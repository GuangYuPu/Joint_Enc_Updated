# 电感编码器 BiSS-C 接口实现规格书 v3

> 目标工程：`MotorControl_XND`（STM32G473RCT6 / LQFP64 / STM32Cube FW_G4 V1.6.3 / EIDE + AC5）
> 目标板：**258_130V1** 的 U97（电机控制 MCU），编码器 = **MOSRAC DP2035A170105B 外圈，BiSS-C**
> 协议依据：`BiSS-C协议解读.md`（供应商 iC-Haus BiSS C 规范 D2 + 供应商书面确认）
> 本文档是实现规格，不是讨论稿。按 §4 写代码、按 §7 调试验收。

---

## 0. 给执行者（AI）的 30 秒摘要

```
MA   : TIM3_CH2 → PB5   ，2.5075 MHz，每帧 48 拍，帧间停在高电平
起拍 : TIM1_CH4 比较 → DMA2_Ch3 写 TIM3->CR1（硬件），比 ADC1 触发晚 25.3 µs
       └ 即 PWM 周期另一半：0~25.3 µs 总线干净，25.3~44.4 µs 只吃 DMA 不吃 CPU
SLO  : PC12（普通 GPIO 输入）
采样 : TIM3_CH1 比较事件 → DMA2_Ch1 → 把 GPIOC->IDR 搬进 slo_raw[48]
停拍 : TIM3_UP → DMA2_Ch2 → 往 TIM3->CR1 写"运行/OPM"序列，硬件精确停在第 48 拍
帧   : ACK(0,变长) → STR(1) → CDS(1) → 17bit 位置 → ERR → WRN → CRC6(取反) → STP(0)
解析 : DMA2_Ch1 传输完成中断 → 找 ACK→STR 上升沿 → 切 27 位 → CRC（取反比对）
```

新增文件：`EncDecode/BISS_C.h`、`EncDecode/BISS_C.c`（完整代码见 §4）。
改动文件：`Core/Src/main.c`（3 行）、`.eide/eide.yml`（1 行）。
**不要**改 `tim.c / spi.c / dma.c / gpio.c / stm32g4xx_it.c`（CubeMX 生成区）。

---

## 1. 关键设计点（与早期版本的四处修正）

方案可行（定时器 burst + DMA 采 IDR + 中断解帧），但和 v1 相比有四处必须改：

### 1.1 MA 实际接在 PB5（TIM3_CH2），不是 PC9

板级网表：`PB5 = PWM_OUT` → U187（MAX14783E）→ `MA±` → CN4.3/4。
所以 **MA 用 TIM3_CH2**（PB5 的唯一定时器复用）；采样触发改用 **TIM3_CH1**（内部比较，不配引脚——PB4 是 485 RX，不能占）。

### 1.2 MA 按 2.5 MHz，但 168 MHz 除不出整数

`168 MHz / 67 = 2.5075 MHz`（+0.3%，最接近）；`168 MHz / 68 = 2.4706 MHz`（−1.2%）。
本方案取 **ARR = 66 → 67 计数/bit → 2.5075 MHz**。协议允许 80 kHz~10 MHz，两种都合法。

### 1.3 MA 起拍错后半拍——把 FOC 计算窗口让出来

ADC1 由 TIM1 的 update（`T1_TRGO`）触发，19.76 kHz、50.6 µs 一拍；**FOC 总计算按 40+ µs 算**，留给 BiSS 的余量只有 ~10.6 µs。

帧长 19.14 µs（48 拍 @2.5075 MHz），放在 50.6 µs 周期的哪里，受三条硬约束：

1. **ADC 采样点前后（t≈0 与 t≈50.6）MA 必须静止**——2.5 MHz 的边沿串进电流采样就是噪声；
2. 解析中断（~3.6 µs）尽量落在 FOC 之后，不打断它；
3. 帧必须在 50.6 µs 内收官。

| 放法 | 结果 |
|---|---|
| 0 ~ 19.1 µs（与 ADC 同刻） | MA 正在 ADC 采样点附近跳变 ✗；解析压进 FOC 最忙的开头 ✗ |
| 40 ~ 59.1 µs（等 FOC 跑完再起） | 帧尾跨过下一次 ADC，MA 边沿正好落在采样点上 ✗ |
| **25.3 ~ 44.4 µs** | 两头都让开，解析落在 44.4 µs（FOC 之后）✓ |

所以起拍定在**半个周期 = ARR 个计数（25.3 µs）**：用 **TIM1_CH4 比较**触发一条 DMA 把 `CEN|ARPE` 写进 `TIM3->CR1`，硬件起拍。

与 FOC（0~40 µs）重叠的只有 25.3~40 这 14.7 µs，而且**只是 DMA 占总线（约 5%），CPU 零参与**；解析中断即使早到，也会因为 FOC 跑在更高优先级的 ADC 中断里而被 NVIC 自动推迟，不会打断计算。

整拍账：**FOC 40 + 解析 3.6 ≈ 43.6 µs < 50.6 µs**，还剩 ~7 µs。帧率不变，仍 = TIM1 update 频率。

### 1.4 解帧逻辑按供应商协议改写（v1 的"固定 38 位帧"不成立）

本编码器（DP2035 外圈）一帧是：

```
ACK(0，长度可变，≥2 拍) → STR(1) → CDS(1) → D17…D0(17 位) → ERR → WRN → CRC6(6 位，取反) → STP(0)
```

- **ACK 长度不是常数**（t_busy 决定），所以帧内字段位置不固定 → 必须**在采样流里找 ACK(0)→STR(1) 的上升沿**再切字段；
- **没有多圈字段**，DLEN = 17 + ERR + WRN = 19；
- **CRC 发送前按位取反**（`~crc & 0x3F`），不是 v1 的直接比较；
- 位置 17 位 = 131072/圈。

---

## 2. 本工程 / 本板现状

### 2.1 时钟 168 MHz（不是 170）

`SystemClock_Config()`：HSE 8 MHz → PLLM=1, PLLN=42, PLLP=2, PLLR=2 → SYSCLK = 168 MHz，AHB/APB1/APB2 全不分频 → **TIM 时钟 = 168 MHz**。

### 2.2 TIM1 = 电流环节拍（本次要复用的就是它）

```
TIM1: 中心对齐, PSC=0, ARR=4250, RCR=1
  → 一个完整 PWM 周期 = 2×ARR = 8500 计数 = 50.6 µs = 19.76 kHz
  → update(TRGO) 每周期一次 → ADC1 触发（电流环，t = 0）
  → 代码里 OrthPLL 的 dt = 50 µs，与此一致
```

> 全文按**实际 168 MHz** 计算：PWM 周期 **50.6 µs**、帧率 **19.76 kHz**（不是标称的 50 µs / 20 kHz）。偏移量用"**ARR 个计数**"表达，与时钟无关。

**本拍的 CPU 预算**：FOC 总计算 **40+ µs**，留给 BiSS 的只有 ~10.6 µs，所以 MA 帧的位置必须精打细算（见 §1.3、§3.5）。

### 2.3 已占用资源（U97 侧）

| 资源 | 用途 | 引脚 |
|---|---|---|
| TIM1 CH1/2/3 | 三相 PWM 高边 U/V/W | PA8/9/10 |
| TIM8 CH1/2/3 | 三相 PWM 高边 A/B/C | PC6/7/8 |
| TIM4_CH1 | 抱闸 PWM | PB6 |
| ADC1/ADC2 + DMA1_Ch1/2 | 电流/温度采样（TIM1_TRGO 触发） | PA0/1、PC2/3 等 |
| SPI1 主 + DMA | 与 U95 通信 | PB12/13/14/15 |
| USART3 + DMA1_Ch3 | printf | PB10/11 |
| **PB5** | **BiSS MA（本次占用）** | U187 |
| **PC12** | **BiSS SLO（本次占用）** | U188 |
| PB4 / PB7 | 减速端 485 RX / 方向 | U193 |
| PC9 / PB2 | 与 U95 握手（TO_MCU2 / TO_MCU1） | 输入 |

### 2.4 ⚠️ PC12 在旧固件里是 SPI3_MOSI（要给 SLO 让路）

`.ioc` 里 `PC12 = SPI3_MOSI`，`Hardware/KTM5900.c` 用 `hspi3` 读 KTM5900 磁编码器——那是**上一代板**的配置。新板 PC12 是 SLO。

- `KTM58_ReadAngle()` 当前**没有任何调用点**，停用安全；
- 操作：注释掉 `MX_SPI3_Init();`（不初始化 SPI3，PC12 保持复位后的输入态，随后被 `BiSS_Init()` 配成上拉输入）；
- 若以后重新生成代码，务必在 CubeMX 里把 SPI3 设成 Disable，否则 PC12 会被 AF6 抢回去。

> 注意：U95（EtherCAT MCU）的 PC12 是 `LAN_MOSI`，那是另一颗芯片、另一套固件，**不冲突**。

### 2.5 编码器参数（协议解读文档 §3.1/§8.2，供应商已确认）

| 项 | 值 |
|---|---|
| 型号 / 通道 | MOSRAC DP2035A170105B，外圈 = BiSS-C = 电机端单圈绝对 |
| 位置位数 | **17**（二进制原码，MSB 先出，0…131071） |
| 帧内数据 | ACK(0,变长) + STR(1) + CDS(1) + 17 位 + ERR + WRN + CRC6 + STP(0) |
| DLEN | 19（17 + ERR + WRN） |
| CRC | 多项式 0x43，init 0，MSB first，**发送前取反** |
| 时钟范围 | 80 kHz ~ 10 MHz |
| t_TO | 12.5 ~ 40 µs |
| t_busy | ≥2 拍，最长 40 µs（实际 2~3 拍） |
| 更新率 | ≤ 20 kHz |
| 电气 | RS-422/485 差分，5 V 供电；板上无 120 Ω 终端 |
| ERR/WRN 极性 | ⚠ 未确认，代码做成宏（默认 1=有效） |

---

## 3. 时序设计

### 3.1 位时序（TIM3，168 MHz）

```
PSC = 0, ARR = 66  →  1 bit = 67 计数 = 398.8 ns  →  2.5075 MHz
CCR2 = 34          →  MA 高 34 拍、低 33 拍，占空比 50.7%（协议要求 40~60%）
CCR1 = 61          →  采样点（下降沿后 27 拍）
```

```
CNT    0 ....... 33 | 34 ....... 66 | 0 ....... 33 | 34 ...... 66
MA   ‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_________________/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_________________
                     ↑下降沿            ↑上升沿 = LAT（编码器锁存）
SLO  ===== 上一拍 ====================|==== 本拍 ====================
                      编码器在此更新   ↑ 数据眼中心 ≈ CNT 67
                              ▲
                              └─ 采样点 CCR1=61（+DMA 延迟 ≈6 拍 → 落在眼中点）
```

**相位说明**：编码器在 MA **下降沿**更新 SLO，主机在 **上升沿**采样；数据眼 = 两个下降沿之间（398.8 ns 宽），中心正好在上升沿。CCR1 = 61 比上升沿早 6 拍，补偿 DMA 请求→总线读的延迟，实际读 `IDR` 落在眼中点，**两侧余量各约 190 ns**（比 5 MHz 方案宽一倍，这是降到 2.5 MHz 的主要好处）。

### 3.2 一帧发多少拍

帧 = 变长 ACK + 28 位（STR/CDS/17/ERR/WRN/CRC6/STP）。

```
N_clk = 48  →  48 × 398.8 ns = 19.14 µs
```

- ACK 最长可容 **19 拍（7.6 µs）**（48 = 1 拍 LAT + ACK + 28 位帧尾），实际只有 2~3 拍，余量足够；
- 若实测 ACK 更长（STR 一直找不到），把 `BISS_NCLK` 加大，但必须满足 `帧时间 + t_TO < 50.6 µs`。

### 3.3 起拍：TIM1_CH4 比较 → DMA 写 CR1（比 ADC 晚半个周期）

```
TIM1（中心对齐，一周期 50.6 µs / 19.76 kHz）
 ├─ update(TRGO) ──────────────► ADC1/ADC2 触发，电流采样（t = 0）
 └─ CH4 比较(CCR4) ─► DMA2_Ch3 ─► 写 TIM3->CR1 = CEN|ARPE（t = 25.3 µs）
                                      └─► MA 从 CNT=0 起 48 拍（25.3 → 44.4 µs）
TIM3 停拍：TIM3_UP ─► DMA2_Ch2 ─► 写 CR1 序列，第 48 拍 OPM 硬件停机
```

- 比较点落在计数器的**另一端**（波峰 ↔ 波谷），正好**半个周期 = ARR 个计数**；
- 触发链是"比较事件 → DMA 写寄存器"，**全程硬件**，CPU 不参与，抖动 ≈ 一次 DMA 传输（约 40 ns）；
- TIM3 **不再用从机触发模式**（`SMCR=0`）：CEN 由 DMA 写入、OPM 负责停，两个动作都是写 `TIM3->CR1`，跟已有的"停拍 DMA"同一套机制；
- 偏移量用**计数**表达（= ARR = 4250），换时钟（168/170 MHz）都不用改，永远是精确的半个周期；
- **安全**：TIM1_CH4 的引脚是 PA11，但板上 PA11 走的是 AF6 = `TIM1_CH1N`（U 相低边），CH4 在 PA11 上属另一个 AF，所以使能 `CC4E` 不会改到低边驱动；首次上电仍建议用示波器扫一眼 PA11/PB9/PA12 没有多余脉冲。

> **为什么比较值不是 `ARR/2`**
>
> 中心对齐模式下一个完整周期 = **2×ARR** 个计数（0→ARR→0），不是 ARR 个计数。所以 `ARR/2 = 2125` 只有**四分之一周期 = 12.65 µs**：起拍落在 12.65 µs，帧尾 31.8 µs 虽然还没撞 ADC，但只给 FOC 留了 12.65 µs。
>
> 要"提前 25.3 µs"，比较点必须落在计数器另一端：
>
> | ADC 触发在 | 比较点应在 | `BISS_TRIG_CCR4` |
> |---|---|---|
> | **波峰**（CNT=ARR，低边全开、适合采电流） | 波谷（CNT=0 之后 1 拍） | **1**（默认） |
> | 波谷（CNT=0） | 波峰之后 1 拍（下降沿数到 ARR-1） | **ARR-1 = 4249** |
>
> 另一个坑：中心对齐模式 1 下**比较标志只在下降计数时置位**，所以 `CCR4 = ARR` 永远不匹配，要压到波峰必须写 `ARR-1`。
>
> 上电后用示波器确认一次（§7 阶段 1）：MA 的第一个下降沿应出现在"下一次 ADC 触发前半个周期"。若 MA 几乎和 ADC 同时起振，说明相位选反，把 `BISS_TRIG_CCR4` 换成另一个值即可——数据本身不受影响，只是没把 FOC 窗口让出来。

### 3.4 停拍：CR1 序列 + OPM（TIM3 没有 RCR）

TIM3 是通用定时器，**没有重复计数器**，OPM 只能"发一拍就停"；TIM1/TIM8 被电机占死。

做法：**TIM3 的 update 事件触发 DMA，往 `TIM3->CR1` 写序列**

- 第 1 ~ 46 次写 `CEN|ARPE`（继续跑）；
- 第 47 次写 `CEN|ARPE|OPM`（置 OPM）；
- 硬件在第 48 个 update **精确清 CEN 停机**，此时 CNT=0、MA 保持高电平（空闲态）。

序列长度 = `N_clk - 1 = 47`。停拍是硬件行为，与 DMA 延迟无关（只要在本拍 67 个计数内写进去，DMA 典型 6~10 拍）。

### 3.5 帧率、CPU 与 FOC 窗口（FOC = 40+ µs）

| 时间（相对 ADC 触发） | 谁在跑 | 代价 |
|---|---|---|
| 0 ~ 25.3 µs | FOC 前段 | 总线完全干净（BiSS 三个 DMA 空闲），ADC 采样点无干扰 |
| 25.3 ~ 40 µs | FOC 后段 + MA 发波 | 只有 DMA 占总线 ~5%，CPU 零参与 |
| 40 ~ 44.4 µs | MA 收尾（FOC 已结束） | — |
| 44.4 ~ 48.0 µs | 解析中断 ~3.6 µs | FOC 若拖到 44.4 之后，由 NVIC 自动推迟 |
| 48.0 ~ 50.6 µs | 空 | 余量 |

- 整拍 CPU：**FOC 40 + 解析 3.6 ≈ 43.6 µs**，还剩 ~7 µs；
- 帧率 = TIM1 update = **19.76 kHz**（50.6 µs），与电流环同节拍；
- 位置延迟：LAT 在起拍后 0.4 µs（≈25.7 µs），到下一拍控制环使用 ≈ 25.3 µs —— 比 v2 的整周期还小；
- 若实测 ACK 只有 2~3 拍，可把 `BISS_NCLK` 从 48 降到 36（帧 14.3 µs），再省 4.8 µs 余量。

> 若 TIM1 停（电机使能关掉），就没有比较事件 → 没有 MA → 位置不再更新。这是正常的，`frame_cnt` 不涨即可判断。

---

## 4. 实现

### 4.1 参数宏

```c
/* ===== 协议参数（供应商已确认） ===== */
#define BISS_POS_BITS        17      /* 位置位数 */
#define BISS_CRCLEN          6       /* CRC 位数 */
#define BISS_NCLK            48      /* 每帧时钟数（>= ACK + 28） */
#define BISS_ERR_ACTIVE_HIGH 1       /* ERR/WRN 极性：1=位为1表示故障（待实测确认） */

/* ===== 时序参数：168 MHz ===== */
#define BISS_TIM_PSC         0
#define BISS_TIM_ARR         66      /* 67 计数/bit -> 2.5075 MHz */
#define BISS_CCR_MA          34      /* 50.7% */
#define BISS_CCR_SMP         61      /* 采样点（下降沿后 27 拍） */

/* ===== 起拍比较点：TIM1_CH4 的 CCR4 ===== */
#define BISS_TRIG_CCR4       1       /* 波谷+1 拍；若示波器看相位反了改成 4249 (ARR-1) */
```

> 若一定要 2.5 MHz **以下**：`ARR=67` → 2.4706 MHz（`CCR_MA=34`、`CCR_SMP=61` 不变），其余不用改。

### 4.2 `EncDecode/BISS_C.h`

```c
#ifndef __BISS_C_H
#define __BISS_C_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ===== 协议参数（供应商已确认） ===== */
#define BISS_POS_BITS        17
#define BISS_CRCLEN          6
#define BISS_NCLK            48
#define BISS_ERR_ACTIVE_HIGH 1

/* ===== 时序参数：168 MHz ===== */
#define BISS_TIM_PSC         0
#define BISS_TIM_ARR         66
#define BISS_CCR_MA          34
#define BISS_CCR_SMP         61
#define BISS_TRIG_CCR4       1       /* TIM1_CH4 比较值：1 或 4249(ARR-1) */

/* ===== 引脚 ===== */
#define BISS_MA_PORT         GPIOB
#define BISS_MA_PIN          GPIO_PIN_5      /* TIM3_CH2 */
#define BISS_SLO_PORT        GPIOC
#define BISS_SLO_PIN         GPIO_PIN_12     /* SLO 输入 */
#define BISS_SLO_BIT         12

typedef struct
{
    uint32_t pos;            /* 17 位原始位置，0..131071 */
    uint16_t err;            /* 编码器 ERR 位 */
    uint16_t warn;           /* 编码器 WRN 位 */
    uint8_t  crc_ok;         /* 最近一帧 CRC 是否通过 */
    uint32_t frame_cnt;      /* DMA 完成次数 */
    uint32_t crc_err_cnt;    /* CRC 错次数 */
    uint32_t no_str_cnt;     /* 没找到 ACK→STR 次数 */
    uint32_t short_cnt;      /* 采样不足次数 */
} BISS_T;

extern volatile BISS_T g_biss;

void     BiSS_Init(void);
uint8_t  BiSS_Get(BISS_T *out);      /* 主循环调用；返回最近一帧是否有效 */
uint16_t BiSS_GetAngle16(void);      /* 17 位位置 → 0..65535 */
void     BiSS_DumpFrame(char *s);    /* 调试：打成 BISS_NCLK 个 '0'/'1'，s 至少 49 字节 */

#ifdef __cplusplus
}
#endif
#endif /* __BISS_C_H */
```

### 4.3 `EncDecode/BISS_C.c`（完整代码）

```c
#include "BISS_C.h"

volatile BISS_T g_biss;

static volatile uint32_t slo_raw[BISS_NCLK] __ALIGNED(4);
static uint32_t          biss_cr1_seq[BISS_NCLK - 1] __ALIGNED(4);
static uint32_t          biss_start_val = TIM_CR1_CEN | TIM_CR1_ARPE;

static DMA_HandleTypeDef hdma_slo;    /* TIM3_CH1 -> GPIOC->IDR */
static DMA_HandleTypeDef hdma_stop;   /* TIM3_UP  -> TIM3->CR1  */
static DMA_HandleTypeDef hdma_start;  /* TIM1_CH4 -> TIM3->CR1  */

/* ---------- CRC6: 0x43, init 0, MSB first ---------- */
static uint8_t crc6_update(uint8_t crc, uint8_t bit)
{
    uint8_t inv = (uint8_t)(((crc >> 5) & 1u) ^ (bit & 1u));
    crc = (uint8_t)((crc << 1) & 0x3Fu);
    if (inv != 0u) crc ^= 0x03u;
    return crc;
}

/* ---------- 武装两个 DMA（每帧一次） ---------- */
static void biss_arm(void)
{
    DMA2_Channel1->CCR &= ~DMA_CCR_EN;
    DMA2->IFCR          = DMA_IFCR_CGIF1;
    DMA2_Channel1->CMAR  = (uint32_t)slo_raw;
    DMA2_Channel1->CNDTR = BISS_NCLK;
    DMA2_Channel1->CCR  |= (DMA_CCR_EN | DMA_CCR_TCIE);

    DMA2_Channel2->CCR &= ~DMA_CCR_EN;
    DMA2->IFCR          = DMA_IFCR_CGIF2;
    DMA2_Channel2->CMAR  = (uint32_t)biss_cr1_seq;
    DMA2_Channel2->CNDTR = BISS_NCLK - 1;
    DMA2_Channel2->CCR  |= DMA_CCR_EN;
}

/* ---------- 解帧 ---------- */
static void biss_decode(void)
{
    uint32_t i, s = 0xFFFFFFFFu, crc, crc_rx, pos;

    g_biss.frame_cnt++;
    g_biss.crc_ok = 0;

    if (DMA2_Channel1->CNDTR != 0u) { g_biss.short_cnt++; return; }

    /* 找 ACK(0) -> STR(1) 上升沿 */
    for (i = 0; (i + 28u) < BISS_NCLK; i++)
    {
        if ((((slo_raw[i]     >> BISS_SLO_BIT) & 1u) == 0u) &&
            (((slo_raw[i + 1] >> BISS_SLO_BIT) & 1u) == 1u))
        {
            s = i + 1u;
            break;
        }
    }
    if (s == 0xFFFFFFFFu) { g_biss.no_str_cnt++; return; }

    /* CRC：17 位位置 + ERR + WRN = 19 位（不含 STR/CDS/STP） */
    crc = 0;
    for (i = s + 2u; i <= s + 2u + BISS_POS_BITS + 1u; i++)
        crc = crc6_update(crc, (uint8_t)((slo_raw[i] >> BISS_SLO_BIT) & 1u));

    crc_rx = 0;
    for (i = s + 2u + BISS_POS_BITS + 2u;
         i <  s + 2u + BISS_POS_BITS + 2u + BISS_CRCLEN; i++)
        crc_rx = (crc_rx << 1) | ((slo_raw[i] >> BISS_SLO_BIT) & 1u);

    if (((~crc) & 0x3Fu) != crc_rx) { g_biss.crc_err_cnt++; return; }   /* 发送前取反 */

    pos = 0;
    for (i = s + 2u; i < s + 2u + BISS_POS_BITS; i++)
        pos = (pos << 1) | ((slo_raw[i] >> BISS_SLO_BIT) & 1u);

    g_biss.pos    = pos;
    g_biss.err    = (uint16_t)((slo_raw[s + 2u + BISS_POS_BITS]     >> BISS_SLO_BIT) & 1u);
    g_biss.warn   = (uint16_t)((slo_raw[s + 2u + BISS_POS_BITS + 1u] >> BISS_SLO_BIT) & 1u);
    g_biss.crc_ok = 1;
}

/* ---------- 采样完成中断：解帧 + 重新武装 ---------- */
void DMA2_Channel1_IRQHandler(void)
{
    DMA2->IFCR = DMA_IFCR_CGIF1;

    /* 兜底停机并清 OPM，为下一次 CH4 比较做准备 */
    TIM3->CR1 = 0;
    TIM3->CNT = 0;

    biss_decode();
    biss_arm();

    TIM3->CR1 = TIM_CR1_ARPE;        /* CEN=0：等下一次 CH4 比较（DMA 会写 CEN|ARPE） */
}

/* ---------- 初始化 ---------- */
void BiSS_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint32_t i;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* PB5 = TIM3_CH2 = MA（AF2，板上 R185 10k 下拉，输出推挽高电平覆盖它） */
    gpio.Pin       = BISS_MA_PIN;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(BISS_MA_PORT, &gpio);

    /* PC12 = SLO 输入 */
    gpio.Pin       = BISS_SLO_PIN;
    gpio.Mode      = GPIO_MODE_INPUT;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Alternate = 0;
    HAL_GPIO_Init(BISS_SLO_PORT, &gpio);

    /* ---- TIM3：CH2=MA，CH1=采样触发（不配引脚，PB4 是 485 RX） ---- */
    TIM3->CR1   = 0;
    TIM3->SMCR  = 0;                           /* 不用从机触发：CEN 由 DMA 写 */
    TIM3->PSC   = BISS_TIM_PSC;
    TIM3->ARR   = BISS_TIM_ARR;
    TIM3->CCR2  = BISS_CCR_MA;
    TIM3->CCR1  = BISS_CCR_SMP;
    TIM3->CCMR1 = (6u << 12) | (1u << 11)      /* OC2 = PWM1 + 预装载 */
                | (6u << 4)  | (1u << 3);      /* OC1 = PWM1 + 预装载 */
    TIM3->CCER  = TIM_CCER_CC2E | TIM_CCER_CC1E;
    TIM3->EGR   = TIM_EGR_UG;                  /* 载入 PSC/ARR/CCR */
    TIM3->SR    = 0;
    TIM3->DIER  = TIM_DIER_UDE | TIM_DIER_CC1DE;

    /* ---- DMA2_Ch1：TIM3_CH1 -> GPIOC->IDR ---- */
    hdma_slo.Instance                 = DMA2_Channel1;
    hdma_slo.Init.Request             = DMA_REQUEST_TIM3_CH1;
    hdma_slo.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_slo.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_slo.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_slo.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_slo.Init.MemDataAlignment    = DMA_MDATAALIGN_WORD;
    hdma_slo.Init.Mode                = DMA_NORMAL;
    hdma_slo.Init.Priority            = DMA_PRIORITY_VERY_HIGH;
    if (HAL_DMA_Init(&hdma_slo) != HAL_OK) { Error_Handler(); }

    /* ---- DMA2_Ch2：TIM3_UP -> TIM3->CR1 ---- */
    hdma_stop.Instance                 = DMA2_Channel2;
    hdma_stop.Init.Request             = DMA_REQUEST_TIM3_UP;
    hdma_stop.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_stop.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_stop.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_stop.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_stop.Init.MemDataAlignment    = DMA_MDATAALIGN_WORD;
    hdma_stop.Init.Mode                = DMA_NORMAL;
    hdma_stop.Init.Priority            = DMA_PRIORITY_VERY_HIGH;
    if (HAL_DMA_Init(&hdma_stop) != HAL_OK) { Error_Handler(); }
    DMA2_Channel2->CPAR = (uint32_t)&TIM3->CR1;

    /* ---- DMA2_Ch3：TIM1_CH4 -> TIM3->CR1（写 CEN 起拍），循环 1 次 ---- */
    hdma_start.Instance                 = DMA2_Channel3;
    hdma_start.Init.Request             = DMA_REQUEST_TIM1_CH4;
    hdma_start.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_start.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_start.Init.MemInc              = DMA_MINC_DISABLE;    /* 只有 1 个常量 */
    hdma_start.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_start.Init.MemDataAlignment    = DMA_MDATAALIGN_WORD;
    hdma_start.Init.Mode                = DMA_CIRCULAR;        /* 传完自动重装，永久有效 */
    hdma_start.Init.Priority            = DMA_PRIORITY_VERY_HIGH;
    if (HAL_DMA_Init(&hdma_start) != HAL_OK) { Error_Handler(); }
    DMA2_Channel3->CPAR  = (uint32_t)&TIM3->CR1;
    DMA2_Channel3->CMAR  = (uint32_t)&biss_start_val;
    DMA2_Channel3->CNDTR = 1;
    DMA2_Channel3->CCR  |= DMA_CCR_EN;

    /* ---- CR1 序列：前 N-2 次"继续跑"，最后一次"置 OPM" ---- */
    for (i = 0; i < (uint32_t)(BISS_NCLK - 2); i++)
        biss_cr1_seq[i] = TIM_CR1_CEN | TIM_CR1_ARPE;
    biss_cr1_seq[BISS_NCLK - 2] = TIM_CR1_CEN | TIM_CR1_ARPE | TIM_CR1_OPM;

    HAL_NVIC_SetPriority(DMA2_Channel1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA2_Channel1_IRQn);

    g_biss.pos = 0;
    g_biss.crc_ok = 0;

    biss_arm();
    TIM3->CR1 = TIM_CR1_ARPE;                  /* CEN=0，等第一次 CH4 比较 */

    /* ---- 最后才接上 TIM1_CH4 的比较触发（避免初始化中途起拍） ---- */
    TIM1->CCR4  = BISS_TRIG_CCR4;
    TIM1->CCMR2 |= (6u << 12) | (1u << 11);    /* OC4 = PWM1 + 预装载（CH4 无引脚） */
    TIM1->CCER  |= TIM_CCER_CC4E;
    TIM1->DIER  |= TIM_DIER_CC4DE;             /* CC4 事件 -> DMA 请求 */
}

/* ---------- 对外接口（只在主循环调用） ---------- */
uint8_t BiSS_Get(BISS_T *out)
{
    if (out == 0) { return 0; }
    __disable_irq();
    *out = g_biss;
    __enable_irq();
    return out->crc_ok;
}

uint16_t BiSS_GetAngle16(void)               /* 17 → 16 位 */
{
    return (uint16_t)(g_biss.pos >> (BISS_POS_BITS - 16));
}

void BiSS_DumpFrame(char *s)
{
    uint32_t i;
    if (s == 0) { return; }
    for (i = 0; i < (uint32_t)BISS_NCLK; i++)
        s[i] = (((slo_raw[i] >> BISS_SLO_BIT) & 1u) != 0u) ? '1' : '0';
    s[BISS_NCLK] = '\0';
}
```

### 4.4 中断归属

`DMA2_Channel1_IRQHandler` **定义在 `BISS_C.c`**，不要写进 `stm32g4xx_it.c`：
- 启动文件里是 weak 的 `Default_Handler`，强符号直接覆盖；
- `stm32g4xx_it.c` 是 CubeMX 生成区，重新生成会被清；
- 现在 it.c 里没有 DMA2 的 handler，不会重复定义。
- **不启用** TIM3 的 update 中断（UIF 不用）。

### 4.5 `main.c` 改动（3 行）

```c
#include "BISS_C.h"                       /* ① USER CODE Includes 区 */

  MX_GPIO_Init();
  MX_DMA_Init();                          /* 必须在 BiSS_Init 前（DMAMUX 时钟） */
  ...
  // MX_SPI3_Init();                      /* ② 注释掉：PC12 让给 SLO */
  ...
  /* USER CODE BEGIN 2 */
  BiSS_Init();                            /* ③ 放在 MotorInit() 之前（TIM1 未启动时先武装好） */
  MotorInit();
```

> 顺序其实不敏感（第一次触发必然发生在 TIM1 启动之后），但放在 `MotorInit()` **之前**更干净：TIM1 一启动，第一帧就同步跟上。

### 4.6 EIDE 工程加文件

`.eide/eide.yml` 的 `EncDec` 目录下加一行：

```yaml
    - name: EncDec
      files:
        - path: EncDecode/AmpS.c
        - path: EncDecode/EncCalib.c
        - path: EncDecode/OrthPLL.c
        - path: EncDecode/FFT.c
        - path: EncDecode/BISS_C.c        # ← 新增
```

### 4.7 调试打印（可选）

```c
case 5 :
    printf_DMA("biss:%u,%u,%u,%u,%u\n", g_biss.pos, g_biss.crc_ok,
               g_biss.crc_err_cnt, g_biss.no_str_cnt, g_biss.frame_cnt);
    break;
```

**禁止**在中断里调用 `printf_DMA`（USART3 DMA 冲突，且阻塞到发送完成）。

---

## 5. 解帧

### 5.1 找 ACK→STR

```
采样流（每格 = 1 拍）：
 idx : 0    1    2    3    4    5   ...  21   22   ...  27   28
 SLO : 1    0    0    1    1    d16 ...  d0   ERR  WRN  C5..C0  STP(0)
        ↑    └─ACK─┘   ↑    ↑
       LAT          STR   CDS
```

- 扫描 `slo_raw[i]==0 && slo_raw[i+1]==1`，第一个满足的 `i+1` 就是 STR；
- ACK 长度可变（≥2 拍），所以 STR 位置每帧可能不同，**不能写死下标**；
- 找不到 → `no_str_cnt++`（编码器没应答 / MA 没到 / 时钟太少）。

### 5.2 字段

| 相对 STR 的位置 | 内容 | 位数 |
|---|---|---|
| s | STR = 1 | 1 |
| s+1 | CDS（过程数据时为 1） | 1 |
| s+2 … s+18 | **位置 D16…D0**（MSB 先出） | 17 |
| s+19 | ERR | 1 |
| s+20 | WRN | 1 |
| s+21 … s+26 | CRC5…CRC0 | 6 |
| s+27 | STP = 0（可选校验） | 1 |

### 5.3 CRC（与 v1 不同：要取反）

- 覆盖 **s+2 … s+20 共 19 位**（位置 + ERR + WRN），不含 STR/CDS/STP；
- 多项式 0x43（x⁶+x+1），初值 0，MSB first；
- **发送前按位取反**：校验时比较 `(~crc) & 0x3F == crc_rx`。

> 参考实现见 `BiSS-C协议解读.md` §5，两种写法（移位进 MSB / 末尾补 6 个 0）数学等价，我都用 3000 组随机数据对拍过多项式长除法，0 不匹配。

### 5.4 判据

一帧有效需要同时满足：`CNDTR==0`（48 个样本齐）、找到 STR、CRC 通过、（可选）STP==0。
`ERR/WRN` 为 1 时（默认极性）表示编码器报故障/警告，位置仍可用但应记录。

---

## 6. 与现有编码器结构对接

现有工程跑"正余弦 + 正交 PLL"（`EncDecode/OrthPLL.c`，`ENCOD_PLL.ANGLE_ROTOR_MINT` 为 0..65535）。

建议分两步：

1. **先只读不接**：`BiSS_Init()` 后，用 `PrintType=5` 看 `pos / crc_ok / no_str_cnt`，确认 CRC 全过、转轴时 `pos` 连续；
2. **再接管角度**：

```c
if (g_biss.crc_ok)
{
    ENCOD_PLL.ANGLE_ROTOR_MINT = BiSS_GetAngle16();   /* 0..65535 */
}
```

17 位 → 16 位的截断会丢 1 位分辨率（131072 → 65536），对 FOC 够用；若要全分辨率，把 `ANGLE_ROTOR_MINT` 链路改成 32 位。

> 方向相反时用 `65535 - x`；零位对齐沿用现有标定流程（`EncCalib.c`）。

---

## 7. 调试与验收（按顺序）

### 阶段 0：静态检查

1. 编译通过；`frame_cnt` 在涨（说明 TIM1 在跑、DMA 在搬）。
2. 不接编码器：`crc_err_cnt` / `no_str_cnt` 全涨（SLO 上拉全 1，找不到 0）——**正常**。
3. 示波器：PB5 在 **ADC 触发后半个周期（~25.3 µs）** 应有 48 拍、2.5 MHz 的 burst。

### 阶段 1：时序（示波器）

| 测点 | 期望 |
|---|---|
| PB5（MA） | 每帧 **48 个下降沿**，频率 2.5075 MHz，占空比 ~50%，帧间保持高，**周期 50.6 µs** |
| PC12（SLO） | 有数据在动；ACK 段为低（≥2 拍） |
| 起拍时刻 | 比 ADC 触发（TIM1 update）晚**半个周期 ≈ 25.3 µs**；起拍后 202 ns 出现 MA 第一个下降沿、399 ns 出现第一个上升沿（LAT） |

**起拍相位怎么确认**（这是 v3 的核心）：示波器同时看 PB5（MA）和任一相高边 PWM（如 PC6）。ADC 采样点在 PWM 的**波峰**（低边全开），MA 应该在**波谷**起振。

- 若 MA 恰好和 ADC 同时起振 → `CCR4` 相位选反了，把 `BISS_TRIG_CCR4` 从 `1` 改成 `4249`；
- 数据本身不受影响（帧是自包含的），只是没把前 25.3 µs 的 FOC 窗口让出来。

**数下降沿 = 48** 是关键：少 → 序列长度写成 `NCLK`（OPM 提前）；多 → 写成 `NCLK-2`；一直不停 → 最后一项没含 `TIM_CR1_OPM`。

### 阶段 2：位流（不接控制环）

```c
char bits[BISS_NCLK + 1];
BiSS_DumpFrame(bits);
printf_DMA("raw:%s pos:%u crc:%u nostr:%u\n", bits, g_biss.pos, g_biss.crc_ok, g_biss.no_str_cnt);
```

判读：

- 开头应是 `1`（LAT 空闲高）→ 若干 `0`（ACK）→ `1`（STR）；
- `no_str_cnt` 不涨 = ACK 长度在 48 拍以内；
- `crc_ok=1`；转轴时 `pos` 平滑变化（17 位，0..131071）。

### 阶段 3：相位细调

调试器里直接改 `TIM3->CCR1`（有预装载，下一周期生效，**不用重新编译**），从 50 扫到 66，看 `crc_err_cnt`：

- 应出现约 20~30 拍宽的"全对窗口"，取正中（预期 61 附近）；
- 窗口很窄或全错 → 先怀疑 TIM1_CH4 的比较没接通（MA 根本没起振）或 CRC 覆盖/取反；
- 若窗口整体偏左/偏右很多 → DMA 延迟与预估不同，按实测中心写回 `BISS_CCR_SMP`。

### 阶段 4：连续跑

- 10^6 帧，`crc_err_cnt` < 10；
- 与电流环同步检查：`frame_cnt` 应等于 PWM 周期数（示波器数 1 秒 ≈ 19760）。

### 验收标准

- [ ] MA burst = 48 拍，2.5075 MHz，帧周期 50.6 µs，**比 ADC 晚半个周期起拍**
- [ ] 10^6 帧内 CRC 错误 < 10，`no_str_cnt` = 0
- [ ] `pos` 随轴转动连续、无跳变，分辨率 131072/圈
- [ ] 位置延迟 ≤ 1 个电流环周期（实际 ~25.3 µs）
- [ ] **前 25.3 µs 内 PB5 无跳变、BiSS 三个 DMA 无活动**（给 FOC 的干净窗口）
- [ ] 整拍 CPU：FOC(40) + 解析(3.6) < 48 µs，留 2 µs 以上余量
- [ ] CPU 占用 < 10%

---

## 8. 故障排查

| 现象 | 可能原因 | 处理 |
|---|---|---|
| `frame_cnt` 不涨 | TIM1 没跑 / DMA2 时钟没开 / NVIC 没使能 / 起拍 DMA 没接通 | 查 `__HAL_RCC_DMA2_CLK_ENABLE()`、TIM1 是否使能、DMA2_Ch3 是否 `EN` |
| PB5 无波形 | 起拍链路断：`TIM1->DIER.CC4DE` 没开 / DMA2_Ch3 没武装 / `CCR4` 没配上 / CC2E 没使能 / AF 不对 | 依次查 `DIER`、DMA2_Ch3 的 `EN+CNDTR`、`TIM1->CCR4`、`TIM3->CCER`、`CCMR1`、PB5 的 AF2 |
| MA 起振时刻和 ADC 撞在一起 | `CCR4` 相位选反（ADC 在波谷而不是波峰） | 把 `BISS_TRIG_CCR4` 从 1 改成 4249（或反之） |
| MA 连续不停 | OPM 序列长度错 / `DIER.UDE` 没开 / DMA2_Ch2 没武装 | 序列长度 = `NCLK-1`、末项含 `OPM`、`DIER` 要有 `UDE` |
| 只有 47 拍 / 49 拍 | 序列长度写成 `NCLK` / `NCLK-2` | 按 §3.4 改 |
| 位流全 1 | 编码器没应答：MA 没到、供电、线序（见协议解读 §8.3）、t_busy 超窗 | 示波器看 MA/SLO；先解决线序 |
| 位流全 0 | SLO 被拉死（线序/短路） | 断电查线 |
| `no_str_cnt` 一直涨 | ACK 太长（>19 拍，帧装不下）或 SLO 无跳变 | 加大 `BISS_NCLK`；确认 MA 频率 |
| CRC 全错但位流像数据 | 取反忘了 / 覆盖位数错 / 对齐差 1 位 | 检查 `(~crc)`、19 位、试 s±1 |
| CRC 偶错 | 相位余量不足 / 采样被更高优先级 ISR 拖后 | 把 `CCR1` 调到窗口中心；确认 DMA2 通道优先级是 Very High |
| 位置乱跳 | 位序/位数错、ACK 误判 | 转轴看哪几位在变；确认 DLEN=19 |

---

## 附录 A：与 `BiSS-C协议解读.md` 的分工

| 内容 | 看哪份 |
|---|---|
| 协议原理、字段、时间参数、供应商参数确认状态 | **协议解读**（§1~§8） |
| 线序风险、CRC 参考实现、周期预算 | **协议解读**（§5、§7.3、§8.3） |
| 本工程的具体寄存器/引脚/中断/代码 | **本文档** |

## 附录 B：为什么用 1× 采样，而不是协议解读建议的 4×

- 本方案采样时钟与 MA **同一个定时器、同一相位**，起拍由硬件 DMA 写 CR1 完成（不经中断）→ 相位确定、无漂移，1× 采样的余量已经是 **±190 ns**（2.5 MHz）；
- 4× 需要第二个定时器（9.88 MHz 与 2.5 MHz 不成整数比）或 4 个比较通道 + 4 路 DMA，复杂度翻倍，而收益主要是抗"未知固定延迟"——本方案可以直接用 `CCR1` 标定掉；
- 若现场 CRC 错误率仍高（>10⁻⁴），再按"4 个比较通道 + 4 个 DMA 通道 + 软件交织"升级，接口不变。

## 附录 C：参数速查

| 项目 | 值 |
|---|---|
| TIM3 时钟 | 168 MHz |
| 位宽 | 67 counts = 398.8 ns |
| MA 频率 | 2.5075 MHz（ARR=66） |
| MA 占空比 | 50.7%（CCR2=34） |
| 采样点 | CNT=61（CCR1） |
| 每帧时钟 | 48 拍 = 19.14 µs |
| 起拍源 | TIM1_CH4 比较 + DMA2_Ch3，比 ADC 晚半个周期 |
| 起拍比较值 | `CCR4 = 1`（或 4249，按相位） |
| 帧周期 | 50.6 µs / 19.76 kHz |
| 帧占位 | 25.3 ~ 44.4 µs（前 25.3 µs 总线干净） |
| 缓冲 | 48 × uint32 = 192 B |
| CR1 序列长度 | 47 |
| 中断 | DMA2_Ch1，优先级 2 |
| CPU | ≈7% |
| CRC | 0x43 / init 0 / MSB first / 取反 |

---

*v3 · 依据 `BiSS-C协议解读.md` 与 258_130V1 网表 · 相对 v2：起拍改为 TIM1_CH4 比较 + DMA 写 CR1（比 ADC 晚半个周期，前 25.3 µs 让给 FOC）、TIM3 不再用从机触发、DMA 一律 Very High*
