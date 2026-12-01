/**
  ******************************************************************************
  * @file    BISS_C.h
  * @brief   MOSRAC DP2035 外圈 BiSS-C（单圈 17 bit）位置读取
  *          协议：ACK(0,变长) -> STR(1) -> CDS(1) -> 17bit 位置 -> ERR -> WRN -> CRC6(取反) -> STP(0)
  *          CRC6：多项式 0x43、MSB first、初值 0、发送前按位取反
  ******************************************************************************
  */
#ifndef __BISS_C_H
#define __BISS_C_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "Usermain.h"

/* ===== 协议参数（供应商 2026-11-27 确认） ===== */
#define BISS_POS_BITS            17U     /* 单圈位置位数 */
#define BISS_CRCLEN              6U      /* CRC 位数 */
#define BISS_NCLK                36U     /* 每帧时钟数：ACK 最多 26 拍 + 28 位帧 */
#define BISS_ERR_ACTIVE_HIGH     1U      /* ERR/WRN 极性：1 = 位为 1 表示故障（待实测确认） */

/* ===== 位时序（TIM3，168 MHz） ===== */
#define BISS_TIM_PSC             0U
#define BISS_TIM_ARR             66U     /* 67 counts/bit -> 2.5075 MHz */
#define BISS_CCR_MA              34U     /* MA 占空比 50.7% */
#define BISS_CCR_SMP             28U     /* 采样点：软件起拍下实测 DMA 读延迟约 6 拍，
                                            CCR1=28 时实际读在 CNT≈34（MA 下降沿/眼中心）。
                                            注：硬件起拍时该值为 9（延迟约 25 拍），
                                            起拍方式变了必须重新扫 CCR1 标定。 */
#define BISS_TRIG_CCR4           2620U   /* 起拍点（中心对齐下取“下数”那一次）：
                                             t = 50.6us - CCR4*5.953ns = 35.0us，
                                             距下一次 ADC 约 15.6us（原来 25.3us）。
                                             CCR4 越大起拍越晚、延迟越小；若帧跨到下一个
                                             ADC 帧率会掉到 ~9880 -> 把 CCR4 调小。*/
#define BISS_USE_CC4E            0U      /* 0 = 不使能 CH4 引脚输出（PA11 是低边 PWM，安全起见不开） */

/* ===== 引脚 ===== */
#define BISS_SLO_BIT             12U     /* PC12 */

typedef struct
{
    uint32_t pos;            /* 17 位原始位置 0..131071 */
    uint16_t err;            /* 编码器 ERR 位（原始值） */
    uint16_t warn;           /* 编码器 WRN 位（原始值） */
    uint8_t  crc_ok;         /* 最近一帧 CRC 是否通过 */
    uint8_t  fault;          /* 按 BISS_ERR_ACTIVE_HIGH 换算后的故障标志 */
    uint32_t frame_cnt;      /* DMA 完成帧计数 */
    uint32_t trig_cnt;       /* 起拍触发计数（DMA2_Ch3 完成次数） */
    uint32_t crc_err_cnt;    /* CRC 错计数 */
    uint32_t no_str_cnt;     /* 找不到 ACK->STR 计数 */
    uint32_t short_cnt;      /* 采样不齐计数 */
} BISS_T;

extern volatile BISS_T g_biss;

void     BiSS_Init(void);                 /* 在 MotorInit() 之前调用 */
void     BiSS_Start(void);                /* software start, call at ADC ISR entry */
void     BiSS_DecodeIfReady(void);        /* call at FOC(ADC) ISR entry */

/* 诊断：起拍时刻距下一次 ADC 的周期数（168 周期 = 1us） */
extern volatile uint32_t g_start_cycles;   /* 起拍时的 DWT 时间戳 */
extern volatile uint32_t g_start_to_adc;   /* 起拍 -> 下一次 ADC 的周期数 */
extern volatile uint32_t g_start_to_adc_us;/* 同上，单位 us（已除以 168） */
extern volatile uint32_t g_adc_period_us;  /* 实测控制周期（us），应 ~50.6 */
extern volatile uint32_t g_decode_cycles;  /* 解码中断耗时（周期数） */
extern volatile uint32_t g_decode_us;      /* 解码中断耗时（us） */
uint8_t  BiSS_Get(BISS_T *out);           /* 主循环取一份快照，返回 crc_ok */
uint16_t BiSS_GetAngle16(void);           /* 17 bit -> 16 bit */
void     BiSS_DumpFrame(char *s);         /* 调试：BISS_NCLK 位 '0'/'1'，s 至少 NCLK+1 字节 */

#ifdef __cplusplus
}
#endif
#endif /* __BISS_C_H */
