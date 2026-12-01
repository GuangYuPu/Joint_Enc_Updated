/**
 ******************************************************************************
 * @file    BISS_C.c
 * @brief   BiSS-C 单圈位置读取（TIM3 发 MA burst + DMA 采 GPIOC->IDR + 软件解帧）
 *
 *  硬件：
 *    PB5  = TIM3_CH2 (AF2)  -> U187 -> MA+/- -> 编码器
 *    PC12 = GPIO 输入上拉   <- U188 <- SLO+/- <- 编码器
 *
 *  时序（168 MHz）：
 *    1 bit = 67 counts = 398.8 ns -> 2.5075 MHz
 *    TIM1_CH4 比较（半个周期处）-> DMA2_Ch3 写 TIM3->CR1 起拍
 *    即 MA 起拍比下一次 ADC1 触发早 25.3 us
 *    TIM3_UP -> DMA2_Ch2 写 CR1 序列，第 54 拍由 OPM 硬件停机
 *    TIM3_CH1 比较 -> DMA2_Ch1 每次搬 GPIOC->IDR（1 拍 1 个样本）
 *    MA 下降沿在 CNT=34；CH1 比较点 CCR1=9，提前约 25 拍补偿 DMA 读延迟，
 *    使实际读到 IDR 的时刻正好落在 MA 下降沿（= 数据眼中心，两侧各约半拍余量）
 *
 *  说明：本编码器 ACK 段约 10 us（约 26 拍），故 BISS_NCLK = 54。
 ******************************************************************************
 */
#include "BISS_C.h"

volatile BISS_T g_biss;
volatile uint32_t g_start_cycles = 0;
volatile uint32_t g_start_to_adc = 0;
volatile uint32_t g_start_to_adc_us = 0;
volatile uint32_t g_adc_period_us = 0;
volatile uint32_t g_decode_cycles = 0;
volatile uint32_t g_decode_us = 0;

static volatile uint32_t slo_raw[BISS_NCLK] __ALIGNED(4);
static uint32_t biss_cr1_seq[BISS_NCLK - 1U] __ALIGNED(4);
static uint32_t biss_start_val = TIM_CR1_CEN | TIM_CR1_ARPE;

static DMA_HandleTypeDef hdma_slo;   /* TIM3_CH1 -> GPIOC->IDR */
static DMA_HandleTypeDef hdma_stop;  /* TIM3_UP  -> TIM3->CR1  */
static DMA_HandleTypeDef hdma_start; /* TIM1_CH4 -> TIM3->CR1  */

/* ---------- CRC6：poly 0x43、MSB first、初值 0；末尾补 6 个 0 才是 CRC ---------- */
static uint8_t crc6_bit(uint8_t crc, uint8_t bit)
{
    uint8_t msb = (uint8_t)((crc >> 5) & 1U);
    crc = (uint8_t)(((crc << 1) | (bit & 1U)) & 0x3FU);
    if (msb != 0U)
    {
        crc ^= 0x03U;
    }
    return crc;
}

static void biss_decode(void);   /* 前置声明：BiSS_DecodeIfReady 在定义前就要调用 */

/* ---------- 每帧武装两个 DMA ---------- */
static void biss_arm(void)
{
    DMA2_Channel1->CCR &= ~DMA_CCR_EN;
    DMA2->IFCR = DMA_IFCR_CGIF1;
    DMA2_Channel1->CMAR = (uint32_t)slo_raw;
    DMA2_Channel1->CNDTR = BISS_NCLK;
    DMA2_Channel1->CCR |= DMA_CCR_EN;   /* 解码已移到 ADC 中断，不用 TC 中断 */

    DMA2_Channel2->CCR &= ~DMA_CCR_EN;
    DMA2->IFCR = DMA_IFCR_CGIF2;
    DMA2_Channel2->CMAR = (uint32_t)biss_cr1_seq;
    DMA2_Channel2->CNDTR = BISS_NCLK - 1U;
    DMA2_Channel2->CCR |= DMA_CCR_EN;
}

/* ---------- decode if the previous frame is complete ----------
 * 在 FOC(ADC) 中断开头调用：
 *   - 帧已采满(CNDTR==0) -> 同步解码，FOC 立刻用到最新位置
 *   - 帧还没采满      -> short_cnt++（说明起拍太晚，帧跨到 ADC 之后了）
 * 这样 FOC 的启动时刻固定，不会被高优先级解码中断抢占产生抖动
 *------------------------------------------------------------ */
void BiSS_DecodeIfReady(void)
{
    uint32_t t0;

    if (DMA2_Channel1->CNDTR != 0U)
    {
        g_biss.short_cnt++;     /* 帧没采满：起拍太晚 */
        return;
    }

    t0 = DWT->CYCCNT;
    biss_decode();
    g_decode_cycles = DWT->CYCCNT - t0;
    g_decode_us = g_decode_cycles / 168U;

    if (g_biss.crc_ok != 0U)
    {
        g_biss.frame_cnt++;
        SLO_FLAG = 1;
    }
}

/* ---------- software start: called at the beginning of ADC ISR ---------- */
void BiSS_Start(void)
{
    TIM3->CR1 = 0U;                  /* force stop (clear CEN / OPM) */
    TIM3->CNT = 0U;
    biss_arm();                      /* arm Ch1 (samples) + Ch2 (stop seq) */
    TIM3->CR1 = TIM_CR1_CEN | TIM_CR1_ARPE;
}

/* ---------- TIM1_CH4 比较中断：周期中点起拍 ---------- */
void TIM1_CC_IRQHandler(void)
{
    if ((TIM1->SR & TIM_SR_CC4IF) != 0U)
    {
        TIM1->SR = ~TIM_SR_CC4IF;
        /* CCR4 在中心对齐下每周期匹配两次（上数/下数各一次），
           只认“下数”那一次 = 周期后半段 = 靠近下一次 ADC */
        if ((TIM1->CR1 & TIM_CR1_DIR) != 0U)
        {
            BiSS_Start();
            g_start_cycles = DWT->CYCCNT;   /* 记录起拍时刻 */
        }
    }
}

/* ---------- 解帧 ---------- */
static void biss_decode(void)
{
    uint32_t i;
    uint32_t s = 0xFFFFFFFFU;
    uint32_t crc = 0U;
    uint32_t crc_rx = 0U;
    uint32_t pos = 0U;

    // g_biss.frame_cnt++;
    g_biss.crc_ok = 0U;

    /* 54 个样本必须全齐 */
    if (DMA2_Channel1->CNDTR != 0U)
    {
        g_biss.short_cnt++;
        return;
    }

    /* 找 ACK(0) -> STR(1) 上升沿；之后 s 指向 STR 位 */
    for (i = 0U; (i + 28U) < BISS_NCLK; i++)
    {
        if ((((slo_raw[i] >> BISS_SLO_BIT) & 1U) == 0U) &&
            (((slo_raw[i + 1U] >> BISS_SLO_BIT) & 1U) == 1U))
        {
            s = i + 1U;
            break;
        }
    }
    if ((s == 0xFFFFFFFFU) || ((s + 28U) > BISS_NCLK))
    {
        g_biss.no_str_cnt++;
        return;
    }

    /* CRC 覆盖 s+2 .. s+20 共 19 位（17 位置 + ERR + WRN） */
    for (i = s + 2U; i <= (s + 2U + BISS_POS_BITS + 1U); i++)
    {
        crc = crc6_bit(crc, (uint8_t)((slo_raw[i] >> BISS_SLO_BIT) & 1U));
    }
    for (i = 0U; i < 6U; i++)
    {
        crc = crc6_bit(crc, 0U); /* 乘 x^6：末尾补 6 个 0 */
    }
    crc = (~crc) & 0x3FU; /* 发送前取反 */

    /* 接收到的 CRC：s+21 .. s+26 */
    for (i = s + 2U + BISS_POS_BITS + 2U;
         i < (s + 2U + BISS_POS_BITS + 2U + BISS_CRCLEN); i++)
    {
        crc_rx = (crc_rx << 1) | ((slo_raw[i] >> BISS_SLO_BIT) & 1U);
    }

    if (crc != crc_rx)
    {
        g_biss.crc_err_cnt++;
        return;
    }

    /* 取 17 位位置（MSB first） */
    for (i = s + 2U; i < (s + 2U + BISS_POS_BITS); i++)
    {
        pos = (pos << 1) | ((slo_raw[i] >> BISS_SLO_BIT) & 1U);
    }

    g_biss.pos = pos;
    g_biss.err = (uint16_t)((slo_raw[s + 2U + BISS_POS_BITS] >> BISS_SLO_BIT) & 1U);
    g_biss.warn = (uint16_t)((slo_raw[s + 2U + BISS_POS_BITS + 1U] >> BISS_SLO_BIT) & 1U);
#if (BISS_ERR_ACTIVE_HIGH != 0U)
    g_biss.fault = (uint8_t)(g_biss.err | g_biss.warn);
#else
    g_biss.fault = (uint8_t)((g_biss.err == 0U) || (g_biss.warn == 0U));
#endif
    g_biss.crc_ok = 1U;
}

/* ---------- 采样完成中断：解帧 + 重新武装 ---------- */
/* ---------- 起拍计数：TIM1_CH4 -> DMA2_Ch3 完成一次 = 起拍一次 ---------- */
void DMA2_Channel3_IRQHandler(void)
{
    DMA2->IFCR = DMA_IFCR_CGIF3;
    g_biss.trig_cnt++;
}

void DMA2_Channel1_IRQHandler(void)
{
    uint32_t dec_t0 = DWT->CYCCNT;   /* 解码耗时测量 */

    DMA2->IFCR = DMA_IFCR_CGIF1;

    TIM3->CR1 = 0U; /* 兜底停机 */
    TIM3->CNT = 0U;

    biss_decode();
    biss_arm();

    /* P1-1: 只有 CRC 通过的帧才算位置有效；CRC 错时不置位，
       避免 FOC 把旧角度当成新数据继续跑 */
    if (g_biss.crc_ok != 0U)
    {
        g_biss.frame_cnt++;
        SLO_FLAG = 1;
    }

    // if (ADC_FLAG && SLO_FLAG)
    // {
    //     FOC_RUN();
    // }

    TIM3->CR1 = TIM_CR1_ARPE; /* CEN=0，等下一次 TIM1_CH4 比较 */

    g_decode_cycles = DWT->CYCCNT - dec_t0;
    g_decode_us = g_decode_cycles / 168U;
}

/* ---------- 初始化 ---------- */
void BiSS_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint32_t i;

    /* 使能 DWT 周期计数器，用于测量 FOC 中断耗时 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* PB5 = TIM3_CH2 = MA（AF2，推挽；板上 R185 10k 下拉，输出可覆盖） */
    gpio.Pin = GPIO_PIN_5;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* PC12 = SLO 输入（CubeMX 已配，这里再确保一次） */
    gpio.Pin = GPIO_PIN_12;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    gpio.Alternate = 0U;
    HAL_GPIO_Init(GPIOC, &gpio);

    /* ---- TIM3：CH2=MA，CH1=采样触发（无引脚） ---- */
    TIM3->CR1 = 0U;
    TIM3->SMCR = 0U; /* 不用从机模式：CEN 由 DMA 写入 */
    TIM3->PSC = BISS_TIM_PSC;
    TIM3->ARR = BISS_TIM_ARR;
    TIM3->CCR2 = BISS_CCR_MA;
    TIM3->CCR1 = BISS_CCR_SMP;
    TIM3->CCMR1 = (6U << 12) | (1U << 11)  /* OC2 = PWM1 + 预装载 */
                  | (6U << 4) | (1U << 3); /* OC1 = PWM1 + 预装载 */
    TIM3->CCER = TIM_CCER_CC2E | TIM_CCER_CC1E;
    TIM3->EGR = TIM_EGR_UG; /* 载入 PSC/ARR/CCR */
    TIM3->SR = 0U;
    TIM3->DIER = TIM_DIER_UDE | TIM_DIER_CC1DE;

    /* ---- DMA2_Ch1：TIM3_CH1 -> GPIOC->IDR ---- */
    hdma_slo.Instance = DMA2_Channel1;
    hdma_slo.Init.Request = DMA_REQUEST_TIM3_CH1;
    hdma_slo.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_slo.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_slo.Init.MemInc = DMA_MINC_ENABLE;
    hdma_slo.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_slo.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    hdma_slo.Init.Mode = DMA_NORMAL;
    hdma_slo.Init.Priority = DMA_PRIORITY_VERY_HIGH;
    if (HAL_DMA_Init(&hdma_slo) != HAL_OK)
    {
        Error_Handler();
    }
    DMA2_Channel1->CPAR = (uint32_t)&GPIOC->IDR; /* HAL 不会设，必须手写 */

    /* ---- DMA2_Ch2：TIM3_UP -> TIM3->CR1 ---- */
    hdma_stop.Instance = DMA2_Channel2;
    hdma_stop.Init.Request = DMA_REQUEST_TIM3_UP;
    hdma_stop.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_stop.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_stop.Init.MemInc = DMA_MINC_ENABLE;
    hdma_stop.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_stop.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    hdma_stop.Init.Mode = DMA_NORMAL;
    hdma_stop.Init.Priority = DMA_PRIORITY_VERY_HIGH;
    if (HAL_DMA_Init(&hdma_stop) != HAL_OK)
    {
        Error_Handler();
    }
    DMA2_Channel2->CPAR = (uint32_t)&TIM3->CR1;

    /* ---- DMA2_Ch3：TIM1_CH4 -> TIM3->CR1（写 CEN 起拍），循环 1 次 ---- */
    hdma_start.Instance = DMA2_Channel3;
    hdma_start.Init.Request = DMA_REQUEST_TIM1_CH4;
    hdma_start.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_start.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_start.Init.MemInc = DMA_MINC_DISABLE;
    hdma_start.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_start.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    hdma_start.Init.Mode = DMA_CIRCULAR;
    hdma_start.Init.Priority = DMA_PRIORITY_VERY_HIGH;
    if (HAL_DMA_Init(&hdma_start) != HAL_OK)
    {
        Error_Handler();
    }
    DMA2_Channel3->CPAR = (uint32_t)&TIM3->CR1;
    DMA2_Channel3->CMAR = (uint32_t)&biss_start_val;
    DMA2_Channel3->CNDTR = 1U;
    /* DMA2_Ch3 start path disabled (software start now) */

    /* ---- CR1 序列：前 N-2 次继续跑，最后一次置 OPM，第 54 拍硬件停机 ---- */
    for (i = 0U; i < (BISS_NCLK - 2U); i++)
    {
        biss_cr1_seq[i] = TIM_CR1_CEN | TIM_CR1_ARPE;
    }
    biss_cr1_seq[BISS_NCLK - 2U] = TIM_CR1_CEN | TIM_CR1_ARPE | TIM_CR1_OPM;

    /* 运行期再设一次，防止 CubeMX 重新生成 dma.c 时被改回 0 */
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 1U, 0U);   /* FOC 让出最高优先级 */
    /* DMA2_Channel1 中断不再使能：解码在 ADC(FOC) 中断开头同步执行 */
    HAL_NVIC_SetPriority(DMA2_Channel3_IRQn, 3U, 0U); /* 仅统计起拍次数 */
    HAL_NVIC_EnableIRQ(DMA2_Channel3_IRQn);

    g_biss.pos = 0U;
    g_biss.crc_ok = 0U;
    g_biss.fault = 1U;

    biss_arm();
    TIM3->CR1 = TIM_CR1_ARPE; /* CEN=0，等第一次 CH4 比较 */

    /* ---- 最后才接上 TIM1_CH4 比较触发 ---- */
    TIM1->CCR4 = BISS_TRIG_CCR4;
    TIM1->CCMR2 |= (6U << 12) | (1U << 11); /* OC4 = PWM1 + 预装载 */
    /* 起拍改由 TIM1_CH4 比较中断触发（周期中点，25.3us）：
     * 硬件定时精确定位 + 软件强制复位起拍，既保证 20kHz 又保持低延迟 */
    TIM1->SR   &= ~TIM_SR_CC4IF;
    TIM1->DIER |= TIM_DIER_CC4IE;
    HAL_NVIC_SetPriority(TIM1_CC_IRQn, 0U, 0U);
    HAL_NVIC_EnableIRQ(TIM1_CC_IRQn);
#if (BISS_USE_CC4E != 0U)
    TIM1->CCER |= TIM_CCER_CC4E; /* 默认不开：PA11 是 U 相低边 CH1N */
#endif
}

/* ---------- 对外接口（主循环调用） ---------- */
uint8_t BiSS_Get(BISS_T *out)
{
    if (out == 0)
    {
        return 0U;
    }
    __disable_irq();
    *out = g_biss;
    __enable_irq();
    return out->crc_ok;
}

uint16_t BiSS_GetAngle16(void)
{
    return (uint16_t)(g_biss.pos >> (BISS_POS_BITS - 16U));
}

void BiSS_DumpFrame(char *s)
{
    uint32_t i;
    if (s == 0)
    {
        return;
    }
    for (i = 0U; i < BISS_NCLK; i++)
    {
        s[i] = (((slo_raw[i] >> BISS_SLO_BIT) & 1U) != 0U) ? '1' : '0';
    }
    s[BISS_NCLK] = '\0';
}
