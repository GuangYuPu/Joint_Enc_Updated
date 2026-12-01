#ifndef _USER_MAIN_H
#define _USER_MAIN_H

#include "CurrentLoop.h"
#include "TOP_PLL.h"
#include "FlashProg.h"
#include "OrthPLL.h"
#include "BISS_C.h"

extern volatile uint8_t SLO_FLAG;
extern volatile uint8_t ADC_FLAG;

void Pgy_Init();
void Pgy_Fast_Loop();
void Pgy_Slow_Loop();
void Pgy_MainLoop();

void FOC_RUN();

/* 位置采集频率监视（见 Usermain.c） */
extern volatile uint8_t  FREQ_FLAG;      /* 0 = 接近 20 kHz */
extern volatile uint32_t g_pos_freq_hz;  /* BiSS 解帧实测频率 */
extern volatile uint32_t g_foc_freq_hz;  /* FOC 实测频率 */
void PosFreq_Monitor(void);

extern volatile uint16_t duty_a;
extern volatile uint16_t duty_b;
extern volatile uint16_t duty_c;
extern volatile uint16_t duty_u;
extern volatile uint16_t duty_v;
extern volatile uint16_t duty_w;

#endif