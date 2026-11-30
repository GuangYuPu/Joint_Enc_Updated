#ifndef _USER_MAIN_H
#define _USER_MAIN_H

#include "CurrentLoop.h"
#include "TOP_PLL.h"
#include "FlashProg.h"
#include "OrthPLL.h"
#include "BISS_C.h"

extern uint8_t SLO_FLAG;
extern uint8_t ADC_FLAG;

void Pgy_Init();
void Pgy_Fast_Loop();
void Pgy_Slow_Loop();
void Pgy_MainLoop();

void FOC_RUN();

extern uint16_t duty_a;
extern uint16_t duty_b;
extern uint16_t duty_c;
extern uint16_t duty_u;
extern uint16_t duty_v;
extern uint16_t duty_w;

#endif