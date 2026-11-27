#ifndef _USER_MAIN_H
#define _USER_MAIN_H

#include "CurrentLoop.h"
#include "TOP_PLL.h"
#include "FlashProg.h"
#include "OrthPLL.h"

void Pgy_Init();
void Pgy_Fast_Loop();
void Pgy_Slow_Loop();
void Pgy_MainLoop();

#endif