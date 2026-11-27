/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __CURRENTSENSE_H
#define __CURRENTSENSE_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "foc_utils.h"
#include "Protection.h"
/* USER CODE BEGIN Private defines */
void CurrentSenseInit(MOTORController *M);
void ADC_Init_synch(void);
//void LowsideCurrentSense_Init(MOTORController *M);
void CurrentSenseRaw(MOTORController *M);
void PhaseCurrent(MOTORController *M,PhaseCurrent_s*current);
void Current_calibrateOffsets(MOTORController *M,MOTORController*N);
//void PWMShut(void);
PhaseCurrent_s getPhaseCurrents(MOTORController *M);

extern PhaseCurrent_s PhasecurrentM0;
extern PhaseCurrent_s PhasecurrentM1;


float getDCCurrent(MOTORController *M,float motor_electrical_angle);
DQCurrent_s getFOCCurrents(MOTORController *M,float angle_el);

extern DQCurrent_s currentM0,currentM1;
extern AlphBeta_s AlphBetaCurM0,AlphBetCuraIM1;
extern AlphBeta_s AlphBetaVolM0,AlphBetaVolM1;

extern uint16_t  ADC_HIGH[8];
extern uint16_t  ADC_LOW[6];

extern uint8_t ADCCalibDone;

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
