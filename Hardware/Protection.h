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
#ifndef __PROTECTION_H
#define __PROTECTION_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "foc_utils.h"
#include "PID.h"
/* Private includes ----------------------------------------------------------*/
void PWMShut(void);
void ACCurrentProt(MOTORController* M,PhaseCurrent_s*I0);

void HeatProt(void);
void BusVolProt(void);
void PWMRest(void);
void PWMSet(void);
void ParameterClean(void);
void CurrentOverLoadProt(void);
void BZControl(void);
void Motor_ControlStep(float temperature_Board,float temperature_Motor);
extern uint8_t PWMENflag;
extern uint8_t TimGpioReFlag;
extern uint8_t PWMRestFlag;
extern float global_time;
extern float BZComp;

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
