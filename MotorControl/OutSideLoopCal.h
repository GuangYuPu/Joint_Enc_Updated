/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    spi.h
  * @brief   This file contains all the function prototypes for
  *          the spi.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#ifndef __OUTSIDELOOPCAL_H__
#define __OUTSIDELOOPCAL_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "OrthPLL.h"
#include "foc_utils.h"
#include "PID.h"
#include "CurrentSense.h"
#include "FlashRW.h"
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */



/* USER CODE BEGIN Private defines */


/* USER CODE END Private defines */

void MotorSpdCal(void);
void SpdLoop(void);
void PosLoop(void);
void OUTSIDELOOP(void);
float ClimbingTorq( float Vref);

void Climbing(MOTORController* M, float Vref);
/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __CurrentLoop_H__ */

