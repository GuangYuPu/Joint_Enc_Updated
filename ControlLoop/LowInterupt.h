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
#ifndef __LOWINTERUPT_H__
#define __LOWINTERUPT_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
//#include "KTM5900.h"
#include "MotionInit.h"
#include "OutSideLoopCal.h"
#include "spi.h"
//#include "fdcan.h"
#include "CurrentLoop.h"
#include "FFT.h"
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */



/* USER CODE BEGIN Private defines */


/* USER CODE END Private defines */



/* USER CODE BEGIN Prototypes */
extern uint16_t angle;
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __LOWINTERUPT_H__ */

