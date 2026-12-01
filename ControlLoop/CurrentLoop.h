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
#ifndef __CURRENTLOOP_H__
#define __CURRENTLOOP_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
#include "PMSM.h"
#include "KTM5900.h"
#include "spi.h"
#include "OrthPLL.h"
//#include "RS485_Tama.h"
#include "KTH7823.h"
#include "foc_utils.h"
#include "FFT.h"
#include "AmpS.h"
#include "UTILS.h"
#include "OutSideLoopCal.h"
/* USER CODE END Includes */



/* USER CODE BEGIN Private defines */

void Idtest(void);
/* USER CODE END Private defines */



/* USER CODE BEGIN Prototypes */
extern float Atst;
extern float Btst;
extern float Ctst;

extern float SineTST;
extern float CosTST ;

extern float testUd;
extern float testUq;
extern float IDrag;

extern uint16_t BISS_SLO_MISS;

extern int16_t Angle;

extern int16_t AngleAdd;

extern uint8_t AngleComp;

int16_t SineGen(float Hertz,float phase);
int16_t SineGenH(float Hertz,float phase);

void ILoopDrag_D(int16_t AngleAdd,float DragCur);
void ILoopPos(int16_t pos,float DragCur);

/*****测试用代码*****/
extern int16_t TSTX ;
extern int16_t TSTY ;
/*****测试用代码*****/
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __CURRENTLOOP_H__ */

