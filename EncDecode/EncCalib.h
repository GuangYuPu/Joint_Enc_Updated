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
#ifndef __ENCCALIB_H
#define __ENCCALIB_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "foc_utils.h"
#include "PMSM.h"
#include "OrthPLL.h"
#include "CurrentLoop.h"
#include "Protection.h"
#include "AmpS.h"



typedef struct
{
		uint8_t Poles;
		uint16_t DirDtc_count;
		uint16_t DirPosCount;
		uint16_t DirNegCount;
		uint8_t DirDtc_FLAG; //方向验证标志位
		int8_t DirDetect; //编码器方向与电正方向，1为一致，-1为相反；
		
		uint8_t ATO_FLAG;  //矫正完成标志位；
		uint8_t reduction;

		uint16_t ATO_count; //旋转计算；
		uint8_t ATO_Eturns; //电角度圈数记录；
	
		uint16_t ModValue;
		
	  uint16_t PosiRec[21]; //位置记录；
		int16_t  EroRec[21]; //差别记录；
	
		int16_t EroMeanRec; //平均误差；
	
	uint16_t Y_Ofst;
	uint16_t Y_Amp;
	float Y_Amp_f ;  //10000


	uint16_t X_Ofst;
	uint16_t X_Amp;
	float X_Amp_f;
		
} OrthATOCALIB_T;



/* USER CODE BEGIN Private defines */
void OrthZeroPosiSet(MOTORController*M, MOTORController*N);
void bubbleSort(int16_t arr[], int size);
void OrthAUTOCalib(void);

extern OrthATOCALIB_T OrthATOCALIB;
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
