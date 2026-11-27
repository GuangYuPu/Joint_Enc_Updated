// /* USER CODE BEGIN Header */
// /**
//   ******************************************************************************
//   * @file    spi.h
//   * @brief   This file contains all the function prototypes for
//   *          the spi.c file
//   ******************************************************************************
//   * @attention
//   *
//   * Copyright (c) 2025 STMicroelectronics.
//   * All rights reserved.
//   *
//   * This software is licensed under terms that can be found in the LICENSE file
//   * in the root directory of this software component.
//   * If no LICENSE file comes with this software, it is provided AS-IS.
//   *
//   ******************************************************************************
//   */
// /* USER CODE END Header */
// /* Define to prevent recursive inclusion -------------------------------------*/
// #ifndef __FFT_H__
// #define __FFT_H__

// #ifdef __cplusplus
// extern "C" {
// #endif

// /* Includes ------------------------------------------------------------------*/
// #include "main.h"
// #include "arm_math.h"  
// /* USER CODE BEGIN Includes */

// /* USER CODE END Includes */



// /* USER CODE BEGIN Private defines */
// int fft_getpeak(float *inputx,float *input,float *output,uint16_t inlen,uint8_t x,uint8_t N,float y); //  intlen 输入数组长度，x寻找长度
// void FFTDataAcquire(float Da, float Db);
// void FFTCal(void);
// /* USER CODE END Private defines */



// /* USER CODE BEGIN Prototypes */
// //extern arm_cfft_instance_f32  scfft;   // FFT实例结构体
// extern arm_cfft_radix4_instance_f32   scfft;   // FFT实例结构体

// /* USER CODE END Prototypes */

// #ifdef __cplusplus
// }
// #endif

// #endif /* __CURRENTLOOP_H__ */

