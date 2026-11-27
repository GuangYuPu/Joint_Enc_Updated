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
#ifndef __FLASHPROG_H
#define __FLASHPROG_H

#include "stm32g4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "OrthPLL.h"

// STM32G474CBT6 Flash配置
// FLASH总大小: 128KB, 页大小: 2KB, 总页数: 64
#define FLASH_BASE_ADDR          0x08000000
//#define FLASH_PAGE_SIZE          2048  // 2KB
#define FLASH_TOTAL_PAGES        64
#define FLASH_END_ADDR          (FLASH_BASE_ADDR + FLASH_TOTAL_PAGES * FLASH_PAGE_SIZE)

// Flash地址规划 - 使用最后两页存储参数
// 注意：确保不要与程序代码区域重叠
#define FLASH_SECTOR_ADDR_USER   (FLASH_BASE_ADDR + (FLASH_TOTAL_PAGES - 1) * FLASH_PAGE_SIZE)  // 页63: 用户参数
#define FLASH_SECTOR_ADDR_ORG    (FLASH_BASE_ADDR + (FLASH_TOTAL_PAGES - 2) * FLASH_PAGE_SIZE)  // 页62: 默认参数备份


int write_flash_float(float *FloatWriteBuf, uint32_t ADDRESS, uint16_t FloatCount);
void read_flash_float(float *FloatReadBuf, uint32_t ADDRESS, uint16_t FloatCount);

int write_flash_uint16(uint16_t *FlashWriteBuf, uint32_t ADDRESS, uint16_t Amount);
void read_flash_uint16(uint16_t *FlashReadBuf, uint32_t ADDRESS, uint16_t Amount);

// 辅助函数
uint32_t STMFLASH_GetFlashPage(uint32_t addr);




HAL_StatusTypeDef Flash_Write_Int16s(const int16_t *data);
void Flash_Read_Int16s(int16_t *buffer);


// 错误码定义
#define TEST_SUCCESS  0
#define TEST_ERROR    -1

#endif
