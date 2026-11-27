#ifndef __FLASHRW_H
#define __FLASHRW_H

#include "stm32g4xx_hal.h"
#include "OrthPLL.h"

// 错误码定义
#define TEST_ERROR    -1
#define TEST_SUCCESS  0 

// 数据存储数量
#define DATA_FLASH_SAVE_NUM 11

// STM32G474CBT6 Flash配置
// FLASH总大小: 128KB, 页大小: 2KB, 总页数: 64
#define FLASH_BASE_ADDR          0x08000000
//#define FLASH_PAGE_SIZE          2048  // 2KB
#define FLASH_TOTAL_PAGES        64
#define FLASH_END_ADDR           (FLASH_BASE_ADDR + FLASH_TOTAL_PAGES * FLASH_PAGE_SIZE)

// 使用最后一页作为存储区域
#define FLASH_SAVE_ADDR          (FLASH_BASE_ADDR + (FLASH_TOTAL_PAGES - 1) * FLASH_PAGE_SIZE)
#define FLASH_SAVE_PAGE          (FLASH_TOTAL_PAGES - 1)

// 页地址定义 (每页2KB)
#define ADDR_FLASH_PAGE_0        (FLASH_BASE_ADDR)
#define ADDR_FLASH_PAGE_1        (FLASH_BASE_ADDR + FLASH_PAGE_SIZE * 1)
#define ADDR_FLASH_PAGE_2        (FLASH_BASE_ADDR + FLASH_PAGE_SIZE * 2)
// ... 可以根据需要定义更多页

// STM32G4编程类型定义
// 注：STM32G4 HAL库只支持64位编程
#define FLASH_TYPEPROGRAM_DOUBLEWORD     0x00U
#define FLASH_TYPEPROGRAM_FAST           0x01U
#define FLASH_TYPEPROGRAM_DOUBLEWORD_FAST 0x02U

// 函数声明
uint32_t STMFLASH_GetFlashPage(uint32_t addr);
void write_to_flash(uint16_t PosCalib, int8_t dirDect);
void read_flash(uint8_t *FlashReadBuf);
void read_from_flash(void);
int write_flash_uint16(uint16_t *FlashWriteBuf, uint32_t ADDRESS, uint16_t Amount);
void read_flash_uint16(uint16_t *FlashReadBuf, uint32_t ADDRESS, uint16_t Amount);
void FixedParam_EraseAll(uint32_t PageAddress);
// 外部变量声明
extern uint16_t write_data[DATA_FLASH_SAVE_NUM];
extern uint16_t read_data[DATA_FLASH_SAVE_NUM];
extern uint8_t EroCalibDone;


#endif