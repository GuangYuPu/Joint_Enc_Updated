#include "FlashProg.h"


#include <stdint.h>

/* ============== 配置参数 ============== */
#define INT16_COUNT     360                    // int16 个数
#define DATA_BYTES      (INT16_COUNT * 2)       // 4096 字节
#define PAGES_NEEDED    2                       // 需要 2 页（每页 2KB）
#define PAGE_SIZE       2048UL                  // 2KB

/*
 * 存储区起始地址：选择倒数第 5 页（0x0803D800），避开最后两页
 * 计算：0x0803E800 是倒数第3页，再往前推两页得到 0x0803D800
 * 共占用 0x0803D800 ~ 0x0803E7FF（2页，4KB）
 */
#define USER_FLASH_ADDR     0x0803D800UL
#define USER_FLASH_END_ADDR (USER_FLASH_ADDR + DATA_BYTES)

/* ============== 函数声明 ============== */
HAL_StatusTypeDef Flash_Write_Int16s(const int16_t *data);
void              Flash_Read_Int16s(int16_t *buffer);

/* ============== 写入函数 ============== */
HAL_StatusTypeDef Flash_Write_Int16s(const int16_t *data)
{
    HAL_StatusTypeDef status;
    uint32_t pageError = 0;
    FLASH_EraseInitTypeDef eraseCfg;
    uint32_t currentAddr = USER_FLASH_ADDR;

    /* 1. 解锁 Flash */
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    /* 2. 擦除连续的两页 */
    eraseCfg.TypeErase = FLASH_TYPEERASE_PAGES;
    eraseCfg.Banks     = FLASH_BANK_1;
    eraseCfg.Page      = (USER_FLASH_ADDR - FLASH_BASE) / PAGE_SIZE;
    eraseCfg.NbPages   = PAGES_NEEDED;          // 擦除 2 页

    status = HAL_FLASHEx_Erase(&eraseCfg, &pageError);
    if (status != HAL_OK || pageError != 0xFFFFFFFFU)
    {
        HAL_FLASH_Lock();
        return HAL_ERROR;
    }

    /* 3. 按双字（64位）编程，每次写入 4 个 int16 */
    const uint64_t *src64 = (const uint64_t *)data;
    uint32_t dwordCount = DATA_BYTES / 8;       // 4096/8 = 512 个双字

    for (uint32_t i = 0; i < dwordCount; i++)
    {
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                                   currentAddr, src64[i]);
        if (status != HAL_OK)
        {
            HAL_FLASH_Lock();
            return status;
        }
        currentAddr += 8;   // 双字地址递增 8
    }

    /* 4. 锁定 Flash */
    HAL_FLASH_Lock();
    return HAL_OK;
}

/* ============== 读取函数 ============== */
void Flash_Read_Int16s(int16_t *buffer)
{
    const int16_t *src = (const int16_t *)USER_FLASH_ADDR;
    for (uint32_t i = 0; i < INT16_COUNT; i++)
    {
        buffer[i] = src[i];
    }
}