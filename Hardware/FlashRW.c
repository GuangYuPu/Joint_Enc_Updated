#include "FlashRW.h"
#include "string.h"
#include "FlashProg.h"
#include <math.h>

// ?????
uint16_t write_data[DATA_FLASH_SAVE_NUM] = {0};
uint16_t read_data[DATA_FLASH_SAVE_NUM] = {0};
uint8_t EroCalibDone = 0;

// ???????
uint32_t STMFLASH_GetFlashPage(uint32_t addr)
{
    if (addr < FLASH_BASE_ADDR) {
        return 0xFFFFFFFF;  // ????
    }
    
    uint32_t page = (addr - FLASH_BASE_ADDR) / FLASH_PAGE_SIZE;
    
    if (page >= FLASH_TOTAL_PAGES) {
        return 0xFFFFFFFF;  // ????
    }
    
    return page;
}

// ??Flash (??64???)
int write_flash(uint16_t *FlashWriteBuf)
{
    uint32_t StartAddr = FLASH_SAVE_ADDR;
    HAL_StatusTypeDef status = HAL_OK;
    
    // ??????8????
    if (StartAddr & 0x07) {
        return TEST_ERROR;  // ????8????
    }
    
    // ??FLASH
    HAL_FLASH_Unlock();
    
    // ????FLASH????
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    
    // ??????
    FLASH_EraseInitTypeDef EraseInitStruct = {0};
    uint32_t PageError = 0;
    
    EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;
    EraseInitStruct.Page = STMFLASH_GetFlashPage(StartAddr);
    EraseInitStruct.NbPages = 1;
    EraseInitStruct.Banks = FLASH_BANK_1;  // ????????bank
    
    // ?????
    status = HAL_FLASHEx_Erase(&EraseInitStruct, &PageError);
    if (status != HAL_OK) {
        HAL_FLASH_Lock();
        return TEST_ERROR;
    }
    
    // ?16??????64?????
    for (int i = 0; i < DATA_FLASH_SAVE_NUM; i += 4) {
        uint64_t data64 = 0;
        
        // ??4?16????1?64???
        for (int j = 0; j < 4; j++) {
            uint16_t data_16bit = 0;
            
            if ((i + j) < DATA_FLASH_SAVE_NUM) {
                data_16bit = FlashWriteBuf[i + j];
            } else {
                data_16bit = 0xFFFF;  // ?0xFFFF??
            }
            
            // ?16?????64????????
            data64 |= ((uint64_t)data_16bit << (j * 16));
        }
        
        // ??64???
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, StartAddr, data64);
        if (status != HAL_OK) {
            HAL_FLASH_Lock();
            return TEST_ERROR;
        }
        
        // ???????
        uint64_t verify_data = *(__IO uint64_t*)StartAddr;
        if (verify_data != data64) {
            HAL_FLASH_Lock();
            return TEST_ERROR;
        }
        
        StartAddr += 8;  // 64? = 8??
    }
    
    // ??FLASH
    HAL_FLASH_Lock();
    
    return TEST_SUCCESS;
}

// ?Flash?? (?????)
void read_flash(uint8_t *FlashReadBuf)
{
    uint32_t StartAddr = FLASH_SAVE_ADDR;
    
    for (int i = 0; i < DATA_FLASH_SAVE_NUM; i++) {
        FlashReadBuf[i] = *(__IO uint8_t*)StartAddr;
        StartAddr += 1;
    }
}


// ????????????Flash
void write_to_flash(uint16_t PosCalib, int8_t dirDect)
{
    uint16_t temp_data[3] = {0};
    
    temp_data[0] = PosCalib;
    
    if (dirDect == 1) {
        temp_data[1] = 1;
    } else if (dirDect == -1) {
        temp_data[1] = 0;
    }
    
    temp_data[2] = 0;
    
    /*
    // ?????kp?ki??
    write_data[0] = kp;
    write_data[1] = ki;
    */
    
    if (TEST_SUCCESS != write_flash_uint16(temp_data, FLASH_SAVE_ADDR, 3)) {
        return;  // ????
    }
}



// ?Flash??????
void read_from_flash(void)
{
    memset(read_data, 0, sizeof(read_data));
    read_flash_uint16(read_data, FLASH_SAVE_ADDR, 3);
    
    ENCOD_PLL.ANGLE_ROTOR_MFloat_END_Shift = read_data[0] * 360/65535.0f;
}


// 写入16位数据到Flash
int write_flash_uint16(uint16_t *FlashWriteBuf, uint32_t ADDRESS, uint16_t Amount)
{
    uint32_t StartAddr = ADDRESS;
    HAL_StatusTypeDef status = HAL_OK;
    
    // 检查地址是否8字节对齐
    if (StartAddr & 0x07) {
        return TEST_ERROR;  // 64位编程需要8字节对齐
    }
    
    // 擦除目标页
    FixedParam_EraseAll(StartAddr);
    
    // 解锁FLASH
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    
    // 将16位数据组合成64位进行编程
    for (int i = 0; i < Amount; i += 4) {
        uint64_t data64 = 0;
        
        // 组合4个16位数据为1个64位数据
        for (int j = 0; j < 4; j++) {
            uint16_t data_16bit = 0;
            
            if ((i + j) < Amount) {
                data_16bit = FlashWriteBuf[i + j];
            } else {
                data_16bit = 0xFFFF;  // 用0xFFFF填充
            }
            
            // 将16位数据放入64位数据的适当位置
            data64 |= ((uint64_t)data_16bit << (j * 16));
        }
        
        // 使用64位编程
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, StartAddr, data64);
        if (status != HAL_OK) {
            HAL_FLASH_Lock();
            return TEST_ERROR;
        }
        
        // 验证写入的数据
        uint64_t verify_data = *(__IO uint64_t*)StartAddr;
        if (verify_data != data64) {
            HAL_FLASH_Lock();
            return TEST_ERROR;
        }
        
        StartAddr += 8;  // 每个64位占8字节
    }
    
    HAL_FLASH_Lock();
    return TEST_SUCCESS;
}

// 从Flash读取16位数据
void read_flash_uint16(uint16_t *FlashReadBuf, uint32_t ADDRESS, uint16_t Amount)
{
    uint32_t StartAddr = ADDRESS;
    
    // 检查地址是否8字节对齐
    if (StartAddr & 0x07) {
        return;  // 地址未对齐
    }
    
    for (int i = 0; i < Amount; i += 4) {
        // 读取64位数据
        uint64_t data64 = *(__IO uint64_t*)StartAddr;
        
        // 解包为最多4个16位数据
        for (int j = 0; j < 4 && (i + j) < Amount; j++) {
            FlashReadBuf[i + j] = (uint16_t)((data64 >> (j * 16)) & 0xFFFF);
        }
        
        StartAddr += 8;  // 每个64位占8字节
    }
}

void FixedParam_EraseAll(uint32_t PageAddress)
{
    FLASH_EraseInitTypeDef EraseInitStruct = {0};
    uint32_t PageError = 0;
    
    // 获取页号
    uint32_t page = STMFLASH_GetFlashPage(PageAddress);
    if (page == 0xFFFFFFFF) {
        return;
    }
    
    // 解锁FLASH
    HAL_FLASH_Unlock();
    
    // 清除所有FLASH错误标志
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    
    // 配置擦除参数
    EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;
    EraseInitStruct.Page = page;
    EraseInitStruct.NbPages = 1;
    
    // 根据地址确定Bank
    if (PageAddress >= 0x08000000 && PageAddress < 0x08040000) {
        EraseInitStruct.Banks = FLASH_BANK_1;
    } else if (PageAddress >= 0x08040000 && PageAddress < 0x08080000) {
        EraseInitStruct.Banks = FLASH_BANK_2;
    } else {
        EraseInitStruct.Banks = FLASH_BANK_BOTH;
    }
    
    // 执行页擦除
    HAL_FLASHEx_Erase(&EraseInitStruct, &PageError);
    
    // 锁定FLASH
    HAL_FLASH_Lock();
}
