#ifndef __KTM5900_H
#define __KTM5900_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

#define KTM58_READ_ANGLE                     0x23000000
#define KTM58_WRITE_GEARBOX                  0xCB000000
#define KTM58_WRITE_REG                      0x5B000000
#define KTM58_READ_REG                       0x62000000
#define KTM58_NULL_WRITE                     0x46000000
#define KTM58_NULL_READ                      0x15000000

uint8_t KTM58_WriteReg(uint16_t addr, uint8_t data);
uint8_t KTM58_ReadReg(uint16_t addr);
uint32_t KTM58_ReadAngle(void);
void KTM58_WriteGearBox(uint16_t cycCount, uint8_t revCount);



void DataToByteArr(uint8_t* pbuffer, uint64_t data, uint16_t startindex, uint8_t length);
uint64_t ByteArrToData(uint8_t* pbuffer, uint16_t startindex, uint8_t length);

#ifdef __cplusplus
}
#endif

#endif /* __KTM58XX_H */
