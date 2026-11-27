///**KTH7823ç¼–ç å™¨èŠ¯ç‰‡å›ºä»¶æ”¯æŒ**/

//#include "KTH7823.h"

//extern SPI_HandleTypeDef hspi1;

//static uint8_t KTH78_SPI_TransmitReceiveBytes(SPI_HandleTypeDef *hspi, uint8_t *pTxData, uint8_t *pRxData, uint16_t Size)
//{
//  HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET);
//  HAL_SPI_TransmitReceive(hspi, pTxData, pRxData, 2,0xffff);
////  while(HAL_SPI_GetState(hspi) != HAL_SPI_STATE_READY);
//  HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
//  return 0;
//}

////¶ÁÈ¡½Ç¶ÈÖµ
//uint16_t KTH78_ReadAngle(void)
//{
//  uint8_t databack[2];
//  uint8_t cmd[2];

//  cmd[0] = KTH78_READ_ANGLE;
//  cmd[1] = KTH78_NON_DATA;
//  
//  KTH78_SPI_TransmitReceiveBytes(&hspi1, cmd, databack, 2);

//  return (uint16_t)(databack[0] << 8) + databack[1];
//}

////¶ÁÈ¡¼Ä´æÆ÷Êı¾İ
//uint8_t KTH78_ReadReg(uint8_t addr)
//{
//  uint8_t databack[2];
//  uint8_t cmd[2];

//  cmd[0] = KTH78_READ_REG + addr;
//  cmd[1] = KTH78_NON_DATA;

//  KTH78_SPI_TransmitReceiveBytes(&hspi1, cmd, databack, 2);

//  return databack[0];
//}

////Ğ´¼Ä´æÆ÷Êı¾İ
//uint8_t KTH78_WriteReg(uint8_t addr, uint8_t data)
//{
//  uint8_t databack[2];
//  uint8_t cmd[2];

//  cmd[0] = KTH78_WRITE_REG + addr;
//  cmd[1] = data;

//  KTH78_SPI_TransmitReceiveBytes(&hspi1, cmd, databack, 2);

//  return databack[0];
//}

////ÏòMTPÖĞĞ´ÈëÅäÖÃ
//uint8_t KTH78_WriteMTP(uint8_t addr, uint8_t data)
//{
//  uint8_t databack[2];
//  uint8_t cmd[2];

//  cmd[0] = KTH78_WRITE_MTP + addr;
//  cmd[1] = data;

//  KTH78_SPI_TransmitReceiveBytes(&hspi1, cmd, databack, 2);

//  return databack[0];
//}
