#include "MCU_Com.h"

/* ================= 核心常量 ================= */
#define Q24_MAX     16777215.0f   // 2^24 - 1 = 0x7FFFFF
#define Q24_MIN     -16777216.0f  // -2^24

/* ================= 通用限幅宏 ================= */
#define CLAMP(x, min, max) \
    (((x) < (min)) ? (min) : (((x) > (max)) ? (max) : (x)))

/* ================= 25位有符号整数限幅（核心！） ================= */
// 输入：32位int（低25位有效）
// 输出：限幅到 [-2^24, 2^24-1] 的32位int
#define CLAMP_INT25(x) \
    ((int32_t)CLAMP((int64_t)(x), Q24_MIN, Q24_MAX))

/* ================= 发送：Float -> 25位定点（带饱和） ================= */
// 位置转换 (-360 ~ 360) -> (-2^24 ~ 2^24-1)
#define POS_FLOAT_TO_INT25_SAT(f) \
    ((int32_t)CLAMP((f) * (Q24_MAX / 360.0f), Q24_MIN, Q24_MAX))

// 速度转换 (-50 ~ 50) -> (-2^24 ~ 2^24-1)
#define VEL_FLOAT_TO_INT25_SAT(f) \
    ((int32_t)CLAMP((f) * (Q24_MAX / 50.0f), Q24_MIN, Q24_MAX))

// 力矩转换 (-900 ~ 900) -> (-2^24 ~ 2^24-1)
#define TORQ_FLOAT_TO_INT25_SAT(f) \
    ((int32_t)CLAMP((f) * (Q24_MAX / 900.0f), Q24_MIN, Q24_MAX))

/* ================= 接收：25位定点 -> Float（带饱和） ================= */
// 位置解码
#define POS_INT25_TO_FLOAT_SAT(raw) \
    CLAMP((float)CLAMP_INT25(raw) * (360.0f / Q24_MAX), -360.0f, 360.0f)

// 速度解码
#define VEL_INT25_TO_FLOAT_SAT(raw) \
    CLAMP((float)CLAMP_INT25(raw) * (50.0f / Q24_MAX), -50.0f, 50.0f)

// 力矩解码
#define TORQ_INT25_TO_FLOAT_SAT(raw) \
    CLAMP((float)CLAMP_INT25(raw) * (900.0f / Q24_MAX), -900.0f, 900.0f)





// 定义全局变量
TPV_DATA_T_SPI TPV_DATA_SPI = {0};
MotionControlType_SPI Motor_Control_SPI = Type_angle_SPI;
MotorStatusType_SPI Motor_status_SPI = PosZero_SPI;
TPV_DATA_T_1TO2_SPI TPV_data_2to1_SPI = {0};
TPV_DATA_T_1TO2_SPI TPV_data_1to2_SPI = {0};

// 计算数据结构大小（以16位为单位）
#define DATA_SIZE_2TO1 (sizeof(TPV_DATA_T_2TO1_SPI) / sizeof(uint16_t))
#define DATA_SIZE_1TO2 (sizeof(TPV_DATA_T_1TO2_SPI) / sizeof(uint16_t))
#define MAX_DATA_SIZE (DATA_SIZE_2TO1 > DATA_SIZE_1TO2 ? DATA_SIZE_2TO1 : DATA_SIZE_1TO2)

// 内部使用的发送和接收缓冲区
static uint16_t mcu1_tx_buffer[MAX_DATA_SIZE]; // MCU1发送缓冲区（发送给MCU2的数据）
static uint16_t mcu1_rx_buffer[MAX_DATA_SIZE]; // MCU1接收缓冲区（从MCU2接收的数据）

static uint16_t mcu2_tx_buffer[MAX_DATA_SIZE]; // MCU2发送缓冲区（发送给MCU1的数据）
static uint16_t mcu2_rx_buffer[MAX_DATA_SIZE]; // MCU2接收缓冲区（从MCU1接收的数据）

/**
 * @brief  MCU1的SPI初始化配置
 * @param  None
 * @retval None
 */
void User_Communication_Init(void)
{
}

/**
 * @brief  MCU1的SPI数据传输函数
 * @param  pTxData: 发送数据指针
 * @param  pRxData: 接收数据指针
 * @param  Size: 数据大小
 * @retval None
 */
static void MCU1_SPI_TransmitReceive(uint8_t *pTxData, uint8_t *pRxData, uint16_t Size)
{
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA_u16(
    SPI_HandleTypeDef *hspi,
    const uint16_t *pTxData,
    uint16_t *pRxData,
    uint16_t Size)
{
    /* 检查参数有效性 */
    if ((hspi == NULL) || (pTxData == NULL) || (pRxData == NULL) || (Size == 0))
    {
        return HAL_ERROR;
    }

    /* 确保SPI已配置为16位模式 */
    if (hspi->Init.DataSize != SPI_DATASIZE_16BIT)
    {
        /* 可选：自动切换到16位模式 */
        // hspi->Init.DataSize = SPI_DATASIZE_16BIT;
        // SPI_SetConfig(hspi);  // 需要访问私有函数，不建议

        /* 或者直接返回错误 */
        return HAL_ERROR;
    }

    /* 调用原始的DMA传输函数，注意指针转换和Size不变 */
    /* 关键点：Size是数据帧个数，不是字节数，DMA会自动处理16位宽度 */
    return HAL_SPI_TransmitReceive_DMA(hspi,
                                       (uint8_t *)pTxData,
                                       (uint8_t *)pRxData,
                                       Size);
}

/**
 * @brief  MCU1的循环执行发送和接收函数
 * @param  None
 * @retval None
 */


void User_Communication_Loop(void)
{
    uint16_t *pData1to2 = (uint16_t *)&TPV_DATA_SPI.TPV_data_1to2_SPI;
    TPV_DATA_T_2TO1_SPI *pRxData = &TPV_DATA_SPI.TPV_data_2to1_SPI;
    uint16_t *pRxBuffer = (uint16_t *)pRxData;

    // 1. 准备要发送给MCU2的数据（MCU1 -> MCU2）
    for (uint16_t i = 0; i < DATA_SIZE_1TO2; i++)
    {
        mcu1_tx_buffer[i] = pData1to2[i];
    }

    // 填充缓冲区剩余部分为0
    for (uint16_t i = DATA_SIZE_1TO2; i < MAX_DATA_SIZE; i++)
    {
        mcu1_tx_buffer[i] = 0;
    }

    // 2. 执行SPI数据传输

    HAL_SPI_TransmitReceive_DMA_u16(&hspi2, mcu1_tx_buffer, mcu1_rx_buffer, MAX_DATA_SIZE);

    // 3. 处理接收到的数据（MCU2 -> MCU1）
    for (uint16_t i = 0; i < DATA_SIZE_2TO1; i++)
    {
        pRxBuffer[i] = mcu1_rx_buffer[i];
    }
		
//		if(motor_status != ERROR&&ADCCalibDone&&BZflag)
//		{
		if(motor_status != ERROR&&ADCCalibDone)
		{
			
			
			
			motor_status = TPV_DATA_SPI.TPV_data_2to1_SPI.motor_status_SPI;
			M0.controller = TPV_DATA_SPI.TPV_data_2to1_SPI.Motor_Control_SPI;
			
			
			FPV_KP = CLAMP(TPV_DATA_SPI.TPV_data_2to1_SPI.FPV_KP_SPI * 5.9604644775390625e-8 * 200,0,200);
			FPV_KD = CLAMP(TPV_DATA_SPI.TPV_data_2to1_SPI.FPV_KD_SPI * 5.9604644775390625e-8 * 200,0,200);
			
			SpeedRef = VEL_INT25_TO_FLOAT_SAT(TPV_DATA_SPI.TPV_data_2to1_SPI.Vel_ref_SPI);
			TorqueRef = TORQ_INT25_TO_FLOAT_SAT(TPV_DATA_SPI.TPV_data_2to1_SPI.Torq_ref_SPI);
			PosRef = POS_INT25_TO_FLOAT_SAT(TPV_DATA_SPI.TPV_data_2to1_SPI.Pos_ref_SPI);
		}
		else
		{
			FPV_KP = 0;
			FPV_KD = 0;
			
			SpeedRef = 0;
			TorqueRef = 0;
			PosRef = 0;
		}
		
		
		
		
		
		TPV_DATA_SPI.TPV_data_1to2_SPI.motor_status_actual_SPI = motor_status;
		TPV_DATA_SPI.TPV_data_1to2_SPI.Pos_actual_SPI = POS_FLOAT_TO_INT25_SAT(PosFdk);
		TPV_DATA_SPI.TPV_data_1to2_SPI.Torq_actual_SPI = TORQ_FLOAT_TO_INT25_SAT(TorqueFdk);
		TPV_DATA_SPI.TPV_data_1to2_SPI.Vel_actual_SPI = VEL_FLOAT_TO_INT25_SAT(SpdFdk);
		
}

/**
 * @brief  MCU2的SPI初始化配置
 * @param  None
 * @retval None
 */
void User_Communication_Init2(void)
{
}

/**
 * @brief  MCU2的SPI数据传输函数
 * @param  pTxData: 发送数据指针
 * @param  pRxData: 接收数据指针
 * @param  Size: 数据大小
 * @retval None
 */
static void MCU2_SPI_TransmitReceive(uint16_t *pTxData, uint8_t *pRxData, uint8_t Size)
{
}

/**
 * @brief  MCU2的循环执行发送和接收函数
 * @param  None
 * @retval None
 */
void User_Communication_Loop2(void)
{
}







