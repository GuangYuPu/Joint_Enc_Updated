/*低顺序中断-用于运行速度环、通信等低顺序中断*/

#include "LowInterupt.h"
#include "BoardSense.h"
#include "KTH7823.h"
#include "OrthPLL.h"
// #include "RS485_Tama.h"

uint8_t error_flag = 0;
uint16_t angle = 0;
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
        /* USER CODE BEGIN SysTick_IRQn 0 */
        //	KTMSpi32bitRW();
        //		EndPosOrth_CAL();
        //		HAL_GPIO_TogglePin(LED_GPIO_Port,LED_Pin);

        //		BoardTemSense(); //板子温度测试
        //		BusVolSense(); //母线电压采样

        //		my_FDCAN1_Transmit(fdcanTxData); //CANFD传输

        //		FFTDataAcquire(SineTST,CosTST);
    }
    if (htim->Instance == TIM3)
    {
        /*准备用于速度环、位置环、力位混合外环控制*/
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        /* USER CODE BEGIN SysTick_IRQn 0 */
        //	KTMSpi32bitRW();
        //		EndPosOrth_CAL();

        //	if(motor_status == SpdControl)
        //	{
        //		MotorSpdCal();
        //		SpdLoop();
        //	}
        //
        //	if(motor_status == PosControl)
        //	{
        //		PosLoop();
        //	}
    }
}
