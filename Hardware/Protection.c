#include "Protection.h"
#include "CurrentSense.h"
#include "usermain.h"


#define CurrentProtWindow PWM_FREQ/1000   //1ms检测


uint16_t OverCurrentCount = 0;
uint16_t CurrentProtWindowCount = 0;
void ACCurrentProt(MOTORController* M,PhaseCurrent_s*I0)
{
	CurrentProtWindowCount++;
	
	
	if ( fabs(I0->a) > M->IProt|| fabs(I0->b) > M->IProt|| fabs(I0->c) > M->IProt)
	{
		OverCurrentCount++;
	}
	
	if(CurrentProtWindowCount == CurrentProtWindow)      //每个采样窗口进行一次判断
	{
		if(OverCurrentCount > CurrentProtWindow/2)
		{
			PWMRest();
			motor_status = ERROR;
			EroType = EroType|0x40;;
		}
		else
		{
			EroType = EroType&0xBF;
			CurrentProtWindowCount = 0;
			OverCurrentCount = 0;
		}
	
	}
}

uint32_t OCPLCount = 0;
float OCPL = 48.0f;
void CurrentOverLoadProt(void)
{
	if(fabs(currentM0.q) > OCPL)
	{
		OCPLCount++;
	}
	else
	{
		OCPLCount = 0;
	}
	
	if(OCPLCount>250000)
	{
		PWMRest();
		motor_status = ERROR;
	}


}


void BZCurrentControl(void)
{
		M0.PID_BZ.output = PIDoperator(&M0.PID_BZ,(M0.PID_BZ.ref -BzCurrent),TsSpd);
		__HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_1,M0.PID_BZ.output*4250);
}


uint16_t BzCount = 0;
float global_time = 0;
float BZComp = 0;

//void BZControl(void)
//{
//	if(BzControlFlag)
//	{
//			BzCount++;
//			if(BzCount<800)
//			{
//				M0.PID_BZ.ref = 2.0f;
//				M0.PID_BZ.integral_prev = 18.0f/voltage_power_supply;
//				__HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_1,18.0f/voltage_power_supply*4250);
//			}
//			else
//			{
//				BzCount = 801;
//				
//				M0.PID_BZ.ref = 0.9f;
//				BZCurrentControl();
//			}
//			
//	}
//	else
//	{
//		BzCount = 0;
//		__HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_1,0);
//	}
//	global_time+=0.001f;
//}

void BZControl(void)
{
	static uint8_t motor_status_last;
	static uint8_t motor_mo_last;
	static float Current_limit_last;
	static float Speed_limit_last;
	static float PosFdb_last;
	static float pos_Kp_last;
	static uint16_t pos_last;
	static float pos_init;
	
	if(BzControlFlag)
	{
			BzCount++;
		  // if(BzCount<=800)
			if((BzCount <= 500) || (BzCount <= 6100 && BzCount >= 5300) || (BzCount <=16000 && BzCount >= 15500))
			{
				M0.PID_BZ.ref = 2.0f;
				M0.PID_BZ.integral_prev = 18.0f/voltage_power_supply;
				__HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_1,18.0f/voltage_power_supply*4250);
//				__HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_1,0);
			}
			else if(BzCount>=16001)
			{
				BzCount = 16001;
				
				M0.PID_BZ.ref = 0.9f;
				BZCurrentControl();
//				__HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_1,0);
			}
			else
			{
				M0.PID_BZ.integral_prev = 18.0f/voltage_power_supply;
				__HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_1,9.0f/voltage_power_supply*4250);
//				__HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_1,0);
			}
			
			
			
			if(BzCount==1) // enter
			{
				motor_status_last = motor_status;
				Current_limit_last = M0.PID_vel.I;
				Speed_limit_last = M0.P_ang.limit;
				motor_mo_last = M0.controller;
				pos_Kp_last = M0.P_ang.P;
				
				pos_init = (float)((ENCOD_PLL.ANGLE_ROTOR_MINT_Calib))*360/65535;
								
				motor_status = Running;
				M0.controller = Type_angle_rotor;
				
				// 1号
//				M0.P_ang.limit = Speed_limit_last*-0.5f;
//				M0.P_ang.P = pos_Kp_last*0.01f;
//				M0.PID_vel.I = 1.0f;
//				M0.PID_vel.P = 1.0f;
				
				// 2号
				M0.P_ang.limit = Speed_limit_last*-0.5f;
				M0.P_ang.P = pos_Kp_last*0.01f;
				M0.PID_vel.I = 1.0f;
				M0.PID_vel.P = 1.0f;
				
				// 3号
//				M0.P_ang.limit = Speed_limit_last*-2.5f;
//				M0.P_ang.P = pos_Kp_last*0.04f;
//				M0.PID_vel.I = 1.1f;
//				M0.PID_vel.P = 1.1f;
//				
				// 4号
//				M0.P_ang.limit = Speed_limit_last*0.45f;
//				M0.P_ang.P = pos_Kp_last*0.009f;
//				M0.PID_vel.I = 1.5f;
//				M0.PID_vel.P = 1.5f;
			}
			if(BzCount<=6000) //0-2700ms
			{
				if((((ENCOD_PLL.ANGLE_ROTOR_MINT_Calib))-pos_last) >= 32000) BZComp -= 1;
				if((((ENCOD_PLL.ANGLE_ROTOR_MINT_Calib))-pos_last) <= -32000) BZComp += 1;
				PosRefRotor = pos_init + 3.5;
				if(BzCount>=5800 && ((float)((ENCOD_PLL.ANGLE_ROTOR_MINT_Calib))*360/65535)+BZComp*360-(pos_init)>1.2f)
				{
					BzCount = 16000;
				}
			}
			if(BzCount>6000 && BzCount<16000) //2700-8000ms
			{
				if((((ENCOD_PLL.ANGLE_ROTOR_MINT_Calib))-pos_last) >= 32000) BZComp -= 1;
				if((((ENCOD_PLL.ANGLE_ROTOR_MINT_Calib))-pos_last) <= -32000) BZComp += 1;
				PosRefRotor = pos_init - 3.5;
			}
			if(BzCount == 16000) // finish
			{
				motor_status = motor_status_last;
				M0.controller = motor_mo_last;
				M0.PID_vel.I = 0.3;
				M0.PID_vel.P = 0.4;
				M0.P_ang.P = pos_Kp_last;
				M0.P_ang.limit = Speed_limit_last;
				PID_init(&M0); //PID参数初始化
	      PID_init(&M1); //PID参数初始化
				M0.PID_BZ.integral_prev = 18.0f/voltage_power_supply;
			}
			
	}
	else
	{
		BzCount = 0;
		__HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_1,0);
	}
	
//	global_time+=0.001f;
//	pos_last = ENCOD_PLL.ANGLE_ROTOR_MINT_Calib;
}

//void CurrentOverLoadProt(void)
//{
//	static uint16_t CurMeanOvrCount = 0;

////	static uint32_t timeCount = 0;
////	static uint8_t TIMEnableFlag = 0,TIMDisableFlag = 0;

////	if(tempIsum > 2500) //50A
////	{
////		TIMDisableFlag = 0;
////		if(TIMEnableFlag == 0)
////		{
////			TIM_Cmd(TIM6,ENABLE);
////			TIMEnableFlag = 1;
////		}
////		
////		if(TIM6->CNT > 10000)  //20K计数频率，也就是5s
////		{
////			TIM6->CNT = 0;
////			TIM_Cmd(TIM6,DISABLE);
////			TIMDisableFlag = 1;
////			PWMShut();
////			motor_status = ERROR;
////			EroType = MeanCurOver;
////		}
//		
////	}
////	else
////	{
////		TIMEnableFlag = 0;
////		if(TIMDisableFlag == 0)
////		{
////			TIM6->CNT = 0;
////			TIM_Cmd(TIM6,DISABLE);
////			TIMDisableFlag = 1;
////		}
////		
////	}
//	static float tempIsum = 0;
//	tempIsum = currentM0.q *currentM0.q + currentM0.d *currentM0.d;
//	if(tempIsum > 2500) //50A
//	{
//		CurMeanOvrCount++;
//	}
//	else
//	{
//		CurMeanOvrCount = 0;
//	}
//	
//	if(CurMeanOvrCount > 5000)
//	{
//			PWMRest();
//			motor_status = ERROR;
//			EroType = MeanCurOver;
//	}

//}

//void StuckProt(void)
//{
//	static uint16_t PosEroCount = 0;

//	
//	if(fabs(M0.P_ang.ref - position)>10)
//	{
//			PosEroCount++;
//	}
//	else
//	{
//		PosEroCount = 0;
//	}
//	if(PosEroCount>10000)  // 10s没有达到指定位置
//	{
////			PWMShut();
////			motor_status = ERROR;
//			EroType = PosStuck;
//	}
//}

void HeatProt(void)
{
	if(StatorTemp > 120 || StatorTemp2 > 120)
	{
			PWMRest();
			motor_status = ERROR;
			EroType = EroType|0x4;
	}
	else if(BoardTemp > 120||BoardTemp2>120)
	{
			PWMRest();
			motor_status = ERROR;
			EroType = EroType|0x4;
	}
	else
	{
			EroType = EroType&0xFB;
	}
}

void BusVolProt(void)
{
	if(voltage_power_supply >70)
	{
		EroType = EroType|0x10;
	}
	else if(voltage_power_supply < 20)
	{
		EroType = EroType|0x88;
	}
	else
	{
		EroType = EroType&0xE7; //清除电压保护标识位
	}
}



static uint32_t pwm_state = 0;
void PWM_Safe_Low_All(TIM_HandleTypeDef *htim)
{
    // ??????????
    pwm_state = htim->Instance->CCER & (TIM_CCER_CC1E | TIM_CCER_CC1NE | 
                                         TIM_CCER_CC2E | TIM_CCER_CC2NE |
                                         TIM_CCER_CC3E | TIM_CCER_CC3NE);
    
    // 1. ????????
    htim->Instance->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC1NE | 
                              TIM_CCER_CC2E | TIM_CCER_CC2NE |
                              TIM_CCER_CC3E | TIM_CCER_CC3NE);
    
    // 2. ??????????0
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_3, 0);
    
    // 3. ??MOE????,??????
    __HAL_TIM_MOE_ENABLE(htim);
    
    // 4. ???????,??????
    // ??????????
}

void PWM_Restore_All(TIM_HandleTypeDef *htim)
{
    // ????????
    htim->Instance->CCER |= pwm_state;
}



uint8_t PWMSetFlag = 1;
uint8_t PWMResetFlag = 0;


void PWMRest(void)
{
	if(!PWMResetFlag)
	{
		PWM_Safe_Low_All(&htim1);
		PWM_Safe_Low_All(&htim8);
		
		PWMSetFlag = 0;
		PWMResetFlag = 1;
	}
}

void PWMSet(void)
{
	if(!PWMSetFlag)
	{
		PWM_Restore_All(&htim1);
		PWM_Restore_All(&htim8);
		
		PWMSetFlag = 1;
		PWMResetFlag = 0;
	}
}


//void ParameterClean(void)
//{
//	M0.PID_d.ref = 0;
//	M0.PID_d.integral_prev = 0;
//	M0.PID_d.output_prev = 0;
//	M0.PID_d.error_prev = 0;
//	M0.PID_d.output = 0;
//	
//	
//	M0.PID_q.ref = 0;
//	M0.PID_q.integral_prev = 0;
//	M0.PID_q.output_prev = 0;
//	M0.PID_q.error_prev = 0;
//	M0.PID_q.output = 0;
//	
//	M0.PID_vel.ref = 0;
//	M0.PID_vel.integral_prev = 0;
//	M0.PID_vel.output_prev = 0;
//	M0.PID_vel.error_prev = 0;
//	M0.PID_vel.output = 0;
//	
//	if(M0.controller == Type_angle)
//	{
//		M0.P_ang.ref = posout;
//	}
//	else
//	{
//		M0.P_ang.ref = 0;
//	}
//	M0.P_ang.integral_prev = 0;
//	M0.P_ang.output_prev = 0;
//	M0.P_ang.error_prev = 0;
//	M0.P_ang.output = 0;
//	
//	KP_LWS = 0;
//	KD_LWS = 0;
//	
//	TorqueRef = 0;
//	
//}

/* 示例参数 */
#include <stdbool.h>

/* 示例参数 */
#define TEMP_LIMIT_ON_C       100.0f
#define TEMP_LIMIT_OFF_C      70.0f


/* 保存滞环状态，不能在每次调用时重新初始化 */
static bool s_temp_limited = false;

/*
 * 周期调用，例如每 10 ms 调用一次。
 * temperature_c：电机温度，单位 ℃
 * 返回值：当前允许的电流幅值上限，单位 A
 */
float Motor_UpdateCurrentLimit(float motor_temp_c,
                               float board_temp_c)
{
    /* 静态变量保存状态，初始化为正常限流 */
    static bool temp_limited = false;

    if (!temp_limited)
    {
        /* 任意一个温度超过上限，进入高温限流 */
        if ((motor_temp_c > TEMP_LIMIT_ON_C) ||
            (board_temp_c > TEMP_LIMIT_ON_C))
        {
            temp_limited = true;
        }
    }
    else
    {
        /* 两个温度都低于下限，退出高温限流 */
        if ((motor_temp_c < TEMP_LIMIT_OFF_C) &&
            (board_temp_c < TEMP_LIMIT_OFF_C))
        {
            temp_limited = false;
        }
    }

    return temp_limited ? NomimalCurrent
                        : MaxCurrent;
}

/* 在周期控制任务中调用 */
void Motor_ControlStep(float temperature_Board,float temperature_Motor)
{
    TorqueLimit = Motor_UpdateCurrentLimit(temperature_Motor,temperature_Board)/T_I_Ratio;
}