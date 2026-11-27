
#include "CurrentSense.h"
#include "main.h"
//void Current_calibrateOffsets(MOTORController *M);

PhaseCurrent_s PhasecurrentM0;
PhaseCurrent_s PhasecurrentM1;
uint16_t  ADC_HIGH[8];
uint16_t  ADC_LOW[6];

uint8_t ADCCalibDone = 0;
/******************************************************************************/
void CurrentSenseInit(MOTORController *M)
{
	float volts_to_amps_ratio;

//	volts_to_amps_ratio = 0.00080566f /_shunt_resistor / _gain; // 
	volts_to_amps_ratio = 0.04221304701f;
	M->gain_a = volts_to_amps_ratio;//*0.95421f;
	M->gain_b = volts_to_amps_ratio;
	M->gain_c = volts_to_amps_ratio;//*0.92086f;

	//printf("gain_a:%.2f,gain_b:%.2f,gain_c:%.2f.\r\n",gain_a,gain_b,gain_c);  //必须屏蔽，这句话打印会导致下面的函数执行不正常，一下午没有找到原因
}
/******************************************************************************/

void ADC_Init_synch(void)
{
 
	CurrentSenseInit(&M0);
	CurrentSenseInit(&M1);
	
	HAL_TIM_Base_Start(&htim1);
	HAL_TIM_Base_Start(&htim8);
	HAL_TIM_Base_Start(&htim4);
	
	HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_1);
	__HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_1,0.0f*17000);
	
	
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_3);
	
	HAL_TIMEx_PWMN_Start(&htim1,TIM_CHANNEL_1);
	HAL_TIMEx_PWMN_Start(&htim1,TIM_CHANNEL_2);
	HAL_TIMEx_PWMN_Start(&htim1,TIM_CHANNEL_3);
	
	
	HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_3);
	
	HAL_TIMEx_PWMN_Start(&htim8,TIM_CHANNEL_1);
	HAL_TIMEx_PWMN_Start(&htim8,TIM_CHANNEL_2);
	HAL_TIMEx_PWMN_Start(&htim8,TIM_CHANNEL_3);
	
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,0*PWM_PERIOD);/*?????????,????????????,?????*/
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_2,0*PWM_PERIOD);
	__HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,0*PWM_PERIOD);
	__HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_1,0*PWM_PERIOD);/*?????????,????????????,?????*/
	__HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_2,0*PWM_PERIOD);
	__HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_3,0*PWM_PERIOD);
		


		HAL_ADC_Start_DMA(&hadc1,(uint32_t*)ADC_HIGH,8);//???????????????,???,??DMA?
		HAL_ADC_Start_DMA(&hadc2,(uint32_t*)ADC_LOW,6);//???????????????,???,??DMA?

		motor_status = ADCOfst;
		
			PWMRest();
}
/******************************************************************************/
//void LowsideCurrentSense_Init(MOTORController *M)
//{

//	Current_calibrateOffsets(M); //检测偏置电压，也就是电流0A时的运放输出电压值，理论值=1.65V
//}
/******************************************************************************/
// Function finding zero offsets of the ADC

void Current_calibrateOffsets(MOTORController *M,MOTORController*N)
{
	//母线电压一上电就有，不进行矫正
	static uint16_t ad_flag = 0;
	
//	M->offset_ia=0;
//	M->offset_ib=0;
//	M->offset_ic=0;
	
	// read the adc voltage 1000 times ( arbitrary number )
	if(ad_flag<256)
	{

		 M->offset_suma += M->phA;
		 M->offset_sumb += M->phB;
		 M->offset_sumc += M->phC;
		
		M->offset_sumbz +=ADC_LOW[5];
		
		
		 N->offset_suma += N->phA;
		 N->offset_sumb += N->phB;
		 N->offset_sumc += N->phC;
		
//		I2C_DMA_Read(SLAVE_ADDR, ANGLE_REGISTER_HIGH_ADDR,ENCODER.buf, (u8*)(sizeof(ENCODER.buf)));
//		HAL_I2C_Mem_Read_DMA(&hi2c2,SLAVE_ADDR, ANGLE_REGISTER_HIGH_ADDR, I2C_MEMADD_SIZE_8BIT, ENCODER.buf_s, sizeof(ENCODER.buf_s));
	}
	else
	{
	// calculate the mean offsets
		 M->offset_ia = M->offset_suma>>8;
		 M->offset_ib = M->offset_sumb>>8;
		 M->offset_ic = M->offset_sumc>>8;
		 N->offset_ia = N->offset_suma>>8;
		 N->offset_ib = N->offset_sumb>>8;
		 N->offset_ic = N->offset_sumc>>8;
		
			M->offset_ibz = M->offset_sumbz  >> 8;
//		if(InitFlag == 1)
//		{
				motor_status = Standby;
//		}
//		else
//		{
//				motor_status = AtoCalib;
//		}
//		
				PWMRest();
				ADCCalibDone = 1;
//				TIM1->CCR1=0.2*PWM_Period;
//        TIM1->CCR2=0.4*PWM_Period;
//        TIM1->CCR3=0.6*PWM_Period;
//	
//				TIM8->CCR1=0;
//        TIM8->CCR2=0;
//        TIM8->CCR3=0;
	}

		ad_flag++;
}
/******************************************************************************/
// read all three phase currents (if possible 2 or 3)
PhaseCurrent_s getPhaseCurrents(MOTORController *M)
{
	PhaseCurrent_s current;
	
	current.a = (!_isset(M->pinA)) ? 0 : (M->phA - M->offset_ia)*M->gain_a; // amps
	current.b = (!_isset(M->pinB)) ? 0 : (M->phB - M->offset_ib)*M->gain_b; // amps
	current.c = (!_isset(M->pinC)) ? 0 : (M->phC - M->offset_ic)*M->gain_c; // amps
	
	return current;
}

void PhaseCurrentM0(MOTORController *M,PhaseCurrent_s*I)
{
	
	I->a = (float)(M->phA - M->offset_ia)*M->gain_a; // amps

	I->c = (float)(M->phC - M->offset_ic)*M->gain_c;
	I->b = -I->a - I->c; // amps
//	I->c = (M->phC - M->offset_ic)*M->gain_c; // amps
	
}
void PhaseCurrentM1(MOTORController *M,PhaseCurrent_s*I)
{
	
	
	I->b = (M->phB - M->offset_ib)*M->gain_b; // amps
	I->c = (M->phC - M->offset_ic)*M->gain_c; // amps
	I->a = -(I->b + I->c); // amps
	
}

void PhaseCurrent(MOTORController *M,PhaseCurrent_s*I)
{
	
	I->a = (M->phA - M->offset_ia)*M->gain_a; // amps
	I->b = (M->phB - M->offset_ib)*M->gain_b; // amps
	I->c = (M->phC - M->offset_ic)*M->gain_c; // amps

	
}






DQCurrent_s currentM0,currentM1;
AlphBeta_s AlphBetaCurM0,AlphBetCuraIM1;
AlphBeta_s AlphBetaVolM0,AlphBetaVolM1;
/******************************************************************************/
// function used with the foc algorihtm
//   calculating DQ currents from phase currents
//   - function calculating park and clarke transform of the phase currents
//   - using getPhaseCurrents internally
DQCurrent_s getFOCCurrents(MOTORController *M,float angle_el)
{
    PhaseCurrent_s current;
    float i_alpha, i_beta;
    float ct,st;
    DQCurrent_s ret;

    // read current phase currents
    if ( M->id == 0)
    {
        current = PhasecurrentM0;
    }
    else if(M->id == 1)
    {
				current = PhasecurrentM1;
    }
		else
		{
		
		}
//	current = getPhaseCurrents(M);

    // calculate clarke transform
//    if(!current.c)
//    {
//        // if only two measured currents
//        i_alpha = current.a;
//        i_beta = _1_SQRT3 * current.a + _2_SQRT3 * current.b;
//    }
//    if(!current.a)
//    {
//        // if only two measured currents
//        float a = -current.c - current.b;
//        i_alpha = a;
//        i_beta = _1_SQRT3 * a + _2_SQRT3 * current.b;
//    }
//    if(!current.b)
//    {
//        // if only two measured currents
        float b = -current.a - current.c;
        i_alpha = current.a;
        i_beta = _1_SQRT3 * current.a + _2_SQRT3 * b;
//    }
//    else
//    {
//        // signal filtering using identity a + b + c = 0. Assumes measurement error is normally distributed.
//        float mid = (1.f/3) * (current.a + current.b + current.c);
//        float a = current.a - mid;
//        float b = current.b - mid;
//        i_alpha = a;
//        i_beta = _1_SQRT3 * a + _2_SQRT3 * b;
//    }

    // calculate park transform
    Trig_Components Local_Vector_Components;
    Local_Vector_Components = MCM_Trig_Functions(angle_el);

    ct = Local_Vector_Components.hCos;
    st = Local_Vector_Components.hSin;
    ret.d = i_alpha * ct + i_beta * st;
    ret.q = i_beta * ct - i_alpha * st;
    if ( M->id == 0)
    {
      currentM0 = ret;
			AlphBetaCurM0.alph = i_alpha;
			AlphBetaCurM0.beta = i_beta;
    }
    else
    {
        currentM1 = ret;
    }
    return ret;
}
