
#include "MotionInit.h"


void MotorInit(void)
{
	
	M0.id = 0;
	M1.id = 1;
	
	M0.IProt = 85;
	M1.IProt = 85;
	
	read_from_flash();
//	ENCOD_PLL.ANGLE_ROTOR_MFloat_END_Shift = 16.5234375f;
	
	M0.controller = Type_velocity;
	
	
	OrthPLLInit(); //准备用于PLL参数初始化
	PID_init(&M0); //PID参数初始化
	PID_init(&M1); //PID参数初始化
	
	 
	/*电机零位校准*/
	
	
	TorqueLimit = MaxCurrent / T_I_Ratio;


///**1号电机**/
////空载电流 1.6A
// ENCOD_PLL.ANGLE_ROTOR_MINT_Shift = 55740; //42627;
//	
// ADC_X_Shift = 2001; //2007;
// ADC_X_Amp = 1.011f; //1.0;

// ADC_Y_Shift = 2002; // 2017;
// ADC_Y_Amp = 1.0243f; //1.0f;

// ADC_W_Shift = 1994; // 1998;
// ADC_W_Amp = 1.0f; // 1.0f;

// ADC_Z_Shift = 1986; // 2006;
// ADC_Z_Amp = 1.0f; // 1.0f;
	
/**2号电机**/

//空载电流 2.5A
//	ENCOD_PLL.ANGLE_ROTOR_MINT_Shift = 57847; // 24897;
//	
//  ADC_X_Shift = 2006; // 1983; //2007;
//  ADC_X_Amp = 1.0565f; // 1.04729724f; //1.0;

//  ADC_Y_Shift = 2008;// 1991; // 2017;
//  ADC_Y_Amp = 1.0f; // 1.0f; //1.0f;

//  ADC_W_Shift = 1994; // 1980; // 1998;
//  ADC_W_Amp = 1.0; // 1.0; // 1.0f;

//  ADC_Z_Shift = 2003; // 1981; // 2006;
//  ADC_Z_Amp = 1.0f; // 1.03659999f; // 1.0f;
	
/**3号电机**/	
////空载电流 1.6A
// 	ENCOD_PLL.ANGLE_ROTOR_MINT_Shift = 41284;

// 	/*ADC参数偏置初始化*/
// ADC_X_Shift = 1991;
// ADC_X_Amp = 1.0467f;;

// ADC_Y_Shift =  1998;
// ADC_Y_Amp = 1.0f;

// ADC_W_Shift =  2002;
// ADC_W_Amp =  1.0f;

// ADC_Z_Shift = 2006;
// ADC_Z_Amp =  1.132f;
// //	
/**4号电机**/	
////空载电流 1.6A
ENCOD_PLL.ANGLE_ROTOR_MINT_Shift = 65478; // 24897;
	
ADC_X_Shift = 1989; // 1983; //2007;
ADC_X_Amp = 1.14427f; // 1.04729724f; //1.0;

ADC_Y_Shift = 1995;// 1991; // 2017;
ADC_Y_Amp = 1.0f; // 1.0f; //1.0f;

ADC_W_Shift = 2010; // 1980; // 1998;
ADC_W_Amp = 1.0f; // 1.0; // 1.0f;

ADC_Z_Shift = 2011; // 1981; // 2006;
ADC_Z_Amp = 1.1627f; // 1.03659999f; // 1.0f;
}

