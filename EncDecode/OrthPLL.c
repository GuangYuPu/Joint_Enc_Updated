#include "OrthPLL.h"

EndPos_T EndPos; //离轴编码器使用，末端位置
SubMagSense_T SubMag;//离轴编码器使用，辅助磁铁
MotorMagSense_T MotorMag; //电机位置传感

ENCOD_PLL_T ENCOD_PLL;

void OrthPLLInit(void)
{
//	ENCOD_PLL.PLL.P = 1000;//2000;
//	ENCOD_PLL.PLL.I = 40000;//80000;//80000;
	ENCOD_PLL.PLL.P = 10000;
	ENCOD_PLL.PLL.I = 240000;//80000;
	ENCOD_PLL.PLL.D = 0;
	
	ENCOD_PLL.PLL.error_prev = 0;
	ENCOD_PLL.PLL.integral_prev = 0;
	ENCOD_PLL.PLL.output_prev = 0;
	
	ENCOD_PLL.PLL.limit = 32000;
	ENCOD_PLL.PLL.output = 0;
	
	
	ENCOD_PLL.sineValue = 0;
	ENCOD_PLL.cosValue = 0;
	
	ENCOD_PLL.PLL_END.P = 800;
	ENCOD_PLL.PLL_END.I = 200;//80000;
	ENCOD_PLL.PLL_END.D = 0;
	
	ENCOD_PLL.PLL_END.error_prev = 0;
	ENCOD_PLL.PLL_END.integral_prev = 0;
	ENCOD_PLL.PLL_END.output_prev = 0;
	
	ENCOD_PLL.PLL_END.limit = 120000;
	ENCOD_PLL.PLL_END.output = 0;
	
	
	ENCOD_PLL.sineValueEND = 0;
	ENCOD_PLL.cosValueEND = 0;
	
	
	
	
}

void Orth_CAL(ENCOD_PLL_T * V)
{
	float encod1,encod2,error_encod,tempencod1,tempencod2,tempencod3;
	Trig_Components Local_Vector_ComponentsSMO;

	encod1 = V->ADC_X * V->ADC_X;
	encod2 = V->ADC_Y * V->ADC_Y;
	
	tempencod1 = encod1 + encod2;
	tempencod1 = sqrt32(tempencod1);

	
	tempencod2 = V->ADC_X / tempencod1;
	tempencod3 = V->ADC_Y / tempencod1;

	encod1 =  tempencod2*ENCOD_PLL.cosValue;
	encod2 =  tempencod3*ENCOD_PLL.sineValue;
	
	error_encod = encod1 - encod2;
	
	PLL_Cal(&ENCOD_PLL.PLL,error_encod,0.00005f);
	
	Local_Vector_ComponentsSMO = MCM_Trig_Functions(ENCOD_PLL.ANGLE_ROTOR_MINT);
	ENCOD_PLL.sineValue = Local_Vector_ComponentsSMO.hSin;
	ENCOD_PLL.cosValue = Local_Vector_ComponentsSMO.hCos;
}






int16_t comps = 0;
void PLL_Cal(PIDController* PID,float error,float Tstep)
{
    float Ts;
    float proportional,integral,derivative,output;
    float output_rate;

		Ts = Tstep;

    // u(s) = (P + I/s + Ds)e(s)
    // Discrete implementations
    // proportional part
    // u_p  = P *e(k)
    proportional = PID->P * error;
    // Tustin transform of the integral part
    // u_ik = u_ik_1  + I*Ts/2*(ek + ek_1)
    integral = PID->integral_prev + PID->I*Ts*0.5f*(error + PID->error_prev);
    // antiwindup - limit the output
    integral = _constrain(integral, -PID->limit, PID->limit);
    // Discrete derivation
    // u_dk = D(ek - ek_1)/Ts
    derivative = PID->D*(error - PID->error_prev)/Ts;

    // sum all the components
    output = proportional + integral + derivative;
    // antiwindup - limit the output variable
    output = _constrain(output, -PID->limit, PID->limit);

    // if output ramp defined
    if(PID->output_ramp > 0)
    {
        // limit the acceleration by ramping the output
        output_rate = (output - PID->output_prev)/Ts;
        if(output_rate > PID->output_ramp)output = PID->output_prev + PID->output_ramp*Ts;
        else if(output_rate < -PID->output_ramp)output = PID->output_prev - PID->output_ramp*Ts;
    }


		ENCOD_PLL.SPEED_ROTOR = output; //单位为r/min

		
//		ENCOD_PLL.ANGLE_ROTOR_MINT_Calib += 0.5f*(output + PID->output_prev)*0.01092266666666f;
//		if(ENCOD_PLL.ANGLE_ROTOR_MINT_Calib > 0)
//		{
//		
//			ENCOD_PLL.ANGLE_ROTOR_MINT_Calib = ENCOD_PLL.ANGLE_ROTOR_MINT_Calib;
//		}
//		else
//		{
//			ENCOD_PLL.ANGLE_ROTOR_MINT_Calib = 65536 + (ENCOD_PLL.ANGLE_ROTOR_MINT_Calib);
//		}
		
		
		
		ENCOD_PLL.ANGLE_ROTOR_MINT += 0.5f*(output + PID->output_prev)*0.1092266666666f; //积分输出机械角度 V/60*6.28*65536/6.28*0.0001；
		
		if(ENCOD_PLL.ANGLE_ROTOR_MINT > 0)
		{
		
			ENCOD_PLL.ANGLE_ROTOR_MINT_Calib = ENCOD_PLL.ANGLE_ROTOR_MINT;

		}
		else
		{
			ENCOD_PLL.ANGLE_ROTOR_MINT_Calib = 65536 + (ENCOD_PLL.ANGLE_ROTOR_MINT);
		}
		
//		ENCOD_PLL.ANGLE_ROTOR_INT = ((ENCOD_PLL.ANGLE_ROTOR_MINT-OrthATOCALIB.EroMeanRec)*21); 
				ENCOD_PLL.ANGLE_ROTOR_INT = ((ENCOD_PLL.ANGLE_ROTOR_MINT_Calib - ENCOD_PLL.ANGLE_ROTOR_MINT_Shift)); 
		
//			if(ENCOD_PLL.ANGLE_ROTOR_INT > 0)
//		{

//			ENCOD_PLL.ANGLE_ROTOR_EINT_Calib = ENCOD_PLL.ANGLE_ROTOR_MINT;

//		}
//		else
//		{
//			ENCOD_PLL.ANGLE_ROTOR_EINT_Calib = 65536 + (ENCOD_PLL.ANGLE_ROTOR_MINT);
//		}

    // saving for the next pass
    PID->integral_prev = integral;
    PID->output_prev = output;
    PID->error_prev = error;
}

float SPD = 0.0f;

void PLLSpeedCal(void)
{
	ENCOD_PLL.vari_s =  ( ENCOD_PLL.ANGLE_ROTOR_MINT_Calib - ENCOD_PLL.ANGLE_ROTOR_MINT_Calib_OLD);
	if(abs(ENCOD_PLL.vari_s) > 32768)
	{
		if(ENCOD_PLL.vari_s>0)
		{
			ENCOD_PLL.vari_s = -(65536%ENCOD_PLL.vari_s);
		}
		else
		{
			ENCOD_PLL.vari_s = (65536%ENCOD_PLL.vari_s);
		}
	}
	SPD = ENCOD_PLL.vari_s*0.0152587890625f*0.0909090909090909f*20;
	
	
	ENCOD_PLL.SPEED_ROTOR_FILT = ENCOD_PLL.SPEED_ROTOR_FILT * 0.5f + SPD * 0.5f;
	ENCOD_PLL.ANGLE_ROTOR_MINT_Calib_OLD = ENCOD_PLL.ANGLE_ROTOR_MINT_Calib;
	
}

void PLLSpeedCal_pgy(void)
{
	ENCOD_PLL.vari_s =  ( ENCOD_PLL.ANGLE_ROTOR_MINT_Calib - ENCOD_PLL.ANGLE_ROTOR_MINT_Calib_OLD);
	if(abs(ENCOD_PLL.vari_s) > 32768)
	{
		if(ENCOD_PLL.vari_s>0)
		{
			ENCOD_PLL.vari_s = -(65536%ENCOD_PLL.vari_s);
		}
		else
		{
			ENCOD_PLL.vari_s = (65536%ENCOD_PLL.vari_s);
		}
	}
	SPD = ENCOD_PLL.vari_s*0.3051804379339284351873045f*0.07142857f; // 20e3 / 65535 * (1/p)
	
	
	ENCOD_PLL.SPEED_ROTOR_FILT = ENCOD_PLL.SPEED_ROTOR_FILT * 0.5f + SPD * 0.5f;
	ENCOD_PLL.ANGLE_ROTOR_MINT_Calib_OLD = ENCOD_PLL.ANGLE_ROTOR_MINT_Calib;
	
}

void PosSpeed_Cal_pgy(void)
{
	ENCOD_PLL.ANGLE_ROTOR_MINT_Calib = BiSS_GetAngle16();
	ENCOD_PLL.ANGLE_ROTOR_INT = ((ENCOD_PLL.ANGLE_ROTOR_MINT_Calib - ENCOD_PLL.ANGLE_ROTOR_MINT_Shift));
	PLLSpeedCal_pgy();
}






void Orth_CAL_LOW(ENCOD_PLL_T * V)
{
	float encod12,encod22,error_encod2,tempencod12,tempencod22,tempencod32;
	Trig_Components Local_Vector_ComponentsSMO2;

	encod12 = V->ADC_Z * V->ADC_Z;
	encod22 = V->ADC_W * V->ADC_W;
	
	tempencod12 = encod12 + encod22;
	tempencod12 = sqrt32(tempencod12);

	
	tempencod22 = V->ADC_Z / tempencod12;
	tempencod32 = V->ADC_W / tempencod12;

	encod12 =  tempencod22*ENCOD_PLL.cosValueEND;
	encod22 =  tempencod32*ENCOD_PLL.sineValueEND;
	
	error_encod2 = encod12 - encod22;
	
	PLL_Cal_LOW(&ENCOD_PLL.PLL_END,error_encod2,0.001f);
	
	Local_Vector_ComponentsSMO2 = MCM_Trig_Functions(ENCOD_PLL.ANGLE_ROTOR_MINT_END);
	ENCOD_PLL.sineValueEND = Local_Vector_ComponentsSMO2.hSin;
	ENCOD_PLL.cosValueEND = Local_Vector_ComponentsSMO2.hCos;
}


void PLL_Cal_LOW(PIDController* PID,float error,float Tstep)
{
    float Ts;
    float proportional,integral,derivative,output;
    float output_rate;

		Ts = Tstep;

    // u(s) = (P + I/s + Ds)e(s)
    // Discrete implementations
    // proportional part
    // u_p  = P *e(k)
    proportional = PID->P * error;
    // Tustin transform of the integral part
    // u_ik = u_ik_1  + I*Ts/2*(ek + ek_1)
    integral = PID->integral_prev + PID->I*Ts*0.5f*(error + PID->error_prev);
    // antiwindup - limit the output
    integral = _constrain(integral, -PID->limit, PID->limit);
    // Discrete derivation
    // u_dk = D(ek - ek_1)/Ts
    derivative = PID->D*(error - PID->error_prev)/Ts;

    // sum all the components
    output = proportional + integral + derivative;
    // antiwindup - limit the output variable
    output = _constrain(output, -PID->limit, PID->limit);

    // if output ramp defined
    if(PID->output_ramp > 0)
    {
        // limit the acceleration by ramping the output
        output_rate = (output - PID->output_prev)/Ts;
        if(output_rate > PID->output_ramp)output = PID->output_prev + PID->output_ramp*Ts;
        else if(output_rate < -PID->output_ramp)output = PID->output_prev - PID->output_ramp*Ts;
    }


//		ENCOD_PLL.SPEED_ROTOR = output; //单位为r/min

		
//		ENCOD_PLL.ANGLE_ROTOR_MINT_Calib += 0.5f*(output + PID->output_prev)*0.01092266666666f;
//		if(ENCOD_PLL.ANGLE_ROTOR_MINT_Calib > 0)
//		{
//		
//			ENCOD_PLL.ANGLE_ROTOR_MINT_Calib = ENCOD_PLL.ANGLE_ROTOR_MINT_Calib;
//		}
//		else
//		{
//			ENCOD_PLL.ANGLE_ROTOR_MINT_Calib = 65536 + (ENCOD_PLL.ANGLE_ROTOR_MINT_Calib);
//		}
		
		
		
		ENCOD_PLL.ANGLE_ROTOR_MINT_END += 0.5f*(output + PID->output_prev)*1.092266666666f; //积分输出机械角度 V/60*6.28*65536/6.28*0.0001；
		
		if(ENCOD_PLL.ANGLE_ROTOR_MINT_END > 0)
		{
		
			ENCOD_PLL.ANGLE_ROTOR_MINT_END_Calib = ENCOD_PLL.ANGLE_ROTOR_MINT_END;

		}
		else
		{
			ENCOD_PLL.ANGLE_ROTOR_MINT_END_Calib = 65536 + (ENCOD_PLL.ANGLE_ROTOR_MINT_END);
		}
		
		
		
		
		
//		ENCOD_PLL.ANGLE_ROTOR_INT = ((ENCOD_PLL.ANGLE_ROTOR_MINT-OrthATOCALIB.EroMeanRec)*21); 
//				ENCOD_PLL.ANGLE_ROTOR_INT = ((ENCOD_PLL.ANGLE_ROTOR_MINT_Calib - 46140)); 
		
//			if(ENCOD_PLL.ANGLE_ROTOR_INT > 0)
//		{

//			ENCOD_PLL.ANGLE_ROTOR_EINT_Calib = ENCOD_PLL.ANGLE_ROTOR_MINT;

//		}
//		else
//		{
//			ENCOD_PLL.ANGLE_ROTOR_EINT_Calib = 65536 + (ENCOD_PLL.ANGLE_ROTOR_MINT);
//		}

    // saving for the next pass
    PID->integral_prev = integral;
    PID->output_prev = output;
    PID->error_prev = error;
}





int16_t mutiturn = 0;
float posadd = 0;
int32_t oldMpos = 0;
float IniShift = 0;
uint16_t MposCal = 0;
uint16_t MosCalShift = 0;

void MultiCal (void)
{
		if(MposCal - oldMpos > 32767)
		{
			mutiturn--;
		}
		else if (MposCal - oldMpos < -32767)
		{
			mutiturn++;
		}
//	if(mutiturn == (1089+1)||mutiturn == -1089)
//	{
//		mutiturn = 0;
//	}


//	posadd = (float)mutiturn*65535/1089 + (float)MposCal/1089;
//	posadd = posadd*360.0f/65535.0f - IniShift/1089;
	
	posadd = (float)mutiturn*60.17906336088154f + (float)MposCal*9.18273645546e-4;
	
	posadd = posadd*0.00549324788281071183f - IniShift*9.18273645546e-4;
	
	
//	if(posadd>360.0f)
//	{
//		mutiturn = 0;
//		posadd = posadd - 360.0f;
//	}
//	else if(posadd<-360.0f)
//	{
//		mutiturn = 0;
//		posadd = posadd + 360.0f;
//	}

	oldMpos = MposCal;
	
	
	
	PosFdk = posadd + ENCOD_PLL.ANGLE_ROTOR_MFloat_END;
	
	if(PosFdk>360.0f)
	{
		PosFdk = PosFdk - 360.0f;
	}
	else if(PosFdk<-360.0f)
	{
		PosFdk = PosFdk + 360.0f;
	}
	
	
}
float PosFloatEND = 0.0f;
uint16_t countPos = 0;
void DelayPosRead(void)
{
		if(countPos<50000)
		{
			countPos++;
			oldMpos = ENCOD_PLL.ANGLE_ROTOR_MINT_Calib;
		}
		else if (countPos < 60000)
		{
			countPos++;
			ENCOD_PLL.ANGLE_ROTOR_MFloat_END = (ENCOD_PLL.ANGLE_ROTOR_MINT_END_Calib_Comp) * 0.00549316406f - ENCOD_PLL.ANGLE_ROTOR_MFloat_END_Shift;
			
			
			MosCalShift = ENCOD_PLL.ANGLE_ROTOR_MINT_Calib;
			
			MposCal = ENCOD_PLL.ANGLE_ROTOR_MINT_Calib - MosCalShift;
			
			oldMpos = MposCal;
			
			mutiturn = 0;
		}
		
		PosFloatEND = posadd;
		
		MposCal = ENCOD_PLL.ANGLE_ROTOR_MINT_Calib - MosCalShift;
		
}

