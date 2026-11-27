

#include "UTILS.h"


void ILoopDrag_D(int16_t AngleAdd,float DragCur)
{
//				M1.enable = 1;
				M0.enable = 1;

//				voltage_power_supply = 48.0f;
				M0.electrical_angle_int += AngleAdd;
				M1.electrical_angle_int = M0.electrical_angle_int + 32768;
//				Diff = M0.electrical_angle_int - ABZEncoder.ANGLE_ROTOR_INT;
//					M0.electrical_angle_int = ABZEncoder.ANGLE_ROTOR_INT ;//+ ABZEncoder.InitPos;
//					M1.electrical_angle_int = M0.electrical_angle_int + 32768 ;

				M0.PID_q.ref = 0.0f;
				M1.PID_q.ref = 0.0f;

				M0.PID_d.ref = DragCur;
				M1.PID_d.ref = DragCur;
				loopFOC(&M0);
//				loopFOC(&M1);	
}

void ILoopPos(int16_t pos,float DragCur)
{
//				M1.enable = 1;
				M0.enable = 1;

//				voltage_power_supply = 48.0f;
				M0.electrical_angle_int = pos;
				M1.electrical_angle_int = M0.electrical_angle_int + 32768;
//				Diff = M0.electrical_angle_int - ABZEncoder.ANGLE_ROTOR_INT;
//					M0.electrical_angle_int = ABZEncoder.ANGLE_ROTOR_INT ;//+ ABZEncoder.InitPos;
//					M1.electrical_angle_int = M0.electrical_angle_int + 32768 ;

				M0.PID_q.ref = 0;
				M1.PID_q.ref = 0;

				M0.PID_d.ref = DragCur;
				M1.PID_d.ref = DragCur;
				loopFOC(&M0);
//				loopFOC(&M1);	
}




uint8_t angleADDcount = 0;

void AngleAddInc(void)
{
	if(motor_status == EnMean)
	{
		if(!AngleComp)
		{
			if(angleADDcount>80) //分频，让自增角度增加变慢
			{
				AngleAdd++;
				angleADDcount = 0;
			}
			else
			{
				angleADDcount++;
			}
			if(AngleAdd>199)
			{
				AngleAdd = 200;
				AngleComp = 1;
			}
		}
	}
}


void PWMStandby(void)
{
    TIM1 ->CCR1 = 0;
    TIM1 ->CCR2 = 0;
		TIM1 ->CCR3 = 0;

    TIM8 ->CCR1 = 0;
    TIM8 ->CCR2 = 0;
		TIM8 ->CCR3 = 0;
}
