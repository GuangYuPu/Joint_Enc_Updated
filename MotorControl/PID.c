#include "pid.h"


void PID_init(MOTORController *M)
{
	
	
    /**位置环使用比例P**/
    M->P_ang.P=5.0; //180 max error for 180*0.001=0.18
    M->P_ang.I=0.0;
    M->P_ang.D=0;
    M->P_ang.output_ramp=0;
    M->P_ang.limit=6;
    M->P_ang.error_prev=0;
    M->P_ang.output_prev=0;
    M->P_ang.integral_prev=0;
    M->P_ang.output = 0;
	

    /**速度环使用微分D**/
    M->PID_vel.P = 0.4;   //0.2
    M->PID_vel.I = 0.3;     //1
    M->PID_vel.D=0;
    M->PID_vel.output_ramp=0;
    M->PID_vel.limit = 50;       //Motor_init()函数已经对limit初始化，此处无需处理
    M->PID_vel.error_prev=0;
    M->PID_vel.output_prev=0;
    M->PID_vel.integral_prev=0;
    M->PID_vel.ref = 0.0f;
    M->PID_vel.output = 0;




    /**电流环使用PI**/
    M->PID_q.P=0.55;  //航模电机，速度闭环，不能大于1，否则容易失控
    M->PID_q.I=100;    //电流环添加I参数不太好调试，只用P参数也可以//原本是2000

    M->PID_q.D=0;
    M->PID_q.output_ramp=0;
    M->PID_q.limit=35;
    M->PID_q.error_prev=0;
    M->PID_q.output_prev=0;
    M->PID_q.integral_prev=0;
    M->PID_q.ref = 0.0f;

    M->PID_d.P=0.55;  //0.5
    M->PID_d.I=100;

    M->PID_d.D=0;
    M->PID_d.output_ramp=0;
    M->PID_d.limit=35;
    M->PID_d.error_prev=0;
    M->PID_d.output_prev=0;
    M->PID_d.integral_prev=0;
    M->PID_d.ref = 0.0f;
		
		
    M->PID_BZ.P=0.1;  //0.5
    M->PID_BZ.I=1.5;

    M->PID_BZ.D=0;
    M->PID_BZ.output_ramp=0;
    M->PID_BZ.limit=1;
    M->PID_BZ.error_prev=0;
    M->PID_BZ.output_prev=0;
    M->PID_BZ.integral_prev=0;
    M->PID_BZ.ref = 0.0f;
}


/******************************************************************************/
// PID controller function
float PIDoperator(PIDController* PID,float error,float Tstep)
{
    unsigned long timestamp_now;
    float Ts;
    float proportional,integral,derivative,output;
    float output_rate;

//    Ts = (timestamp_now - PID->timestamp_prev) * 1e-6f;
		Ts = Tstep;
    PID->timestamp_prev = timestamp_now;
//	if(Ts <= 0 || Ts > 0.5f) Ts = 1e-3f;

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

    // saving for the next pass
    PID->integral_prev = integral;
    PID->output_prev = output;
    PID->error_prev = error;

    return output;
}
