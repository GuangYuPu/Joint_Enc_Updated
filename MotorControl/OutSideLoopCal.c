

#include "OutSideLoopCal.h"

void MotorSpdCal(void)
{
    MotorMag.PosDelt = MotorMag.PosDir * (MotorMag.PosOrg - MotorMag.PosOrg_Last);

    if (MotorMag.PosDelt > 8388608)
    {
        MotorMag.PosDelt = MotorMag.PosDelt - 16777216;
    }
    else if (MotorMag.PosDelt < -8388608)
    {
        MotorMag.PosDelt = MotorMag.PosDelt + 16777216;
    }
    else
    {
    }
    MotorMag.Speed = MotorMag.PosDelt * MotorMag.DTsRatio;

    MotorMag.PosOrg_Last = MotorMag.PosOrg;
}

void SpdLoop(void)
{

    M0.PID_vel.output = PIDoperator(&M0.PID_vel, (M0.PID_vel.ref - ENCOD_PLL.SPEED_ROTOR_FILT), TsSpd);
    M0.PID_q.ref = M0.PID_vel.output;
    M1.PID_q.ref = M0.PID_q.ref;
}

void PosLoop(void)
{

    float PosError = 0.0f;
    PosError = M0.P_ang.ref - EndPos.PosFloat;
    if (PosError > 180.0f)
    {
        PosError = PosError - 360.0f;
    }
    else if (PosError < -180.0f)
    {
        PosError = PosError + 360.0f;
    }

    M0.P_ang.output = PIDoperator(&M0.P_ang, PosError, TsSpd);
    M0.PID_q.ref = M0.P_ang.output;
}

void OUTSIDELOOP(void)
{

    /**主模式选择**/
    if (motor_status == Running)
    {
        switch (M0.controller)
        {
        /**力位混合模式**/
        case Type_FPVc: {
            float PosError, VELOUT, POSOUT, TorqueOut;
            /***力位混合测试限定参数数据***/
            //				M0.PID_vel.limit = 20;
            //				M0.P_ang.limit = 20;
            /***力位混合测试限定参数数据***/
            //				M0.PID_vel.ref = SpeedRef * 1.65f; //转换为了电机端的r/s
            //				M0.P_ang.ref = PosRef;

            // 最优旋转方向选择

            VELOUT = (SpeedRef * 1.65f - ENCOD_PLL.SPEED_ROTOR_FILT) * FPV_KD;
            POSOUT = (PosRef - PosFdk) * FPV_KP;

            /**速度环1kHz频率**/

            /**位置环分频500Hz频率**/
            //					pos_flag++;
            //				if(pos_flag == 2)
            //				{

            //					pos_flag = 0;
            //				}
            TorqueOut = (VELOUT + POSOUT + TorqueRef);
            TorqueOut = _constrain(TorqueOut, -TorqueLimit, TorqueLimit); 

            /**q轴电流指令 = （位置环输出 + 转速换输出 + 指令转矩）/（电流力矩常数）**/
            TorqueRefClimbing = TorqueOut * T_I_Ratio;

            break;
        }

        /**力矩模式**/
        case Type_torque: {
            /**力矩模式仅改变q轴的参考电流，实际环路频率为主中断频率**/

            /**q轴电流指令 = 测出来的TI比例是用两套绕组通入同样的电流**/
            TorqueRef = _constrain(TorqueRef, -TorqueLimit, TorqueLimit);

            TorqueRefClimbing = TorqueRef * T_I_Ratio;
            break;
        }

        /**速度模式**/
        case Type_velocity: // 速度模式
        {
            /**速度环1kHz频率**/
            //					SpeedRef = _constrain(SpeedRef,-50,50);

            Climbing(&M0, SpeedRef);

            //					M0.PID_vel.ref = SpeedRef*1.65f;
            M0.PID_vel.output = PIDoperator(&M0.PID_vel, (M0.PID_vel.ref - ENCOD_PLL.SPEED_ROTOR_FILT), 0.001f);

            /**q轴电流指令 = 速度环输出**/
            M0.PID_q.ref = M0.PID_vel.output;
            M1.PID_q.ref = M0.PID_vel.output;

            break;
        }

        /**位置模式**/
        case Type_angle: // 位置模式
        {
            static uint8_t pos_flag = 0;
            /**位置环分频500Hz频率**/
            pos_flag++;

            M0.P_ang.ref = PosRef;

            if (pos_flag == 2)
            {
                M0.P_ang.output = PIDoperator(&M0.P_ang, (PosRef - PosFdk), 2e-3);
            }

            /**速度环1kHz频率**/

            M0.PID_vel.ref = M0.P_ang.output; // 位置环输出作为速度环参考
            M0.PID_vel.output = PIDoperator(&M0.PID_vel, (M0.PID_vel.ref - ENCOD_PLL.SPEED_ROTOR_FILT), 1e-3);

            /**q轴电流指令 = 速度环输出**/
            M0.PID_q.ref = M0.PID_vel.output;
            M1.PID_q.ref = M0.PID_vel.output;

            break;
        }

        case Type_angle_rotor: // 位置模式
        {
            static uint8_t pos_flag = 0;
            /**位置环分频500Hz频率**/
            pos_flag++;

            M0.P_ang.ref = PosRefRotor;

            if (pos_flag == 2)
            {
                M0.P_ang.output = PIDoperator(&M0.P_ang, PosRefRotor - ((float)((ENCOD_PLL.ANGLE_ROTOR_MINT_Calib)) * 360 / 65535) + BZComp * 360, 2e-3);
            }

            /**速度环1kHz频率**/

            M0.PID_vel.ref = M0.P_ang.output; // 位置环输出作为速度环参考
            M0.PID_vel.output = PIDoperator(&M0.PID_vel, (M0.PID_vel.ref - ENCOD_PLL.SPEED_ROTOR_FILT), 1e-3);

            /**q轴电流指令 = 速度环输出**/
            M0.PID_q.ref = M0.PID_vel.output;
            M1.PID_q.ref = M0.PID_vel.output;

            break;
        }
        }
    }

    if (motor_status == ZeroPos)
    {
        //		motor_status = Standby;
        if (PosZeroFlag)
        {
            posadd = 0;
            mutiturn = 0;
            IniShift = 0;
            MosCalShift = ENCOD_PLL.ANGLE_ROTOR_MINT_Calib;
            oldMpos = 0;
            ENCOD_PLL.ANGLE_ROTOR_MFloat_END = 0;

            ENCOD_PLL.ANGLE_ROTOR_MFloat_END_Shift = (ENCOD_PLL.ANGLE_ROTOR_MINT_END_Calib_Comp) * 0.00549316406f;

            PWMRest();
            PosZeroFlag = 0;
            write_to_flash(ENCOD_PLL.ANGLE_ROTOR_MINT_END_Calib_Comp, 1);
        }
    }

    TorqueFdk = currentM0.q / T_I_Ratio;
    SpdFdk = ENCOD_PLL.SPEED_ROTOR_FILT * 0.60606060f;
}

float ClimbingTorq(float Vref)
{
    static float TorqIq = 0.0f;
    // 1K频率速度环爬坡，斜率给8r/s/s,每次进1k的速度环加0.008指令,从0加速到8r/s需要1s
    if (fabs(TorqIq - Vref) < 0.3)
    {
        TorqIq = Vref;
    }
    else if (TorqIq < Vref)
    {
        TorqIq += 0.3;
    }
    else if (TorqIq > Vref)
    {
        TorqIq -= 0.3;
    }

    return TorqIq;
}

void Climbing(MOTORController *M, float Vref)
{
    // 1K频率速度环爬坡，斜率给8r/s/s,每次进1k的速度环加0.008指令,从0加速到8r/s需要1s
    if (fabs(M->PID_vel.ref - Vref) < 0.01)
    {
        M->PID_vel.ref = Vref;
    }
    else if (M->PID_vel.ref < Vref)
    {
        M->PID_vel.ref += 0.01;
    }
    else if (M->PID_vel.ref > Vref)
    {
        M->PID_vel.ref -= 0.01;
    }
}