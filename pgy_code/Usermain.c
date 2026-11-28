#include "Usermain.h"

uint8_t SLO_FLAG = 0;
uint8_t ADC_FLAG = 0;

void Pgy_Init()
{
    // User_Communication_Init();
    //    TOP_PLL_Init(&Top_Rotor_Hall);
    //    TOP_PLL_Init(&Top_Axis_Hall);
    //    ReadFromFlash_PGY(comp_I, COMP_TABLE_SIZE, PGY_ADDR_FLASH_SECTOR_5);
    //    ReadFromFlash_PGY(HALL_Comp, 12, PGY_ADDR_FLASH_SECTOR_4);
    Flash_Read_Int16s(comp_I);
}

void Pgy_Fast_Loop()
{
    // global_time += 5e-5;

    //    TOP_PLL_Loop(&Top_Rotor_Hall, (float)ENCOD_PLL.ADC_X, (float)ENCOD_PLL.ADC_Y, 5e-5, 10);
    //    NOTOP_PLL_Loop(&Top_Axis_Hall, (float)ENCOD_PLL.ADC_Z, (float)ENCOD_PLL.ADC_W, 5e-5, 1, 3.1415926f / 4);
}

void Pgy_Slow_Loop()
{
    // global_time += 1e-3;
    // User_Communication_Loop();
    Axis_Pos_Comp_Loop(ENCOD_PLL.SPEED_ROTOR_FILT * 69.08, 1089, ENCOD_PLL.ANGLE_ROTOR_MINT_END, 1e-3);
}

void Pgy_MainLoop()
{
    if (WriteToFlash_FLAG)
    {
        //        WriteToFlash_PGY(comp_I, COMP_TABLE_SIZE, PGY_ADDR_FLASH_SECTOR_5);
        //        WriteToFlash_PGY(HALL_Comp, 12, PGY_ADDR_FLASH_SECTOR_4);
        Flash_Write_Int16s(comp_I);
        WriteToFlash_FLAG = 0;
    }
}

void FOC_RUN()
{
    static uint8_t adc_tick = 0;
    adc_tick++;
    PosSpeed_Cal_pgy();
    if (adc_tick >= 20)
    {
        adc_tick = 0;

        OUTSIDELOOP();
    }

    if (ADCCalibDone)
    {
        ACCurrentProt(&M0, &PhasecurrentM0);
        ACCurrentProt(&M1, &PhasecurrentM1);
        CurrentOverLoadProt();
    }

    if (M0.controller == Type_FPVc || M0.controller == Type_torque)
    {
        M0.PID_q.ref = ClimbingTorq(TorqueRefClimbing);
        M1.PID_q.ref = M0.PID_q.ref;
    }

    /*******»ñÈ¡ÏàµçÁ÷Öµ*******/
    /*******µç»úÔËÐÐ×´Ì¬ÇÐ»»*******/

    switch (motor_status)
    {
    case Standby: {
        PWMRest();
        break;
    }
    case ADCOfst: {
        Current_calibrateOffsets(&M0, &M1);
        break;
    }
    case PrePos: {
        break;
    }
    case VolControl: {
        /**********µçÑ¹¿ª»·²âÊÔ*******/

        PWMSet();
        voltage_power_supply = 48.0f;
        Angle += AngleAdd;

        M0.electrical_angle_int = Angle;
        getFOCCurrents(&M0, M0.electrical_angle_int);
        setPhaseVoltage(&M0, testUq, testUd, Angle);

        M1.electrical_angle_int = Angle;
        getFOCCurrents(&M1, M1.electrical_angle_int);
        setPhaseVoltage(&M1, testUq, testUd, Angle);

        /**********µçÑ¹¿ª»·²âÊÔ*******/

        break;
    }
    case CurControl: {
        PWMSet();

        voltage_power_supply = 48.0f;

        Angle += AngleAdd;

        M0.enable = 1;
        M0.electrical_angle_int = Angle;

        M0.PID_q.ref = 0.0f;

        M0.PID_d.ref = IDrag;
        loopFOC(&M0);

        M1.enable = 1;
        M1.electrical_angle_int = Angle;

        M1.PID_q.ref = 0.0f;

        M1.PID_d.ref = IDrag;
        loopFOC(&M1);

        /**********µçÑ¹¿ª»·²âÊÔ*******/

        break;
    }
    case Running: {

        /**********µçÑ¹¿ª»·²âÊÔ*******/
        PWMSet();
        //            voltage_power_supply = 48.0f;
        M0.enable = 1;
        M0.electrical_angle_int = ENCOD_PLL.ANGLE_ROTOR_INT;

        M0.PID_d.ref = 0.0f;

        loopFOC(&M0);

        M1.enable = 1;
        M1.electrical_angle_int = ENCOD_PLL.ANGLE_ROTOR_INT;

        M1.PID_d.ref = 0.0f;

        loopFOC(&M1);

        /**********µçÑ¹¿ª»·²âÊÔ*******/

        break;
    }
    case ZeroPos: {
        PWMRest();
        break;
    }
    case ERROR: {

        PWMRest();
        break;
    }
    case StillStandby: {
        M0.PID_d.integral_prev = 0;
        M0.PID_q.integral_prev = 0;
        M0.PID_vel.integral_prev = 0;

        M1.PID_d.integral_prev = 0;
        M1.PID_q.integral_prev = 0;
        M1.PID_vel.integral_prev = 0;

        TIM1->CCR1 = 0;
        TIM1->CCR2 = 0;
        TIM1->CCR3 = 0;

        TIM8->CCR1 = 0;
        TIM8->CCR2 = 0;
        TIM8->CCR3 = 0;
        break;
    }
    case RelxStandby: {
        M0.PID_d.integral_prev = 0;
        M0.PID_q.integral_prev = 0;
        M0.PID_vel.integral_prev = 0;

        M1.PID_d.integral_prev = 0;
        M1.PID_q.integral_prev = 0;
        M1.PID_vel.integral_prev = 0;
        PWMRest();
        break;
    }
    }
}
