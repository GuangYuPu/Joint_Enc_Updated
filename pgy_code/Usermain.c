#include "Usermain.h"

/* ================= 台架功率级测试开关（临时，测完置 0） =================
 * 0 = 正常
 * 1 = 实验A：关掉低边输出，只留高边
 *       注意：高边靠自举供电，低边不导通时自举充不上电，高边只能维持很短时间，
 *       所以"电流消失"是必然结果，不能作为低边导通的证据（只能证明反命题）
 * 2 = 实验B：关掉高边输出，只留低边
 * 3 = 实验C：反转低边极性（若 LIN 是低有效，这会让直通消失 -> 结论确定）
 *======================================================================== */
#define FOC_TEST_MODE   0

uint8_t SLO_FLAG = 0;
uint8_t ADC_FLAG = 0;

/* ================= 位置采集频率监视 =================
 * FREQ_FLAG = 0 : 位置采集频率接近 20 kHz（本系统标称 19.76 kHz）
 * FREQ_FLAG = 1 : 其它情况（定时器没跑 / 编码器无帧 / 频率异常）
 * 用 HAL_GetTick() 计算真实时间窗，窗口约 10 ms，测量误差 < 1%
 *=================================================== */
#define POS_FREQ_MIN_HZ   19000U    /* 允许下限 */
#define POS_FREQ_MAX_HZ   20500U    /* 允许上限 */
#define POS_FREQ_WIN_MS   10U       /* 统计窗口（ms） */

volatile uint8_t  FREQ_FLAG     = 1;
volatile uint32_t g_pos_freq_hz = 0;   /* 位置采集（BiSS 解帧）实测频率 */
volatile uint32_t g_foc_freq_hz = 0;   /* FOC_RUN 实测调用频率 */
volatile uint32_t g_foc_cnt     = 0;   /* FOC_RUN 调用计数 */
volatile uint32_t g_trig_freq_hz = 0;  /* BiSS 起拍触发实测频率 */

/* 每 1 ms 在 SysTick（Pgy_Slow_Loop）里调用一次 */
void PosFreq_Monitor(void)
{
    static uint32_t last_ms  = 0;
    static uint32_t last_enc = 0;
    static uint32_t last_foc = 0;
    static uint32_t last_trig = 0;
    uint32_t now_ms = HAL_GetTick();
    uint32_t dt     = now_ms - last_ms;
    uint32_t d_enc, d_foc;

    if (dt < POS_FREQ_WIN_MS)
    {
        return;
    }
    last_ms = now_ms;

    d_enc = g_biss.frame_cnt - last_enc;
    d_foc = g_foc_cnt         - last_foc;
    last_enc = g_biss.frame_cnt;
    last_foc = g_foc_cnt;

    g_pos_freq_hz = (d_enc * 1000U) / dt;
    g_foc_freq_hz = (d_foc * 1000U) / dt;
    g_trig_freq_hz = ((g_biss.trig_cnt - last_trig) * 1000U) / dt;
    last_trig = g_biss.trig_cnt;

    if ((g_pos_freq_hz >= POS_FREQ_MIN_HZ) && (g_pos_freq_hz <= POS_FREQ_MAX_HZ))
    {
        FREQ_FLAG = 0U;
    }
    else
    {
        FREQ_FLAG = 1U;
    }
}

uint16_t duty_a = 0;
uint16_t duty_b = 0;
uint16_t duty_c = 0;
uint16_t duty_u = 0;
uint16_t duty_v = 0;
uint16_t duty_w = 0;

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
    PosFreq_Monitor();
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
    g_foc_cnt++;
    adc_tick++;
//     PosSpeed_Cal_pgy();
//     if (adc_tick >= 20)
//     {
//         adc_tick = 0;

//         OUTSIDELOOP();
//     }

//     if (ADCCalibDone)
//     {
//         ACCurrentProt(&M0, &PhasecurrentM0);
//         ACCurrentProt(&M1, &PhasecurrentM1);
//         CurrentOverLoadProt();
//     }

//     if (M0.controller == Type_FPVc || M0.controller == Type_torque)
//     {
//         M0.PID_q.ref = ClimbingTorq(TorqueRefClimbing);
//         M1.PID_q.ref = M0.PID_q.ref;
//     }

//     /*******»ñÈ¡ÏàµçÁ÷Öµ*******/
//     /*******µç»úÔËÐÐ×´Ì¬ÇÐ»»*******/

//     switch (motor_status)
//     {
//     case Standby: {
//         PWMRest();
//         break;
//     }
//     case ADCOfst: {
//         Current_calibrateOffsets(&M0, &M1);
//         break;
//     }
//     case PrePos: {
//         break;
//     }
//     case VolControl: {
//         /**********µçÑ¹¿ª»·²âÊÔ*******/

//         PWMSet();
// //        voltage_power_supply = 72.0f;
// //        Angle += AngleAdd;

// //        M0.electrical_angle_int = Angle;
// //        getFOCCurrents(&M0, M0.electrical_angle_int);
// //        setPhaseVoltage(&M0, testUq, testUd, Angle);

// //        M1.electrical_angle_int = Angle;
// //        getFOCCurrents(&M1, M1.electrical_angle_int);
// //        setPhaseVoltage(&M1, testUq, testUd, Angle);

// #if (FOC_TEST_MODE != 0)
//         /* 每拍都执行：PWMSet() 会用 pwm_state 把 CCER 恢复回来，单次执行会被覆盖 */
// #if (FOC_TEST_MODE == 1)
//         /* 实验A：关掉三路低边输出 */
//         TIM1->CCER &= ~(TIM_CCER_CC1NE | TIM_CCER_CC2NE | TIM_CCER_CC3NE);
//         TIM8->CCER &= ~(TIM_CCER_CC1NE | TIM_CCER_CC2NE | TIM_CCER_CC3NE);
// #elif (FOC_TEST_MODE == 2)
//         /* 实验B：关掉三路高边输出 */
//         TIM1->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E);
//         TIM8->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E);
// #elif (FOC_TEST_MODE == 3)
//         /* 实验C：反转低边输出极性（CCxNP） */
//         TIM1->CCER |= (TIM_CCER_CC1NP | TIM_CCER_CC2NP | TIM_CCER_CC3NP);
//         TIM8->CCER |= (TIM_CCER_CC1NP | TIM_CCER_CC2NP | TIM_CCER_CC3NP);
// #endif
// #endif

//        TIM1->CCR1 = duty_u;
//        TIM1->CCR2 = duty_v;
//        TIM1->CCR3 = duty_w;

//        TIM8->CCR1 = duty_a;
//        TIM8->CCR2 = duty_b;
//        TIM8->CCR3 = duty_c;

//         /**********µçÑ¹¿ª»·²âÊÔ*******/

//         break;
//     }
//     case CurControl: {
//         PWMSet();

//         voltage_power_supply = 48.0f;

//         Angle += AngleAdd;

//         M0.enable = 1;
//         M0.electrical_angle_int = Angle;

//         M0.PID_q.ref = 0.0f;

//         M0.PID_d.ref = IDrag;
//         loopFOC(&M0);

//         M1.enable = 1;
//         M1.electrical_angle_int = Angle;

//         M1.PID_q.ref = 0.0f;

//         M1.PID_d.ref = IDrag;
//         loopFOC(&M1);

//         /**********µçÑ¹¿ª»·²âÊÔ*******/

//         break;
//     }
//     case Running: {

//         /**********µçÑ¹¿ª»·²âÊÔ*******/
//         PWMSet();
//         //            voltage_power_supply = 48.0f;
//         M0.enable = 1;
//         M0.electrical_angle_int = ENCOD_PLL.ANGLE_ROTOR_INT;

//         M0.PID_d.ref = 0.0f;

//         loopFOC(&M0);

//         M1.enable = 1;
//         M1.electrical_angle_int = ENCOD_PLL.ANGLE_ROTOR_INT;

//         M1.PID_d.ref = 0.0f;

//         loopFOC(&M1);

//         /**********µçÑ¹¿ª»·²âÊÔ*******/

//         break;
//     }
//     case ZeroPos: {
//         PWMRest();
//         break;
//     }
//     case ERROR: {

//         PWMRest();
//         break;
//     }
//     case StillStandby: {
//         M0.PID_d.integral_prev = 0;
//         M0.PID_q.integral_prev = 0;
//         M0.PID_vel.integral_prev = 0;

//         M1.PID_d.integral_prev = 0;
//         M1.PID_q.integral_prev = 0;
//         M1.PID_vel.integral_prev = 0;

//         TIM1->CCR1 = 0;
//         TIM1->CCR2 = 0;
//         TIM1->CCR3 = 0;

//         TIM8->CCR1 = 0;
//         TIM8->CCR2 = 0;
//         TIM8->CCR3 = 0;
//         break;
//     }
//     case RelxStandby: {
//         M0.PID_d.integral_prev = 0;
//         M0.PID_q.integral_prev = 0;
//         M0.PID_vel.integral_prev = 0;

//         M1.PID_d.integral_prev = 0;
//         M1.PID_q.integral_prev = 0;
//         M1.PID_vel.integral_prev = 0;
//         PWMRest();
//         break;
//     }
//     }
}
