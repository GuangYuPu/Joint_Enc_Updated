/*‰∏ª‰∏≠Êñ≠-Áî®‰∫éËøùË°åÁîµÊµùÁéØÁ≠âÂÖ≥ÈîÆÁéØË∑Ø*/
#include "CurrentLoop.h"
#include "usermain.h"
#include "BISS_C.h"
#include "Protection.h"

/* P1-2: BiSS Œª÷√ ß¡™º∆ ˝£®¡¨–¯∂‡…Ÿ∏ˆ PWM ÷‹∆⁄√ª”–”––ß÷°£© */
static uint16_t BISS_SLO_MISS = 0;

int16_t Angle = 0;
int16_t AngleAdd = 121;
float testUd = 0.5f;
float testUq = 0.0f;
float IDrag = 2.0f;
float testPI_P = 0.1f;
float testPI_I = 20.0f;
float Atst = 0.0f;
float Btst = 0.0f;
float Ctst = 0.0f;

Trig_Components Local_Vector_Components;
Trig_Components Local_Vector_Components2S;
float SineTST;
float CosTST;

float DragCurrentEnMean = 5.0f;
uint8_t AngleComp = 0;
uint16_t EnMeanCount = 0;

/*****≤‚ ‘”√¥˙¬Î*****/
uint16_t Tcount = 0;
uint8_t SearchStart = 0;
int16_t TSTX = 0;
int16_t TSTY = 0;
float testHz = 0.0f;

float Filt1;

float Filt2;

float Filt3;

float Filt4;
/*****≤‚ ‘”√¥˙¬Î*****/

/* FOC ÷–∂œ∫ƒ ±≤‚¡ø£®DWT£¨168MHz -> 1us=168 clocks£© */
volatile uint32_t g_isr_cycles = 0;
volatile uint32_t g_isr_cycles_max = 0;

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        uint32_t isr_t0 = DWT->CYCCNT;
        BiSS_DecodeIfReady();   /* decode position synchronously at FOC ISR entry */


        HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, 0);

        /*******ªÒ»°œ‡µÁ¡˜÷µ*******/

        M1.phA = ADC_HIGH[0];
        M1.phC = ADC_HIGH[1];
        PhasecurrentM1.a = (M1.phA - M1.offset_ia) * M1.gain_a;
        PhasecurrentM1.c = (M1.phC - M1.offset_ic) * M1.gain_c;
        PhasecurrentM1.b = -PhasecurrentM1.a - PhasecurrentM1.c;

        M0.phA = ADC_HIGH[2];
        M0.phC = ADC_HIGH[3];
        ////		PhaseCurrentM1(&M0,&PhasecurrentM0);
        PhasecurrentM0.a = (M0.phA - M0.offset_ia) * M0.gain_a;
        PhasecurrentM0.c = (M0.phC - M0.offset_ic) * M0.gain_c;
        PhasecurrentM0.b = -PhasecurrentM0.a - PhasecurrentM0.c;

        /* 2026-11: sin/cos encoder replaced by BiSS-C; angle from BISS_C.c */

        // DelayPosRead();

        // MultiCal();

        ADC_FLAG = 1;

        // if (ADC_FLAG && SLO_FLAG)
        if (1)
        {
            SLO_FLAG = 0;
            ADC_FLAG = 0;
            BISS_SLO_MISS = 0;
            FOC_RUN();
        }
        else if ((motor_status == Running) || (motor_status == CurControl))
        {
            /* P1-2: ±‡¬Î∆˜ ß¡™±£ª§£∫¡¨–¯ 20 ∏ˆ PWM ÷‹∆⁄(‘º 1ms)√ª”––¬Œª÷√£¨
               œ»πÿ PWM ‘ŸΩ¯π ’œ£¨±‹√‚”√æ…Ω«∂»/æ…’ºø’±»ºÃ–¯≈‹ */
            if (BISS_SLO_MISS < 0xFFFFU)
            {
                BISS_SLO_MISS++;
            }
            if (BISS_SLO_MISS >= 20U)
            {
                PWMRest();
                motor_status = ERROR;
            }
        }
        else
        {
            BISS_SLO_MISS = 0;
        }

        g_start_to_adc = isr_t0 - g_start_cycles;   /* start -> next ADC */
        g_start_to_adc_us = g_start_to_adc / 168U;      /* 168 cycles = 1us */
        {
            static uint32_t prev_t0 = 0;
            static uint32_t first = 1;
            if (first) { first = 0; }
            else { g_adc_period_us = (isr_t0 - prev_t0) / 168U; }
            prev_t0 = isr_t0;
        }

        g_isr_cycles = DWT->CYCCNT - isr_t0;
        if (g_isr_cycles > g_isr_cycles_max)
        {
            g_isr_cycles_max = g_isr_cycles;
        }

        HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, 1);
    }
}

float SineWave = 0;
float SineWaveInt = 0;
int16_t AngleSine = 0;
int16_t angleinc = 65;
void Idtest(void)
{
    //	static float IdH = 2;
    //	static float IdL = -2;
    //	static uint8_t ChangeFlag = 0;
    //	static int16_t AngleInc = 0;
    //
    //	if(ChangeFlag == 0)
    //	{
    //		testId = IdH;
    //		ChangeFlag = 1;
    //	}
    //	else
    //	{
    //		testId = IdL;
    //		ChangeFlag = 0;
    //	}

    Trig_Components Local_Vector_ComponentsTEST;
    Local_Vector_ComponentsTEST = MCM_Trig_Functions(AngleSine);

    SineWave = Local_Vector_ComponentsTEST.hSin;
    //		SineWaveInt = 1.5f*(SineWave+1);
    //		ENCOD_PLL.ADC_Y = Local_Vector_ComponentsTEST.hCos;

    AngleSine = AngleSine + angleinc;
}

// void BusVolSense(void)
//{
//	uint16_t BusVoltageRaw_sum = 0,BusVoltageRaw = 0;
//
//
//	for(uint8_t num = 0; num<4; num++)
//	{
//		BusVoltageRaw_sum += adc0_value[2+num*3];
//	}
//	BusVoltageRaw = BusVoltageRaw_sum >>2;
//	voltage_power_supply = 0.02739926739926739*BusVoltageRaw;
// }

/*****≤‚ ‘”√¥˙¬Î*****/
int16_t SineGen(float Hertz, float phase)
{
    static int16_t Inc = 0, Ang = 0, val = 0, PhaseInt = 0;
    PhaseInt = phase * 182.0444f;
    Trig_Components Local_Vector_ComponentsTEST;
    Local_Vector_ComponentsTEST = MCM_Trig_Functions(Ang + PhaseInt);
    val = 2000 * Local_Vector_ComponentsTEST.hSin;

    Inc = Hertz * 3.2768f;
    Ang = Ang + Inc;
    return val;
    //		ENCOD_PLL.ADC_Y = Local_Vector_ComponentsTEST.hCos;
}
int16_t SineGenH(float Hertz, float phase)
{
    static int16_t Inc = 0, Ang = 0, val = 0, PhaseInt = 0;
    PhaseInt = phase * 182.0444f;
    Trig_Components Local_Vector_ComponentsTEST;
    Local_Vector_ComponentsTEST = MCM_Trig_Functions(Ang + PhaseInt);
    val = 1000 * Local_Vector_ComponentsTEST.hSin;

    Inc = Hertz * 3.2768f;
    Ang = Ang + Inc;
    return val;
    //		ENCOD_PLL.ADC_Y = Local_Vector_ComponentsTEST.hCos;
}
