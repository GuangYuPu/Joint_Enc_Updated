#include "EncCalib.h"

int16_t DirDiff = 0;

OrthATOCALIB_T OrthATOCALIB;

void DirDetCal(int16_t dirdata)
{

    if (dirdata > 0)
    {
        OrthATOCALIB.DirPosCount++;
    }
    else if (dirdata < 0)
    {
        OrthATOCALIB.DirNegCount++;
    }
    else
    {
    }
}
uint8_t DragCalibUpSucs[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF9};
uint8_t DragCalibUpFailType1[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x01};
uint8_t DragCalibUpFailType2[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x02};

void OrthAUTOCalib(void)
{
    static uint16_t DirDtcOld = 0;

    if (OrthATOCALIB.DirDtc_FLAG == 0)
    {
        OrthATOCALIB.DirDtc_count++;
        if (OrthATOCALIB.DirDtc_count < 60000)
        {
            ILoopDrag_D(50, 4);

            if ((OrthATOCALIB.DirDtc_count % 20) == 0) // 将10k分频为1k
            {

                DirDiff = ENCOD_PLL.ANGLE_ROTOR_MINT_Calib - DirDtcOld;

                if (abs(DirDiff) > 32768)
                {
                    if (DirDiff > 0)
                    {
                        DirDiff = -(65536 % DirDiff);
                    }
                    else
                    {
                        DirDiff = (65536 % DirDiff);
                    }
                }
                DirDetCal(DirDiff);
                DirDtcOld = DirDiff = ENCOD_PLL.ANGLE_ROTOR_MINT_Calib;
            }
        }
        else
        {

            if ((OrthATOCALIB.DirPosCount - OrthATOCALIB.DirNegCount) > 1000)
            {
                //				OrthATOCALIB.DirDetect = 1; //上电默认为正转
                OrthATOCALIB.DirDtc_FLAG = 1;
                OrthATOCALIB.DirPosCount = 0;
                OrthATOCALIB.DirNegCount = 0;
            }
            else if (((OrthATOCALIB.DirNegCount - OrthATOCALIB.DirPosCount) > 1000))
            {
                OrthATOCALIB.DirDetect = -OrthATOCALIB.DirDetect;
                OrthATOCALIB.DirPosCount = 0;
                OrthATOCALIB.DirNegCount = 0;
                OrthATOCALIB.DirDtc_count = 0;
            }
            else
            {
                PWMRest();
            }
        }
    }
    else
    {
        //		OrthATOCALIB.Poles = 10;
        //		OrthATOCALIB.DirDetect = -1;
        if (OrthATOCALIB.ATO_FLAG == 0 && OrthATOCALIB.ATO_Eturns == 0)
        {
            OrthZeroPosiSet(&M0, &M1);
            //			PWMStandby();
        }
        if (OrthATOCALIB.ATO_FLAG == 0 && OrthATOCALIB.ATO_Eturns < OrthATOCALIB.Poles && OrthATOCALIB.ATO_Eturns > 0)
        {
            OrthATOCALIB.ATO_count++;
            if (OrthATOCALIB.ATO_count < 8192)
            {
                ILoopDrag_D(8, 8); // 2048*32 = 65536,强拉的话差不多一个周期
            }
            else
            {
                OrthZeroPosiSet(&M0, &M1);
                if (OrthATOCALIB.ATO_Eturns == OrthATOCALIB.Poles)
                {
                    OrthATOCALIB.ATO_FLAG = 1;
                    int32_t Ero_Sum = 0;

                    //						for (uint8_t i = 0; i < OrthATOCALIB.Poles; i++)
                    //						{
                    ////							if(OrthATOCALIB.EroRec[i] > OrthATOCALIB.ModValue/2)  //大于半个周期算作负方向，否则会出现累计的误差
                    ////							{
                    ////								OrthATOCALIB.EroRec[i] = OrthATOCALIB.EroRec[i] - OrthATOCALIB.ModValue;
                    ////							}
                    //							Ero_Sum += OrthATOCALIB.EroRec[i];
                    //						}

                    bubbleSort(OrthATOCALIB.EroRec, OrthATOCALIB.Poles);
                    if (OrthATOCALIB.EroRec[OrthATOCALIB.Poles - 1] - OrthATOCALIB.EroRec[0] > OrthATOCALIB.ModValue / 2)
                    {
                        for (uint8_t i = 0; i < OrthATOCALIB.Poles; i++)
                        {
                            if (OrthATOCALIB.EroRec[i] > OrthATOCALIB.ModValue / 2) // 大于半个周期算作负方向，否则会出现累计的误差
                            {
                                OrthATOCALIB.EroRec[i] = OrthATOCALIB.EroRec[i] - OrthATOCALIB.ModValue;
                            }
                        }
                    }
                    else if (OrthATOCALIB.EroRec[OrthATOCALIB.Poles - 1] - OrthATOCALIB.EroRec[0] < 400)
                    {
                        for (uint8_t i = 0; i < OrthATOCALIB.Poles; i++)
                        {
                            Ero_Sum += OrthATOCALIB.EroRec[i];
                        }
                        OrthATOCALIB.EroMeanRec = Ero_Sum / OrthATOCALIB.Poles;
                        //						write_to_flash(OrthATOCALIB.EroMeanRec,OrthATOCALIB.DirDetect);
                        //						CAN_SendMessage(NODEID, DragCalibUpSucs,8);
                        //					PWMStandby();
                        motor_status = Standby;
                    }
                    else
                    {
                        //						CAN_SendMessage(NODEID, DragCalibUpFailType2,8);
                        motor_status = Standby;
                    }
                }
            }
        }
    }
}

void bubbleSort(int16_t arr[], int size)
{
    for (int i = 0; i < size - 1; i++)
    {
        // 优化：检查是否已经有序
        int swapped = 0;
        for (int j = 0; j < size - i - 1; j++)
        {
            if (arr[j] > arr[j + 1])
            {
                // 交换相邻元素
                int temp = arr[j];
                arr[j] = arr[j + 1];
                arr[j + 1] = temp;
                swapped = 1; // 标记交换发生
            }
        }
        // 如果本次遍历没有交换，说明数组已有序
        if (!swapped)
            break;
    }
}

void OrthZeroPosiSet(MOTORController *M, MOTORController *N)
{
    static uint16_t prepos_flg = 0;

    prepos_flg++;

    if (prepos_flg <= 6000)
    {
        ILoopPos(0, 5);
    }
    else if (prepos_flg > 6000)
    {

        OrthATOCALIB.PosiRec[OrthATOCALIB.ATO_Eturns] = ENCOD_PLL.ANGLE_ROTOR_MINT_Calib;
        OrthATOCALIB.EroRec[OrthATOCALIB.ATO_Eturns] = (ENCOD_PLL.ANGLE_ROTOR_MINT_Calib) % OrthATOCALIB.ModValue;

        OrthATOCALIB.ATO_Eturns++;
        PWMStandby();
        OrthATOCALIB.ATO_count = 0;

        prepos_flg = 0;
    }
}
