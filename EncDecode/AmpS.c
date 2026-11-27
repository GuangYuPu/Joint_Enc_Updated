#include "AmpS.h"


//int16_t RecArrBef[RecNum] = {0};
void PeakJudge(AMPS_T*M);


AMPS_T AmpS_X = {0};
AMPS_T AmpS_Y = {0};

SCFilt_T SCFilt;

//要求：对速度进行滤波，判断动起来途中才记录数据，若是动的途中断了，则三组数据从头开始记录。另外可对正余弦信号进行滤波处理
void AmpSearch(AMPS_T*v,int16_t SC)
{

//	static uint16_t AmpSCountNum = 0;
//	if(fabs(ENCOD_PLL.SPEED_ROTOR_FILT) > 2)   //需要加上速度滤波，不然计算数值会有误差
//	{
		if(v->PosAmpComF < 4 || v->NegAmpComF < 4)
		{
			if(v->FstSearFlag == 0)
			{
				if(v->ASearFlag == 0)
				{
					v->RecArrA[v->AmpSCountNum] = SC;
					v->AmpSCountNum++;
					if(v->AmpSCountNum > RecNum)
					{
						v->ASearFlag = 1;
						v->AmpSCountNum = 0;
					}
				}


				if(v->BSearFlag == 0)
				{
					v->RecArrB[v->AmpSCountNum] = SC;
					v->AmpSCountNum++;
					if(v->AmpSCountNum > RecNum)
					{
						v->BSearFlag = 1;
						v->AmpSCountNum = 0;
					}
				}


				
				if(v->ASearFlag * v->BSearFlag)
				{
					v->AmpSCountNum = 0;
					v->FstSearFlag = 1;   //找齐前两组数据
				}
			}
			else
			{
				if(v->AmpSCountNum < RecNum)          //找齐第三组数据，然后进行计算判定；
				{
					v->RecArrC[v->AmpSCountNum] = SC;
					v->AmpSCountNum++;
				}
				else
				{
					v->VariA = v->RecArrA[RecNum-1] - v->RecArrA[0];
					v->VariB = v->RecArrB[RecNum-1] - v->RecArrB[0];
					v->VariC = v->RecArrC[RecNum-1] - v->RecArrC[0];
					
					v->ABSVariA = abs(v->VariA);
					v->ABSVariB = abs(v->VariB);
					v->ABSVariC = abs(v->VariC);
					PeakJudge(v);

					
					switch(v->PeakJudge)
					{
						case 1:
						{
							v->SearCompFlagPos = 1;
//							v->PeakJudge = 0;
							
							for(uint16_t count = 0;count < RecNum;count++)
							{
								v->RecArrJud[count] = v->RecArrB[count];
								v->RecArrA[count] = v->RecArrB[count];
								v->RecArrB[count] = v->RecArrC[count];
							}
							v->AmpSCountNum = 0;
							break;
						}
						case -1:
						{
							v->SearCompFlagNeg = 1;
//							v->PeakJudge = 0;

							for(uint16_t count = 0;count < RecNum;count++)
							{
								v->RecArrJud[count] = v->RecArrB[count];
								v->RecArrA[count] = v->RecArrB[count];
								v->RecArrB[count] = v->RecArrC[count];
							}
							v->AmpSCountNum = 0;
							break;
						}
						default:
						{
							for(uint16_t count = 0;count < RecNum;count++)
							{
								v->RecArrA[count] = v->RecArrB[count];
								v->RecArrB[count] = v->RecArrC[count];
							}
							v->AmpSCountNum = 0;
							break;
						}
					}



//					if(PeakJudge(v))  //
//					{
//						
//						v->AllSearFlag = 1;
//					}
//					else                                              //不满足则继续寻找
//					{
//						for(uint16_t count = 0;count < RecNum;count++)
//						{
//							v->RecArrA[count] = v->RecArrB[count];
//							v->RecArrB[count] = v->RecArrC[count];
//						}
////						memcpy(v->RecArrA,v->RecArrB,RecNum);           //数组递进
////						memcpy(v->RecArrB,v->RecArrC,RecNum);
//						v->AmpSCountNum = 0;
//					}
				}
			}
		}
		else
		{
//			v->Mean = (v->PosAmp + v->NegAmp)>>1;
		}
//	}
//	else
//	{
////		v->FstSearFlag = 0;
////		v->AmpSCountNum = 0;
//	}
		
	
}


void MeanValue(void)  //变频取平均不太好做；
{

}

float PosJudge = 0.0f;
void AMPDataProcess(AMPS_T*v)
{
//	int16_t tempSeq = 0;
//	switch(v->PeakJudge)
//	{
//		case 1:
//		{
//			static uint8_t PosCount = 0;
//			for(uint16_t SeqNum1 = 0;SeqNum1 < RecNum; SeqNum1++)     //冒泡排序
//			{
//				for(uint16_t SeqNum2 = 0;SeqNum2 < RecNum; SeqNum2++)
//					if(v->RecArrB[SeqNum1] > v->RecArrB[SeqNum2])
//					{
//						tempSeq = v->RecArrB[SeqNum1];
//						v->RecArrB[SeqNum1] = v->RecArrB[SeqNum2];
//						v->RecArrB[SeqNum2] = tempSeq;
//					}
//			}
//			
//			v->Amp = 0;
//			for(uint8_t AddNum = 5;AddNum<9;AddNum++)             //提出前4个数据，取后8个数据的平均
//			{
//				v->Amp += v->RecArrB[AddNum];
//			}
//			
//			v->PosAmp =  v->Amp>>2;
//			v->PosAmpArr[PosCount] = v->PosAmp;
//			v->PosAmpComF++;
//			v->SearComplit++;
//			PosCount++;
//			
//			v->SearCompFlagPos = 0;
//			v->PeakJudge = 0 ;
//			v->FstSearFlag = 0;
//			v->ASearFlag = 0;
//			v->BSearFlag = 0;
//			v->AmpSCountNum = 0;

//			if(v->PosAmpComF == 4)
//			{
//				v->PosAmp = (v->PosAmpArr[0]+v->PosAmpArr[1]+v->PosAmpArr[2]+v->PosAmpArr[3])>>2;
//			}
//			
//			break;
//		}

//		case -1:
//		{
//			static uint8_t NegCount = 0;
//			for(uint16_t SeqNum1 = 0;SeqNum1 < RecNum; SeqNum1++)     //冒泡排序
//			{
//				for(uint16_t SeqNum2 = 0;SeqNum2 < RecNum; SeqNum2++)
//					if(v->RecArrB[SeqNum1] < v->RecArrB[SeqNum2])
//					{
//						tempSeq = v->RecArrB[SeqNum1];
//						v->RecArrB[SeqNum1] = v->RecArrB[SeqNum2];
//						v->RecArrB[SeqNum2] = tempSeq;
//					}
//			}
//			v->Amp = 0;
//			for(uint8_t AddNum = 5;AddNum<9;AddNum++)             //提出前4个数据，取后8个数据的平均
//			{
//				v->Amp += v->RecArrB[AddNum];
//			}
//			
//			v->NegAmp =  v->Amp>>2;
//			v->NegAmpArr[NegCount] = v->NegAmp;
//			v->NegAmpComF++;
//			v->SearComplit++;
//			NegCount++;
//			
//			v->SearCompFlagNeg = 0;
//			v->PeakJudge = 0 ;
//			v->FstSearFlag = 0;
//			v->ASearFlag = 0;
//			v->BSearFlag = 0;
//			v->AmpSCountNum = 0;
//			
//			
//			if(v->NegAmpComF == 4)
//			{
//				v->NegAmp = (v->NegAmpArr[0]+v->NegAmpArr[1]+v->NegAmpArr[2]+v->NegAmpArr[3])>>2;
//			}
//			break;
//		}
		
		
int16_t tempSeq = 0;

	if(v->SearCompFlagPos == 1)
	{
		PosJudge = v->RecArrJud[RecNum>>1]*0.01f * v->RecArrJud[RecNum-1]*0.01f * v->RecArrJud[0]*0.01f;
		if(PosJudge > 0)
		{

			for(uint16_t SeqNum1 = 0;SeqNum1 < RecNum; SeqNum1++)     //冒泡排序
			{
				for(uint16_t SeqNum2 = 0;SeqNum2 < RecNum; SeqNum2++)
					if(v->RecArrJud[SeqNum1] > v->RecArrJud[SeqNum2])
					{
						tempSeq = v->RecArrJud[SeqNum1];
						v->RecArrJud[SeqNum1] = v->RecArrJud[SeqNum2];
						v->RecArrJud[SeqNum2] = tempSeq;
					}
			}
			
			v->Amp = 0;
			for(uint16_t AddNum = 0;AddNum<RecNum/2;AddNum++)             //提出前4个数据，取后8个数据的平均
			{
				v->Amp += v->RecArrJud[AddNum];
			}
			
			v->PosAmp =  v->Amp*0.0125f;
			v->PosAmpArr[v->PosCount] = v->PosAmp;
			v->PosAmpComF++;
			v->PosCount++;
			
			v->SearCompFlagPos = 0;
			v->PeakJudge = 0 ;
//			v->FstSearFlag = 0;
//			v->ASearFlag = 0;
//			v->BSearFlag = 0;
//			v->AmpSCountNum = 0;

			if(v->PosAmpComF > 3)
			{
				v->PosAmp = (v->PosAmpArr[0]+v->PosAmpArr[1]+v->PosAmpArr[2]+v->PosAmpArr[3])>>2;
				v->PosCount = 0;   //防止数组溢出，会跳到下一个数组里去
			}
			
		}
		else
		{
				v->SearCompFlagPos = 0;
				v->PeakJudge = 0 ;
		}
	}
		

	if(v->SearCompFlagNeg == 1)
	{
		PosJudge = v->RecArrJud[RecNum>>1]*0.01f * v->RecArrJud[RecNum-1]*0.01f * v->RecArrJud[0]*0.01f;
		if(v->NegAmpComF == 3)
		{
			v->NegAmpComF = 3;
		}
		
		if(PosJudge < 0)
		{

			for(uint16_t SeqNum1 = 0;SeqNum1 < RecNum; SeqNum1++)     //冒泡排序
			{
				for(uint16_t SeqNum2 = 0;SeqNum2 < RecNum; SeqNum2++)
					if(v->RecArrJud[SeqNum1] < v->RecArrJud[SeqNum2])
					{
						tempSeq = v->RecArrJud[SeqNum1];
						v->RecArrJud[SeqNum1] = v->RecArrJud[SeqNum2];
						v->RecArrJud[SeqNum2] = tempSeq;
					}
			}
			v->Amp = 0;
			for(uint16_t AddNum = 0;AddNum<RecNum/2;AddNum++)             //提出前4个数据，取后8个数据的平均
			{
				v->Amp += v->RecArrJud[AddNum];
			}
			
			
			v->NegAmp =  v->Amp*0.0125f;
			v->NegAmpArr[v->NegCount] = v->NegAmp;
			v->NegAmpComF++;
			v->NegCount++;
			
			v->SearCompFlagNeg = 0;
			v->PeakJudge = 0 ;
//			v->FstSearFlag = 0;
//			v->ASearFlag = 0;
//			v->BSearFlag = 0;
//			v->AmpSCountNum = 0;
			
			
			if(v->NegAmpComF > 3)
			{
				v->NegAmp = (v->NegAmpArr[0]+v->NegAmpArr[1]+v->NegAmpArr[2]+v->NegAmpArr[3])>>2;
				v->NegCount = 0;
			}
		
			
		}
		else
		{
			v->SearCompFlagNeg = 0;
			v->PeakJudge = 0 ;
		}
	}
	
	
//			v->Amp = 0;
//	if((v->RecArrA[RecNum-1] - v->RecArrA[0])>0)           //判断是正峰值还是负峰值
//	{
//		v->PosAmp =  v->Amp>>2;
//		v->SearCompFlagPos = 1;
//	}
//	else
//	{
//		v->NegAmp =  v->Amp>>2;
//		v->SearCompFlagNeg = 1;
//	}
}

void PeakJudge(AMPS_T*M)
{
	int8_t judge1 = 0,judge2 = 0;
	if(M->VariA > 0 && M->VariC < 0)
	{
		judge1 = 1;
	}
	
	if(M->VariA < 0 && M->VariC > 0)
	{
		judge1 = -1;
	}
	
	if(M->ABSVariB < M->ABSVariA && M->ABSVariB < M->ABSVariC)
	{
		judge2 = 1;
	}
	M->PeakJudge = judge1*judge2;
	
}

void SinCosFilt(SCFilt_T * SC)
{
	SC->ADC_X_1st = SC->ADC_X_1st * 0.5 + SC->ADC_X * 0.5;
	SC->ADC_Y_1st = SC->ADC_Y_1st * 0.5 + SC->ADC_Y * 0.5;
	
	SC->ADC_X_2st = SC->ADC_X_2st * 0.5 + SC->ADC_X_1st * 0.5;
	SC->ADC_Y_2st = SC->ADC_Y_2st * 0.5 + SC->ADC_Y_1st * 0.5;
	
	SC->ADC_X_3st = SC->ADC_X_3st * 0.5 + SC->ADC_X_2st * 0.5;
	SC->ADC_Y_3st = SC->ADC_Y_3st * 0.5 + SC->ADC_Y_2st * 0.5;
}

void AMPSearCompCheck(AMPS_T*M)
{
	if(M->NegAmp * M->PosAmp)
	{

	}
}

void PosAmpCheck(AMPS_T*M)
{
	if(M->RecArrJud[RecNum>>2] > M->RecArrJud[0]&&M->RecArrJud[RecNum>>2] > M->RecArrJud[RecNum-1])
	{
		
	}
	else
	{
		
	}
}

void SpeedFilt()
{

}

void AmpJudgPros(AMPS_T*M)
{
		if((M->SearCompFlagPos == 1||M->SearCompFlagNeg == 1)&&(M->PosAmpComF < 4 || M->NegAmpComF < 4))
		{
			AMPDataProcess(M);
		}
		
		if((M->PosAmpComF > 3 && M->NegAmpComF > 3)&&!(M->AmpSearFlag))
		{
			M->Mean = (M->NegAmp + M->PosAmp)>>1;
			M->NegAmp -= M->Mean;
			M->PosAmp -= M->Mean;
			M->AmpSearFlag = 1;    //峰值检测完毕
		}
}

void AmpCalTrans(AMPS_T*X,AMPS_T*Y)
{
	if(X->AmpSearFlag * Y->AmpSearFlag)
	{
		OrthATOCALIB.X_Ofst = X->Mean + 2050;
		OrthATOCALIB.X_Amp = 10000;
		OrthATOCALIB.X_Amp_f = 1.0f;

		OrthATOCALIB.Y_Ofst = Y->Mean + 2050;
		OrthATOCALIB.Y_Amp_f = (float)X->PosAmp / Y->PosAmp;
		OrthATOCALIB.Y_Amp = 10000 * OrthATOCALIB.Y_Amp_f;

		X->AmpCalFlag = 1;
		Y->AmpCalFlag = 1;

	}
}
