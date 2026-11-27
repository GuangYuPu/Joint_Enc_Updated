
#ifndef _AMPS_H
#define _AMPS_H

#include "main.h"
#include "OrthPLL.h"
#include "EncCalib.h"
/******************************************************************************/
#define RecNum  160

typedef struct
{
	int8_t PeakJudge;
	uint8_t InitSearCount;
	
	uint8_t FstSearFlag;

	
	uint8_t ASearFlag;
	uint8_t BSearFlag;
	uint8_t CSearFlag;
	
	uint8_t SearCompFlagPos;
	uint8_t SearCompFlagNeg;

	uint8_t PosAmpComF;
	uint8_t NegAmpComF;	

	uint8_t AmpSearFlag;
	uint8_t AmpCalFlag;
	
	int16_t RecArrA[RecNum];
	int16_t RecArrB[RecNum];
	int16_t RecArrC[RecNum];
	int16_t RecArrJud[RecNum];
	int16_t VariA;
	int16_t VariB;
	int16_t VariC;
	
	uint16_t ABSVariA;
	uint16_t ABSVariB;
	uint16_t ABSVariC;
	
	uint16_t AmpSCountNum;
	
	int32_t Amp;
	int32_t PosAmp;
	int32_t NegAmp;
	
	uint8_t PosCount;
	uint8_t NegCount;
	
	int16_t PosAmpArr[4];
	int16_t NegAmpArr[4];
	
	int16_t Mean;
} AMPS_T;






typedef struct
{
		int16_t  ADC_X;
		int16_t ADC_X_1st;
		int16_t ADC_X_2st;
		int16_t ADC_X_3st;
		int16_t ADC_Y;
		int16_t ADC_Y_1st;
		int16_t ADC_Y_2st;
		int16_t ADC_Y_3st;
} SCFilt_T;


void AmpSearch(AMPS_T*v,int16_t SC);
void AMPDataProcess(AMPS_T*v);
void SinCosFilt(SCFilt_T * SC);
void AmpJudgPros(AMPS_T*M);
void AmpCalTrans(AMPS_T*X,AMPS_T*Y);

extern AMPS_T AmpS_X ;
extern AMPS_T AmpS_Y ;
extern SCFilt_T SCFilt;

#endif
