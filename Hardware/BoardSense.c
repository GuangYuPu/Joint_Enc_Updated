#include "BoardSense.h"
#include "CurrentSense.h"

void BoardTemSense(void)
{
	uint16_t TemRaw_Sum = 0,TemRaw = 0, middle;
	
//	for(uint8_t num = 0; num<4; num++)
//	{
		TemRaw = ADC_LOW[3];
//	}
//	TemRaw = TemRaw_Sum >>2;
	
	
	uint16_t high = 159,low = 0;
	
	while(1)
	{
   	middle=(high+low)>>1;
		if(TemRaw>hTEMPERATURE_TABLE[middle])
		{
			high = (high+low)>>1;
		}
		else if (TemRaw<hTEMPERATURE_TABLE[middle])
		{
			low = (high+low)>>1;
		}
		else
		{
			BoardTemp = middle - 40;
			break;
		}
		if(high == low+1)
		{
			BoardTemp = middle - 40;
			break;
		}
	}
}

void BoardTemSense2(void)
{
	uint16_t TemRaw_Sum = 0,TemRaw = 0, middle;
	
//	for(uint8_t num = 0; num<4; num++)
//	{
		TemRaw = ADC_LOW[4];
//	}
//	TemRaw = TemRaw_Sum >>2;
	
	
	uint16_t high = 159,low = 0;
	
	while(1)
	{
   	middle=(high+low)>>1;
		if(TemRaw>hTEMPERATURE_TABLE[middle])
		{
			high = (high+low)>>1;
		}
		else if (TemRaw<hTEMPERATURE_TABLE[middle])
		{
			low = (high+low)>>1;
		}
		else
		{
			BoardTemp2 = middle - 40;
			break;
		}
		if(high == low+1)
		{
			BoardTemp2 = middle - 40;
			break;
		}
	}
}

void BusVolSense(void)
{
	uint16_t BusVoltageRaw_sum = 0,BusVoltageRaw = 0;
	
	
//	for(uint8_t num = 0; num<4; num++)
//	{
		BusVoltageRaw = ADC_LOW[0];
//	}
//	BusVoltageRaw = BusVoltageRaw_sum >>2;
	voltage_power_supply = 0.02739926739926739*BusVoltageRaw*1.034f;
}


void StatorTemSense(void)
{
	uint16_t STemRaw_Sum = 0,STemRaw = 0, Smiddle;
	

		STemRaw= ADC_LOW[1];

	
	
	uint16_t Shigh = 240,Slow = 0;
	
	while(1)
	{
		if(STemRaw>4087)
		{
			StatorTemp = 0; //开路
			break;
		}
		if(STemRaw<368)
		{
			StatorTemp = 1; //短路
			break;
		}
		
   	Smiddle=(Shigh+Slow)>>1;
		if(STemRaw>hStatorTEMP_TABLE[Smiddle])
		{
			Shigh = (Shigh+Slow)>>1;
		}
		else if (STemRaw<hStatorTEMP_TABLE[Smiddle])
		{
			Slow = (Shigh+Slow)>>1;
		}
		else
		{
			StatorTemp = Smiddle - 40;
			break;
		}
		if(Shigh == Slow+1)
		{
			StatorTemp = Smiddle - 40;
			break;
		}

	}
}


void StatorTemSense2(void)
{
	uint16_t STemRaw_Sum2 = 0,STemRaw2 = 0, Smiddle2;
	

		STemRaw2= ADC_LOW[2];

	
	
	uint16_t Shigh = 240,Slow = 0;
	
	while(1)
	{
		if(STemRaw2>4087)
		{
			StatorTemp = 0; //开路
			break;
		}
		if(STemRaw2<368)
		{
			StatorTemp = 1; //短路
			break;
		}
		
   	Smiddle2=(Shigh+Slow)>>1;
		if(STemRaw2>hStatorTEMP_TABLE[Smiddle2])
		{
			Shigh = (Shigh+Slow)>>1;
		}
		else if (STemRaw2<hStatorTEMP_TABLE[Smiddle2])
		{
			Slow = (Shigh+Slow)>>1;
		}
		else
		{
			StatorTemp2 = Smiddle2 - 40;
			break;
		}
		if(Shigh == Slow+1)
		{
			StatorTemp2 = Smiddle2 - 40;
			break;
		}

	}
}