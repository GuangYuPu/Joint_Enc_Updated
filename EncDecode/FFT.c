// #include "FFT.h"

// #define sampledot  1024
// #define FFT_LENGTH		1024		//4096点FFT
// #define fft_arr 10     // 用于计算FFT采样频率的系数             
// #define fft_psc 84       // 用于计算FFT采样频率的系数

// const uint32_t  fft_sample_freq=20000;  // 计算FFT采样频率

// float fft_inputbuf[FFT_LENGTH*2];	 // FFT输入数组，用于存放复数
// float fft_outputbuf[FFT_LENGTH];	 // FFT输出数组，存放幅值


// float fft_mag_buff[FFT_LENGTH];


// //arm_cfft_instance_f32  scfft;   // FFT实例结构体
// arm_cfft_radix4_instance_f32 scfft;



// float sampledata[sampledot]={0};//用于存放ADC采样数据的数组,高16位保存adc2 pa5， 低16位保存adc1 pa6


// float phase_difference=0; // 用于存放相位差的变量
// float freamp[50];//用于存放各次谐波频率和幅值的数组


// uint8_t FFTDataRDY = 0;
// uint8_t FFTCalDone = 0;

// void FFTDataAcquire(float Da, float Db)
// {
// 	static uint16_t Savecount = 0;
	
// 	if(!FFTDataRDY)
// 	{
// 		sampledata[Savecount] = Da;
// 		Savecount++;
// 	}

// 	if(Savecount == FFT_LENGTH)
// 	{
// 		FFTDataRDY = 1;
// 		if(FFTCalDone == 0)
// 		{
// 			FFTCal();
// 			FFTCalDone = 1;
// 		}
// 	}

// }


// uint16_t freamplen = 0;
// int16_t bias_voltage2 = 0;
// float HZ2,amplitude2,phase2;


// void FFTCal(void)
// {
// 	uint16_t idex = 0;
// 		for(idex=0;idex<sampledot;idex++) //高16位fft，adc2 fft1 //sampledot==4096
// 		{			
// 			fft_inputbuf[2*idex]=(sampledata[idex]);    //生成输入信号实部
// 			fft_inputbuf[2*idex+1]=0;//虚部全部为0
// 		}
		
// //		arm_cfft_f32(&scfft,fft_inputbuf,0,1);  //fft运算
// 		arm_cfft_radix4_f32(&scfft,fft_inputbuf);
// 		arm_cmplx_mag_f32(fft_inputbuf,fft_mag_buff,FFT_LENGTH);	//把运算结果复数求模得幅值	
// 		freamplen=fft_getpeak(fft_inputbuf,fft_mag_buff+1,freamp,FFT_LENGTH/2,10,5,0.2f);//寻找基波和谐波	
		
// 		bias_voltage2=fft_mag_buff[0]/FFT_LENGTH;//直流 
// 		HZ2=freamp[0];//频率
// 		amplitude2=freamp[1];//幅度
// 		phase2=freamp[2];//相位
// //		freamp[0]=0;freamp[1]=0;freamp[2]=0;


// }

// int fft_getpeak(float *inputx,float *input,float *output,uint16_t inlen,uint8_t x,uint8_t N,float y) //  intlen 输入数组长度，x寻找长度
// {                                    
// 	int i,i2;
// 	uint32_t idex;  //不同于上一个函数中的，因为他们在不同的函数中被定义
// 	float datas;
// 	uint32_t sum;
// 	int outlen=0;
// 	for(i=0;i<inlen-x;i+=x)
// 	{
// 		arm_max_f32(input+i,x,&datas,&idex);   
// 		if( (input[i+idex]>=input[i+idex+1])&&(input[i+idex]>=input[i+idex-1])&&( (2*datas)/FFT_LENGTH )>y)   
// 		   {
// 			   sum=0;   
// 			   for(i2=i+idex-N;i2<i+idex+N;i2++)   
// 			   {
// 				   sum+=input[i2];          
// 			   }        
// 			   if(1.5f*sum/(2*N)<datas)       
// 			   {                                                                                             
// 				     output[3*outlen+2] = atan2(inputx[2*(i+idex+1)+1],inputx[2*(i+idex+1)])*180.0f/3.1415926f;	//计算相位		   
// 				     output[3*outlen+1] = 1.0f*(2*datas)/FFT_LENGTH;   //计算幅度
// 					   output[3*outlen] = 1.0f*fft_sample_freq*(i+idex+1)/FFT_LENGTH;//计算频率
// 					   outlen++;				   
// 			   }                                                                                               
//                else continue;			   
// 		   }
			
// 		else continue;
		
// 	}
// 	return outlen;
	
	
// }
