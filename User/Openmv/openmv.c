#include "openmv.h"
#include "stm32h7xx.h"
#include "stdio.h"
#include "usart.h"
#include "fifo.h"
#include "Emm_V5.h"
#include "main.h" 
//extern uint8_t UART1_RxBuffer;
//uint8_t uart1_rxbuff;
uint8_t  Num=0,coordinate_x = 0, coordinate_y = 0 , ShunXv = 0 , Color = 0;
uint8_t UART1_TxBuffer;
//uint8_t uart4_rxbuff;
uint8_t sendBuf[4];
uint8_t Fflag1,Fflag2,Fflag3,Sflag1,Sflag2,Sflag3;
 uint8_t x0 =0 ,x1 = 0,x2 = 0,x3 = 0,y0 = 0,y1 = 0,y2 = 0,y3 = 0,x4 = 0,y4 = 0 , sig_x0 = 0, sig_y0 = 0;



//void RaspberryPi_Receive_Data(uint8_t com_data)
//{
//		uint8_t i;
//		static uint8_t RxCounter1=0;//计数
//		static uint16_t RxBuffer1[10]={0};
//		static uint8_t RxState = 0;	
// 		static uint8_t RxFlag1 = 0;

//		if(RxState==0&&com_data==0x2C)  //0x2c帧头
//		{
//			
//			RxState=1;
//			RxBuffer1[RxCounter1++]=com_data;  
//		}

//		else if(RxState==1&&com_data==0x12)  //0x12帧头
//		{
//			RxState=2;
//			RxBuffer1[RxCounter1++]=com_data;
//		}
//		
//		else if(RxState==2)
//		{
//			 
//			RxBuffer1[RxCounter1++]=com_data;
//			if(RxCounter1>=10||com_data == 0x5B)       //RxBuffer1接受满了,接收数据结束
//			{
//				RxState=3;
//				RxFlag1=1;
//				
//				 //正常情况下,运行到这RxCounter1 == 7？  7-5 = 2    openmv发送过来的一个数据包有8个
//				Num =          RxBuffer1[RxCounter1-5]; 
//				Color =          RxBuffer1[RxCounter1-4];     //-1是左， 1是右，0表示还没有识别到任何数字
//				coordinate_x =  RxBuffer1[RxCounter1-3];
//				coordinate_y =      RxBuffer1[RxCounter1-2];
//				
//				//RxCounter1-1是帧尾
//				
//				//greenLED_Toggle;    //用来看是否接收数据的,电平翻转一次则成功接收一个数据，跟下面的一个意思
//		  	//GetOpenmvDataCount++;      
//				//用来看1秒内成功解码多少个数据包的 需要在1s钟的延时中清除，帧率越高越准确，个位数的话偏差就大了
//				//不如改一下解码代码，将openmv那里的帧率直接传过来
//				
//			}
//		}

//		else if(RxState==3)		//检测是否接受到结束标志
//		{
//				if(RxBuffer1[RxCounter1-1] == 0x5B)
//				{
//							
//							RxFlag1 = 0;
//							RxCounter1 = 0;
//							RxState = 0;
//                             
//				}
//				else   //接收错误
//				{
//							RxState = 0;
//							RxCounter1=0;
//							for(i=0;i<10;i++)
//							{
//									RxBuffer1[i]=0x00;      //将存放数据数组清零
//							}
//				}
//		} 

//		else   //接收异常
//		{
//				RxState = 0;
//				RxCounter1=0;
//				for(i=0;i<10;i++)
//				{
//						RxBuffer1[i]=0x00;      //将存放数据数组清零
//				}
//		}
//}


//void Openmv_Receive_Data(uint8_t com_data)
//{
//		uint8_t i;
//		static uint8_t RxCounter1=0;//计数
//		static uint16_t RxBuffer1[10];
//		static uint8_t RxState = 0;	
// 		static uint8_t RxFlag1 = 0;

////		if(RxState==0&&com_data==0x65)  //0x2c帧头
//    if(RxState==0)
//		{
//			
//			RxState=1;
//			RxBuffer1[RxCounter1++]=com_data;  
//		}

//		else if(RxState==1&&com_data==0x01)  //0x12帧头
//		{
//			RxState=2;
//			RxBuffer1[RxCounter1++]=com_data;
//		}
//		
//		else if(RxState==2)
//		{
//			 
//			RxBuffer1[RxCounter1++]=com_data;
//			if(RxCounter1>=10||com_data == 0xFF)       //RxBuffer1接受满了,接收数据结束
//			{
//				RxState=3;
//				RxFlag1=1;
//				
//                x0 = RxBuffer1[2];
//                y0 = RxBuffer1[3];
//				x1 = RxBuffer1[4];
//                y1 = RxBuffer1[5];
//                x2 = RxBuffer1[6];
//                y2 = RxBuffer1[7];
//                x3 = RxBuffer1[8];
//                y3 = RxBuffer1[9]; 
//				 
//				
//			}
//		}

//		else if(RxState==3)		//检测是否接受到结束标志
//		{
//				if(RxBuffer1[RxCounter1-1] == 0x5B)
//				{
//							
//							RxFlag1 = 0;
//							RxCounter1 = 0;
//							RxState = 0;
//                             
//				}
//				else   //接收错误
//				{
//							RxState = 0;
//							RxCounter1=0;
//							for(i=0;i<10;i++)
//							{
//									RxBuffer1[i]=0x00;      //将存放数据数组清零
//							}
//				}
//		} 

//		else   //接收异常
//		{
//				RxState = 0;
//				RxCounter1=0;
//				for(i=0;i<10;i++)
//				{
//						RxBuffer1[i]=0x00;      //将存放数据数组清零
//				}
//		}
//}
// 
// 
void Openmv_Receive_Data(uint8_t com_data)
{
		uint8_t i;
		static uint8_t RxCounter1=0;//计数
		static uint16_t RxBuffer1[14];
		static uint8_t RxState = 0;	
 		static uint8_t RxFlag1 = 0;

	//	if(RxState==0&&com_data==0x65)  //0x2c帧头
            if(RxState==0)
		{
			
			RxState=1;
			RxBuffer1[RxCounter1++]=com_data;//RxBuffer1[0]  
		}

		else if(RxState==1&&com_data==0x01)  //0x12帧头
		{
			RxState=2;
			RxBuffer1[RxCounter1++]=com_data;//RxBuffer1[1]  
		}
		
		else if(RxState==2)
		{
			 
			RxBuffer1[RxCounter1++]=com_data;
			if(RxCounter1>=14||com_data == 0xFF)       //RxBuffer1接受满了,接收数据结束
			{
				RxState=3;
				RxFlag1=1;
				x0 = RxBuffer1[2];
                y0 = RxBuffer1[3];
				x1 = RxBuffer1[4];
                y1 = RxBuffer1[5];
                x2 = RxBuffer1[6];
                y2 = RxBuffer1[7];
                x3 = RxBuffer1[8];
                y3 = RxBuffer1[9];
                x4 = RxBuffer1[10];
                y4 = RxBuffer1[11];
                sig_x0 = RxBuffer1[12];
                sig_y0 = RxBuffer1[13];   				
			}
		}

		else if(RxState==3)		//检测是否接受到结束标志
		{
				if(RxBuffer1[12]== 0x5B)
				{
							
							RxFlag1 = 0;
							RxCounter1 = 0;
							RxState = 0;
                             
				}
				else   //接收错误
				{
							RxState = 0;
							RxCounter1=0;
							for(i=0;i<13;i++)
							{
									RxBuffer1[i]=0x00;      //将存放数据数组清零
							}
				}
		} 

		else   //接收异常
		{
				RxState = 0;
				RxCounter1=0;
				for(i=0;i<13;i++)
				{
						RxBuffer1[i]=0x00;      //将存放数据数组清零
				}
		}
}
