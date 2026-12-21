                // Device header

#include "jy62.h"
#include <string.h>
#include <stdio.h>
#include "usart.h"
//#include "pid.h"
#include "main.h"
#include "openmv.h"
#include "PID.h"

#define WAIT_HEADER1 0
#define WAIT_HEADER2 1
#define RECEIVE_DATA 2
uint8_t RxState = WAIT_HEADER1;
uint8_t receivedData[9];
uint8_t dataIndex = 0;
uint8_t RollL, RollH, PitchL, PitchH, YawL, YawH, VL, VH, SUM;
uint8_t AxL, AxH, AyL, AyH, AzL, AzH, TL, TH;
uint8_t WxL, WxH, WyL, WyH, WzL, WzH;
uint8_t Car_mode = 0;
uint8_t uart2_rxbuff;
uint8_t HMI_FLAG = 0;
uint16_t value = 0;
//uint8_t RxBuffer1[10]={0};
float Roll, Pitch, Yaw,Ax, Ay, Az,Wx,Wy,Wz; 

void jy62(int com_data) {

        switch (RxState) 
       {
        case WAIT_HEADER1:
            if (com_data == 0x55) {
                RxState = WAIT_HEADER2;
            }
            break;
        case WAIT_HEADER2:
            if (com_data == 0x53) {
                RxState = RECEIVE_DATA;
                dataIndex = 0;
            } 
            else if (com_data == 0x51) {
                RxState = 3;
                dataIndex = 0;
            } 
            else if (com_data == 0x52) {
                RxState = 4;
                dataIndex = 0;
            } 
            else {
                RxState = WAIT_HEADER1; // 如果不是期望的第二个头，重置状态
            }
            break;
        case RECEIVE_DATA: //角度接收
            receivedData[dataIndex++] = com_data;
            if (dataIndex == 9) {
                // 数据接收完毕，分配给具体的变量
                RollL = receivedData[0];
                RollH = receivedData[1];
                PitchL = receivedData[2];
                PitchH = receivedData[3];
                YawL = receivedData[4];
                YawH = receivedData[5];
                VL = receivedData[6];
                VH = receivedData[7];
                SUM = receivedData[8];

                // 校验SUM是否正确
                uint8_t calculatedSum = 0x55 + 0x53 + RollH + RollL + PitchH + PitchL + YawH + YawL + VH + VL;
                if (calculatedSum == SUM) {
                    // 校验成功，可以进行后续处理
                    Roll = (float)(((uint16_t)RollH << 8) | RollL) / 32768 * 180;
                    if (Roll > 180) {
                        Roll -= 360;
                    }

                    Pitch = (float)(((uint16_t)PitchH << 8) | PitchL) / 32768 * 180;
                    if (Pitch > 180) {
                        Pitch -= 360;
                    }
                    Yaw = (float)(((uint16_t)YawH << 8) | YawL) / 32768 * 180;
                    if (Yaw > 180) {
                        Yaw -= 360;
                    }
                    if(Yaw < -90)
                    {
                        Yaw = Yaw + 360;
                    }
                } 
                else {
                    // 校验失败，处理错误
                }

                RxState = WAIT_HEADER1; // 重置状态以等待下一个数据包
                dataIndex = 0; // 重置数据索引
            }
            break;
        case 3:         //加速度接收
            receivedData[dataIndex++] = com_data;
            if (dataIndex == 9) 
            {
                // 数据接收完毕，分配给具体的变量
                AxL = receivedData[0];
                AxH = receivedData[1];
                AyL = receivedData[2];
                AyH = receivedData[3];
                AzL = receivedData[4];
                AzH = receivedData[5];
                Ax = (float)(((int16_t)AxH<<8)|AxL)/32768*16*9.8;
                if(Ax > 157)
                {
                    Ax -= 314;
                }
                Ay = (float)(((int16_t)AyH<<8)|AyL)/32768*16*9.8;
                 if(Ay > 157)
                {
                    Ay -= 314;
                }
                Az = (float)(((int16_t)AzH<<8)|AzL)/32768*16*9.8;
                RxState = WAIT_HEADER1; // 重置状态以等待下一个数据包
                dataIndex = 0; // 重置数据索引
            }
            break;
         case 4:         //角速度接收
            receivedData[dataIndex++] = com_data;
            if (dataIndex == 9) 
            {
                // 数据接收完毕，分配给具体的变量
                WxL = receivedData[0];
                WxH = receivedData[1];
                WyL = receivedData[2];
                WyH = receivedData[3];
                WzL = receivedData[4];
                WzH = receivedData[5];
                Wx = (float)(((int16_t)WxH<<8)|WxL)/32768*2000;
                if(Wx > 2000)
                {
                    Wx -= 4000;
                }
                Wy = (float)(((int16_t)WyH<<8)|WyL)/32768*2000;
                if(Wy > 2000)
                {
                    Wy -= 4000;
                }
                Wz = (float)(((int16_t)WzH<<8)|WzL)/32768*2000;
                if(Wz > 2000)
                {
                    Wz -= 4000;
                }
                RxState = WAIT_HEADER1; // 重置状态以等待下一个数据包
                dataIndex = 0; // 重置数据索引
            }
            break;
        }


    }

void HW101(int com_data) 
{

        switch (RxState) {
        case WAIT_HEADER1:
            if (com_data == 0x55) {
                RxState = WAIT_HEADER2;
            }
            break;
        case WAIT_HEADER2:
            if (com_data == 0x53) {
                RxState = RECEIVE_DATA;
                dataIndex = 0;
            } else {
                RxState = WAIT_HEADER1; // 如果不是期望的第二个头，重置状态
            }
            break;
        case RECEIVE_DATA:
            receivedData[dataIndex++] = com_data;
            if (dataIndex == 9) {
                // 数据接收完毕，分配给具体的变量
                RollL = receivedData[0];
                RollH = receivedData[1];
                PitchL = receivedData[2];
                PitchH = receivedData[3];
                YawL = receivedData[4];
                YawH = receivedData[5];
                VL = receivedData[6];
                VH = receivedData[7];
                SUM = receivedData[8];

                // 校验SUM是否正确
                uint8_t calculatedSum = 0x55 + 0x53 + RollH + RollL + PitchH + PitchL + YawH + YawL + VH + VL;
                if (calculatedSum == SUM) {
                    // 校验成功，可以进行后续处理
//                    Roll = (float)(((uint16_t)RollH << 8) | RollL) / 32768 * 180;
//                    if (Roll > 180) {
//                        Roll -= 360;
//                    }

//                    Pitch = (float)(((uint16_t)PitchH << 8) | PitchL) / 32768 * 180;
//                    if (Pitch > 180) {
//                        Pitch -= 360;
//                    }
                    Yaw = (float)(((uint16_t)YawH << 8) | YawL) / 32768 * 180;
                    if (Yaw > 180) {
                        Yaw -= 360;
                    }
                    if(Yaw < -90)
                    {
                        Yaw = Yaw + 360;
                    }
                } 
                else {
                    // 校验失败，处理错误
                }

                RxState = WAIT_HEADER1; // 重置状态以等待下一个数据包
                dataIndex = 0; // 重置数据索引
            }
            break;
        }


    }

void USART_HMI_testmode(uint8_t com_data) 
{

		uint8_t i;
		 static uint8_t RxCounter1=0;//计数
		static uint16_t RxBuffer1[10];
		static uint8_t RxState = 0;	
 		//static uint8_t RxFlag1 = 0;

		if(RxState==0&&com_data==0x66)  //0x66帧头
		{
			
			RxState=1;
			RxBuffer1[RxCounter1++]=com_data;  
		}

		else if(RxState==1&&com_data==0x01)  //0x01帧头
		{
			RxState=2;
			RxBuffer1[RxCounter1++]=com_data;
		}
        else if(RxState==1&&com_data==0x02)  //0x02帧头
		{
			RxState=2;
			RxBuffer1[RxCounter1++]=com_data;
		}
        else if(RxState==1&&com_data==0x03)  //0x03帧头
		{
			RxState=2;
			RxBuffer1[RxCounter1++]=com_data;
		}
        else if(RxState==2)
		{
			 
			RxBuffer1[RxCounter1++]=com_data;
			if(RxCounter1>=10||com_data == 0xFF)       //RxBuffer1接受满了,接收数据结束
			{
				RxState=3;
				//RxFlag1=1;
                if(RxBuffer1[1] == 0x01)
                {
                    value = (RxBuffer1[3]<<8) | RxBuffer1[2];
                    Kp = (float)value / 100.f;
                }
                if(RxBuffer1[1] == 0x02)
                {
                    value = (RxBuffer1[3]<<8) | RxBuffer1[2];
                    Ki = (float)value / 100.f;
                }
                if(RxBuffer1[1] == 0x03)
                {
                    value = (RxBuffer1[3]<<8) | RxBuffer1[2];
                    Kd = (float)value / 100.f;
                }
            }
		}

		else if(RxState==3)		//检测是否接受到结束标志
		{
            RxBuffer1[RxCounter1++]=com_data;
				if(RxBuffer1[4] == 0xFF)
				{
							
							//RxFlag1 = 0;
							RxCounter1 = 0;
							RxState = 0;
                             
				}

		} 

		else   //接收异常
		{
				RxState = 0;
				RxCounter1=0;
				for(i=0;i<10;i++)
				{
						RxBuffer1[i]=0x00;      //将存放数据数组清零
				}
		}

}
    
void USART_HMI(uint8_t com_data) 
{

		uint8_t i;
		static uint8_t RxCounter1=0;//计数
		static uint16_t RxBuffer1[10];
		static uint8_t RxState = 0;	
 		static uint8_t RxFlag1 = 0;

		if(RxState==0&&com_data==0x65)  //0x65帧头
		{
			
			RxState=1;
			RxBuffer1[RxCounter1++]=com_data;  
		}

		else if(RxState==1&&com_data==0x01)  //0x01帧头
		{
			RxState=2;
			RxBuffer1[RxCounter1++]=com_data;
		}
        else if(RxState==1&&com_data==0x02)  //0x02帧头
		{
			RxState=3;
			RxBuffer1[RxCounter1++]=com_data;
		}
		else if(RxState==1&&com_data==0x03)  //0x03帧头
		{
			RxState=4;
			RxBuffer1[RxCounter1++]=com_data;
		}
        else if(RxState==1&&com_data==0x00)  //0x03帧头
		{
			RxState=6;
			RxBuffer1[RxCounter1++]=com_data;
		}
		else if(RxState==2)//menu
		{
			 
			RxBuffer1[RxCounter1++]=com_data;
			if(RxCounter1>=10||com_data == 0xFF)       //RxBuffer1接受满了,接收数据结束
			{
				RxState=5;
				RxFlag1=1;
                switch(RxBuffer1[2])
                {

                    case 0x04:
                        HMI_FLAG = 1;
                    break;
                    case 0x05:
                        HMI_FLAG = 7;
                    break;
                }				
				 
				
			}
		}
        else if(RxState==3)//page0
		{
			 
			RxBuffer1[RxCounter1++]=com_data;
			if(RxCounter1>=10||com_data == 0xFF)       //RxBuffer1接受满了,接收数据结束
			{
				RxState=5;
				RxFlag1=1;
                switch(RxBuffer1[2])
                {
                    case 0x01:
                        HMI_FLAG = 3;
                    break;
                    case 0x02:
                        HMI_FLAG = 4;
                    break;
                    case 0x03:
                        HMI_FLAG = 5;
                    break;

                }				
				 
				
			}
		}
        else if(RxState==4)//page1
		{
			 
			RxBuffer1[RxCounter1++]=com_data;
			if(RxCounter1>=10||com_data == 0xFF)       //RxBuffer1接受满了,接收数据结束
			{
				RxState=5;
				RxFlag1=1;
                switch(RxBuffer1[2])
                {
                    case 0x02:
                        HMI_FLAG = 8;
                    break;
                    case 0x03:
                        HMI_FLAG = 9;
                    break;
                    case 0x04:
                        HMI_FLAG = 10;
                    break;

                }				
				 
				
			}
		}
         else if(RxState==6)//mode_Set
		{
			 
			RxBuffer1[RxCounter1++]=com_data;
			if(RxCounter1>=10||com_data == 0xFF)       //RxBuffer1接受满了,接收数据结束
			{
				RxState=5;
				RxFlag1=1;
                switch(RxBuffer1[2])
                {
                    case 0x06:
                        Car_mode = 1;
                    break;
                    case 0x07:
                        Car_mode = 2;
                    break;
                    

                }				
				 
				
			}
		}
		else if(RxState==5)		//检测是否接受到结束标志
		{
            RxBuffer1[RxCounter1++]=com_data;
				if(RxBuffer1[6] == 0xFF)
				{
							
							RxFlag1 = 0;
							RxCounter1 = 0;
							RxState = 0;
                             
				}

		} 

		else   //接收异常
		{
				RxState = 0;
				RxCounter1=0;
				for(i=0;i<10;i++)
				{
						RxBuffer1[i]=0x00;      //将存放数据数组清零
				}
		}

}




    
 




