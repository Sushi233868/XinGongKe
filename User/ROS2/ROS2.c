#include "main.h"
#include "ROS2.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "control.h"
#include "jy62.h"
#include "stdio.h"
#include "PID.h"
#include "fifo.h"
#include "Emm_V5.h"
#include "pstwo.h"
#include "W25Q64.h"
#include "string.h"
#include "stdio.h"
#include <stdarg.h> 

uint8_t Send_Data[24];
uint8_t uart6_rxbuff;
float Move_X, Move_Y, Move_Z;
short Voltage = 12000;
uint8_t Flag_Stop = 0;    //机器人软件失能标志位


void Data_to_ROS2(void)
{
    Velocity_Transform();
    Vy = -Vy;
    if((V1==0)&&(V2==0)&&(V3==0)&&(V4==0))
    {
        Flag_Stop = 1;
    }
    else 
    {
        Flag_Stop = 0;
    }
    if(Flag_Stop == 1)
    {
        WzH = 0;
        WzL = 0;
    }
    Send_Data[0] = FRAME_HEADER; //帧头
    Send_Data[1] = Flag_Stop;    //软件失能标志位
    
    Send_Data[2] = Vx >> 8;      //小车三轴速度
    Send_Data[3] = Vx ;
    Send_Data[4] = Vy >> 8;
    Send_Data[5] = Vy ;
    Send_Data[6] = Vz >> 8;
    Send_Data[7] = Vz ;
    
    Send_Data[8] =  AyH;      //IMU加速度计三轴加速度
    Send_Data[9] =  AyL ;
    Send_Data[10] = AxH;
    Send_Data[11] = AxL ;
    Send_Data[12] = AzH;
    Send_Data[13] = AzL ;
    
    Send_Data[14] = WyH;      //IMU角速度计三轴角速度
    Send_Data[15] = WyL ;
    Send_Data[16] = WxH;
    Send_Data[17] = WxL ;
    Send_Data[18] = WzH;
    Send_Data[19] = WzL ;
    
    Send_Data[20] = Voltage >> 8;      //电池电压,拆分为两个8位数据发送
    Send_Data[21] = Voltage ;
    
    Send_Data[22] = Check_Sum(22,1);          //数据校验位计算，模式1是发送数据校验
    
    Send_Data[23] = FRAME_TAIL ;
    
    usart_SendCmd_ros2(Send_Data, 24);
}

/**************************************************************************
Function: Calculates the check bits of data to be sent/received
Input   : Count_Number: The first few digits of a check; Mode: 0-Verify the received data, 1-Validate the sent data
Output  : Check result
函数功能：计算要发送/接收的数据校验结果
入口参数：Count_Number：校验的·前几位数；Mode：0-对接收数据进行校验，1-对发送数据进行校验
返回  值：校验结果
**************************************************************************/
uint8_t Check_Sum(unsigned char Count_Number,unsigned char Mode)
{
	unsigned char check_sum=0,k;
	
	//Validate the data to be sent
	//对要发送的数据进行校验
	if(Mode==1)
	for(k=0;k<Count_Number;k++)
	{
	check_sum=check_sum^Send_Data[k];
	}
	
	//Verify the data received
	//对接收到的数据进行校验
//	if(Mode==0)
//	for(k=0;k<Count_Number;k++)
//	{
//	check_sum=check_sum^Send_Data[k];
//	}
	return check_sum;
}








void USART_ros2_receive(uint8_t com_data) 
{
        uint8_t i;
        static uint8_t RxCounter1=0;//计数
		static uint8_t RxBuffer1[11];
		static uint8_t RxState = 0;	
 		//static uint8_t RxFlag1 = 0;

		if(RxState==0&&com_data==0x7B)  //0x7B帧头
		{
			
			RxState=1;
			RxBuffer1[RxCounter1++]=com_data;  
		}
        else if(RxState==1)
		{
			RxBuffer1[RxCounter1++]=com_data;
			if(RxCounter1>=15||com_data == 0x7D)       //RxBuffer1接受满了,接收数据结束
			{
				RxState=2;
				Move_X = XYZ_Target_Speed_transition(RxBuffer1[3],RxBuffer1[4]); 
                Move_Y = XYZ_Target_Speed_transition(RxBuffer1[5],RxBuffer1[6]); 
                Move_Z = XYZ_Target_Speed_transition(RxBuffer1[7],RxBuffer1[8]); 
            }
		}

		else if(RxState==2)		//检测是否接受到结束标志
		{
            RxBuffer1[RxCounter1++]=com_data;
				if(RxBuffer1[10] == 0x7D)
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

/**************************************************************************
Function: After the top 8 and low 8 figures are integrated into a short type data, the unit reduction is converted
Input   : 8 bits high, 8 bits low
Output  : The target velocity of the robot on the X/Y/Z axis
函数功能：将上位机发过来的高8位和低8位数据整合成一个short型数据后，再做单位还原换算
入口参数：高8位，低8位
返回  值：机器人X/Y/Z轴的目标速度
**************************************************************************/
float XYZ_Target_Speed_transition(uint8_t High,uint8_t Low)
{
	//Data conversion intermediate variable
	//数据转换的中间变量
	short transition; 
	
	//将高8位和低8位整合成一个16位的short型数据
	//The high 8 and low 8 bits are integrated into a 16-bit short data
	transition=((High<<8)+Low); 
	return 
		transition/1000+(transition%1000)*0.001; //Unit conversion, mm/s->m/s //单位转换, mm/s->m/s						
}



