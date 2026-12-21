#ifndef __ROS2_H
#define __ROS2_H

#include "usart.h"
#include "stdio.h"
#include "string.h"

#define FRAME_HEADER      0X7B //Frame_header //֡ͷ
#define FRAME_TAIL        0X7D //Frame_tail   //֡β


extern uint8_t Send_Data[24];
extern uint8_t uart6_rxbuff;
extern float Move_X, Move_Y, Move_Z;

void Data_to_ROS2(void);
void USART_ros2_receive(uint8_t com_data);
float XYZ_Target_Speed_transition(uint8_t High,uint8_t Low);
uint8_t Check_Sum(unsigned char Count_Number,unsigned char Mode);





#endif


