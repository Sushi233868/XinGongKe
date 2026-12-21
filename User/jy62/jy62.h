#ifndef __JY62_H
#define __JY62_H

#include "stm32h7xx.h"

extern uint8_t HMI_FLAG;


void jy62(int com_data);
void HW101(int com_data);
void USART_HMI(uint8_t com_data) ;
void USART_HMI_testmode(uint8_t com_data);
extern float Roll, Pitch, Yaw,Ax, Ay, Az,Wx,Wy,Wz; 
extern uint8_t uart2_rxbuff;
extern uint8_t AxL, AxH, AyL, AyH, AzL, AzH, TL, TH;
extern uint8_t WxL, WxH, WyL, WyH, WzL, WzH;

#endif
