#ifndef __OPENMV_H
#define __OPENMV_H

 
#include "stm32h7xx.h"
#include "stdio.h"
#include "usart.h"
 
#define RED    1 
#define GREEN  2 
#define BLUE   3  

 
 
 
//extern uint8_t uart1_rxbuff;
extern uint8_t  Num;
extern uint8_t  ShunXv;
extern uint8_t  LoR;
extern uint8_t  coordinate_x;
extern uint8_t  coordinate_y;
extern uint8_t Fflag1,Fflag2,Fflag3,Sflag1,Sflag2,Sflag3; 
void  RaspberryPi_Receive_Data(uint8_t data);
void Openmv_Receive_Data(uint8_t com_data);
void SETShunxv(void);

#endif
