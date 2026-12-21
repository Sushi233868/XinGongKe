#ifndef __PID_H
#define __PID_H

#include "stm32h7xx.h" 
extern volatile uint32_t Counter;

extern double Kp ;
extern double Ki ;//0.001
extern double Kd ;

extern double Kp1 ; //0.00001 
extern double Ki1 ;
extern double Kd1 ;

extern double Kp2 ;    //0.1   0   100//0.00001 
extern double Ki2 ;
extern double Kd2 ;

int PIDvalue(double Target_angle );//90
int PIDvalue2(double Target_angle );
uint16_t PIDvalue3(int err_x );


#endif
