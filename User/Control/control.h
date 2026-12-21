#ifndef __CONTROL_H
#define __CONTROL_H

#include "stm32h7xx.h"

#define Spd_fb            80
#define plusSpd_fd        200
#define Spd_turn          10





#define Zhuanpanlenth     72
#define Oncarlenth        800
#define Ongroundlenth     2000

#define Shangxiazhuansu   100
#define Zuoyouzhuansu     80


#define spd   60
#define lenth 64.5

#define Redplace      1000
#define Greenplace    1620
#define Blueplace     2400

#define Redplace1      950
#define Greenplace1    1680
#define Blueplace1     2400

#define Redplace2      1000
#define Greenplace2    1680
#define Blueplace2     2400

#define maduored        79  
extern uint8_t Count_flag;
extern uint32_t Route_Count;

void Car_go(uint32_t length , uint16_t Crl ,uint16_t Spd ,uint16_t plusSpd);
void Car_go_ros2(float X,float Y,float Z);
void Car_turn(uint16_t Crl ,uint16_t Spd ,uint16_t plusSpd,double Target_angle);
void Car_adjust(double Target_angle);
void Route_Go(void);
void Route_Go2(void);
void Route_Planing(void);
void Route_Planing2(void);
void Robotic_armXia(uint32_t length,int16_t Crl,uint16_t Spd ,uint16_t plusSpd);
void Robotic_armShang(uint32_t length,int16_t Crl,uint16_t Spd ,uint16_t plusSpd);
void CatchTest(void);
void CatchTest1(void);
void PS2_Control(void);
void PS2_Control_ros2(void);
void Targetangle_set(void);

void Count_Transform(uint32_t number,uint8_t *buffer);
uint32_t read_large_number(uint8_t* buffer);

#endif

