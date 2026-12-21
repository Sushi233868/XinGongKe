#include "PID.h"
#include "gpio.h"
#include "tim.h"
#include "jy62.h"
#include "stdio.h"
#include "stdlib.h"
#include <stdint.h>

double Kp =  0.1;
double Ki =  0.00001;//0.001
double Kd =  100;

double Kp1 =  0.1; //0.00001 
double Ki1 =  0;
double Kd1 =  0.1;

double Kp2 =  0.1;    //0.1   0   100//0.00001 
double Ki2 =  0;
double Kd2 =  100;

int Yawerr;
int output = 0;
volatile uint32_t Counter = 0;
extern int flag;
extern uint16_t Spd;
float YawNew;
extern double Target_angle1;


 


int PIDvalue(double Target_angle)
{
    static int integral;
    if(Target_angle == 270 && Yaw < -45)
    {
        Yaw = Yaw + 360;
    }
    //static int last_Yawerror;
    YawNew = Yaw - Target_angle;
    
    Yawerr = (int)(YawNew * 10);  //0.89  8.9  8
     
    integral +=  Yawerr;
    
    output = Kp * Yawerr + Ki * integral ;//30
    if(output <  -30)
    {
        output = -30;
    }
    else if(output > 30)//899
    {
        output = 30;
    }
    //last_Yawerror = Yawerr;
    return output;
}


int PIDvalue2(double Target_angle )
{
    static int integral;
    static int last_Yawerror;
    YawNew = Yaw - Target_angle;
    
    Yawerr = (int)(YawNew * 10);  //0.89  8.9  8
     
    integral +=  Yawerr;
    
    output = Kp1 * Yawerr + Ki1 * integral + Kd1 * (Yawerr - last_Yawerror);//
    if(output <  -5)
    {
        output = -5;
    }
    else if(output > 5) 
    {
        output = 5;
    }
    last_Yawerror = Yawerr;
    return output;
}

uint16_t PIDvalue3(int err_x )
{
    static int integral;
    static int last_xerror;
     
    if(err_x < 0)
    {
        err_x = -err_x;
    }
    
    integral +=  err_x;
    
    output = Kp2 * err_x + Ki2 * integral + Kd2 * (err_x - last_xerror);//
    if(output < 0)
    {
        output = 0;
    }
    else if(output > 20) 
    {
        output = 20;
    }
    last_xerror = err_x;
    return output;
}

