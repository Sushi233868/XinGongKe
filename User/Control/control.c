#include "control.h"
#include "gpio.h"
#include "tim.h"
#include "PID.h"
#include "oled.h"
#include "jy62.h"
#include "stdio.h"
#include "fifo.h"
#include "Emm_V5.h"
#include "openmv.h"
#include "pstwo.h"
#include "main.h"
#include "W25Q64.h"
#include "spi.h"
#include <stdlib.h>
#include "main.h"

extern uint8_t display_buf[20];
double Target_angle1;
uint16_t Target_Counter;
extern uint16_t Spd;
extern float present_angle;
extern __IO bool rxFrameFlag ;
extern __IO uint8_t rxCmd[FIFO_SIZE];
extern __IO uint8_t rxCount;
extern uint8_t Color;
extern uint8_t PS2_key;
extern volatile uint32_t Counter ;

extern uint8_t read_buf[10];
extern uint8_t read_buf1[10];

extern uint8_t write_buf[10]; //1行进方式存储数组
extern uint8_t write_buf1[10];//1行进距离存储数组
extern uint8_t write_buf3[10];//1搬运位置存储数组

extern uint8_t write_buf5[10];//2行进方式存储数组
extern uint8_t write_buf6[10];//2行进距离存储数组
extern uint8_t write_buf7[10];//2搬运位置存储数组

uint8_t way_buf[10]; //行进方式本地存储数组1
uint8_t way_buf1[10];//行进方式本地存储数组2
uint8_t way_buf2[10];//行进方式本地存储数组3

uint8_t down_buf[10]; //搬运位置本地存储数组1
uint8_t down_buf1[10];//搬运位置本地存储数组2
uint8_t down_buf2[10];//搬运位置本地存储数组3

int err_x , err_y;

uint8_t Count_flag = 0;
uint32_t Route_Count = 0;
uint8_t Do_Count = 0;
uint8_t Do1_Count = 0;
uint8_t start_flag = 0;
uint8_t next_flag = 0;

double Target_angle;

extern uint32_t Counter1[10] ;
extern uint32_t Counter2[10] ;
void Servo1_SetAngle(uint16_t Angle);
void Servo2_SetAngle(uint16_t Angle);
void PS2_GET(void);
void Data_to_Taojinchi(void);

void Count_Transform(uint32_t number,uint8_t *buffer)
{
    buffer[0] = (number >> 24) & 0xFF;  // 最高位字节
    buffer[1] = (number >> 16) & 0xFF;
    buffer[2] = (number >> 8)  & 0xFF;
    buffer[3] = number & 0xFF; 
    
     for(int i = 4; i < 10; i++) 
    {
        buffer[i] = 0;
    }
}

uint32_t read_large_number(uint8_t* buffer)
{
    return (buffer[0] << 24) | 
           (buffer[1] << 16) | 
           (buffer[2] << 8)  | 
           buffer[3];
}

void Targetangle_set(void)
{
    if(Yaw < 45 && Yaw > -45)
    {
        Target_angle = 0;
    }
    else if(Yaw < 135 && Yaw > 45)
    {
        Target_angle = 90;
    }
    else if(Yaw < 225 && Yaw > 135)
    {
        Target_angle = 180;
    }
    else if(Yaw < -45 || Yaw > 225)
    {
        Target_angle = 270;
    }
}

void Route_Planing(void)
{
    PS2_Control(); 
    switch(PS2_key)
    {   
        case 0:
            Count_flag = 0;
        break;
        case 5:
            Count_flag = 1;
        break; 
        case 7:
            Count_flag = 1;
        break;
        case 8:
            Count_flag = 1;
        break;
        case 6:
            Count_flag = 1;
        break;
    }
 
    // 1forward  2backward 3rightward 4leftward
    switch(Do_Count)
    {
      //*******************************************************************//      
        case 0:              //write_buf[0]
            switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)//forward_flag
                    {
                        write_buf[0] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)//backward_flag
                    {       
                        write_buf[0] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)//rightward_flag
                    {
                        write_buf[0] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)//leftward_flag
                    {
                        write_buf[0] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf1);
                        W25QXX_Page_Program(write_buf, 0, 10);//写入行驶方式数据
                        W25QXX_Page_Program(write_buf1, 4096, 10);//写入行驶距离数据                        
                    }
                    if(PS2_key == 12)
                    {
                        write_buf3[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf3, 30, 10);//写入机械臂放下位置数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf1);
                            W25QXX_Page_Program(write_buf1, 4096, 10);//写入行驶距离数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;
        
                
        
                
                
        case 1:                 //write_buf[1]
            switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf[1] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf[1] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf[1] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf[1] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf1);
                        W25QXX_Page_Program(write_buf, 0, 10);//写数据
                        W25QXX_Page_Program(write_buf1, 4106, 10);//写数据                        
                    }   
                    if(PS2_key == 12)
                    {
                        write_buf3[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf3, 30, 10);//写数据
                    }                 
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf1);
                            W25QXX_Page_Program(write_buf1, 4106, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;
              
              
              
              
        case 2:         //write_buf[2]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf[2] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf[2] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf[2] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf[2] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf1);
                        W25QXX_Page_Program(write_buf, 0, 10);//写数据
                        W25QXX_Page_Program(write_buf1, 4116, 10);//写数据                        
                    }  
                    if(PS2_key == 12)
                    {
                        write_buf3[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf3, 30, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf1);
                            W25QXX_Page_Program(write_buf1, 4116, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;
              
        case 3:    //write_buf[3]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf[3] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf[3] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf[3] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf[3] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf1);
                        W25QXX_Page_Program(write_buf, 0, 10);//写数据
                        W25QXX_Page_Program(write_buf1, 4126, 10);//写数据                        
                    } 
                    if(PS2_key == 12)
                    {
                        write_buf3[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf3, 30, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf1);
                            W25QXX_Page_Program(write_buf1, 4126, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;
              
              
              
        case 4:    //write_buf[4]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf[4] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf[4] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf[4] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf[4] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf1);
                        W25QXX_Page_Program(write_buf, 0, 10);//写数据
                        W25QXX_Page_Program(write_buf1, 4136, 10);//写数据                        
                    } 
                    if(PS2_key == 12)
                    {
                        write_buf3[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf3, 30, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf1);
                            W25QXX_Page_Program(write_buf1, 4136, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;
              
              
        case 5:       //write_buf[5]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf[5] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf[5] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf[5] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf[5] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf1);
                        W25QXX_Page_Program(write_buf, 0, 10);//写数据
                        W25QXX_Page_Program(write_buf1, 4146, 10);//写数据                        
                    } 
                    if(PS2_key == 12)
                    {
                        write_buf3[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf3, 30, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf1);
                            W25QXX_Page_Program(write_buf1, 4146, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;
              
              
        case 6:    //write_buf[6]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf[6] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf[6] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf[6] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf[6] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf1);
                        W25QXX_Page_Program(write_buf, 0, 10);//写数据
                        W25QXX_Page_Program(write_buf1, 4156, 10);//写数据                        
                    } 
                    if(PS2_key == 12)
                    {
                        write_buf3[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf3, 30, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf1);
                            W25QXX_Page_Program(write_buf1, 4156, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;


        case 7:    //write_buf[7]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf[7] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf[7] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf[7] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf[7] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf1);
                        W25QXX_Page_Program(write_buf, 0, 10);//写数据
                        W25QXX_Page_Program(write_buf1, 4166, 10);//写数据                        
                    } 
                    if(PS2_key == 12)
                    {
                        write_buf3[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf3, 30, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf1);
                            W25QXX_Page_Program(write_buf1, 4166, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;


        case 8:    //write_buf[8]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf[8] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf[8] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf[8] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf[8] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf1);
                        W25QXX_Page_Program(write_buf, 0, 10);//写数据
                        W25QXX_Page_Program(write_buf1, 4176, 10);//写数据                        
                    } 
                    if(PS2_key == 12)
                    {
                        write_buf3[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf3, 30, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf1);
                            W25QXX_Page_Program(write_buf1, 4176, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;


        case 9:    //write_buf[9]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf[9] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf[9] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf[9] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf[9] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf1);
                        W25QXX_Page_Program(write_buf, 0, 10);//写数据
                        W25QXX_Page_Program(write_buf1, 4186, 10);//写数据                        
                    } 
                    if(PS2_key == 12)
                    {
                        write_buf3[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf3, 30, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf1);
                            W25QXX_Page_Program(write_buf1, 4186, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;
     //.................//         
    //*******************************************************************//     
    }
}

void Route_Planing2(void)
{
    PS2_Control(); 
    switch(PS2_key)
    {   
        case 0:
            Count_flag = 0;
        break;
        case 5:
            Count_flag = 1;
        break; 
        case 7:
            Count_flag = 1;
        break;
        case 8:
            Count_flag = 1;
        break;
        case 6:
            Count_flag = 1;
        break;
    }
 


    // 1forward  2backward 3rightward 4leftward
    switch(Do_Count)
    {
      //*******************************************************************//      
        case 0:              //write_buf[0]
            switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)//forward_flag
                    {
                        write_buf5[0] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)//backward_flag
                    {       
                        write_buf5[0] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)//rightward_flag
                    {
                        write_buf5[0] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)//leftward_flag
                    {
                        write_buf5[0] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf6);
                        W25QXX_Page_Program(write_buf5, 100, 10); //写数据
                        W25QXX_Page_Program(write_buf6, 4196, 10);//写数据                        
                    }
                    if(PS2_key == 12)
                    {
                        write_buf7[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf7, 130, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf6);
                            W25QXX_Page_Program(write_buf6, 4196, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;
        
                
        
                
                
        case 1:                 //write_buf[1]
            switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf5[1] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf5[1] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf5[1] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf5[1] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf6);
                        W25QXX_Page_Program(write_buf5, 100, 10);//写数据
                        W25QXX_Page_Program(write_buf6, 4206, 10);//写数据                        
                    }   
                    if(PS2_key == 12)
                    {
                        write_buf7[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf7, 130, 10);//写数据
                    }                 
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf6);
                            W25QXX_Page_Program(write_buf6, 4206, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;
              
              
              
              
        case 2:         //write_buf[2]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf5[2] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf5[2] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf5[2] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf5[2] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf6);
                        W25QXX_Page_Program(write_buf5, 100, 10);//写数据
                        W25QXX_Page_Program(write_buf6, 4216, 10);//写数据                        
                    }  
                    if(PS2_key == 12)
                    {
                        write_buf7[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf7, 130, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf6);
                            W25QXX_Page_Program(write_buf6, 4216, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;
              
        case 3:    //write_buf[3]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf5[3] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf5[3] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf5[3] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf5[3] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf6);
                        W25QXX_Page_Program(write_buf5, 100, 10);//写数据
                        W25QXX_Page_Program(write_buf6, 4226, 10);//写数据                        
                    } 
                    if(PS2_key == 12)
                    {
                        write_buf7[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf7, 130, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf6);
                            W25QXX_Page_Program(write_buf6, 4226, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;
              
              
              
        case 4:    //write_buf[4]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf5[4] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf5[4] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf5[4] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf5[4] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf6);
                        W25QXX_Page_Program(write_buf5, 100, 10);//写数据
                        W25QXX_Page_Program(write_buf6, 4236, 10);//写数据                        
                    } 
                    if(PS2_key == 12)
                    {
                        write_buf7[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf7, 130, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf6);
                            W25QXX_Page_Program(write_buf6, 4236, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;
              
              
        case 5:       //write_buf[5]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf5[5] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf5[5] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf5[5] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf5[5] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf6);
                        W25QXX_Page_Program(write_buf5, 100, 10);//写数据
                        W25QXX_Page_Program(write_buf6, 4246, 10);//写数据                        
                    } 
                    if(PS2_key == 12)
                    {
                        write_buf7[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf7, 130, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf6);
                            W25QXX_Page_Program(write_buf6, 4246, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;
              
              
        case 6:    //write_buf[6]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf5[6] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf5[6] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf5[6] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf5[6] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf6);
                        W25QXX_Page_Program(write_buf5, 100, 10);//写数据
                        W25QXX_Page_Program(write_buf6, 4256, 10);//写数据                        
                    } 
                    if(PS2_key == 12)
                    {
                        write_buf7[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf7, 130, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf6);
                            W25QXX_Page_Program(write_buf6, 4256, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;


        case 7:    //write_buf[7]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf5[7] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf5[7] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf5[7] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf5[7] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf6);
                        W25QXX_Page_Program(write_buf5, 100, 10);//写数据
                        W25QXX_Page_Program(write_buf6, 4266, 10);//写数据                        
                    } 
                    if(PS2_key == 12)
                    {
                        write_buf7[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf7, 130, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf6);
                            W25QXX_Page_Program(write_buf6, 4266, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;


        case 8:    //write_buf[8]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf5[8] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf5[8] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf5[8] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf5[8] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf6);
                        W25QXX_Page_Program(write_buf5, 100, 10);//写数据
                        W25QXX_Page_Program(write_buf6, 4276, 10);//写数据                        
                    } 
                    if(PS2_key == 12)
                    {
                        write_buf7[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf7, 130, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf6);
                            W25QXX_Page_Program(write_buf6, 4276, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;


        case 9:    //write_buf[9]
             switch(next_flag)
              {
                case 0:
                    if(PS2_key == 5)
                    {
                        write_buf5[9] = 1;
                        start_flag = 5; 
                    }
                    else if(PS2_key == 7)
                    {       
                        write_buf5[9] = 2;
                        start_flag = 7; 
                    }
                    else if(PS2_key == 6)
                    {
                        write_buf5[9] = 4;
                        start_flag = 6; 
                    }
                    else if(PS2_key == 8)
                    {
                        write_buf5[9] = 3;
                        start_flag = 8; 
                    }
                    if(start_flag != 0)
                    {
                        if(PS2_key == 0)
                        {
                            next_flag++;
                        }
                    }
                    
                break;
                case 1:
                    if(HMI_FLAG == 7)
                    {
                        Count_Transform(Route_Count,write_buf6);
                        W25QXX_Page_Program(write_buf5, 100, 10);//写数据
                        W25QXX_Page_Program(write_buf6, 4286, 10);//写数据                        
                    } 
                    if(PS2_key == 12)
                    {
                        write_buf7[Do_Count] = 1;
                        W25QXX_Page_Program(write_buf7, 130, 10);//写数据
                    }
                    if((PS2_key != 0)&&(PS2_key != 12))
                    {
                        if(PS2_key != start_flag)
                        {
                            Count_Transform(Route_Count,write_buf6);
                            W25QXX_Page_Program(write_buf6, 4186, 10);//写数据
                            Route_Count = 0;
                            next_flag = 0;
                            Do_Count++;
                        }
                    }
                break;
              }
        break;
     //.................//         
    //*******************************************************************//     
    }
}

void Route_Go(void)
{
     switch(Do1_Count)
     {
        case 0:
            if(way_buf[0] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf[0] == 1)
            {
               Car_go(Counter1[0], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[0] == 2)
            {
               Car_go(Counter1[0], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[0] == 3)
            {
               Car_go(Counter1[0], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[0] == 4)
            {
               Car_go(Counter1[0], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf[0] == 1)
            {
                CatchTest1();
            }
        break;
         
        case 1:
             if(way_buf[1] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf[1] == 1)
            {
               Car_go(Counter1[1], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[1] == 2)
            {
               Car_go(Counter1[1], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[1] == 3)
            {
               Car_go(Counter1[1], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[1] == 4)
            {
               Car_go(Counter1[1], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf[1] == 1)
            {
                CatchTest1();
            }
        break;
         
        case 2:
            if(way_buf[2] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf[2] == 1)
            {
               Car_go(Counter1[2], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[2] == 2)
            {
               Car_go(Counter1[2], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[2] == 3)
            {
               Car_go(Counter1[2], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[2] == 4)
            {
               Car_go(Counter1[2], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf[2] == 1)
            {
                CatchTest1();
            }
        break;
         
        case 3:
            if(way_buf[3] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf[3] == 1)
            {
               Car_go(Counter1[3], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[3] == 2)
            {
               Car_go(Counter1[3], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[3] == 3)
            {
               Car_go(Counter1[3], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[3] == 4)
            {
               Car_go(Counter1[3], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf[3] == 1)
            {
                CatchTest1();
            }
        break;
         
        case 4:
            if(way_buf[4] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf[4] == 1)
            {
               Car_go(Counter1[4], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[4] == 2)
            {
               Car_go(Counter1[4], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[4] == 3)
            {
               Car_go(Counter1[4], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[4] == 4)
            {
               Car_go(Counter1[4], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf[4] == 1)
            {
                CatchTest1();
            }
        break;
         
        case 5:
            if(way_buf[5] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf[5] == 1)
            {
               Car_go(Counter1[5], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[5] == 2)
            {
               Car_go(Counter1[5], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[5] == 3)
            {
               Car_go(Counter1[5], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[5] == 4)
            {
               Car_go(Counter1[5], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf[5] == 1)
            {
                CatchTest1();
            }
        break;
         
        case 6:
            if(way_buf[6] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf[6] == 1)
            {
               Car_go(Counter1[6], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[6] == 2)
            {
               Car_go(Counter1[6], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[6] == 3)
            {
               Car_go(Counter1[6], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[6] == 4)
            {
               Car_go(Counter1[6], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf[6] == 1)
            {
                CatchTest1();
            }
        break;
            


        case 7:
            if(way_buf[7] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf[7] == 1)
            {
               Car_go(Counter1[7], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[7] == 2)
            {
               Car_go(Counter1[7], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[7] == 3)
            {
               Car_go(Counter1[7], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[7] == 4)
            {
               Car_go(Counter1[7], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf[7] == 1)
            {
                CatchTest1();
            }
        break;


        case 8:
            if(way_buf[8] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf[8] == 1)
            {
               Car_go(Counter1[8], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[8] == 2)
            {
               Car_go(Counter1[8], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[8] == 3)
            {
               Car_go(Counter1[8], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[8] == 4)
            {
               Car_go(Counter1[8], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf[8] == 1)
            {
                CatchTest1();
            }
        break;

        case 9:
            if(way_buf[9] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf[9] == 1)
            {
               Car_go(Counter1[9], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[9] == 2)
            {
               Car_go(Counter1[9], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[9] == 3)
            {
               Car_go(Counter1[9], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf[9] == 4)
            {
               Car_go(Counter1[9], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf[9] == 1)
            {
                CatchTest1();
            }
        break;
         
         
         
         case 10:
             
         break;
         
       //......//
     }

    
}


void Route_Go2(void)
{

          
     switch(Do1_Count)
     {
        case 0:
            if(way_buf1[0] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf1[0] == 1)
            {
               Car_go(Counter2[0], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[0] == 2)
            {
               Car_go(Counter2[0], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[0] == 3)
            {
               Car_go(Counter2[0], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[0] == 4)
            {
               Car_go(Counter2[0], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf1[0] == 1)
            {
                CatchTest1();
            }
        break;
         
        case 1:
             if(way_buf1[1] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf1[1] == 1)
            {
               Car_go(Counter2[1], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[1] == 2)
            {
               Car_go(Counter2[1], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[1] == 3)
            {
               Car_go(Counter2[1], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[1] == 4)
            {
               Car_go(Counter2[1], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf1[1] == 1)
            {
                CatchTest1();
            }
        break;
         
        case 2:
            if(way_buf1[2] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf1[2] == 1)
            {
               Car_go(Counter2[2], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[2] == 2)
            {
               Car_go(Counter2[2], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[2] == 3)
            {
               Car_go(Counter2[2], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[2] == 4)
            {
               Car_go(Counter2[2], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf1[2] == 1)
            {
                CatchTest1();
            }
        break;
         
        case 3:
            if(way_buf1[3] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf1[3] == 1)
            {
               Car_go(Counter2[3], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[3] == 2)
            {
               Car_go(Counter2[3], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[3] == 3)
            {
               Car_go(Counter2[3], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[3] == 4)
            {
               Car_go(Counter2[3], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf1[3] == 1)
            {
                CatchTest1();
            }
        break;
         
        case 4:
            if(way_buf1[4] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf1[4] == 1)
            {
               Car_go(Counter2[4], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[4] == 2)
            {
               Car_go(Counter2[4], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[4] == 3)
            {
               Car_go(Counter2[4], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[4] == 4)
            {
               Car_go(Counter2[4], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf1[4] == 1)
            {
                CatchTest1();
            }
        break;
         
        case 5:
            if(way_buf1[5] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf1[5] == 1)
            {
               Car_go(Counter2[5], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[5] == 2)
            {
               Car_go(Counter2[5], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[5] == 3)
            {
               Car_go(Counter2[5], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[5] == 4)
            {
               Car_go(Counter2[5], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf1[5] == 1)
            {
                CatchTest1();
            }
        break;
         
        case 6:
            if(way_buf1[6] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf1[6] == 1)
            {
               Car_go(Counter2[6], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[6] == 2)
            {
               Car_go(Counter2[6], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[6] == 3)
            {
               Car_go(Counter2[6], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[6] == 4)
            {
               Car_go(Counter2[6], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf1[6] == 1)
            {
                CatchTest1();
            }
        break;
            


        case 7:
            if(way_buf1[7] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf1[7] == 1)
            {
               Car_go(Counter2[7], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[7] == 2)
            {
               Car_go(Counter2[7], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[7] == 3)
            {
               Car_go(Counter2[7], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[7] == 4)
            {
               Car_go(Counter2[7], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf1[7] == 1)
            {
                CatchTest1();
            }
        break;


        case 8:
            if(way_buf1[8] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf1[8] == 1)
            {
               Car_go(Counter2[8], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[8] == 2)
            {
               Car_go(Counter2[8], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[8] == 3)
            {
               Car_go(Counter2[8], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[8] == 4)
            {
               Car_go(Counter2[8], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf1[8] == 1)
            {
                CatchTest1();
            }
        break;

        case 9:
            if(way_buf1[9] == 0)
            {
                Do1_Count = 10;
            }
            if(way_buf1[9] == 1)
            {
               Car_go(Counter2[9], 1 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[9] == 2)
            {
               Car_go(Counter2[9], 2 ,80 ,200);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[9] == 3)
            {
               Car_go(Counter2[9], 3 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            else if(way_buf1[9] == 4)
            {
               Car_go(Counter2[9], 4 ,20 ,100);
               HAL_Delay(100);
               Do1_Count++;
            }
            if(down_buf1[9] == 1)
            {
                CatchTest1();
            }
        break;
         
         
         
         case 10:
             
         break;
         
       //......//
     }

    
}


void CatchTest(void)//向内转向搬运
{
    Servo1_SetAngle(1500);//机械爪张开
    HAL_Delay(10);
    Robotic_armXia(1490,1,20 ,100);//1 逆时针旋转  2 顺时针旋转
    HAL_Delay(10);
    Robotic_armShang(Ongroundlenth,2,Shangxiazhuansu ,200);// 2 是机械爪向下 1是机械爪向上
    HAL_Delay(10);
    Servo1_SetAngle(980);//机械爪闭合
    HAL_Delay(10);
    Robotic_armShang(Ongroundlenth+265,1,Shangxiazhuansu ,200);// 2 是机械爪向下 1是机械爪向上
    HAL_Delay(10);
    Robotic_armXia(2000,2,20 ,100);//1 逆时针旋转  2 顺时针旋转
    HAL_Delay(10);
    Robotic_armShang(Oncarlenth,2,Shangxiazhuansu ,200);//爪子下
    HAL_Delay(10);
    Servo1_SetAngle(1500);//机械爪张开
    HAL_Delay(10);
    Robotic_armShang(Oncarlenth+265,1,Shangxiazhuansu ,200);//爪子上
    HAL_Delay(10);
    Robotic_armXia(500,1,20 ,100);//1 逆时针旋转  2 顺时针旋转
    HAL_Delay(10);
}

void CatchTest1(void)//向外转向搬运
{
    Servo1_SetAngle(1500);//机械爪张开
    HAL_Delay(10);
    Robotic_armXia(550,2,20 ,100);//1 逆时针旋转  2 顺时针旋转
    HAL_Delay(10);
    Robotic_armShang(Oncarlenth,2,Shangxiazhuansu ,200);// 2 是机械爪向下 1是机械爪向上
    HAL_Delay(10);
    Servo1_SetAngle(980);//机械爪闭合
    HAL_Delay(10);
    Robotic_armShang(Oncarlenth+265,1,Shangxiazhuansu ,200);// 2 是机械爪向下 1是机械爪向上
    HAL_Delay(10);
    Robotic_armXia(2080,1,20 ,100);//1 逆时针旋转  2 顺时针旋转
    HAL_Delay(10);
    Robotic_armShang(Ongroundlenth,2,Shangxiazhuansu ,200);//爪子下
    HAL_Delay(10);
    Servo1_SetAngle(1500);//机械爪张开
    HAL_Delay(10);
    Robotic_armShang(Ongroundlenth+265,1,Shangxiazhuansu ,200);//爪子上
    HAL_Delay(10);
    Robotic_armXia(1490,2,20 ,100);//1 逆时针旋转  2 顺时针旋转
    HAL_Delay(10);
}




 
void Robotic_armXia(uint32_t length,int16_t Crl,uint16_t Spd ,uint16_t plusSpd) 
{
    
    uint8_t flag1 = 1;
    if(Crl == 1)
    {
        Emm_V5_Vel_Control(5,0,Spd,plusSpd,0);
        HAL_Delay(20);
    }
    else if(Crl == 2)
    {
        Emm_V5_Vel_Control(5,1,Spd,plusSpd,0);
        HAL_Delay(20);
    } 
    Counter = 0;
    while(flag1 == 1)
    {

        
        if(Counter > length)
        {
           
            if(Crl == 1)
            {
                Emm_V5_Vel_Control(5,0,0,plusSpd,0);
                HAL_Delay(1);
            }
            else if(Crl == 2)
            {
                Emm_V5_Vel_Control(5,1,0,plusSpd,0);
                HAL_Delay(1);
            }

            flag1 = 0;
            Counter = 0;
         }
    }

     
}

void Robotic_armShang(uint32_t length,int16_t Crl,uint16_t Spd ,uint16_t plusSpd) 
{
    uint8_t flag1 = 1;
    if(Crl == 1)
    {
        Emm_V5_Vel_Control(6,0,Spd,plusSpd,0);
        HAL_Delay(20);
    }
    else if(Crl == 2)
    {
        Emm_V5_Vel_Control(6,1,Spd,plusSpd,0);
        HAL_Delay(20);
    }
    Counter = 0;
    while(flag1 == 1)
    {
       
        if(Counter > length)
        {
            if(Crl == 1)
            {
                Emm_V5_Vel_Control(6,0,0,plusSpd,0);
            }
            else if(Crl == 2)
            {
                Emm_V5_Vel_Control(6,1,0,plusSpd,0);
            }
//            while(Counter < (length + 40))
//            {
//                
//            }  
            flag1 = 0;
            Counter = 0;
         }
    } 
    
}

void PS2_Control_ros2(void) //ros2遥控函数
{
       static uint8_t i = 0;
       PS2_GET();
       if((i == 1)&&(PS2_key == 0))
       {
            Emm_V5_Vel_Control(1,0,0,200,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(2,0,0,200,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(3,1,0,200,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(4,1,0,200,0);
            HAL_Delay(1);
            i = 0;
       }
       if(PS2_key == 5)//前进
       {
          Emm_V5_Vel_Control(1,0,30,100,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(2,0,30,100,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(3,1,30,100,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(4,1,30,100,0);
          HAL_Delay(1);
          i = 1;
       } 
       else if(PS2_key == 6)//右转
       {
         Emm_V5_Vel_Control(1,0,20,100,0);
         HAL_Delay(1);
         Emm_V5_Vel_Control(2,0,20,100,0);
         HAL_Delay(1);
         Emm_V5_Vel_Control(3,0,20,100,0);
         HAL_Delay(1);
         Emm_V5_Vel_Control(4,0,20,100,0);
         HAL_Delay(1);
         i = 1;
       } 
       else if(PS2_key == 8)//左转
       {
         Emm_V5_Vel_Control(1,1,20,100,0);
         HAL_Delay(1);
         Emm_V5_Vel_Control(2,1,20,100,0);
         HAL_Delay(1);
         Emm_V5_Vel_Control(3,1,20,100,0);
         HAL_Delay(1);
         Emm_V5_Vel_Control(4,1,20,100,0);
         HAL_Delay(1);
         i = 1;
       } 
       else if(PS2_key == 7)//后退
       {
          Emm_V5_Vel_Control(1,1,30,100,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(2,1,30,100,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(3,0,30,100,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(4,0,30,100,0);
          HAL_Delay(1);
          i = 1;
       } 
       else if(PS2_key == 16)
       {
          Emm_V5_Vel_Control(1,1,30,50,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(2,0,30,50,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(3,0,30,50,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(4,1,30,50,0);
          HAL_Delay(1);
          i = 1;
       } 
       else if(PS2_key == 14)
       {
          Emm_V5_Vel_Control(1,0,30,50,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(2,1,30,50,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(3,1,30,50,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(4,0,30,50,0);
          HAL_Delay(1);
          i = 1;
       } 
       else
       {
          
//               Emm_V5_Vel_Control(1,0,0,200,0);
//               HAL_Delay(1);
//               Emm_V5_Vel_Control(2,0,0,200,0);
//               HAL_Delay(1);
//               Emm_V5_Vel_Control(3,1,0,200,0);
//               HAL_Delay(1);
//               Emm_V5_Vel_Control(4,1,0,200,0);
//               HAL_Delay(1);

//           Emm_V5_Stop_Now(5, 1);
//           HAL_Delay(1);
//           Emm_V5_Stop_Now(6, 1);
//           HAL_Delay(1);
       }
}
 
void PS2_Control(void) //遥控函数
{
       PS2_GET();
       Targetangle_set();
       if(PS2_key == 5)//前进
       {
          Emm_V5_Vel_Control(1,0,Spd_fb+PIDvalue(Target_angle),plusSpd_fd,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(2,0,Spd_fb+PIDvalue(Target_angle),plusSpd_fd,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(3,1,Spd_fb-PIDvalue(Target_angle),plusSpd_fd,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(4,1,Spd_fb-PIDvalue(Target_angle),plusSpd_fd,0);
          HAL_Delay(1);
       } 
       else if(PS2_key == 6)//右转
       {
         Emm_V5_Vel_Control(1,0,20,100,0);
         HAL_Delay(1);
         Emm_V5_Vel_Control(2,0,20,100,0);
         HAL_Delay(1);
         Emm_V5_Vel_Control(3,0,20,100,0);
         HAL_Delay(1);
         Emm_V5_Vel_Control(4,0,20,100,0);
         HAL_Delay(1);

       } 
       else if(PS2_key == 8)//左转
       {
         Emm_V5_Vel_Control(1,1,20,100,0);
         HAL_Delay(1);
         Emm_V5_Vel_Control(2,1,20,100,0);
         HAL_Delay(1);
         Emm_V5_Vel_Control(3,1,20,100,0);
         HAL_Delay(1);
         Emm_V5_Vel_Control(4,1,20,100,0);
         HAL_Delay(1);

       } 
       else if(PS2_key == 7)//后退
       {
          Emm_V5_Vel_Control(1,1,Spd_fb-PIDvalue(Target_angle),plusSpd_fd,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(2,1,Spd_fb-PIDvalue(Target_angle),plusSpd_fd,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(3,0,Spd_fb+PIDvalue(Target_angle),plusSpd_fd,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(4,0,Spd_fb+PIDvalue(Target_angle),plusSpd_fd,0);
          HAL_Delay(1);
       } 
       else if(PS2_key == 16)
       {
          Emm_V5_Vel_Control(1,1,30,50,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(2,0,30,50,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(3,0,30,50,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(4,1,30,50,0);
          HAL_Delay(1);
       } 
       else if(PS2_key == 14)
       {
          Emm_V5_Vel_Control(1,0,30,50,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(2,1,30,50,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(3,1,30,50,0);
          HAL_Delay(1);
          Emm_V5_Vel_Control(4,0,30,50,0);
          HAL_Delay(1);
       } 
       else
       {
           Emm_V5_Vel_Control(1,0,0,200,0);
           HAL_Delay(1);
           Emm_V5_Vel_Control(2,0,0,200,0);
           HAL_Delay(1);
           Emm_V5_Vel_Control(3,1,0,200,0);
           HAL_Delay(1);
           Emm_V5_Vel_Control(4,1,0,200,0);
           HAL_Delay(1);
           Emm_V5_Stop_Now(5, 1);
           HAL_Delay(1);
           Emm_V5_Stop_Now(6, 1);
           HAL_Delay(1);
       }
}

void Car_turn(uint16_t Crl ,uint16_t Spd ,uint16_t plusSpd,double Target_angle)
{
    float err = 0;
    uint8_t flag = 1;
    Counter = 0;
    while(flag == 1)
    {
        err = Yaw - Target_angle;
        Data_to_Taojinchi();
        if(Crl == 1)//zuo zhuan
        {
            Emm_V5_Vel_Control(1,1,Spd_turn-PIDvalue2(Target_angle),plusSpd,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(2,1,Spd_turn-PIDvalue2(Target_angle),plusSpd,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(3,1,Spd_turn-PIDvalue2(Target_angle),plusSpd,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(4,1,Spd_turn-PIDvalue2(Target_angle),plusSpd,0);
            HAL_Delay(1);
        }    
        else if(Crl == 2)//you zhuan
        {
            Emm_V5_Vel_Control(1,0,Spd_turn+PIDvalue2(Target_angle),plusSpd,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(2,0,Spd_turn+PIDvalue2(Target_angle),plusSpd,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(3,0,Spd_turn+PIDvalue2(Target_angle),plusSpd,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(4,0,Spd_turn+PIDvalue2(Target_angle),plusSpd,0);
            HAL_Delay(1);
        } 
        
        if(err < 1||err > -1)
        {
            Emm_V5_Vel_Control(1,1,0,plusSpd,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(2,1,0,plusSpd,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(3,1,0,plusSpd,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(4,1,0,plusSpd,0);
            HAL_Delay(1);
            flag = 0;
        }
 
    }
}
void Car_adjust(double Target_angle)//Target_angle = 180
{
    double err = 0;
    uint8_t flag = 1;
    Counter = 0;
    while(flag == 1)
    {
        Data_to_Taojinchi();
        err = Yaw - Target_angle;
        if(err < 0)
        {
            Emm_V5_Vel_Control(1,1,10+PIDvalue2(Target_angle),150,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(2,1,10+PIDvalue2(Target_angle),150,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(3,1,10+PIDvalue2(Target_angle),150,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(4,1,10+PIDvalue2(Target_angle),150,0);
            HAL_Delay(1);
            if(Counter > 2000) 
            {    
                Emm_V5_Stop_Now(1,0);
                HAL_Delay(1);
                Emm_V5_Stop_Now(2,0);
                HAL_Delay(1);
                Emm_V5_Stop_Now(3,0);
                HAL_Delay(1);
                Emm_V5_Stop_Now(4,0);
                HAL_Delay(1);
                flag = 0;
            }
            
        }
        else if(err  > 0)
        {
            Emm_V5_Vel_Control(1,0,10+PIDvalue2(Target_angle),150,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(2,0,10+PIDvalue2(Target_angle),150,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(3,0,10+PIDvalue2(Target_angle),150,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(4,0,10+PIDvalue2(Target_angle),150,0);
            HAL_Delay(1);
            if(Counter > 2000) 
            {    
                Emm_V5_Stop_Now(1,0);
                HAL_Delay(1);
                Emm_V5_Stop_Now(2,0);
                HAL_Delay(1);
                Emm_V5_Stop_Now(3,0);
                HAL_Delay(1);
                Emm_V5_Stop_Now(4,0);
                HAL_Delay(1);
                
                flag = 0;
            }
        }
    }
}
 
void Car_go_ros2(float X,float Y,float Z)
{
    float v1_f = 254.65f * (X + Y - Z * 0.2125f);
    float v2_f = 254.65f * (X - Y - Z * 0.2125f);
    float v3_f = 254.65f * (X + Y + Z * 0.2125f);
    float v4_f = 254.65f * (X - Y + Z * 0.2125f);

    #define CLAMP_I8(x) ((x) > 127.0f ? 127.0f : ((x) < -127.0f ? -127.0f : (x)))
    v1_f = CLAMP_I8(v1_f);
    v2_f = CLAMP_I8(v2_f);
    v3_f = CLAMP_I8(v3_f);
    v4_f = CLAMP_I8(v4_f);

    int8_t V1 = (int8_t)(v1_f + (v1_f >= 0 ? 0.5f : -0.5f)); // 四舍五入
    int8_t V2 = (int8_t)(v2_f + (v2_f >= 0 ? 0.5f : -0.5f));
    int8_t V3 = (int8_t)(v3_f + (v3_f >= 0 ? 0.5f : -0.5f));
    int8_t V4 = (int8_t)(v4_f + (v4_f >= 0 ? 0.5f : -0.5f));

   
    if (V1 > 0) {
        Emm_V5_Vel_Control(1, 0, V1, 100, 0);
    } else if (V1 < 0) {
        Emm_V5_Vel_Control(1, 1, -V1, 100, 0);
    }
    HAL_Delay(1);

    if (V2 > 0) {
        Emm_V5_Vel_Control(2, 0, V2, 100, 0);
    } else if (V2 < 0) {
        Emm_V5_Vel_Control(2, 1, -V2, 100, 0);
    }
    HAL_Delay(1);

    if (V3 > 0) {
        Emm_V5_Vel_Control(3, 1, V3, 100, 0);
    } else if (V3 < 0) {
        Emm_V5_Vel_Control(3, 0, -V3, 100, 0);
    }
    HAL_Delay(1);

    if (V4 > 0) {
        Emm_V5_Vel_Control(4, 1, V4, 100, 0);
    } else if (V4 < 0) {
        Emm_V5_Vel_Control(4, 0, -V4, 100, 0);
    }
    HAL_Delay(1);
}
void Car_go (uint32_t length , uint16_t Crl ,uint16_t Spd ,uint16_t plusSpd)
{ 
    uint8_t flag = 1;
    if(Crl == 1)//zhi zou
    {
        Counter = 0;
        while(flag == 1)
        {
            Data_to_Taojinchi();
            Targetangle_set();
            Emm_V5_Vel_Control(1,0,Spd_fb+PIDvalue(Target_angle),plusSpd_fd,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(2,0,Spd_fb+PIDvalue(Target_angle),plusSpd_fd,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(3,1,Spd_fb-PIDvalue(Target_angle),plusSpd_fd,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(4,1,Spd_fb-PIDvalue(Target_angle),plusSpd_fd,0);
            HAL_Delay(1);
            if(Counter > length)
            {
               Emm_V5_Vel_Control(1,0,0,plusSpd,0);
               HAL_Delay(1);
               Emm_V5_Vel_Control(2,0,0,plusSpd,0);
               HAL_Delay(1);
               Emm_V5_Vel_Control(3,1,0,plusSpd,0);
               HAL_Delay(1);
               Emm_V5_Vel_Control(4,1,0,plusSpd,0);
               HAL_Delay(1);
               while(Counter < (length + 40))
               {
                    
               }    
               flag = 0;
            }
        }
        
    }
    else if(Crl == 2)//hou tui
    {
        Counter = 0;
        while(flag == 1)
        {
            Data_to_Taojinchi();
            Targetangle_set();
            Emm_V5_Vel_Control(1,1,Spd_fb-PIDvalue(Target_angle),plusSpd_fd,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(2,1,Spd_fb-PIDvalue(Target_angle),plusSpd_fd,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(3,0,Spd_fb+PIDvalue(Target_angle),plusSpd_fd,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(4,0,Spd_fb+PIDvalue(Target_angle),plusSpd_fd,0);
            HAL_Delay(1);
            if(Counter > length)
            {
               Emm_V5_Vel_Control(1,0,0,plusSpd_fd,0);
               HAL_Delay(1);
               Emm_V5_Vel_Control(2,0,0,plusSpd_fd,0);
               HAL_Delay(1);
               Emm_V5_Vel_Control(3,1,0,plusSpd_fd,0);
               HAL_Delay(1);
               Emm_V5_Vel_Control(4,1,0,plusSpd_fd,0);
               HAL_Delay(1);
               while(Counter < (length + 40))
               {
                    
               }    
               flag = 0;
            }
        }
    }
    
    else if(Crl == 3)//左转
    {
        Counter = 0;
        while(flag == 1)
        {
            Data_to_Taojinchi();
            Emm_V5_Vel_Control(1,1,20,100,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(2,1,20,100,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(3,1,20,100,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(4,1,20,100,0);
            HAL_Delay(1);
            if(Counter > length)
            {
               Emm_V5_Vel_Control(1,1,0,100,0);
               HAL_Delay(1);
               Emm_V5_Vel_Control(2,1,0,100,0);
               HAL_Delay(1);
               Emm_V5_Vel_Control(3,1,0,100,0);
               HAL_Delay(1);
               Emm_V5_Vel_Control(4,1,0,100,0);
               HAL_Delay(1);
               while(Counter < (length + 40))
               {
                    
               } 
               flag = 0;
            }
        
        }
    }
    else if(Crl == 4)//右转
    {
        Counter = 0;
        while(flag == 1)
        {
            Data_to_Taojinchi();
            Emm_V5_Vel_Control(1,0,20,100,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(2,0,20,100,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(3,0,20,100,0);
            HAL_Delay(1);
            Emm_V5_Vel_Control(4,0,20,100,0);
            HAL_Delay(1);
            if(Counter > length)
            {
               Emm_V5_Vel_Control(1,0,0,100,0);
               HAL_Delay(1);
               Emm_V5_Vel_Control(2,0,0,100,0);
               HAL_Delay(1);
               Emm_V5_Vel_Control(3,0,0,100,0);
               HAL_Delay(1);
               Emm_V5_Vel_Control(4,0,0,100,0);
               HAL_Delay(1);
               while(Counter < (length + 40))
               {
                    
               } 
               flag = 0;
            }
        
        }
    }
    
}


