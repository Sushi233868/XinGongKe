/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "openmv.h"
#include "oled.h"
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
#include <stdarg.h> // ����va_start��ͷ�ļ�
#include "tjc_usart_hmi.h"
#include "ROS2.h"
#define FRAME_LENGTH 7
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
float Angle;
int present_angle;
int flag=1;
int flag2=1;
uint8_t PS2_key = 0;
uint16_t PS2_LX= 0,PS2_LY= 0,PS2_RX= 0,PS2_RY= 0;
extern uint8_t uart1_rxbuff;
extern uint8_t uart3_rxbuff;
extern uint8_t uart4_rxbuff;
uint8_t display_buf[20];
uint8_t rx_data[1] ;
uint8_t movie_flag ;
uint8_t target_flag = 0 ;
extern uint32_t Yawerr;
uint16_t Spd = 1299;
extern uint8_t sendBuf[4];
extern uint8_t Color;
extern uint8_t hexData1[];
extern  volatile uint32_t volatileCounter;
extern uint8_t RxBuffer1[10];

uint32_t Counter1[10] = {0};
uint32_t Counter2[10] = {0};

uint16_t device_id;

uint8_t read_buf[10] = {0};//�н���ʽ��ȡ����
uint8_t read_buf1[10] = {0};//�н������ȡ����;
uint8_t read_buf3[10] = {0};//����λ�ô洢����;

uint8_t write_buf[10] = {0};//1�н���ʽ�洢����
uint8_t write_buf1[10] = {0};//1�н�����洢����;
uint8_t write_buf3[10] = {0};//1����λ�ô洢����;

uint8_t write_buf5[10] = {0};//2�н���ʽ�洢����
uint8_t write_buf6[10] = {0};//2�н�����洢����;
uint8_t write_buf7[10] = {0};//2����λ�ô洢����;

uint32_t Usart_Counter = 0;
uint8_t Usart_sendflag = 0;

extern uint8_t way_buf[10];//�н���ʽ���ش洢����
extern uint8_t way_buf1[10];//�н���ʽ���ش洢����2
extern uint8_t way_buf2[10];//�н���ʽ���ش洢����3

extern uint8_t down_buf[10];//����λ�ñ��ش洢����
extern uint8_t down_buf1[10];//����λ�ñ��ش洢����2
extern uint8_t down_buf2[10];//����λ�ñ��ش洢����3

extern uint8_t Car_mode;


extern uint8_t Do_Count;
extern uint8_t Do1_Count;

uint8_t PS2_buf[1] = {0};

uint8_t addr = 5;
uint8_t sw1 =0 ,sw2 = 0,sw3 = 0,sw4 = 0;

#define TEST_ADDRESS 0x1000  // ���Ե�ַ��ȷ���ڲ����������ڣ�
#define TEST_VALUE   10000   // ����ֵ

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_NVIC_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
      if (htim == (&htim6))//1MS
    {
        Counter++;
        Usart_Counter++;
        if(Count_flag == 1)
        {
            Route_Count ++;
        }
        if(Usart_Counter > 50)
        {
            Usart_sendflag = 1;
            Usart_Counter = 0;
        }
    }
}


void PS2_GET(void)
{
      PS2_key = PS2_DataKey();
      PS2_LX=PS2_AnologData(PSS_LX);      
	  PS2_LY=PS2_AnologData(PSS_LY);
	  PS2_RX=PS2_AnologData(PSS_RX);
	  PS2_RY=PS2_AnologData(PSS_RY);

} 

void Servo1_SetAngle(uint16_t Angle)
{
	__HAL_TIM_SetCompare(&htim3,TIM_CHANNEL_1,Angle);
}
void Servo2_SetAngle(uint16_t Angle)
{
	__HAL_TIM_SetCompare(&htim3,TIM_CHANNEL_2,Angle);
}

int fputc(int ch, FILE *f)
{
HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 0xffff);
return ch;
}

int fgetc(FILE *f)
{
uint8_t ch = 0;
HAL_UART_Receive(&huart3, &ch, 1, 0xffff);
return ch;
}

void USART_SCREEN_write(uint8_t data) {
    HAL_UART_Transmit(&huart3, &data, 1, 0xFFFF); // ʹ��HAL�ⷢ�͵����ֽ�
}

// ��ʽ���ַ��������͵�������
// �޸ĺ��ScreenPrintf������֧�ָ�ʽ���ַ����ͱ�������
void ScreenPrintf(const char *format, ...) {
    uint8_t txt[128];  // ���ӻ�������С�����ɸ�ʽ������ַ���
    uint8_t *txt_p;
    va_list args;
    
    memset(txt, 0, sizeof(txt));  // ��ջ�����
    
    va_start(args, format);  // ��ʼ���ɱ�����б�
    vsnprintf((char *)txt, sizeof(txt) - 1, format, args);  // ʹ�ð�ȫ��ʽ������
    va_end(args);  // �����ɱ�����б�
    
    txt_p = txt;
    while (*txt_p != '\0') {
        USART_SCREEN_write(*txt_p);
        txt_p++;
    }
    
    // ���ͽ�������3��0xFF��
    USART_SCREEN_write(0xff);
    USART_SCREEN_write(0xff);
    USART_SCREEN_write(0xff);
}


void Data_to_Taojinchi(void)
{
    ScreenPrintf("menu.t3.txt=\"%.2f\"",Yaw);
    ScreenPrintf("page0.t3.txt=\"%.2f\"",Yaw);
    ScreenPrintf("page1.t3.txt=\"%.2f\"",Yaw);
    ScreenPrintf("page3.t6.txt=\"%hd\"",V1);
    ScreenPrintf("page3.t8.txt=\"%hd\"",V2);
    ScreenPrintf("page3.t10.txt=\"%hd\"",V3);
    ScreenPrintf("page3.t12.txt=\"%hd\"",V4);
    ScreenPrintf("page3.t16.txt=\"%hd\"",Vx);
    ScreenPrintf("page3.t17.txt=\"%hd\"",Vy);
    ScreenPrintf("page3.t18.txt=\"%hd\"",Vz);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM6_Init();
  MX_I2C1_Init();
  MX_UART4_Init();
  MX_SPI2_Init();
  MX_USART6_UART_Init();

  /* Initialize interrupts */
  MX_NVIC_Init();
  /* USER CODE BEGIN 2 */
  
__HAL_UART_ENABLE_IT(&huart1,UART_IT_IDLE);    //���̵��
  HAL_UART_Receive_IT(&huart1,&uart1_rxbuff,1);//�������
  HAL_UART_Receive_IT(&huart2,&uart2_rxbuff,1);//������
__HAL_UART_ENABLE_IT(&huart3,UART_IT_IDLE);    //������
  HAL_UART_Receive_IT(&huart3,&uart3_rxbuff,1);//������
  HAL_UART_Receive_IT(&huart6,&uart6_rxbuff ,1);//ROS2
  HAL_TIM_Base_Start_IT(&htim6);
  
  
  HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_1); //��еצ�������
  HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_2); //ת�̶������

//void ShuJu_Xianshi(void);
  void W25Q64_Mode(void);
  void ROS2_Mode(void);
  delay_init();
  PS2_SetInit();
  HAL_Delay(500);

 
    
 
 
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
 


  while (1)
  { 
      if(Car_mode == 1)
      {
          delay_us(100);
          
          ROS2_Mode();
          
         
      }
      if(Car_mode == 2)
      {     
          
          W25Q64_Mode();
      
          
      }
      //W25Q64_Mode();
      //Car_go_ros2(Move_X,Move_Y,Move_Z);
      
     
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 5;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief NVIC Configuration.
  * @retval None
  */
static void MX_NVIC_Init(void)
{
  /* USART1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(USART1_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
}

/* USER CODE BEGIN 4 */
void ROS2_Mode(void)
{
    PS2_Control_ros2();
      Emm_V5_Read_Velocity(1);
      HAL_Delay(3);
      Emm_V5_Read_Velocity(2);
      HAL_Delay(3);
      Emm_V5_Read_Velocity(3);
      HAL_Delay(3);
      Emm_V5_Read_Velocity(4);
      HAL_Delay(3);
      Data_to_Taojinchi();
      if(Usart_sendflag == 1)
      {
          Data_to_ROS2();
          Usart_sendflag = 0;
      }
}
void W25Q64_Mode(void)
{
      if(HMI_FLAG == 1) //�������
      {
          W25QXX_Erase_Sector(1);
          W25QXX_Erase_Sector(0);
          HAL_GPIO_WritePin(LED_GPIO_Port,LED_Pin,GPIO_PIN_RESET);
          HAL_Delay(100);
          HAL_GPIO_WritePin(LED_GPIO_Port,LED_Pin,GPIO_PIN_SET);
          HMI_FLAG = 0;
      }
      
      
      if(HMI_FLAG == 3) //·��1��¼
      {
          HMI_FLAG = 0;
          HAL_GPIO_WritePin(LED_GPIO_Port,LED_Pin,GPIO_PIN_RESET);
          //*****************TEST********************//
//          ShuJu_Xianshi();
          //*****************************************//
          while(HMI_FLAG != 7) 
          {
              Data_to_Taojinchi();
              HMI_FLAG = 0;
              PS2_GET();
              Route_Planing();  //·���ƻ�
          }
          HMI_FLAG = 0;
          W25QXX_Page_Program(write_buf, 0, 10);//д����
          Do_Count = 0;
          //*****************TEST********************//
//          ShuJu_Xianshi();
          //*************************** **************//
          HAL_GPIO_WritePin(LED_GPIO_Port,LED_Pin,GPIO_PIN_SET);
      }
      
      if(HMI_FLAG == 4) //·��2��¼
      {
          HMI_FLAG = 0;
          HAL_GPIO_WritePin(LED_GPIO_Port,LED_Pin,GPIO_PIN_RESET);
          //*****************TEST********************//
//          ShuJu_Xianshi();
          //*****************************************//
          while(HMI_FLAG != 7) 
          {
              Data_to_Taojinchi();
              HMI_FLAG = 0;
              PS2_GET();
              Route_Planing2();  //·���ƻ�
          }
          HMI_FLAG = 0;
          W25QXX_Page_Program(write_buf, 10, 10);//д����
          Do_Count = 0;
          //*****************TEST********************//
//          ShuJu_Xianshi();
          //*************************** **************//
          HAL_GPIO_WritePin(LED_GPIO_Port,LED_Pin,GPIO_PIN_SET);
      }
    
      if(HMI_FLAG == 8) //·��1�н�
      {
          HMI_FLAG = 0;
          HAL_GPIO_WritePin(LED_GPIO_Port,LED_Pin,GPIO_PIN_RESET);
          W25QXX_Read(way_buf, 0, 10);
//          for(int i = 0; i < 10; i++) 
//          {
//              way_buf[i] = read_buf[i];
//          }
          W25QXX_Read(down_buf, 30, 10);
//          for(int i = 0; i < 10; i++) 
//          {
//              down_buf[i] = read_buf3[i];
//          }
          W25QXX_Read(read_buf1, 4096, 10);
          Counter1[0] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4106, 10);
          Counter1[1] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4116, 10);
          Counter1[2] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4126, 10);
          Counter1[3] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4136, 10);
          Counter1[4] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4146, 10);
          Counter1[5] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4156, 10);
          Counter1[6] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4166, 10);
          Counter1[7] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4176, 10);
          Counter1[8] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4186, 10);
          Counter1[9] = read_large_number(read_buf1);
        while(Do1_Count < 10)
        {
            Data_to_Taojinchi();
            Route_Go();
        } 
        Do1_Count = 0;
//        for(int i = 0; i < 10; i++) 
//        {
//              Counter1[i]= 0;
//              down_buf[i]= 0;
//              way_buf[i] = 0;
//        }
         HAL_GPIO_WritePin(LED_GPIO_Port,LED_Pin,GPIO_PIN_SET);
      }
      
      
      
      if(HMI_FLAG == 9) //·��2�н�
      {
          HMI_FLAG = 0;
          HAL_GPIO_WritePin(LED_GPIO_Port,LED_Pin,GPIO_PIN_RESET);
          W25QXX_Read(way_buf1, 100, 10);
//          for(int i = 0; i < 10; i++) 
//          {
//              way_buf1[i] = read_buf[i];
//          }
          W25QXX_Read(down_buf1, 130, 10);
//          for(int i = 0; i < 10; i++) 
//          {
//              down_buf1[i] = read_buf3[i];
//          }
          W25QXX_Read(read_buf1, 4196, 10);
          Counter2[0] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4206, 10);
          Counter2[1] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4216, 10);
          Counter2[2] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4226, 10);
          Counter2[3] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4236, 10);
          Counter2[4] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4246, 10);
          Counter2[5] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4256, 10);
          Counter2[6] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4266, 10);
          Counter2[7] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4276, 10);
          Counter2[8] = read_large_number(read_buf1);
          W25QXX_Read(read_buf1, 4286, 10);
          Counter2[9] = read_large_number(read_buf1);
        while(Do1_Count < 10)
        {
            Data_to_Taojinchi();
            Route_Go2();
        }         
          Do1_Count = 0;
//        for(int i = 0; i < 10; i++) 
//        {
//              Counter2[i] = 0;
//              down_buf1[i]= 0;
//              way_buf1[i] = 0;
//        }
          HAL_GPIO_WritePin(LED_GPIO_Port,LED_Pin,GPIO_PIN_SET);
      }
 
}

//void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
//{
//    if(GPIO_Pin == SW1_Pin)
//    {
//        if(HAL_GPIO_ReadPin(SW1_GPIO_Port,SW1_Pin) == GPIO_PIN_RESET)
//        {
//            sw1 = 1;
//        }
//        else if(HAL_GPIO_ReadPin(SW1_GPIO_Port,SW1_Pin) == GPIO_PIN_SET)
//        {
//            sw1 = 0;
//        }
//    }
//    else if(GPIO_Pin == SW2_Pin)
//    {
//        if(HAL_GPIO_ReadPin(SW2_GPIO_Port,SW2_Pin) == GPIO_PIN_RESET)
//        {
//            sw2 = 1;
//        }
//        else if(HAL_GPIO_ReadPin(SW2_GPIO_Port,SW2_Pin) == GPIO_PIN_SET)
//        {
//            sw2 = 0;
//        }
//    }
//    else if(GPIO_Pin == SW3_Pin)
//    {
//        if(HAL_GPIO_ReadPin(SW3_GPIO_Port,SW3_Pin) == GPIO_PIN_RESET)
//        {
//            sw3 = 1;
//        }
//        else if(HAL_GPIO_ReadPin(SW3_GPIO_Port,SW3_Pin) == GPIO_PIN_SET)
//        {
//            sw3 = 0;
//        }
//    }
//    else if(GPIO_Pin == SW4_Pin)
//    {
//        if(HAL_GPIO_ReadPin(SW4_GPIO_Port,SW4_Pin) == GPIO_PIN_RESET)
//        {
//            sw4 = 1;
//        }
//        else if(HAL_GPIO_ReadPin(SW4_GPIO_Port,SW4_Pin) == GPIO_PIN_SET)
//        {
//            sw4 = 0;
//        }
//    }
//}
//void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)//ָ����ܺ���
//{
//    
//    
//    
////    if (huart->Instance == USART3) // �滻Ϊʵ��ʹ�õĴ���
////    {
////        uint8_t data = USART3->DR; // ��ȡ���յ�������
////        USART_HMI(data);          // ���ô�������
////        
////        // ����ʹ�ܽ����ж�
////        HAL_UART_Receive_IT(huart, &rx_data, 1);
////    }
//      
////  if (huart->Instance == USART3) // ???????????? USART1
////  {
////    if (rx_data[0] == '0') // ??????????? 0
////    {
////       movie_flag = 0;
////			//HAL_GPIO_WritePin(GPIOA,GPIO_PIN_12,GPIO_PIN_SET);
////    }
////		if (rx_data[0] == '1') // ??????????? 0
////    {
////        movie_flag = 1;
////			//HAL_GPIO_WritePin(GPIOA,GPIO_PIN_12,GPIO_PIN_RESET);
////    }
////    	if (rx_data[0] == '2') // ??????????? 0
////    {
////       movie_flag = 2;
////			//HAL_GPIO_WritePin(GPIOA,GPIO_PIN_12,GPIO_PIN_RESET);
////    }
////    	if (rx_data[0] == '3') // ??????????? 0
////    {
////       movie_flag = 3;
////			//HAL_GPIO_WritePin(GPIOA,GPIO_PIN_12,GPIO_PIN_RESET);
////    }
////    	if (rx_data[0] == '4') // ??????????? 0
////    {
////       movie_flag = 4;
////			//HAL_GPIO_WritePin(GPIOA,GPIO_PIN_12,GPIO_PIN_RESET);
////    }
////    	if (rx_data[0] == '5') // ??????????? 0
////    {
////       movie_flag = 5;
////			//HAL_GPIO_WritePin(GPIOA,GPIO_PIN_12,GPIO_PIN_RESET);
////    }
////    	if (rx_data[0] == '6') // ??????????? 0
////    {
////       movie_flag = 6;
////			//HAL_GPIO_WritePin(GPIOA,GPIO_PIN_12,GPIO_PIN_RESET);
////    }
////    	if (rx_data[0] == '7') // ??????????? 0
////    {
////       movie_flag = 7;
////			//HAL_GPIO_WritePin(GPIOA,GPIO_PIN_12,GPIO_PIN_RESET);
////    }
////    	if (rx_data[0] == '8') // ??????????? 0
////    {
////       movie_flag = 8;
////			//HAL_GPIO_WritePin(GPIOA,GPIO_PIN_12,GPIO_PIN_RESET);
////    }
////    	if (rx_data[0] == '9') // ??????????? 0
////    {
////       movie_flag = 9;
////			//HAL_GPIO_WritePin(GPIOA,GPIO_PIN_12,GPIO_PIN_RESET);
////    }
////    HAL_UART_Receive_IT(&huart3, (uint8_t*)rx_data, sizeof(rx_data)); // ???? UART ????
////  }
////  return;
//}
/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
