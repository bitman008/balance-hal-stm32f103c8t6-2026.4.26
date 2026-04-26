/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "i2c.h"
#include "IIC.h"
#include "mpu6050.h"
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"
#include "oled.h"
#include <stdio.h> // 支持 sprintf 函数
#include "sr04.h"
#include "MOTOR.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

float Pitch, Roll, Yaw; // 定义用来接数据的变量
volatile uint8_t dmp_ready_flag = 0; // 定义全局标志位
uint8_t display_buf[32]; //定义用于屏幕显示的字符串缓存数组
extern float distance; // 定义超声波检查距离的变量

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

void Set_Motor_PWM(int moto1, int moto2); // 提前声明电机控制函数
int my_abs(int value);                    // 提前声明绝对值函数
int Vertical_PID_Control(float Current_Angle); // 提前声明 PID 函数

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */



/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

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
  MX_TIM1_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

    // 1. 释放 PB3 和 PB4,让它们可以作为普通 IO 模拟 IIC
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_AFIO_REMAP_SWJ_NOJTAG();

    OLED_Init();
    OLED_Clear();
    
    // 2. 测试第一步：基础 I2C 通信
    uint8_t res = MPU_Init();
    if(res == 0) {
        OLED_ShowString(0, 0, "MPU Init OK!  ", 16);
    } else {
        // 如果基础通信失败，打印出错误码
        sprintf((char *)display_buf, "MPU Fail: %d  ", res);
        OLED_ShowString(0, 0, display_buf, 16);
        while(1) HAL_Delay(100); // 卡死在这里，不往下跑了
    }
    
    HAL_Delay(500); // 稍微等一下让人看清屏幕

    // 3. 测试第二步：加载 DMP 固件
    while(mpu_dmp_init() != 0) {
        OLED_ShowString(0, 2, "DMP Error!    ", 16);
        HAL_Delay(500);
    }
    OLED_ShowString(0, 2, "DMP Success!  ", 16); 
    HAL_Delay(500);
    OLED_Clear(); // 成功后清屏，准备显示角度


      //4. 启动电机控制的 PWM 通道
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    Load(-1000,1000);


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
 {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  
    HAL_Delay(10);
    mpu_dmp_get_data(&Pitch,&Roll,&Yaw);
    
    // (这里保留你原来的 OLED 显示代码)
    sprintf((char *)display_buf,"roll:%.2f   ",Roll);
    OLED_ShowString(0,2,display_buf,16);
    GET_Distance();
    sprintf((char *)display_buf,"distance:%.2f   ",distance);
    OLED_ShowString(0,4,display_buf,16);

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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

// --- 平衡车 PID 参数定义 ---
float Kp = 150.0;  // 比例系数 (P) - 决定恢复直立的力度
float Kd = 1.5;    // 微分系数 (D) - 决定抵抗震荡的阻尼力
float Target_Angle = 1.5; // 机械中值 - 小车能完美平衡在手上的真实物理角度（绝大多数不是绝对的0度）

float Last_Roll = 0.0; // 记录上一次的 Roll 角度，用于近似计算角速度

// 直立环 PD 控制器
// 参数：当前的倾角 (传入 Roll)
// 返回值：计算出的电机 PWM 值
int Vertical_PID_Control(float Current_Angle) 
{
    float Angle_Error;
    float Gyro_Rate;
    int PWM_Output;

    // 1. 计算角度偏差 (当前角度 - 目标平衡角度)
    Angle_Error = Current_Angle - Target_Angle;

    // 2. 近似计算角速度 (当前角度 - 上次角度)
    Gyro_Rate = Current_Angle - Last_Roll;
    Last_Roll = Current_Angle;

    // 3. PD 核心公式：P乘以偏差 + D乘以角速度
    PWM_Output = (Kp * Angle_Error) + (Kd * Gyro_Rate);

    return PWM_Output;
}

// ... 这里保留你原来的 Set_Motor_PWM 函数 ...
// int my_abs(int value) { ... }
// void Set_Motor_PWM(int moto1, int moto2) { ... }


// 限制 PWM 最大值，防止电机暴走 (根据你的 ARR=7199 设定)
#define PWM_MAX 7000 
#define PWM_MIN -7000

// 绝对值函数
int my_abs(int value) {
    return value >= 0 ? value : -value;
}

// 电机控制函数
// moto1: 左电机 PWM，正数前进，负数后退
// moto2: 右电机 PWM，正数前进，负数后退
void Set_Motor_PWM(int moto1, int moto2)
{
    // 1. 限制 PWM 幅值
    if(moto1 > PWM_MAX) moto1 = PWM_MAX;
    if(moto1 < PWM_MIN) moto1 = PWM_MIN;
    if(moto2 > PWM_MAX) moto2 = PWM_MAX;
    if(moto2 < PWM_MIN) moto2 = PWM_MIN;

    // 2. 控制左电机 (根据你的引脚，假设 PB14/PB15 控制左边)
    if(moto1 > 0) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
    } else if (moto1 < 0) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);
    } else { // 刹车
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
    }
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, my_abs(moto1)); // PA8 输出 PWM

    // 3. 控制右电机 (假设 PB12/PB13 控制右边)
    if(moto2 > 0) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
    } else if(moto2 < 0) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
    } else { // 刹车
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
    }
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, my_abs(moto2)); // PA11 输出 PWM
}

/* USER CODE END 4 */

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
