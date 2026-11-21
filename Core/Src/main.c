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
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include<stdio.h>
#include<math.h>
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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#include <stdio.h>

// 定义 4 个关节的当前角度和目标角度（单位：0.1度）
// 比如 900 代表 90.0 度
int16_t q_act[4] = {900, 900, 900, 900}; // 实际角度
int16_t q_tgt[4] = {900, 900, 900, 900}; // 目标角度
int16_t pitch_val = 0;                   // 俯仰角（没接传感器先填0）
uint8_t status_val = 0x00;               // 状态位（手动模式）

// 任务书标准的 CRC8 算法
uint8_t crc8(const uint8_t *buf, uint32_t len) {
    uint8_t crc = 0x00;
    while (len--) {
        crc ^= *buf++;
        for (int i = 0; i < 8; i++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}
int __io_putchar(int ch) {
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xFFFF);
    return ch;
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
  MX_TIM2_Init();
  MX_USB_DEVICE_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
 
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* USER CODE BEGIN 3 */

// // --- 1. 控制真实机械臂动起来 ---
// static int current_angle = 1000; 
// static int target_angle = 2000;  
// static uint32_t move_tick = 0;

// if (HAL_GetTick() - move_tick >= 20) {
//     move_tick = HAL_GetTick();
    
//     if (current_angle != target_angle) {
//         if (target_angle > current_angle) current_angle += 5;
//         else current_angle -= 5;
        
//         if (target_angle > 1500 && current_angle > target_angle) current_angle = target_angle;
//         if (target_angle < 1500 && current_angle < target_angle) current_angle = target_angle;
        
//         // 真机械臂动
//         __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, current_angle);
//         __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, current_angle);
//         __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, current_angle);
        
//         // --- 核心联动：把当前角度同步给上位机数据包 ---
//         // 因为 1000 对应 0度，2000 对应 180度（或者根据你的标定），我们需要转换一下。
//         // 如果协议里 900 是 90度，那我们需要把脉宽转成角度值：
//         int16_t angle_deg = (current_angle - 500) * 180 / 2000 * 10; // 把 500~2500 映射到 0~1800(0.1度)
        
//         // 因为现在 3 个轴同步，所以 q_act 都填一样的值
//         q_act[0] = angle_deg;
//         q_act[1] = angle_deg;
//         q_act[2] = angle_deg;
//     }
// }

// // --- 2. 定时切换目标（每 3 秒来回一次） ---
// static uint32_t state_tick = 0;
// if (HAL_GetTick() - state_tick >= 3000) {
//     state_tick = HAL_GetTick();
//     if (target_angle == 2000) target_angle = 1000;
//     else target_angle = 2000;
// }

// // --- 3. 定时发送状态给上位机（20Hz） ---
// static uint32_t proto_tick = 0;
// if (HAL_GetTick() - proto_tick >= 50) {
//     proto_tick = HAL_GetTick();
//     Send_Status_Frame(); // 把刚才算好的 q_act 发给电脑
// }

// 假设这是你测试出的刹车点（如果你不知道，先填 1500 试试）
#define SERVO_STOP_US 1500 
#define KP 3.0f        // 比例系数，太大容易摇摆，太小转不动

static uint32_t mpu_tick = 0;
static float current_yaw = 0.0f;
static float gyro_z_bias = 0.0f;
static uint8_t is_calibrated = 0;
static uint32_t calib_start = 0;
static float error = 0.0f; // 必须在外面声明

// === 1. 前2秒校准 ===
if (is_calibrated == 0) {
    if (calib_start == 0) { calib_start = HAL_GetTick(); printf("Calibrating...\r\n"); }
    static int32_t sum_z = 0; static uint16_t count = 0;
    uint8_t gyro_data[2];
    HAL_I2C_Mem_Read(&hi2c1, 0xD0, 0x47, 1, gyro_data, 2, 100);
    sum_z += (int16_t)((gyro_data[0] << 8) | gyro_data[1]); count++;
    
    if (HAL_GetTick() - calib_start >= 2000) {
        gyro_z_bias = (float)sum_z / count; is_calibrated = 1;
        printf("Done!\r\n");
    }
    continue; // 抄他的，跳过控制
}

// === 2. 积分 + wrap180（抄同学的防绕圈神器） ===
if (HAL_GetTick() - mpu_tick >= 20) {
    mpu_tick = HAL_GetTick();
    uint8_t gyro_data[2];
    HAL_I2C_Mem_Read(&hi2c1, 0xD0, 0x47, 1, gyro_data, 2, 100); 
    float gyro_z_dps = ((int16_t)((gyro_data[0] << 8) | gyro_data[1]) - gyro_z_bias) / 131.0f;
    
    if (gyro_z_dps > -1.0f && gyro_z_dps < 1.0f) gyro_z_dps = 0; // 过滤微抖
    current_yaw += gyro_z_dps * 0.02f; 
    
    // 抄同学的 wrap180
    while (current_yaw > 180.0f) current_yaw -= 360.0f;
    while (current_yaw < -180.0f) current_yaw += 360.0f;
}

// === 3. 闭环控制（抄同学的 前馈+P控制，简化版） ===
static uint32_t control_tick = 0;
if (HAL_GetTick() - control_tick >= 20) {
    control_tick = HAL_GetTick();
    
    float target_yaw = 90.0f;
    error = target_yaw - current_yaw;
    // 误差也要 wrap180
    while (error > 180.0f) error -= 360.0f;
    while (error < -180.0f) error += 360.0f;

    // 死区：误差在 5 度以内，就认为到了
    if (error > -5.0f && error < 5.0f) {
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, SERVO_STOP_US); 
    } 
    else {
        // 比例控制 (抄同学的 Kp * 误差)
        float u = error * KP;
        if (u > 400.0f) u = 400.0f;   // 限幅
        if (u < -400.0f) u = -400.0f;
        
        int out_pwm = (int)(SERVO_STOP_US + u);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, out_pwm); 
    }
}

// 打印
static uint32_t print_tick = 0;
if (HAL_GetTick() - print_tick >= 500) {
    print_tick = HAL_GetTick();
    printf("Yaw: %.1f | Err: %.1f\r\n", current_yaw, error);
}
  /* USER CODE END 3 */
}
}
/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */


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
