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
#include <stdio.h>
#include <string.h>
#include "bsp.h"
#include "config.h"
#include "control.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 板上的 LED / 按键没有在 CubeMX 里起标签，这里按实际接线固定。
 * 默认接法（最常见、也是和现在 .ioc 一致的）：
 *   LED ：PA0 -- 220Ω~1kΩ -- LED 阳极，LED 阴极 -- GND   （PA0 输出高电平点亮）
 *   KEY ：PB0 -- 轻触开关 -- GND                        （芯片内部上拉，按下为低，不用外接电阻）
 * 接反了不用改逻辑，只改下面两个 0/1：
 *   LED_ACTIVE_LOW = 1 表示 3.3V -- LED -- 电阻 -- PA0（低电平亮）
 *   KEY_ACTIVE_LOW = 0 表示按键接 3.3V，且 .ioc 里 PB0 要改成下拉输入
 * 判断方法：上电后短按一次，如果 LCD 常亮时反而是灭的，就把 LED_ACTIVE_LOW 取反。 */
#define LED_PIN         GPIO_PIN_0
#define LED_PORT        GPIOA
#define KEY_PIN         GPIO_PIN_0
#define KEY_PORT        GPIOB

#define LED_ACTIVE_LOW  0
#define KEY_ACTIVE_LOW  1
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
/* printf 重定向到 USART1。走 bsp_debug_putc()：和协议帧共用同一个发送队列，
 * 既不会阻塞控制节拍，也不会把状态帧切碎。 */
/* 用途：printf 的底层输出，转到串口调试口 */
int __io_putchar(int ch)
{
    bsp_debug_putc((char)ch);
    return ch;
}

/* T0 要求串口自检信息里写明复位原因 */
/* 用途：把复位原因翻译成可读字符串 */
static const char *reset_cause_str(void)
{
    static char buf[48];

    buf[0] = '\0';
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST))  strcat(buf, "PIN ");
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST))  strcat(buf, "POR ");
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST))  strcat(buf, "SOFT ");
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) strcat(buf, "IWDG ");
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)) strcat(buf, "WWDG ");
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST)) strcat(buf, "LPWR ");
    if (buf[0] == '\0') strcpy(buf, "UNKNOWN");

    __HAL_RCC_CLEAR_RESET_FLAGS();
    return buf;
}

/* 用途：按极性写 LED 引脚 */
static void led_write(bool on)
{
    GPIO_PinState s = LED_ACTIVE_LOW ? (on ? GPIO_PIN_RESET : GPIO_PIN_SET)
                                     : (on ? GPIO_PIN_SET   : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, s);
}

/* 用途：读按键电平，按下返回 true */
static bool key_down(void)
{
    GPIO_PinState s = HAL_GPIO_ReadPin(KEY_PORT, KEY_PIN);
    return KEY_ACTIVE_LOW ? (s == GPIO_PIN_RESET) : (s == GPIO_PIN_SET);
}

/* 用途：上电自检：打印时钟、复位原因、引脚与传感器配置 */
static void boot_selfcheck(void)
{
    printf("\r\n=== robot_arm boot ===\r\n");
    printf("project : cvir-ec-round2  robot_arm\r\n");
    printf("sysclk  : %lu Hz   apb1: %lu Hz\r\n",
           (unsigned long)HAL_RCC_GetHCLKFreq(),
           (unsigned long)HAL_RCC_GetPCLK1Freq());
    printf("reset   : %s\r\n", reset_cause_str());
    printf("led     : 1Hz blink, key toggles steady\r\n");
    printf("servo   : TIM2 CH1-4 (PA15/PB3/PA2/PA3) 50Hz\r\n");
    printf("sensor  : MPU6050 0x68 on I2C1 (PB6/PB7)\r\n");
    fflush(stdout);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
/* 用途：上电初始化 + 主循环：节拍、链路、按键、LED */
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
  bsp_init();        /* 起四路 PWM */
  ctrl_init();       /* 初始化 + 上电自动定零（底座把当前姿态当作 0°，见 BASE_AUTOZERO_BOOT） */
  boot_selfcheck();

  uint32_t tick      = HAL_GetTick();
  uint32_t led_tick  = tick;
  uint8_t  led_steady = 0;      /* 0 = 1Hz 闪，1 = 常亮 */
  bool     key_last  = false;
  bool     key_long  = false;
  uint32_t key_start = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();

    /* 1ms 节拍：插补 + 底座闭环 + 40Hz 上报都在里面 */
    if (now != tick) {
        tick = now;
        ctrl_tick_1ms();
    }

    /* 把状态帧推给两条链路：USB CDC 和 CH340 串口兜底 */
    bsp_link_poll();

    /* 按键：短按切 LED 闪/常亮（T0）；长按 1.2s 循环切状态（T6）
     *   MANUAL -> AUTO -> HOMING -> MANUAL
     *   FAULT 不参与循环（安全态只能由故障事件进入），在故障态长按 = 清除故障 */
    {
        bool key = key_down();

        if (key && !key_last) {
            key_last  = true;
            key_long  = false;
            key_start = now;
        } else if (key && key_last && !key_long &&
                   (uint32_t)(now - key_start) >= 1200u) {
            key_long = true;
            switch (ctrl_state()) {
            case CTRL_FAULT:
                ctrl_cmd_mode(MODE_CLEAR);
                printf("mode: clear fault -> manual\r\n");
                break;
            case CTRL_MANUAL:
                ctrl_cmd_mode(MODE_AUTO);
                printf("mode: auto\r\n");
                break;
            case CTRL_AUTO:
                ctrl_cmd_mode(MODE_HOMING);
                printf("mode: homing\r\n");
                break;
            default:                                  /* HOMING -> MANUAL */
                ctrl_cmd_mode(MODE_MANUAL);
                printf("mode: manual\r\n");
                break;
            }
        } else if (!key && key_last) {
            key_last = false;
            if (!key_long && (uint32_t)(now - key_start) >= 30u) {   /* 短按，30ms 防抖 */
                led_steady = !led_steady;
                led_write(led_steady);
                printf("LED mode: %s\r\n", led_steady ? "steady" : "blink");
            }
        }
    }

    /* LED：1Hz 闪（500ms 翻转一次），常亮模式下保持点亮 */
    if (!led_steady && (now - led_tick >= 500u)) {
        led_tick = now;
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
    }

    /* 这个右括号必须留在 USER CODE 3 里面：CubeMX 重新生成时只保留这里面的内容 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
/* 用途：配置 72MHz 系统时钟（HSE × PLL） */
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
/* 用途：错误死循环，出错时关中断停住 */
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
/* 用途：断言失败回调，交给 Error_Handler */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameter value: file %s line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
