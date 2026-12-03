/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "encoder_motor.h"
#include "motor_porting.h"
#include "bt_port.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 上电自启动相关的宏统一放在下面的 "USER CODE BEGIN 0" 区，
 * 和 MOTOR_BOOT_MODE / MOTOR_BOOT_RPS 放在一起，改的时候只看一处。 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_NVIC_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* motor_init() / motors[] 等四路电机接口在 motor_porting.h 中声明 */

/* ==================== 上电直驱模式（不依赖蓝牙） ====================
 * MOTOR_BOOT_MODE 取值：
 *   0 = 上电静止，等蓝牙指令（11-27 之后的行为）
 *   1 = 开环直驱：完全不经过编码器和 PID，四路固定占空比持续输出
 *       -> 能转 = 驱动芯片、电机供电、PWM 通道都是好的，问题在蓝牙/编码器
 *       -> 不转 = 电机侧硬件问题，和固件、蓝牙都无关
 *   2 = 闭环直驱：走完整 PID，四路跟踪 BT_START_RPS（2.0 r/s）
 *       -> 能稳在 2 r/s = 编码器反馈也是好的，整条链通
 *       -> 飞车/不转 = 编码器方向或接线有问题
 *
 * 注意：模式 1 会停掉 TIM6 的 50ms 控制节拍，此时蓝牙指令只改设定值、
 *       不会真正输出 PWM。要恢复蓝牙控制就把这个宏改回 0。
 * ==================================================================== */
#ifndef MOTOR_BOOT_MODE
#define MOTOR_BOOT_MODE        2      /* 2 = 上电自启动，走闭环 PID 低速运转 */
#endif

/* ===== 模式 2 的转速（推荐方式）=====
 * 上电后四路自动跟踪这个目标速度，不依赖蓝牙。
 * 0.2 r/s = 输出轴 12 转/分（5 秒一圈），属于"蠕行"级别。
 *
 * 【为什么不能再低】测速分辨率 = 1 计数 / (T * ticks_per_circle)
 *   = 1 / (0.05 * 1040) = 0.019 rps（T=50ms 时）
 * 0.2 r/s 对应 10.4 个计数，是分辨率的 10 倍，PID 有可用的误差梯度。
 * 再往下 0.05 r/s 只剩 2.6 个计数，又会退化成"在几格之间跳"。
 * 想更慢只能提高编码器线数或改用 M/T 法测速，单靠调参数无解。
 *
 * 想快点：0.3 ~ 1.0（上限受 MOTOR_MG310_RPS_LIMIT = 12.0 约束）
 * 运行中仍可用蓝牙 '0' 停车、'S0.3' 改速。
 * 注意这里和 bt_port.h 的 BT_START_RPS(0.5) 是两个独立场景：
 * 本宏是"上电自动"，BT_START_RPS 是"手动发 1 启动"。
 */
#define MOTOR_BOOT_RPS         0.2f

/* ===== 模式 1 的固定占空比百分比（直接把 PWM 压下来）=====
 * 只对 MOTOR_BOOT_MODE == 1 有效：完全不经过编码器和 PID，
 * 四路按这个占空比持续输出。"给多少电就转多快"，最直接。
 * 原来 40 偏快，这里给 15；想更慢就降，8~10 以下可能推不动。
 * 注意：开环模式下 TIM6 会被停掉，蓝牙只能改设定值、不能再控制 PWM。
 */
#define MOTOR_BOOT_DUTY        15

#if MOTOR_BOOT_MODE == 1
/**
 * @brief 开环直驱：四路固定占空比，不经 PID
 * @note  必须先停掉 50ms 控制节拍。否则 enabled==0 时 PID 每 50ms 会把 PWM
 *        清回 0，这里设的占空比几十毫秒内就被覆盖，现象和"硬件坏了"一模一样。
 */
static void motor_boot_drive_openloop(void)
{
    int i;

    HAL_TIM_Base_Stop_IT(&htim6);       /* 让 PID 彻底退出，PWM 由这里独占 */

    for (i = 0; i < MOTOR_COUNT; ++i) {
        motors[i]->set_pulse(motors[i], MOTOR_BOOT_DUTY);
    }

    printf("[BOOT] open-loop drive %d%% on M1~M4, PID disabled\r\n", MOTOR_BOOT_DUTY);
}
#elif MOTOR_BOOT_MODE == 2
/**
 * @brief 闭环直驱：走完整 PID，上电自动跟踪 MOTOR_BOOT_RPS
 */
static void motor_boot_drive_closedloop(void)
{
    motor_set_speed_all(MOTOR_BOOT_RPS);
    printf("[BOOT] auto start, closed-loop %.2f r/s on M1~M4\r\n", MOTOR_BOOT_RPS);
}
#endif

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
  MX_TIM1_Init();   /* M1/M2 PWM : PE13 PE14 PE9 PE11 */
  MX_TIM2_Init();   /* M2 编码器 : PA15 / PB3 */
  MX_TIM3_Init();   /* M3 编码器 : PB4  / PB5 */
  MX_TIM4_Init();   /* M4 编码器 : PB6  / PB7 */
  MX_TIM5_Init();   /* M1 编码器 : PA0  / PA1 */
  MX_TIM6_Init();   /* 50ms 控制节拍 */
  MX_TIM9_Init();   /* M3 PWM    : PE5 / PE6 */
  MX_TIM10_Init();  /* M4 IN2 PWM: PB8 */
  MX_TIM11_Init();  /* M4 IN1 PWM: PB9 */

  /* Initialize interrupts */
  MX_NVIC_Init();
  /* USER CODE BEGIN 2 */

    /* 电机初始化  ！！注意：电机型号、减速比、PID 参数都在 motor_porting.c 的 motor_init() 里 ！！ */
    motor_init();

    /* 蓝牙模块（USART2，PD5=TX / PD6=RX）初始化，必须在 MX_GPIO_Init 和 motor_init 之后 */
    bt_init();

    /* 上电默认静止：设定值清零、PWM 全关，等蓝牙指令再动 */
    motor_stop_all();

    printf("\r\n=== 4x MG310 ready, FW built %s %s ===\r\n", __DATE__, __TIME__);
    printf("BT cmd: '1' -> start %.2f r/s   '0' -> stop\r\n", BT_START_RPS);

    /* 上电直驱：不等蓝牙指令，按 MOTOR_BOOT_MODE 决定是否立刻驱动 */
#if MOTOR_BOOT_MODE == 1
    motor_boot_drive_openloop();
#elif MOTOR_BOOT_MODE == 2
    motor_boot_drive_closedloop();
#endif

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    {
        uint32_t last_print = 0;

        while (1) {
            /* 处理手机端发来的蓝牙指令（非阻塞，中断收字节 + 主循环解析） */
            bt_task();

            /* 每 200ms 往调试串口(USART1)打一行状态，不影响蓝牙口
             * 带上 PWM 百分比：低速蠕行时 rps 只有 0.2，光看转速判断不出
             * "是 PID 在正常微调"还是"已经顶到限幅在硬撑"，看占空比一眼就清楚。
             * 0.2 r/s 正常应稳定在 1%~3%，若一直是 0 或一直是 100 就是有问题。 */
            if (HAL_GetTick() - last_print >= 200) {
                last_print = HAL_GetTick();
                printf("set:%.2f | M1:%.2f(%3.0f%%) M2:%.2f(%3.0f%%) M3:%.2f(%3.0f%%) M4:%.2f(%3.0f%%)\r\n",
                       motor1.pid_controller.set_point,
                       motor1.rps, motor1.current_pulse, motor2.rps, motor2.current_pulse,
                       motor3.rps, motor3.current_pulse, motor4.rps, motor4.current_pulse);
            }

            /* 堵转 / 编码器失效提示：中断里只置位，这里打印一次后清掉。
             * 出现这一行说明某一路"给了电却不转"，已自动停机，不是 PID 参数问题，
             * 优先查编码器 A/B 相线、码盘插头、轮子是否被卡。 */
            {
                uint8_t f = (uint8_t)(motor_stall_flag[0] | motor_stall_flag[1] |
                                      motor_stall_flag[2] | motor_stall_flag[3]);
                if (f) {
                    for (int i = 0; i < MOTOR_COUNT; ++i) {
                        if (motor_stall_flag[i]) {
                            printf("[FAULT] M%d stall or encoder lost -> stopped\r\n", i + 1);
                            motor_stall_flag[i] = 0;
                        }
                    }
                }
            }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
        }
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enables the Clock Security System
  */
  HAL_RCC_EnableCSS();
}

/**
  * @brief NVIC Configuration.
  * @retval None
  */
static void MX_NVIC_Init(void)
{
  /* TIM6_DAC_IRQn interrupt configuration : 50ms 控制节拍 */
  HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM14 interrupt took place, inside
  *         HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  *         a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM14) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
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
    while (1) {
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
