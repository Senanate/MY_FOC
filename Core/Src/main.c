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
#include "adc.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "foc.h"
#include "as5600.h"
#include "InlineCurrentSense.h"
#include "serial.h"
#include "SEGGER_RTT.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  float   ch[5];    /* VOFA+ JustFloat 5 通道（力矩环: Id, Iq, target_iq, Iu, Iv；速度环: Id, Iq, Iu, Iv, vel） */
  uint8_t tail[4];  /* 固定帧尾 0x00, 0x00, 0x80, 0x7F */
} RttJustFloatFrame_t;

typedef char rtt_frame_size_assert[(sizeof(RttJustFloatFrame_t) == 24U) ? 1 : -1];
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define FOC_MODE_VELOCITY  0U  /**< 速度 PI 闭环 + 开环 Id/Iq 校验模式 */
#define FOC_MODE_TORQUE    1U  /**< 电流力矩 PI 闭环模式 (Id = 0, Iq = g_target_iq) */
#define FOC_RUN_MODE       FOC_MODE_TORQUE
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint16_t          g_raw_angle  = 0;         /**< 原始角度 0 ~ 4095（供 Keil Watch 观察） */
volatile float             g_angle_deg  = 0.0f;      /**< 单圈机械角度 0 ~ 360° */
volatile float             g_angle_rad  = 0.0f;      /**< 多圈累计机械角度 (rad) */
volatile uint8_t           g_mag_status = 0;         /**< 磁铁状态 0x0B（正常为 0x20） */
volatile HAL_StatusTypeDef g_i2c_ret    = HAL_OK;    /**< I2C 读取返回值（0=HAL_OK） */
volatile float             g_target_vel = 15.0f;      /**< 目标机械角速度 (rad/s，约 48 RPM)，可直接改初值或在 Keil Watch 在线修改 */
volatile float             g_vel_rad    = 0.0f;      /**< 实测滤波后机械角速度 (rad/s) */
volatile HAL_StatusTypeDef g_align_ret  = HAL_ERROR; /**< 上电校准状态（0=HAL_OK） */
InlineCurrentSense_t       g_current    = {0};       /**< 两相原始 ADC 与三相电流 (A) */
volatile HAL_StatusTypeDef g_cs_ret     = HAL_ERROR; /**< ADC 电流采样返回值（0=HAL_OK） */
volatile float             g_target_id  = 0.0f;      /**< 目标 d 轴电流 Id (A)：代码写死初值（测大电流/解耦可直接改如 0.2f~0.4f，平时保持 0） */
volatile float             g_target_iq  = 0.0f;      /**< 目标 q 轴力矩电流 Iq (A)：由 VOFA+ 通过 RTT 在线控制，上电默认 0A 保安全 */
volatile float             g_id_amp     = 0.0f;      /**< 实测 d 轴电流 Id (A)，力矩环下跟踪 g_target_id */
volatile float             g_iq_amp     = 0.0f;      /**< 实测 q 轴电流 Iq (A)，力矩环下跟踪 g_target_iq */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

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
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  SEGGER_RTT_Init();

  /* 先启动 TIM2 PWM（零相电压，TIM2_CH4 已开始 25 kHz 触发 ADC），同时保持 DRV_EN 为低电平（无电流） */
  HAL_TIM_Base_Start(&htim3);                      /* 启动 TIM3 (1 us 计数) 用于 1 kHz 控制定时 */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);        /* 启动三相 SVPWM 输出 */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  set_phase_voltage(0.0f, 0.0f, 0.0f);             /* 保持 50% 对称零电压，使能 DRV8313 瞬间无冲击 */

  /* 在 DRV_EN 拉低、TIM2_TRGO 真实硬件触发链路下完成 ADC 自校准与 128 拍 0A 零偏标定 */
  float off_w = 0.0f;
  float off_v = 0.0f;
  g_cs_ret = inline_current_sense_init(&off_w, &off_v);
  printf("cs_init ret:%d off_w:%.1f off_v:%.1f\r\n", (int)g_cs_ret, off_w, off_v);

  HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_SET); /* 使能电机驱动芯片 */

  g_i2c_ret = as5600_init();                       /* 初始化 AS5600 多圈计数参考位置 */
  as5600_read_status((uint8_t *)&g_mag_status);
  if (g_i2c_ret == HAL_OK)
  {
    g_align_ret = foc_align_sensor();              /* 上电自动校准编码器方向与电角度零偏 */
  }
  if (g_align_ret != HAL_OK)
  {
    /* 校准或编码器初始化失败时关闭驱动使能，避免失控 */
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
  }

  /* 丢弃电角度校准期间累计的电流中断样本，避免主循环首拍混入校准电流 */
  (void)inline_current_sense_read(&g_current);
  uint16_t last_us     = __HAL_TIM_GET_COUNTER(&htim3); /* 校准结束后再取起始时间戳，避免首拍 dt 异常 */
  uint16_t rtt_cnt     = 0;                        /* RTT 二进制波形输出分频计数（2 ms = 500 Hz） */
  uint16_t led_cnt     = 0;                        /* LED 心跳与磁铁状态刷新计数（500 ms = 2 Hz） */
  uint8_t  i2c_err_cnt = 0;                        /* 连续 I2C 通信失败计数，用于掉线断电保护 */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint16_t now_us = __HAL_TIM_GET_COUNTER(&htim3);
    uint16_t dt_us  = (uint16_t)(now_us - last_us);
    if (dt_us >= 1000U) /* 每 1 ms (1 kHz) 执行一次 FOC 控制循环 */
    {
      uint16_t raw     = 0;
      float    rad     = 0.0f;
      float    cmd_val = 0.0f;
      last_us = now_us;

      /* 非阻塞读取 RTT 下行指令（不回发文本，避免打断 500 Hz JustFloat 二进制流） */
#if (FOC_RUN_MODE == FOC_MODE_TORQUE)
      if (rtt_cmd_poll(&cmd_val, RTT_TARGET_IQ_MAX))
      {
        g_target_iq = cmd_val;
      }
#else
      if (rtt_cmd_poll(&cmd_val, RTT_TARGET_VEL_MAX))
      {
        g_target_vel = cmd_val;
      }
#endif

      /* 先排空上一拍旧电流累加器，再读 AS5600（耗时 ~0.45 ms），紧接着取走这 0.45 ms 窗口内的
       * ~11 拍硬件同步采样均值，使电流与电角度采样中心时刻重合（消除 ~0.75 ms 时间错位） */
      (void)inline_current_sense_read(&g_current);
      g_i2c_ret = as5600_get_angle(&rad, &raw);
      g_cs_ret  = inline_current_sense_read(&g_current);
      if (g_i2c_ret == HAL_OK)
      {
        i2c_err_cnt = 0;
        g_raw_angle = raw;
        g_angle_deg = (float)raw * (360.0f / AS5600_CPR);
        g_angle_rad = rad;

        if (g_align_ret == HAL_OK)
        {
          float dt_s = (float)dt_us * 1e-6f;
#if (FOC_RUN_MODE == FOC_MODE_TORQUE)
          /* 阶段 2：Id = g_target_id（代码设定）、Iq = g_target_iq（VOFA+ 在线控制）双路电流 PI 闭环 */
          if (g_cs_ret == HAL_OK)
          {
            float id = 0.0f;
            float iq = 0.0f;
            foc_current_control(g_target_id, g_target_iq, g_current.iu, g_current.iv, g_current.iw, rad, dt_s, &id, &iq);
            g_id_amp = id;
            g_iq_amp = iq;
          }
#else
          /* 阶段 1：速度 PI 闭环运行 + 开环计算 Id/Iq 校验极性与正交性 */
          g_vel_rad = foc_velocity_control(g_target_vel, rad, dt_s);
          if (g_cs_ret == HAL_OK)
          {
            float id = 0.0f;
            float iq = 0.0f;
            foc_clarke_park(g_current.iu, g_current.iv, g_current.iw, rad, &id, &iq);
            g_id_amp = id;
            g_iq_amp = iq;
          }
#endif
        }
      }
      else if (++i2c_err_cnt >= 20U)
      {
        /* 连续 20 ms 读不到编码器时切断相电压并清零控制器积分，防止失控与恢复猛冲 */
        set_phase_voltage(0.0f, 0.0f, 0.0f);
        foc_velocity_reset();
        foc_current_reset();
      }

      if (++rtt_cnt >= 2U) /* 每 2 ms (500 Hz) 发送 VOFA+ JustFloat 二进制帧，耗时约 3 us */
      {
        rtt_cnt = 0;
        RttJustFloatFrame_t frame = {
#if (FOC_RUN_MODE == FOC_MODE_TORQUE)
          { g_id_amp, g_iq_amp, g_target_iq, g_current.iu, g_current.iv },
#else
          { g_id_amp, g_iq_amp, g_current.iu, g_current.iv, g_vel_rad },
#endif
          { 0x00U, 0x00U, 0x80U, 0x7FU }
        };
        SEGGER_RTT_Write(0, &frame, sizeof(frame));
      }

      if (++led_cnt >= 500U) /* 每 0.5 s 翻转 LED0 作为运行心跳，并刷新磁铁状态 */
      {
        led_cnt = 0;
        HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
        as5600_read_status((uint8_t *)&g_mag_status);
      }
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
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
#ifdef USE_FULL_ASSERT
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
