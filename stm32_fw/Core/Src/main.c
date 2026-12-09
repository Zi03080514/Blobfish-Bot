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
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include "encoder.h"
#include "wheel_speed.h"
#include "battery.h"
#include "serial_app.h"
#include "serial_motion_config.h"
#include "lsm6dsox_lite.h"
#include "dma.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Bench only: 0 = normal firmware; 1 = timed positive-PWM direction test.
 * Suspend neither CPU nor SysTick during the test. Reset repeats the sequence. */
#ifndef MOTOR_DIRECTION_TEST
#define MOTOR_DIRECTION_TEST 0U
#endif
#define MOTOR_DIRECTION_TEST_PWM 15
#if MOTOR_DIRECTION_TEST != 0U && MOTOR_DIRECTION_TEST != 1U
#error MOTOR_DIRECTION_TEST must be 0 or 1
#endif
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

static encoder_t s_encoder_left;
static encoder_t s_encoder_right;
static lsm6dsox_t s_imu;

volatile int32_t cal_left_counts = 0;
volatile int32_t cal_right_counts = 0;
/* Test stages: 0=normal, 1=wait, 2=left, 3=wait, 4=right, 5=complete. */
volatile uint32_t motor_direction_test_stage = 0;
volatile int32_t motor_direction_left_delta = 0;
volatile int32_t motor_direction_right_delta = 0;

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
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM10_Init();
  MX_USART6_UART_Init();
  MX_ADC1_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
    battery_init(&hadc1);
    if (lsm6dsox_init(&s_imu, &hspi1, IMU_CS_GPIO_Port, IMU_CS_Pin)) {
        (void)lsm6dsox_calibrate_gyro_z(&s_imu, 200U);
    }
    encoder_init(&s_encoder_left, &htim1);
    encoder_init(&s_encoder_right, &htim4);
    encoder_set_wheel_parameters(&s_encoder_left, LEFT_WHEEL_DIAMETER_M, LEFT_COUNTS_PER_WHEEL_REV);
    encoder_set_wheel_parameters(&s_encoder_right, RIGHT_WHEEL_DIAMETER_M,
                                 RIGHT_COUNTS_PER_WHEEL_REV);

    if ((encoder_start(&s_encoder_left) != HAL_OK) || (encoder_start(&s_encoder_right) != HAL_OK) ||
        (HAL_TIM_Base_Start_IT(&htim10) != HAL_OK)) {
        Error_Handler();
    }

    motor_init_pwm();
    wheel_speed_init(&s_encoder_left, &s_encoder_right);
    wheel_speed_set_target(0, 0);
#if MOTOR_DIRECTION_TEST
    /* Run once at boot, before starting serial service. TIM10 continues
     * sampling encoders but skips PI, so it cannot overwrite these PWM values.
     * Delays run only in main; interrupts and SysTick remain enabled. */
    motor_run(0, 0);
    motor_direction_test_stage = 1U;
    HAL_Delay(2000U);
    int32_t left_before = cal_left_counts;
    motor_direction_test_stage = 2U;
    motor_run(MOTOR_DIRECTION_TEST_PWM, 0);
    HAL_Delay(1000U);
    motor_run(0, 0);
    motor_direction_left_delta = cal_left_counts - left_before;
    motor_direction_test_stage = 3U;
    HAL_Delay(2000U);
    int32_t right_before = cal_right_counts;
    motor_direction_test_stage = 4U;
    motor_run(0, MOTOR_DIRECTION_TEST_PWM);
    HAL_Delay(1000U);
    motor_run(0, 0);
    motor_direction_right_delta = cal_right_counts - right_before;
    motor_direction_test_stage = 5U;
#endif
    (void)serial_app_init(&huart6, &s_imu); /* Failed starts are retried in main. */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1) {
        serial_app_poll();
        static uint32_t s_battery_update_tick = 0U;

        if (HAL_GetTick() - s_battery_update_tick >= 200U) {
            s_battery_update_tick = HAL_GetTick();
            (void)battery_update();
        }

        serial_app_poll();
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 100;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *p_timer)
{
    if (p_timer->Instance == TIM10) {
        encoder_sample_all(&s_encoder_left, &s_encoder_right);
        lsm6dsox_update_integration(&s_imu, SERIAL_ENCODER_SAMPLE_PERIOD_S);

      cal_left_counts += encoder_get_speed(&s_encoder_left);
      cal_right_counts += encoder_get_speed(&s_encoder_right);
      
#if !MOTOR_DIRECTION_TEST
        wheel_speed_control10ms();
#endif
    }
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
    while (1) {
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
