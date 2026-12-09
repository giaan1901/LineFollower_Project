
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "app_line_follower.h"
#include "app_motor_test.h"
#include "bsp_motor.h"

/* Set to 500 to run the 50% open-loop motor test at boot. */
#define APP_BOOT_MOTOR_TEST_DUTY_PERMILLE 0U

void SystemClock_Config(void);

/* Motor Lab sets this through GDB at main(), after startup clears BSS. */
volatile uint32_t app_motor_test_boot;

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  BSP_Motor_Init();
#ifdef APP_BOOT_MULTISTEP
  if (app_motor_test_boot == 0U)
  {
    app_motor_test_config.armed = 1U;
    app_motor_test_config.mode = 2U;
    app_motor_test_config.duty_permille = APP_STEP_DUTY_PERMILLE;
    app_motor_test_config.duration_ms = APP_STEP_HOLD_MS;
    app_motor_test_boot = 1U;
  }
#endif
  if (app_motor_test_boot == 0U && APP_BOOT_MOTOR_TEST_DUTY_PERMILLE != 0U)
  {
    app_motor_test_config.mode = 0U;
    app_motor_test_config.duty_permille = APP_BOOT_MOTOR_TEST_DUTY_PERMILLE;
    app_motor_test_boot = 1U;
  }

  if (app_motor_test_boot != 0U)
  {
    App_MotorTest_Init(HAL_GetTick());
    while (1)
      App_MotorTest_Update(HAL_GetTick());
  }

#ifdef APP_BOOT_FULL_PWM
  __HAL_RCC_GPIOC_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
  {
    GPIO_InitTypeDef led = {
      .Pin = GPIO_PIN_13,
      .Mode = GPIO_MODE_OUTPUT_PP,
      .Pull = GPIO_NOPULL,
      .Speed = GPIO_SPEED_FREQ_LOW,
    };
    HAL_GPIO_Init(GPIOC, &led);
  }
  BSP_Motor_SetDuty(BSP_MOTOR_LEFT, 1000);
  BSP_Motor_SetDuty(BSP_MOTOR_RIGHT, 1000);
  while (1)
  {
  }
#endif

#ifdef APP_BOOT_INNER_SYNC
  App_InnerSync_Init(HAL_GetTick());
  while (1)
    App_InnerSync_Update(HAL_GetTick());
#endif

#ifdef APP_BOOT_LINE_TEST
  App_LineTest_Init(HAL_GetTick());
  while (1)
    App_LineTest_Update(HAL_GetTick());
#endif

  App_LineFollower_Init(HAL_GetTick());
  while (1)
    App_LineFollower_Update(HAL_GetTick());
}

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
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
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
  BSP_Motor_StopAll();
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
