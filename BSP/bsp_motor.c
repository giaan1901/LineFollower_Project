#include "bsp_motor.h"
#include "main.h"

static TIM_HandleTypeDef encoder[2];
static TIM_HandleTypeDef pwm;
static uint8_t ready;
static const uint32_t channels[2] = { TIM_CHANNEL_2, TIM_CHANNEL_1 };

static void InitEncoder(TIM_HandleTypeDef *timer, TIM_TypeDef *instance)
{
  TIM_Encoder_InitTypeDef config = {0};
  timer->Instance = instance;
  timer->Init.Prescaler = 0;
  timer->Init.CounterMode = TIM_COUNTERMODE_UP;
  timer->Init.Period = 65535;
  timer->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  timer->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  config.EncoderMode = TIM_ENCODERMODE_TI12;
  config.IC1Polarity = config.IC2Polarity = TIM_ICPOLARITY_RISING;
  config.IC1Selection = config.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  config.IC1Prescaler = config.IC2Prescaler = TIM_ICPSC_DIV1;
  config.IC1Filter = config.IC2Filter = 3;
  if (HAL_TIM_Encoder_Init(timer, &config) != HAL_OK ||
      HAL_TIM_Encoder_Start(timer, TIM_CHANNEL_ALL) != HAL_OK)
    Error_Handler();
}

void BSP_Motor_Init(void)
{
  GPIO_InitTypeDef gpio = {0};
  TIM_OC_InitTypeDef config = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOB, MOTOR1_IN1_Pin | MOTOR1_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, MOTOR2_IN3_Pin | MOTOR2_IN4_Pin, GPIO_PIN_RESET);
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Pin = MOTOR1_IN1_Pin | MOTOR1_IN2_Pin;
  HAL_GPIO_Init(GPIOB, &gpio);
  gpio.Pin = MOTOR2_IN3_Pin | MOTOR2_IN4_Pin;
  HAL_GPIO_Init(GPIOA, &gpio);

  InitEncoder(&encoder[BSP_MOTOR_1], TIM4);
  InitEncoder(&encoder[BSP_MOTOR_2], TIM1);
  pwm.Instance = TIM2;
  pwm.Init.Prescaler = 0;
  pwm.Init.CounterMode = TIM_COUNTERMODE_UP;
  pwm.Init.Period = MOTOR_PWM_PERIOD;
  pwm.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  pwm.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  config.OCMode = TIM_OCMODE_PWM1;
  config.OCPolarity = TIM_OCPOLARITY_HIGH;
  config.OCFastMode = TIM_OCFAST_DISABLE;
  config.Pulse = 0;
  if (HAL_TIM_PWM_Init(&pwm) != HAL_OK ||
      HAL_TIM_PWM_ConfigChannel(&pwm, &config, TIM_CHANNEL_1) != HAL_OK ||
      HAL_TIM_PWM_ConfigChannel(&pwm, &config, TIM_CHANNEL_2) != HAL_OK)
    Error_Handler();
  /* Immediate CCR writes allow disabling one motor without resetting the
   * shared timer or disturbing the other motor's PWM channel. */
  __HAL_TIM_DISABLE_OCxPRELOAD(&pwm, TIM_CHANNEL_1);
  __HAL_TIM_DISABLE_OCxPRELOAD(&pwm, TIM_CHANNEL_2);
  if (HAL_TIM_PWM_Start(&pwm, TIM_CHANNEL_1) != HAL_OK ||
      HAL_TIM_PWM_Start(&pwm, TIM_CHANNEL_2) != HAL_OK)
    Error_Handler();
  ready = 1;
  BSP_Motor_StopAll();
}

void BSP_Motor_SetDuty(BSP_MotorId motor, int16_t duty)
{
  if (!ready || (motor != BSP_MOTOR_1 && motor != BSP_MOTOR_2)) return;
  if (duty > 1000) duty = 1000;
  if (duty < -1000) duty = -1000;
  uint32_t channel = channels[motor];
  uint32_t magnitude = (uint32_t)((duty < 0) ? -duty : duty);
  /* PWM LOW before changing direction. Callers must allow settling time
   * between opposite commands; this is not a motor-current controller. */
  __HAL_TIM_SET_COMPARE(&pwm, channel, 0);
  if (motor == BSP_MOTOR_1)
  {
    HAL_GPIO_WritePin(MOTOR1_IN1_GPIO_Port, MOTOR1_IN1_Pin,
                     duty > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR1_IN2_GPIO_Port, MOTOR1_IN2_Pin,
                     duty < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
  else
  {
    HAL_GPIO_WritePin(MOTOR2_IN3_GPIO_Port, MOTOR2_IN3_Pin,
                     duty > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR2_IN4_GPIO_Port, MOTOR2_IN4_Pin,
                     duty < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
  __HAL_TIM_SET_COMPARE(&pwm, channel,
                       magnitude * (MOTOR_PWM_PERIOD + 1U) / 1000U);
}

void BSP_Motor_StopAll(void)
{
  BSP_Motor_SetDuty(BSP_MOTOR_1, 0);
  BSP_Motor_SetDuty(BSP_MOTOR_2, 0);
}

uint16_t BSP_Motor_ReadEncoder(BSP_MotorId motor)
{
  if (!ready || (motor != BSP_MOTOR_1 && motor != BSP_MOTOR_2)) return 0;
  return (uint16_t)__HAL_TIM_GET_COUNTER(&encoder[motor]);
}

void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *timer)
{
  GPIO_InitTypeDef gpio = {0};
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL; /* Open collectors need external 3.3 V pull-ups. */
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  if (timer->Instance == TIM4)
  {
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    gpio.Pin = MOTOR1_ENCODER_A_Pin | MOTOR1_ENCODER_B_Pin;
    gpio.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(MOTOR1_ENCODER_GPIO_Port, &gpio);
  }
  else if (timer->Instance == TIM1)
  {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();
    gpio.Pin = MOTOR2_ENCODER_A_Pin | MOTOR2_ENCODER_B_Pin;
    gpio.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(MOTOR2_ENCODER_GPIO_Port, &gpio);
  }
}

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *timer)
{
  if (timer->Instance != TIM2) return;
  GPIO_InitTypeDef gpio = {0};
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_PULLDOWN;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  gpio.Alternate = GPIO_AF1_TIM2;
  gpio.Pin = MOTOR2_PWM_Pin;
  HAL_GPIO_Init(MOTOR2_PWM_GPIO_Port, &gpio);
  gpio.Pin = MOTOR1_PWM_Pin;
  HAL_GPIO_Init(MOTOR1_PWM_GPIO_Port, &gpio);
}

