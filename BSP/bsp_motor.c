#include "bsp_motor.h"
#include "main.h"

static TIM_HandleTypeDef encoder[2];
static TIM_HandleTypeDef pwm;
static uint8_t ready;

static const struct {
  uint32_t channel;
  GPIO_TypeDef *direction_port;
  uint32_t forward_pin;
  uint32_t reverse_pin;
} outputs[2] = {
  [BSP_MOTOR_LEFT] = {TIM_CHANNEL_1, LEFT_DIR_GPIO_Port, LIN2_Pin, LIN1_Pin},
  [BSP_MOTOR_RIGHT] = {TIM_CHANNEL_2, RIGHT_DIR_GPIO_Port, RIN2_Pin, RIN1_Pin},
};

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
  config.IC1Filter = config.IC2Filter = 8;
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

  /* Open-drain active-high PWM for XY-160D ENA/ENB:
   *  - Inactive (LOW) pulls pin to 0 V (motor OFF).
   *  - Active (HIGH) releases pin to floating so XY-160D pulls it up to 5 V (motor ON). */
  gpio.Mode = GPIO_MODE_AF_OD;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  gpio.Alternate = GPIO_AF1_TIM2;
  gpio.Pin = LPWM_Pin;
  HAL_GPIO_Init(LPWM_GPIO_Port, &gpio);
  gpio.Pin = RPWM_Pin;
  HAL_GPIO_Init(RPWM_GPIO_Port, &gpio);

  /* Set direction latches LOW (0 V) before entering open-drain output mode.
   * Active direction pin is released (floating -> 5 V); inactive pin is pulled LOW (0 V). */
  HAL_GPIO_WritePin(LEFT_DIR_GPIO_Port, LIN1_Pin | LIN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(RIGHT_DIR_GPIO_Port, RIN1_Pin | RIN2_Pin, GPIO_PIN_RESET);
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Pin = LIN1_Pin | LIN2_Pin;
  HAL_GPIO_Init(LEFT_DIR_GPIO_Port, &gpio);
  gpio.Pin = RIN1_Pin | RIN2_Pin;
  HAL_GPIO_Init(RIGHT_DIR_GPIO_Port, &gpio);

  InitEncoder(&encoder[BSP_MOTOR_LEFT], TIM4);
  InitEncoder(&encoder[BSP_MOTOR_RIGHT], TIM1);
  ready = 1;
  BSP_Motor_StopAll();
}

void BSP_Motor_SetDuty(BSP_MotorId motor, int16_t duty)
{
  if (!ready || (motor != BSP_MOTOR_1 && motor != BSP_MOTOR_2)) return;
  if (duty > 1000) duty = 1000;
  if (duty < -1000) duty = -1000;
  uint32_t magnitude = (uint32_t)((duty < 0) ? -duty : duty);
  uint32_t channel = outputs[motor].channel;
  GPIO_TypeDef *port = outputs[motor].direction_port;
  uint32_t forward_pin = outputs[motor].forward_pin;
  uint32_t reverse_pin = outputs[motor].reverse_pin;
  uint32_t direction_pins = forward_pin | reverse_pin;
  uint32_t active_pin = duty > 0 ? forward_pin : duty < 0 ? reverse_pin : 0U;
  uint32_t inactive_pins = direction_pins & ~active_pin;

  if ((port->ODR & direction_pins) != active_pin)
  {
    /* Disable PWM before changing direction. Drive the selected direction
     * pin HIGH and the opposite pin LOW together (push-pull active-high). */
    __HAL_TIM_SET_COMPARE(&pwm, channel, 0);
    port->BSRR = active_pin | (inactive_pins << 16U);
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
  if (timer->Instance == TIM1)
  {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();
    gpio.Pin = REA_Pin | REB_Pin;
    gpio.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(RIGHT_ENCODER_GPIO_Port, &gpio);
  }
  else if (timer->Instance == TIM4)
  {
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    gpio.Pin = LEA_Pin | LEB_Pin;
    gpio.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(LEFT_ENCODER_GPIO_Port, &gpio);
  }
}

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *timer)
{
  if (timer->Instance == TIM2)
    __HAL_RCC_TIM2_CLK_ENABLE();
}

