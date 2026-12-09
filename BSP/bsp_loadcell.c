#include "bsp_loadcell.h"
#include "main.h"

#define HX711_DATA_BITS 24U

static uint32_t pulse_cycles;

static void DelayPulse(void)
{
  uint32_t started = DWT->CYCCNT;
  uint32_t guard = pulse_cycles * 8U + 64U;
  while ((uint32_t)(DWT->CYCCNT - started) < pulse_cycles && --guard > 0U)
  {
  }
}

static uint32_t ClockBit(void)
{
  /* Keep SCK high for about 1 us even if a SysTick interrupt is pending. */
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  HX711_GPIO_Port->BSRR = HX711_SCK_PIN;
  DelayPulse();
  uint32_t bit = (HX711_GPIO_Port->IDR & HX711_DOUT_PIN) != 0U;
  HX711_GPIO_Port->BSRR = (uint32_t)HX711_SCK_PIN << 16U;
  __set_PRIMASK(primask);
  DelayPulse();
  return bit;
}

void BSP_LoadCell_Init(void)
{
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* HX711 operates with SCK low while idle. Set the latch before output mode. */
  HX711_GPIO_Port->BSRR = (uint32_t)HX711_SCK_PIN << 16U;
  GPIO_InitTypeDef gpio = {
    .Pin = HX711_SCK_PIN,
    .Mode = GPIO_MODE_OUTPUT_PP,
    .Pull = GPIO_NOPULL,
    .Speed = GPIO_SPEED_FREQ_LOW,
  };
  HAL_GPIO_Init(HX711_GPIO_Port, &gpio);

  gpio.Pin = HX711_DOUT_PIN;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(HX711_GPIO_Port, &gpio);

  pulse_cycles = SystemCoreClock / 1000000U;
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

bool BSP_LoadCell_TryRead(int32_t *raw)
{
  if ((HX711_GPIO_Port->IDR & HX711_DOUT_PIN) != 0U) return false;

  uint32_t word = 0U;
  for (unsigned i = 0; i < HX711_DATA_BITS; ++i)
    word = (word << 1U) | ClockBit();

  /* Pulse 25 selects channel A, gain 128, for the next conversion. */
  ClockBit();
  if ((HX711_GPIO_Port->IDR & HX711_DOUT_PIN) == 0U) return false;

  int32_t value = (int32_t)word;
  if ((word & (1UL << 23U)) != 0U)
    value -= (int32_t)(1UL << HX711_DATA_BITS);
  *raw = value;
  return true;
}
