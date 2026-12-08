#include "bsp_line_sensor.h"
#include "main.h"

#define ADC_SAMPLE_144_CYCLES 6U /* SMP[2:0] encoding in RM0383. */
#define ADC_FRAME_TIMEOUT_MS 2U

void BSP_LineSensor_Init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_ADC1_CLK_ENABLE();
  GPIO_InitTypeDef gpio = {
    .Pin = SS1_Pin | SS2_Pin | SS3_Pin | SS4_Pin | SS5_Pin | SS6_Pin | SS7_Pin,
    .Mode = GPIO_MODE_ANALOG,
    .Pull = GPIO_NOPULL,
  };
  HAL_GPIO_Init(LINE_SENSOR_GPIO_Port, &gpio);

  /* ADC1 is dedicated to the line array. PCLK2/2, 12 bits, one conversion
   * per software trigger, right-aligned. The project does not link ADC HAL. */
  CLEAR_BIT(ADC1_COMMON->CCR, ADC_CCR_ADCPRE);
  ADC1->CR1 = 0U;
  ADC1->CR2 = 0U;
  ADC1->SQR1 = 0U;
  ADC1->SR = 0U;

  uint32_t sample_times = 0U;
  for (unsigned i = 0; i < BSP_LINE_SENSOR_COUNT; ++i)
    sample_times |= ADC_SAMPLE_144_CYCLES << (3U * (LINE_SENSOR_FIRST_CHANNEL + i));
  ADC1->SMPR2 = sample_times;
  ADC1->CR2 = ADC_CR2_ADON;
  HAL_Delay(1U); /* Allow the ADC to stabilize before the first conversion. */
}

static bool ReadConversion(uint32_t started_ms, uint16_t *sample)
{
  SET_BIT(ADC1->CR2, ADC_CR2_SWSTART);
  while ((ADC1->SR & ADC_SR_EOC) == 0U)
  {
    if (HAL_GetTick() - started_ms >= ADC_FRAME_TIMEOUT_MS)
    {
      /* Abort the conversion. The next control period allows stabilization. */
      ADC1->CR2 = 0U;
      ADC1->SR = 0U;
      ADC1->CR2 = ADC_CR2_ADON;
      return false;
    }
  }
  *sample = (uint16_t)ADC1->DR;
  return true;
}

static uint16_t MedianOfThree(uint16_t first, uint16_t second, uint16_t third)
{
  if (first > second)
  {
    uint16_t swap = first;
    first = second;
    second = swap;
  }
  if (third < first) return first;
  return third < second ? third : second;
}

bool BSP_LineSensor_Read(uint16_t samples[BSP_LINE_SENSOR_COUNT])
{
  uint32_t started_ms = HAL_GetTick();
  for (unsigned i = 0; i < BSP_LINE_SENSOR_COUNT; ++i)
  {
    uint16_t first, second, third;
    ADC1->SQR3 = (LINE_SENSOR_FIRST_CHANNEL + i) << ADC_SQR3_SQ1_Pos;
    if (!ReadConversion(started_ms, &first) ||
        !ReadConversion(started_ms, &second) ||
        !ReadConversion(started_ms, &third))
      return false;
    samples[i] = MedianOfThree(first, second, third);
  }
  return true;
}
