#ifndef BSP_LINE_SENSOR_H
#define BSP_LINE_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_LINE_SENSOR_COUNT 7U
#define BSP_LINE_SENSOR_ALL_MASK ((1U << BSP_LINE_SENSOR_COUNT) - 1U)

void BSP_LineSensor_Init(void);
/* Read a three-conversion median for each of SS1..SS7. Discard failed frames. */
bool BSP_LineSensor_Read(uint16_t samples[BSP_LINE_SENSOR_COUNT]);

#endif
