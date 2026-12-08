#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

#include <stdint.h>

typedef enum { BSP_MOTOR_1 = 0, BSP_MOTOR_2 = 1,
               BSP_MOTOR_LEFT = BSP_MOTOR_1,
               BSP_MOTOR_RIGHT = BSP_MOTOR_2 } BSP_MotorId;

/* JGB37-520 111 RPM, 11 pulses per motor turn, 90:1 gearbox, x4 decoding. */
#define BSP_MOTOR_NOMINAL_COUNTS_PER_WHEEL_REV (11U * 90U * 4U)
#define BSP_MOTOR_LEFT_COUNTS_PER_WHEEL_REV BSP_MOTOR_NOMINAL_COUNTS_PER_WHEEL_REV
#define BSP_MOTOR_RIGHT_COUNTS_PER_WHEEL_REV BSP_MOTOR_NOMINAL_COUNTS_PER_WHEEL_REV

void BSP_Motor_Init(void);
/* Signed duty in per mille: -1000 reverse, 0 stop (driver-dependent brake/coast), +1000 forward.
 * Stop and allow the motor to settle before reversing direction. */
void BSP_Motor_SetDuty(BSP_MotorId motor, int16_t duty);
void BSP_Motor_StopAll(void);
uint16_t BSP_Motor_ReadEncoder(BSP_MotorId motor);

/* Signed 16-bit counter displacement. Samples must be less than 32768 counts apart. */
static inline int32_t BSP_Motor_EncoderDelta(uint16_t current, uint16_t previous)
{
  uint16_t difference = (uint16_t)(current - previous);
  return difference <= 32767U ? (int32_t)difference : (int32_t)difference - 65536;
}

#endif

