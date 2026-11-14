#ifndef APP_MOTOR_TEST_H
#define APP_MOTOR_TEST_H
#include <stdint.h>

/* PWM fraction is the identification input, not measured terminal voltage. */
#define APP_STEP_DUTY_PERMILLE 800
#define APP_STEP_SAMPLE_MS 10U
#define APP_STEP_BASELINE_MS 1000U
#define APP_RAMP_DURATION_MS 10000U
#define APP_STEP_HOLD_MS 8000U
#define APP_STEP_STOP_MS 3000U
#define APP_MULTISTEP_BASELINE_MS 2000U
#define APP_MULTISTEP_STOP_MS 2000U
#define APP_STEP_LOG_CAPACITY 1500U
/* Set actual x4 counts per OUTPUT shaft revolution. Zero means unknown. */
#define APP_LEFT_COUNTS_PER_REV 0U
#define APP_RIGHT_COUNTS_PER_REV 0U

/* Written by Motor Lab while stopped at the first Update call. */
typedef struct {
  uint32_t armed;
  uint32_t mode; /* 0 = step, 1 = ramp, 2 = 40/80/30/60% multistep. */
  uint32_t duty_permille;
  uint32_t duration_ms; /* Multistep: total of four equal powered stages. */
} App_MotorTestConfig;
extern volatile App_MotorTestConfig app_motor_test_config;
void App_MotorTest_Complete(void);

typedef enum {
  APP_TEST_WAIT, APP_TEST_FORWARD, APP_TEST_STOP, APP_TEST_DONE, APP_TEST_PEAK
} App_MotorTestState;

/* 24-byte little-endian record, exported directly using GDB. Duty describes
 * the interval ending at time_ms; speed uses delta / elapsed_ms. */
typedef struct {
  uint32_t time_ms;
  uint32_t elapsed_ms;
  int16_t duty_permille[2];
  int32_t encoder_delta[2];
  uint16_t encoder_count[2];
} App_MotorStepSample;

typedef struct {
  App_MotorTestState state;
  uint32_t now_ms;
  uint32_t update_count;
  int16_t motor1_duty_permille;
  int16_t motor2_duty_permille;
  int32_t encoder_counts_per_second[2];
  float encoder_rpm[2]; /* Valid only when corresponding counts/rev is nonzero. */
  uint16_t encoder_count[2];
  int32_t encoder_delta[2];
  uint32_t sample_elapsed_ms;
  uint32_t log_count;
  uint32_t step_started_ms; /* Relative to test start. */
  uint32_t step_stopped_ms;
  uint32_t late_samples; /* Intervals longer than the requested period. */
  uint8_t log_full;
} App_MotorTestStatus;

extern volatile App_MotorTestStatus app_motor_test_status;
extern volatile App_MotorStepSample app_motor_step_log[APP_STEP_LOG_CAPACITY];
/* Start once on boot. Reset the MCU to repeat; do not halt during acquisition. */
void App_MotorTest_Init(uint32_t now_ms);
void App_MotorTest_Update(uint32_t now_ms);
#endif




