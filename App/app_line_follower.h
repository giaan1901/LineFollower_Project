#ifndef APP_LINE_FOLLOWER_H
#define APP_LINE_FOLLOWER_H

#include "bsp_line_sensor.h"

/* Debugger status. Wheel index 0 is left and 1 is right. */
typedef struct {
  uint16_t sensor_adc[BSP_LINE_SENSOR_COUNT]; /* Last complete frame, SS1..SS7. */
  uint8_t adc_ok;
  uint8_t sensor_mask; /* Bit 0 is SS1. A set bit indicates line contrast. */
  uint8_t tracking;
  float line_error; /* -1 at the left edge, +1 at the right edge. */
  float target_counts_per_second[2];
  float measured_counts_per_second[2];
  int16_t duty_permille[2];
  uint16_t encoder_count[2]; /* Raw timer counters, wrapping at 65536. */
  uint32_t sample_ms;
  int32_t loadcell_raw; /* Last complete signed HX711 conversion. */
  float loadcell_grams;
  uint32_t loadcell_samples;
  uint32_t loadcell_sample_ms;
  uint8_t loadcell_ok; /* A fresh conversion has arrived. */
  uint8_t loadcell_calibrated; /* loadcell_grams is configured. */
  float sensor_strength[BSP_LINE_SENSOR_COUNT]; /* Floor = 0, line = 1. */
  uint16_t sensor_adc_min[BSP_LINE_SENSOR_COUNT]; /* Since init, UINT16_MAX until read. */
  uint16_t sensor_adc_max[BSP_LINE_SENSOR_COUNT];
  uint8_t sensor_seen_mask; /* OR of observed sensor masks since init. */
  float requested_cruise_mps;
  float limited_cruise_mps; /* Straight-line request capped by the motor models. */
  float target_wheel_mps[2];
  float measured_wheel_mps[2];
  float measured_vehicle_mps; /* Mean of the two forward wheel speeds. */
} App_LineFollowerStatus;

extern volatile App_LineFollowerStatus app_line_follower_status;

typedef enum {
  APP_WHEEL_PID_INACTIVE,
  APP_WHEEL_PID_ARMING,
  APP_WHEEL_PID_RUNNING,
  APP_WHEEL_PID_DONE,
  APP_WHEEL_PID_ENCODER_FAULT,
  APP_WHEEL_PID_TIMING_FAULT,
  APP_WHEEL_PID_CANCELLED
} App_WheelPidTestState;

typedef struct {
  App_WheelPidTestState state;
  uint32_t elapsed_ms;
  int32_t encoder_delta[2]; /* Forward-normalized counts accumulated during the test. */
  float peak_speed_cps[2];
  int16_t peak_duty_permille[2];
} App_WheelPidTestStatus;

/* Set to 1 to run a test, or to 0 to cancel. Reset resumes line following. */
extern volatile uint32_t app_wheel_pid_test_command;
extern volatile App_WheelPidTestStatus app_wheel_pid_test_status;

void App_LineFollower_Init(uint32_t now_ms);
void App_LineFollower_Update(uint32_t now_ms);

/* Standalone inner-loop synchronized speed commissioning test (2s wait, 5s run
 * at 9.23 rad/s = 0.30 m/s, 1s stop). Logs 10 ms samples to app_motor_step_log. */
void App_InnerSync_Init(uint32_t now_ms);
void App_InnerSync_Update(uint32_t now_ms);

#endif
