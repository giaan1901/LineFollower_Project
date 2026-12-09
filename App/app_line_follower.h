#ifndef APP_LINE_FOLLOWER_H
#define APP_LINE_FOLLOWER_H

#include "bsp_line_sensor.h"

typedef enum {
  APP_MISSION_START_WAIT = 0,
  APP_MISSION_TO_LOADING,
  APP_MISSION_WAIT_LOAD,
  APP_MISSION_LEAVE_LOADING,
  APP_MISSION_TO_BRANCH,
  APP_MISSION_FINISHED,
  APP_MISSION_LINE_LOST
} App_MissionState;

typedef enum {
  APP_BRANCH_NONE = 0,
  APP_BRANCH_LEFT = 1,  /* 1 kg -> Left (upper) Y-branch */
  APP_BRANCH_RIGHT = 2  /* 2 kg -> Right (lower) Y-branch */
} App_BranchChoice;

/* Debugger status. Wheel index 0 is left (TIM4) and 1 is right (TIM1). */
typedef struct {
  uint16_t sensor_adc[BSP_LINE_SENSOR_COUNT]; /* Last complete frame, SS1..SS7. */
  uint8_t adc_ok;
  uint8_t sensor_mask; /* Bit 0 is SS1. A set bit indicates line contrast. */
  uint8_t tracking;
  App_MissionState mission_state;
  App_BranchChoice selected_branch;
  uint8_t cluster_count;
  float line_error; /* Normalized e2 / 39 mm in [-1, +1] for legacy Live Expressions. */
  float e2_mm; /* Lateral error at sensor bar [mm], + = line on right. */
  float e2_dot_mps; /* Filtered lateral error rate [m/s]. */
  float e3_rad; /* Estimated heading error [rad], + = turn right needed. */
  float omega_ref_rad_s; /* Outer Full State-Feedback yaw-rate command [rad/s]. */
  float v_ref_mps; /* Dynamic cornering linear velocity reference [m/s]. */
  float distance_m; /* Total encoder odometry since start [m]. */
  float distance_since_load_m; /* Odometry since leaving loading zone [m]. */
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

/* Standalone inner-loop synchronized speed commissioning test (1s wait, 0.3s
 * polarity verify, continuous synchronized run at 9.23 rad/s = 0.30 m/s). */
void App_InnerSync_Init(uint32_t now_ms);
void App_InnerSync_Update(uint32_t now_ms);

/* Direct continuous line-sensor interaction test (no stop/mission guards):
 * runs straight at gentle speed when no line is seen (PC13 blinking), and
 * steers live with Full State-Feedback whenever any black line is seen (PC13 solid ON). */
void App_LineTest_Init(uint32_t now_ms);
void App_LineTest_Update(uint32_t now_ms);

#endif
