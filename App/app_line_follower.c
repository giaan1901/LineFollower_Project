#include "app_line_follower.h"
#include "app_motor_test.h"
#include "bsp_loadcell.h"
#include "bsp_motor.h"
#include "main.h"

#define CONTROL_PERIOD_MS 10U
#define LINE_CONTROL_PERIOD_MS 40U
#define MAX_CONTROL_GAP_MS 50U
#define LINE_CONFIRM_SAMPLES 3U
#define REQUESTED_CRUISE_MPS 0.300f
#define WHEEL_DIAMETER_M 0.065f
#define WHEEL_RADIUS_M (0.5f * WHEEL_DIAMETER_M)
#define WHEEL_CIRCUMFERENCE_M (3.14159265f * WHEEL_DIAMETER_M)
#define MOTOR_SUPPLY_VOLTS 12.0f
#define MAX_DUTY_PERMILLE 950.0f
#define SPEED_FILTER_TAU_S 0.015f
#define SPEED_LOOP_LAMBDA_S 0.100f
#define SPEED_FF_SCALE 0.85f
#define SYNC_KP_V 0.80f
#define SYNC_KI_V 10.0f
#define SYNC_INTEGRAL_LIMIT_RAD 2.0f
#define SYNC_VOLT_LIMIT 3.0f
#define HEAVY_LOAD_THRESHOLD_G 1500.0f
#define HEAVY_LOAD_GAIN_SCALE 1.25f
#define SS1_IS_LEFT 1 /* Set to 0 if the sensor board is mounted the other way. */
#define LOADCELL_STALE_MS 750U
#define WHEEL_TEST_ARM_MS 250U
#define WHEEL_TEST_DURATION_MS 2000U
#define WHEEL_TEST_ENCODER_CHECK_MS 500U
#define WHEEL_TEST_MIN_ENCODER_COUNTS 8
#define WHEEL_TEST_SPEED_CPS 5817.0f /* 9.23 rad/s = 0.300 m/s for 3960 counts/rev */
#define WHEEL_TEST_MAX_DUTY_PERMILLE 950.0f
#define INNER_SYNC_WAIT_MS 1000U
#define INNER_SYNC_DETECT_MS 300U
#define INNER_SYNC_DETECT_DUTY_PERMILLE 450
#define INNER_SYNC_MIN_DETECT_COUNTS 5
#define INNER_SYNC_TARGET_RAD_S 9.23f /* v = 9.23 * 0.0325 = 0.300 m/s */

_Static_assert(BSP_MOTOR_LEFT_COUNTS_PER_WHEEL_REV > 0U &&
               BSP_MOTOR_RIGHT_COUNTS_PER_WHEEL_REV > 0U,
               "Wheel speed control requires positive counts per revolution");

/* Fill these from a no-load reading and a known reference weight. */
#define LOADCELL_ZERO_RAW 0
#define LOADCELL_COUNTS_PER_GRAM 0.0f

typedef struct {
  uint16_t floor_adc;
  uint16_t line_adc;
  uint16_t release_adc;
  uint16_t detect_adc;
} SensorCalibration;

typedef struct {
  float kp, ki, kd;
  float derivative_tau_s;
} PidGains;

typedef struct {
  float integral;
  float previous_input;
  float derivative;
  uint8_t initialized;
} PidState;

typedef struct {
  int8_t duty_sign;
  int8_t encoder_sign;
  uint32_t counts_per_wheel_rev;
  float gain_cps_per_pwm_fraction;
  float time_constant_s;
} WheelConfig;

typedef struct {
  uint16_t previous_count;
  int32_t delta;
  float speed; /* Filtered forward speed in counts/s. */
  float meters_per_count;
  float rad_per_count;
  float km_rad_s_per_v;
  float kp_v; /* V / (rad/s) */
  float ki_v; /* V / rad */
  float integral_v;
} WheelState;

/* Steering PID output is in m/s. Convert the original counts/s gains. */
#define NOMINAL_METERS_PER_COUNT (WHEEL_CIRCUMFERENCE_M / BSP_MOTOR_NOMINAL_COUNTS_PER_WHEEL_REV)
static const PidGains line_gains = {
  .kp = 2050.0f * NOMINAL_METERS_PER_COUNT,
  .ki = 180.0f * NOMINAL_METERS_PER_COUNT,
  .kd = 45.0f * NOMINAL_METERS_PER_COUNT,
  .derivative_tau_s = 0.040f,
};

/* Weighted white and black averages from Tools/calibrate_line_sensor.py.
 * Fields are floor, line, release, and detection ADC counts. */
static const SensorCalibration sensor_calibration[BSP_LINE_SENSOR_COUNT] = {
  {257U, 3381U, 1468U, 2064U}, /* SS1 */
  {285U, 3415U, 1517U, 2120U}, /* SS2 */
  {243U, 3295U, 1415U, 1996U}, /* SS3 */
  {229U, 3328U, 1430U, 2028U}, /* SS4 */
  {231U, 3216U, 1357U, 1914U}, /* SS5 */
  {228U, 3265U, 1381U, 1952U}, /* SS6 */
  {294U, 3479U, 1697U, 2223U}, /* SS7 */
};

/* Motor models mapped to the current wheels by encoder timer:
 * Left = TIM4 (PB6/PB7), Right = TIM1 (PA8/PA9). */
static const WheelConfig wheel_config[2] = {
  [BSP_MOTOR_LEFT] = {
    .duty_sign = 1, .encoder_sign = 1,
    .counts_per_wheel_rev = BSP_MOTOR_LEFT_COUNTS_PER_WHEEL_REV,
    .gain_cps_per_pwm_fraction = 7725.1911f, .time_constant_s = 0.1986906f,
  },
  [BSP_MOTOR_RIGHT] = {
    .duty_sign = 1, .encoder_sign = -1,
    .counts_per_wheel_rev = BSP_MOTOR_RIGHT_COUNTS_PER_WHEEL_REV,
    .gain_cps_per_pwm_fraction = 7895.8957f, .time_constant_s = 0.26450894f,
  },
};

volatile App_LineFollowerStatus app_line_follower_status;
volatile uint32_t app_wheel_pid_test_command;
volatile App_WheelPidTestStatus app_wheel_pid_test_status;
static PidState line_pid;
static WheelState wheels[2];
static float sync_integral_rad;
static uint32_t sampled_ms;
static uint32_t line_sampled_ms;
static uint32_t wheel_test_started_ms;
static float max_wheel_speed_mps;
static float cruise_speed_mps;
static float line_correction_mps;
static uint8_t sensor_active_mask;
static uint8_t valid_samples;
static uint32_t inner_sync_started_ms;
static uint32_t inner_sync_state_started_ms;
/* 0=wait, 1=brief polarity check (both wheels), 2=closed-loop sync */
static uint8_t inner_sync_phase;
static int8_t inner_sync_enc_sign[2];
static uint16_t inner_sync_prev_raw[2];
static int32_t inner_sync_probe_counts[2];

static float Clamp(float value, float minimum, float maximum)
{
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
}

static float UpdatePid(PidState *pid, const PidGains *gains, float error,
                       float derivative_input, float dt, float minimum,
                       float maximum)
{
  if (pid->initialized)
  {
    float derivative = (derivative_input - pid->previous_input) / dt;
    float alpha = dt / (gains->derivative_tau_s + dt);
    pid->derivative += alpha * (derivative - pid->derivative);
  }
  pid->previous_input = derivative_input;
  pid->initialized = 1U;

  float output = gains->kp * error + gains->kd * pid->derivative + pid->integral;
  float increment = gains->ki * error * dt;
  /* Limit integration in the direction that would deepen saturation. */
  float available_down = Clamp(minimum - output, -maximum, 0.0f);
  float available_up = Clamp(maximum - output, 0.0f, maximum);
  float integral = Clamp(pid->integral + Clamp(increment, available_down, available_up),
                         -maximum, maximum);
  output += integral - pid->integral;
  pid->integral = integral;
  return Clamp(output, minimum, maximum);
}

static void StopTracking(void)
{
  BSP_Motor_StopAll();
  line_pid = (PidState){0};
  line_correction_mps = 0.0f;
  valid_samples = 0U;
  app_line_follower_status.tracking = 0U;
  app_line_follower_status.line_error = 0.0f;

  sync_integral_rad = 0.0f;
  for (unsigned i = 0; i < 2U; ++i)
  {
    wheels[i].integral_v = 0.0f;
    app_line_follower_status.target_counts_per_second[i] = 0.0f;
    app_line_follower_status.target_wheel_mps[i] = 0.0f;
    app_line_follower_status.duty_permille[i] = 0;
  }
}

static void ResetEncoderSamples(void)
{
  for (unsigned i = 0; i < 2U; ++i)
  {
    wheels[i].previous_count = BSP_Motor_ReadEncoder((BSP_MotorId)i);
    wheels[i].delta = 0;
    app_line_follower_status.encoder_count[i] = wheels[i].previous_count;
    wheels[i].speed = 0.0f;
    app_line_follower_status.measured_counts_per_second[i] = 0.0f;
    app_line_follower_status.measured_wheel_mps[i] = 0.0f;
  }
  app_line_follower_status.measured_vehicle_mps = 0.0f;
}

static void UpdateWheelSpeeds(float dt)
{
  float alpha = dt / (SPEED_FILTER_TAU_S + dt);
  for (unsigned i = 0; i < 2U; ++i)
  {
    WheelState *wheel = &wheels[i];
    uint16_t count = BSP_Motor_ReadEncoder((BSP_MotorId)i);
    int32_t delta = BSP_Motor_EncoderDelta(count, wheel->previous_count);
    wheel->delta = delta * wheel_config[i].encoder_sign;
    wheel->previous_count = count;
    app_line_follower_status.encoder_count[i] = count;
    float speed = (float)wheel->delta / dt;
    wheel->speed += alpha * (speed - wheel->speed);
    app_line_follower_status.measured_counts_per_second[i] = wheel->speed;
    app_line_follower_status.measured_wheel_mps[i] = wheel->speed * wheel->meters_per_count;
  }
  app_line_follower_status.measured_vehicle_mps =
      0.5f * (app_line_follower_status.measured_wheel_mps[BSP_MOTOR_LEFT] +
              app_line_follower_status.measured_wheel_mps[BSP_MOTOR_RIGHT]);
}

static void UpdateLoadCell(uint32_t now_ms)
{
  int32_t raw;
  if (BSP_LoadCell_TryRead(&raw))
  {
    app_line_follower_status.loadcell_raw = raw;
    app_line_follower_status.loadcell_sample_ms = now_ms;
    ++app_line_follower_status.loadcell_samples;
    if (LOADCELL_COUNTS_PER_GRAM != 0.0f)
    {
      app_line_follower_status.loadcell_grams =
          ((float)raw - (float)LOADCELL_ZERO_RAW) / LOADCELL_COUNTS_PER_GRAM;
    }
    app_line_follower_status.loadcell_ok = 1U;
  }
  else if (now_ms - app_line_follower_status.loadcell_sample_ms >= LOADCELL_STALE_MS)
  {
    app_line_follower_status.loadcell_ok = 0U;
  }
}

static bool EstimateLinePosition(const uint16_t adc[BSP_LINE_SENSOR_COUNT],
                                 float *error)
{
  const int center = (int)(BSP_LINE_SENSOR_COUNT / 2U);
  float weighted_sum = 0.0f;
  float total_weight = 0.0f;
  uint8_t active = 0U;
  for (unsigned i = 0; i < BSP_LINE_SENSOR_COUNT; ++i)
  {
    const SensorCalibration *cal = &sensor_calibration[i];
    int32_t span = (int32_t)cal->line_adc - cal->floor_adc;
    if (span == 0)
    {
      sensor_active_mask = 0U;
      return false;
    }

    /* Convert ADC and thresholds to the same floor-to-line scale. */
    float scale = 1.0f / (float)span;
    float release = (float)((int32_t)cal->release_adc - cal->floor_adc) * scale;
    float detect = (float)((int32_t)cal->detect_adc - cal->floor_adc) * scale;
    if (release <= 0.0f || detect <= release || detect >= 1.0f)
    {
      sensor_active_mask = 0U;
      return false;
    }

    float contrast = Clamp((float)((int32_t)adc[i] - cal->floor_adc) * scale, 0.0f, 1.0f);
    app_line_follower_status.sensor_strength[i] = contrast;
    uint8_t bit = (uint8_t)(1U << i);
    float threshold = (sensor_active_mask & bit) ? release : detect;
    if (contrast > threshold)
    {
      float weight = (contrast - release) / (1.0f - release);
      active |= bit;
      weighted_sum += ((int)i - center) * weight;
      total_weight += weight;
    }
  }
  sensor_active_mask = active;
  if (active == 0U || active == BSP_LINE_SENSOR_ALL_MASK) return false;

  /* A single line has one contiguous group of active sensors. */
  unsigned contiguous = active;
  while ((contiguous & 1U) == 0U) contiguous >>= 1U;
  if ((contiguous & (contiguous + 1U)) != 0U) return false;

  float position = weighted_sum / (total_weight * (float)center);
  *error = Clamp(SS1_IS_LEFT ? position : -position, -1.0f, 1.0f);
  return true;
}

static void DriveWheelsSynchronized(float left_target_cps, float right_target_cps,
                                    float dt, float max_duty)
{
  const float targets_cps[2] = {left_target_cps, right_target_cps};
  const float u_max = MOTOR_SUPPLY_VOLTS * (max_duty / 1000.0f);
  float gain_scale = 1.0f;
  if (app_line_follower_status.loadcell_calibrated &&
      app_line_follower_status.loadcell_ok &&
      app_line_follower_status.loadcell_grams >= HEAVY_LOAD_THRESHOLD_G)
  {
    gain_scale = HEAVY_LOAD_GAIN_SCALE;
  }

  float w_ref[2];
  float w_meas[2];
  float u_base[2] = {0.0f, 0.0f};
  bool both_active = (targets_cps[0] > 0.0f) && (targets_cps[1] > 0.0f);

  for (unsigned i = 0; i < 2U; ++i)
  {
    WheelState *wheel = &wheels[i];
    w_ref[i] = targets_cps[i] * wheel->rad_per_count;
    w_meas[i] = wheel->speed * wheel->rad_per_count;
    if (targets_cps[i] > 0.0f)
    {
      float err = w_ref[i] - w_meas[i];
      float kp = wheel->kp_v * gain_scale;
      float ki = wheel->ki_v * gain_scale;
      float u_ff = SPEED_FF_SCALE * (w_ref[i] / wheel->km_rad_s_per_v);
      float u_unsat = u_ff + kp * err + wheel->integral_v;
      /* Conditional integration anti-windup */
      if (!((u_unsat > u_max && err > 0.0f) || (u_unsat < 0.0f && err < 0.0f)))
      {
        wheel->integral_v = Clamp(wheel->integral_v + ki * err * dt, -u_max, u_max);
      }
      u_base[i] = Clamp(u_ff + kp * err + wheel->integral_v, 0.0f, u_max);
    }
    else
    {
      wheel->integral_v = 0.0f;
      u_base[i] = 0.0f;
    }
  }

  /* Saturation-aware Koren cross-coupling synchronization on differential
   * tracking error: (w_L - w_L_ref) - (w_R - w_R_ref). When running straight
   * (w_L_ref == w_R_ref), this equals (w_L - w_R) directly. */
  float u_sync = 0.0f;
  if (both_active)
  {
    float e_sync = (w_meas[BSP_MOTOR_LEFT] - w_ref[BSP_MOTOR_LEFT]) -
                   (w_meas[BSP_MOTOR_RIGHT] - w_ref[BSP_MOTOR_RIGHT]);
    sync_integral_rad = Clamp(sync_integral_rad + e_sync * dt,
                              -SYNC_INTEGRAL_LIMIT_RAD, SYNC_INTEGRAL_LIMIT_RAD);
    u_sync = Clamp(SYNC_KP_V * e_sync + SYNC_KI_V * sync_integral_rad,
                   -SYNC_VOLT_LIMIT, SYNC_VOLT_LIMIT);
  }
  else
  {
    sync_integral_rad = 0.0f;
  }

  float u_cmd[2] = {
    both_active ? Clamp(u_base[0] - u_sync, 0.0f, u_max) : u_base[0],
    both_active ? Clamp(u_base[1] + u_sync, 0.0f, u_max) : u_base[1],
  };

  for (unsigned i = 0; i < 2U; ++i)
  {
    WheelState *wheel = &wheels[i];
    const WheelConfig *config = &wheel_config[i];
    int16_t duty = 0;
    if (targets_cps[i] > 0.0f)
    {
      float pwm = Clamp(u_cmd[i] * (1000.0f / MOTOR_SUPPLY_VOLTS), 0.0f, max_duty);
      duty = (int16_t)((int16_t)(pwm + 0.5f) * config->duty_sign);
    }
    BSP_Motor_SetDuty((BSP_MotorId)i, duty);
    app_line_follower_status.target_counts_per_second[i] = targets_cps[i];
    app_line_follower_status.target_wheel_mps[i] = targets_cps[i] * wheel->meters_per_count;
    app_line_follower_status.duty_permille[i] = duty;
  }
}

static void FinishWheelTest(App_WheelPidTestState state)
{
  StopTracking();
  app_wheel_pid_test_command = 0U;
  app_wheel_pid_test_status.state = state;
}

static bool UpdateWheelTest(uint32_t now_ms, float dt)
{
  App_WheelPidTestState state = app_wheel_pid_test_status.state;
  bool active = state == APP_WHEEL_PID_ARMING || state == APP_WHEEL_PID_RUNNING;

  if (app_wheel_pid_test_command != 1U)
  {
    if (active) FinishWheelTest(APP_WHEEL_PID_CANCELLED);
    return state != APP_WHEEL_PID_INACTIVE;
  }

  if (!active)
  {
    StopTracking();
    app_wheel_pid_test_status = (App_WheelPidTestStatus){ .state = APP_WHEEL_PID_ARMING };
    wheel_test_started_ms = now_ms;
    return true;
  }

  if (state == APP_WHEEL_PID_ARMING)
  {
    if (now_ms - wheel_test_started_ms < WHEEL_TEST_ARM_MS) return true;
    ResetEncoderSamples();
    app_wheel_pid_test_status.state = APP_WHEEL_PID_RUNNING;
    wheel_test_started_ms = now_ms;
  }

  uint32_t elapsed_ms = now_ms - wheel_test_started_ms;
  app_wheel_pid_test_status.elapsed_ms = elapsed_ms;
  for (unsigned i = 0; i < 2U; ++i)
  {
    app_wheel_pid_test_status.encoder_delta[i] += wheels[i].delta;
    if (wheels[i].speed > app_wheel_pid_test_status.peak_speed_cps[i])
      app_wheel_pid_test_status.peak_speed_cps[i] = wheels[i].speed;
  }

  if (elapsed_ms >= WHEEL_TEST_ENCODER_CHECK_MS &&
      (app_wheel_pid_test_status.encoder_delta[BSP_MOTOR_LEFT] < WHEEL_TEST_MIN_ENCODER_COUNTS ||
       app_wheel_pid_test_status.encoder_delta[BSP_MOTOR_RIGHT] < WHEEL_TEST_MIN_ENCODER_COUNTS))
  {
    FinishWheelTest(APP_WHEEL_PID_ENCODER_FAULT);
    return true;
  }
  if (elapsed_ms >= WHEEL_TEST_DURATION_MS)
  {
    FinishWheelTest(APP_WHEEL_PID_DONE);
    return true;
  }

  DriveWheelsSynchronized(WHEEL_TEST_SPEED_CPS, WHEEL_TEST_SPEED_CPS,
                          dt, WHEEL_TEST_MAX_DUTY_PERMILLE);
  for (unsigned i = 0; i < 2U; ++i)
  {
    int16_t duty = app_line_follower_status.duty_permille[i];
    if (duty < 0) duty = -duty;
    if (duty > app_wheel_pid_test_status.peak_duty_permille[i])
      app_wheel_pid_test_status.peak_duty_permille[i] = duty;
  }
  return true;
}

static void StatusLedInit(void)
{
  __HAL_RCC_GPIOC_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET); /* Active-low LED off */
  GPIO_InitTypeDef gpio = {
    .Pin = GPIO_PIN_13,
    .Mode = GPIO_MODE_OUTPUT_PP,
    .Pull = GPIO_NOPULL,
    .Speed = GPIO_SPEED_FREQ_LOW,
  };
  HAL_GPIO_Init(GPIOC, &gpio);
}

static void StatusLedSet(bool on)
{
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void InitWheelControllers(void)
{
  for (unsigned i = 0; i < 2U; ++i)
  {
    const WheelConfig *config = &wheel_config[i];
    wheels[i].meters_per_count = WHEEL_CIRCUMFERENCE_M / (float)config->counts_per_wheel_rev;
    wheels[i].rad_per_count = (2.0f * 3.14159265f) / (float)config->counts_per_wheel_rev;
    wheels[i].km_rad_s_per_v =
        (config->gain_cps_per_pwm_fraction * wheels[i].rad_per_count) / MOTOR_SUPPLY_VOLTS;
    wheels[i].ki_v = 1.0f / (wheels[i].km_rad_s_per_v * SPEED_LOOP_LAMBDA_S);
    wheels[i].kp_v = wheels[i].ki_v * config->time_constant_s;
    wheels[i].integral_v = 0.0f;
  }
}

void App_LineFollower_Init(uint32_t now_ms)
{
  BSP_LineSensor_Init();
  BSP_LoadCell_Init();
  app_line_follower_status = (App_LineFollowerStatus){0};
  app_wheel_pid_test_status = (App_WheelPidTestStatus){0};
  app_line_follower_status.loadcell_calibrated = LOADCELL_COUNTS_PER_GRAM != 0.0f;
  for (unsigned i = 0; i < BSP_LINE_SENSOR_COUNT; ++i)
    app_line_follower_status.sensor_adc_min[i] = UINT16_MAX;

  /* Compute per-wheel model-matched PI + Feedforward gains in Volt units.
   * G_m(s) = Km / (tau*s + 1) => Kp = tau / (Km * lambda), Ki = 1 / (Km * lambda). */
  InitWheelControllers();

  /* The slower wheel sets the model-based straight-line limit at the PWM cap. */
  float left_max = wheel_config[BSP_MOTOR_LEFT].gain_cps_per_pwm_fraction *
                   wheels[BSP_MOTOR_LEFT].meters_per_count;
  float right_max = wheel_config[BSP_MOTOR_RIGHT].gain_cps_per_pwm_fraction *
                    wheels[BSP_MOTOR_RIGHT].meters_per_count;
  max_wheel_speed_mps = (left_max < right_max ? left_max : right_max) *
                        (MAX_DUTY_PERMILLE / 1000.0f);
  cruise_speed_mps = Clamp(REQUESTED_CRUISE_MPS, 0.0f, max_wheel_speed_mps);
  app_line_follower_status.requested_cruise_mps = REQUESTED_CRUISE_MPS;
  app_line_follower_status.limited_cruise_mps = cruise_speed_mps;

  sensor_active_mask = 0U;
  StopTracking();
  ResetEncoderSamples();
  sampled_ms = now_ms;
}

void App_LineFollower_Update(uint32_t now_ms)
{
  uint32_t elapsed_ms = now_ms - sampled_ms;
  if (elapsed_ms < CONTROL_PERIOD_MS) return;
  sampled_ms = now_ms;
  app_line_follower_status.sample_ms = now_ms;
  UpdateLoadCell(now_ms);

  if (elapsed_ms > MAX_CONTROL_GAP_MS)
  {
    if (app_wheel_pid_test_status.state == APP_WHEEL_PID_ARMING ||
        app_wheel_pid_test_status.state == APP_WHEEL_PID_RUNNING)
      FinishWheelTest(APP_WHEEL_PID_TIMING_FAULT);
    else
      StopTracking();
    ResetEncoderSamples();
    app_line_follower_status.adc_ok = 0U;
    sensor_active_mask = 0U;
    app_line_follower_status.sensor_mask = 0U;
    return;
  }

  float dt = (float)elapsed_ms * 0.001f;
  UpdateWheelSpeeds(dt);
  uint16_t adc[BSP_LINE_SENSOR_COUNT];
  bool adc_ok = BSP_LineSensor_Read(adc);
  app_line_follower_status.adc_ok = adc_ok;
  if (adc_ok)
  {
    for (unsigned i = 0; i < BSP_LINE_SENSOR_COUNT; ++i)
    {
      app_line_follower_status.sensor_adc[i] = adc[i];
      if (adc[i] < app_line_follower_status.sensor_adc_min[i])
        app_line_follower_status.sensor_adc_min[i] = adc[i];
      if (adc[i] > app_line_follower_status.sensor_adc_max[i])
        app_line_follower_status.sensor_adc_max[i] = adc[i];
    }
  }

  float error = 0.0f;
  if (!adc_ok) sensor_active_mask = 0U;
  bool line_valid = adc_ok && EstimateLinePosition(adc, &error);
  app_line_follower_status.sensor_mask = sensor_active_mask;
  app_line_follower_status.sensor_seen_mask |= sensor_active_mask;
  app_line_follower_status.line_error = error;
  if (UpdateWheelTest(now_ms, dt)) return;
  if (!line_valid)
  {
    StopTracking();
    return;
  }

  if (valid_samples < LINE_CONFIRM_SAMPLES)
  {
    ++valid_samples;
    if (valid_samples < LINE_CONFIRM_SAMPLES) return;
  }

  /* Hold the outer-loop correction between its updates. The inner speed
   * loops continue to read encoders and adjust PWM every control tick. */
  uint32_t line_elapsed_ms = now_ms - line_sampled_ms;
  if (!line_pid.initialized || line_elapsed_ms >= LINE_CONTROL_PERIOD_MS)
  {
    float line_dt = (float)(line_pid.initialized ? line_elapsed_ms : LINE_CONTROL_PERIOD_MS)
                    * 0.001f;
    float limit = Clamp(cruise_speed_mps, 0.0f, 0.5f * max_wheel_speed_mps);
    line_correction_mps = UpdatePid(&line_pid, &line_gains, error, error, line_dt,
                                    -limit, limit);
    line_sampled_ms = now_ms;
  }

  /* Preserve the requested speed difference with both targets in range. */
  float magnitude = line_correction_mps >= 0.0f ? line_correction_mps : -line_correction_mps;
  float base = Clamp(cruise_speed_mps, 0.0f, max_wheel_speed_mps - magnitude);
  float left_cps = (base + line_correction_mps) / wheels[BSP_MOTOR_LEFT].meters_per_count;
  float right_cps = (base - line_correction_mps) / wheels[BSP_MOTOR_RIGHT].meters_per_count;
  DriveWheelsSynchronized(left_cps, right_cps, dt, MAX_DUTY_PERMILLE);
  app_line_follower_status.tracking = 1U;
}

void App_InnerSync_Init(uint32_t now_ms)
{
  StatusLedInit();
  app_line_follower_status = (App_LineFollowerStatus){0};
  app_motor_test_status = (App_MotorTestStatus){0};
  app_wheel_pid_test_status = (App_WheelPidTestStatus){ .state = APP_WHEEL_PID_ARMING };
  InitWheelControllers();
  StopTracking();
  ResetEncoderSamples();
  inner_sync_started_ms = now_ms;
  inner_sync_state_started_ms = now_ms;
  inner_sync_phase = 0U;
  inner_sync_enc_sign[0] = wheel_config[0].encoder_sign;
  inner_sync_enc_sign[1] = wheel_config[1].encoder_sign;
  for (unsigned i = 0; i < 2U; ++i)
  {
    inner_sync_prev_raw[i] = BSP_Motor_ReadEncoder((BSP_MotorId)i);
    inner_sync_probe_counts[i] = 0;
  }
  sampled_ms = now_ms;
}

void App_InnerSync_Update(uint32_t now_ms)
{
  /* Visual status on BlackPill onboard LED (PC13, active-low):
   *  - Phase 0 (Wait 1s):               fast blink (100 ms)
   *  - Phase 1 (Detect / waiting enc):  double-blink (45% open-loop)
   *  - Phase 2 (Closed-loop sync):      solid ON (9.23 rad/s = 0.30 m/s) */
  if (inner_sync_phase == 0U)
  {
    StatusLedSet(((now_ms / 100U) & 1U) != 0U);
  }
  else if (inner_sync_phase == 1U)
  {
    uint32_t t = now_ms % 1000U;
    StatusLedSet((t < 100U) || (t >= 200U && t < 300U));
  }
  else
  {
    StatusLedSet(true);
  }

  uint32_t elapsed_ms = now_ms - sampled_ms;
  if (elapsed_ms < CONTROL_PERIOD_MS) return;
  sampled_ms = now_ms;
  app_line_follower_status.sample_ms = now_ms;

  float dt = (float)elapsed_ms * 0.001f;
  int16_t prev_duty[2] = {
    app_line_follower_status.duty_permille[0],
    app_line_follower_status.duty_permille[1],
  };

  /* Read encoders directly (BSP_MOTOR_LEFT = TIM4, BSP_MOTOR_RIGHT = TIM1). */
  uint16_t raw_cnt[2];
  int32_t raw_delta[2];
  float alpha = dt / (SPEED_FILTER_TAU_S + dt);
  for (unsigned i = 0; i < 2U; ++i)
  {
    WheelState *wheel = &wheels[i];
    raw_cnt[i] = BSP_Motor_ReadEncoder((BSP_MotorId)i);
    raw_delta[i] = BSP_Motor_EncoderDelta(raw_cnt[i], inner_sync_prev_raw[i]);
    inner_sync_prev_raw[i] = raw_cnt[i];
    wheel->previous_count = raw_cnt[i];
    wheel->delta = raw_delta[i] * inner_sync_enc_sign[i];
    app_line_follower_status.encoder_count[i] = raw_cnt[i];
    float speed = (float)wheel->delta / dt;
    wheel->speed += alpha * (speed - wheel->speed);
    app_line_follower_status.measured_counts_per_second[i] = wheel->speed;
    app_line_follower_status.measured_wheel_mps[i] = wheel->speed * wheel->meters_per_count;
  }
  app_line_follower_status.measured_vehicle_mps =
      0.5f * (app_line_follower_status.measured_wheel_mps[BSP_MOTOR_LEFT] +
              app_line_follower_status.measured_wheel_mps[BSP_MOTOR_RIGHT]);

  /* Log first 1200 samples (12 s) in App_MotorStepSample format. */
  uint32_t idx = app_motor_test_status.log_count;
  if (idx < 1200U && idx < APP_STEP_LOG_CAPACITY)
  {
    volatile App_MotorStepSample *s = &app_motor_step_log[idx];
    s->time_ms = now_ms - inner_sync_started_ms;
    s->elapsed_ms = elapsed_ms;
    s->duty_permille[0] = prev_duty[0];
    s->duty_permille[1] = prev_duty[1];
    s->encoder_delta[0] = raw_delta[0];
    s->encoder_delta[1] = raw_delta[1];
    s->encoder_count[0] = raw_cnt[0];
    s->encoder_count[1] = raw_cnt[1];
    app_motor_test_status.log_count = idx + 1U;
    if (elapsed_ms > CONTROL_PERIOD_MS) ++app_motor_test_status.late_samples;
  }

  uint32_t phase_elapsed = now_ms - inner_sync_state_started_ms;

  /* Phase 0: 1.0 s startup wait. */
  if (inner_sync_phase == 0U)
  {
    if (phase_elapsed >= INNER_SYNC_WAIT_MS)
    {
      inner_sync_probe_counts[0] = 0;
      inner_sync_probe_counts[1] = 0;
      inner_sync_phase = 1U;
      inner_sync_state_started_ms = now_ms;
    }
    return;
  }

  /* Phase 1: Spin both wheels gently at 45% for 300 ms to confirm encoder signs. */
  if (inner_sync_phase == 1U)
  {
    for (unsigned i = 0; i < 2U; ++i)
    {
      int16_t d = (int16_t)(INNER_SYNC_DETECT_DUTY_PERMILLE * wheel_config[i].duty_sign);
      BSP_Motor_SetDuty((BSP_MotorId)i, d);
      app_line_follower_status.duty_permille[i] = d;
      inner_sync_probe_counts[i] += raw_delta[i];
    }

    if (phase_elapsed >= INNER_SYNC_DETECT_MS)
    {
      int32_t a0 = inner_sync_probe_counts[0] < 0 ? -inner_sync_probe_counts[0] : inner_sync_probe_counts[0];
      int32_t a1 = inner_sync_probe_counts[1] < 0 ? -inner_sync_probe_counts[1] : inner_sync_probe_counts[1];
      if (a0 >= INNER_SYNC_MIN_DETECT_COUNTS && a1 >= INNER_SYNC_MIN_DETECT_COUNTS)
      {
        inner_sync_enc_sign[0] = inner_sync_probe_counts[0] >= 0 ? 1 : -1;
        inner_sync_enc_sign[1] = inner_sync_probe_counts[1] >= 0 ? 1 : -1;
        sync_integral_rad = 0.0f;
        wheels[0].integral_v = 0.0f;
        wheels[1].integral_v = 0.0f;
        wheels[0].speed = (float)a0 / ((float)phase_elapsed * 0.001f);
        wheels[1].speed = (float)a1 / ((float)phase_elapsed * 0.001f);
        app_wheel_pid_test_status = (App_WheelPidTestStatus){ .state = APP_WHEEL_PID_RUNNING };
        inner_sync_phase = 2U;
        inner_sync_state_started_ms = now_ms;
      }
      else
      {
        inner_sync_probe_counts[0] = 0;
        inner_sync_probe_counts[1] = 0;
        inner_sync_state_started_ms = now_ms;
      }
    }
    return;
  }

  /* Phase 2: Continuous closed-loop synchronized speed at 9.23 rad/s (0.30 m/s). */
  app_wheel_pid_test_status.elapsed_ms = phase_elapsed;
  for (unsigned i = 0; i < 2U; ++i)
  {
    app_wheel_pid_test_status.encoder_delta[i] += wheels[i].delta;
    if (wheels[i].speed > app_wheel_pid_test_status.peak_speed_cps[i])
      app_wheel_pid_test_status.peak_speed_cps[i] = wheels[i].speed;
  }

  float target_cps_l = INNER_SYNC_TARGET_RAD_S / wheels[BSP_MOTOR_LEFT].rad_per_count;
  float target_cps_r = INNER_SYNC_TARGET_RAD_S / wheels[BSP_MOTOR_RIGHT].rad_per_count;
  DriveWheelsSynchronized(target_cps_l, target_cps_r, dt, MAX_DUTY_PERMILLE);

  for (unsigned i = 0; i < 2U; ++i)
  {
    int16_t duty = app_line_follower_status.duty_permille[i];
    if (duty < 0) duty = -duty;
    if (duty > app_wheel_pid_test_status.peak_duty_permille[i])
      app_wheel_pid_test_status.peak_duty_permille[i] = duty;
  }
}
