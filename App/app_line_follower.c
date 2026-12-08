#include "app_line_follower.h"
#include "bsp_loadcell.h"
#include "bsp_motor.h"

#define CONTROL_PERIOD_MS 10U
#define LINE_CONTROL_PERIOD_MS 40U
#define MAX_CONTROL_GAP_MS 50U
#define LINE_CONFIRM_SAMPLES 3U
#define REQUESTED_CRUISE_MPS 0.400f
#define WHEEL_DIAMETER_M 0.065f
#define WHEEL_CIRCUMFERENCE_M (3.14159265f * WHEEL_DIAMETER_M)
#define MAX_DUTY_PERMILLE 600.0f
#define SPEED_FILTER_TAU_S 0.030f
#define SPEED_LOOP_LAMBDA_S 0.200f
#define SPEED_DERIVATIVE_TAU_S 0.015f
#define SS1_IS_LEFT 1 /* Set to 0 if the sensor board is mounted the other way. */
#define LOADCELL_STALE_MS 750U
#define WHEEL_TEST_ARM_MS 250U
#define WHEEL_TEST_DURATION_MS 2000U
#define WHEEL_TEST_ENCODER_CHECK_MS 500U
#define WHEEL_TEST_MIN_ENCODER_COUNTS 8
#define WHEEL_TEST_SPEED_CPS 2000.0f
#define WHEEL_TEST_MAX_DUTY_PERMILLE 550.0f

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
  float speed;
  float meters_per_count;
  PidGains gains;
  PidState pid;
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

/* Motor models mapped to the current wheels by encoder timer.
 * Use forward-normalized gain magnitudes here. */
static const WheelConfig wheel_config[2] = {
  [BSP_MOTOR_LEFT] = {
    .duty_sign = 1, .encoder_sign = -1,
    .counts_per_wheel_rev = BSP_MOTOR_LEFT_COUNTS_PER_WHEEL_REV,
    .gain_cps_per_pwm_fraction = 7895.8957f, .time_constant_s = 0.26450894f,
  },
  [BSP_MOTOR_RIGHT] = {
    .duty_sign = 1, .encoder_sign = 1,
    .counts_per_wheel_rev = BSP_MOTOR_RIGHT_COUNTS_PER_WHEEL_REV,
    .gain_cps_per_pwm_fraction = 7725.1911f, .time_constant_s = 0.1986906f,
  },
};

volatile App_LineFollowerStatus app_line_follower_status;
volatile uint32_t app_wheel_pid_test_command;
volatile App_WheelPidTestStatus app_wheel_pid_test_status;
static PidState line_pid;
static WheelState wheels[2];
static uint32_t sampled_ms;
static uint32_t line_sampled_ms;
static uint32_t wheel_test_started_ms;
static float max_wheel_speed_mps;
static float cruise_speed_mps;
static float line_correction_mps;
static uint8_t sensor_active_mask;
static uint8_t valid_samples;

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

  for (unsigned i = 0; i < 2U; ++i)
  {
    wheels[i].pid = (PidState){0};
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

static void DriveWheel(BSP_MotorId id, float target, float dt, float max_duty)
{
  WheelState *wheel = &wheels[id];
  const WheelConfig *config = &wheel_config[id];
  int16_t duty = 0;
  if (target > 0.0f)
  {
    float pwm = UpdatePid(&wheel->pid, &wheel->gains, target - wheel->speed,
                          -wheel->speed, dt, 0.0f, max_duty);
    duty = (int16_t)((int16_t)(pwm + 0.5f) * config->duty_sign);
  }
  else
  {
    wheel->pid = (PidState){0};
  }
  BSP_Motor_SetDuty(id, duty);
  app_line_follower_status.target_counts_per_second[id] = target;
  app_line_follower_status.target_wheel_mps[id] = target * wheel->meters_per_count;
  app_line_follower_status.duty_permille[id] = duty;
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

  for (unsigned i = 0; i < 2U; ++i)
  {
    DriveWheel((BSP_MotorId)i, WHEEL_TEST_SPEED_CPS, dt, WHEEL_TEST_MAX_DUTY_PERMILLE);
    int16_t duty = app_line_follower_status.duty_permille[i];
    if (duty < 0) duty = -duty;
    if (duty > app_wheel_pid_test_status.peak_duty_permille[i])
      app_wheel_pid_test_status.peak_duty_permille[i] = duty;
  }
  return true;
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

  /* Invert the nominal motor and speed-filter poles and set the desired
   * feedback time constant. Convert PWM fraction to permille for the BSP. */
  for (unsigned i = 0; i < 2U; ++i)
  {
    const WheelConfig *config = &wheel_config[i];
    float ki = 1000.0f / (config->gain_cps_per_pwm_fraction * SPEED_LOOP_LAMBDA_S);
    wheels[i].meters_per_count = WHEEL_CIRCUMFERENCE_M / (float)config->counts_per_wheel_rev;
    wheels[i].gains = (PidGains){
      .kp = ki * (config->time_constant_s + SPEED_FILTER_TAU_S),
      .ki = ki,
      .kd = ki * config->time_constant_s * SPEED_FILTER_TAU_S,
      .derivative_tau_s = SPEED_DERIVATIVE_TAU_S,
    };
  }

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
  DriveWheel(BSP_MOTOR_LEFT, left_cps, dt, MAX_DUTY_PERMILLE);
  DriveWheel(BSP_MOTOR_RIGHT, right_cps, dt, MAX_DUTY_PERMILLE);
  app_line_follower_status.tracking = 1U;
}
