#include "app_line_follower.h"
#include "app_motor_test.h"
#include "bsp_loadcell.h"
#include "bsp_motor.h"
#include "main.h"
#include <math.h>

/* ============================================================================
 * 1. HARDWARE & MECHANICAL PARAMETERS (ME4071 Spec + PDF Pages 1-5)
 * ============================================================================ */
#define MAX_DUTY_PERMILLE 1000.0f         /* Mở khóa 100% duty cycle */
#define CONTROL_PERIOD_MS 10U             /* 100 Hz outer FSF + inner speed loop */
#define MAX_CONTROL_GAP_MS 50U
#define START_WAIT_MS 1000U
#define LINE_CONFIRM_SAMPLES 3U

#define WHEEL_DIAMETER_M 0.065f           /* D = 65 mm */
#define WHEEL_RADIUS_M (0.5f * WHEEL_DIAMETER_M) /* r = 32.5 mm */
#define WHEEL_CIRCUMFERENCE_M (3.14159265f * WHEEL_DIAMETER_M)
#define TRACK_WIDTH_B_M 0.192f            /* b = 192 mm between drive wheels */
#define LOOKAHEAD_D_M 0.075f              /* d = 75 mm from wheel axle to S1..S7 */

#define MOTOR_SUPPLY_VOLTS 12.0f
#define SS1_IS_LEFT 1                     /* Set to 0 if sensor PCB is mounted reversed */

/* ============================================================================
 * 2. INNER SPEED LOOP (PI + Feedforward + Koren Cross-Coupling Sync)
 * ============================================================================ */
#define SPEED_FILTER_TAU_S 0.025f         /* 15 ms LPF on encoder velocity */
#define SPEED_LOOP_LAMBDA_S 0.130f        /* 0.10 s closed-loop target time constant */
#define SPEED_FF_SCALE 0.90f              /* Feedforward fraction u_ff = 0.85 * w_ref / Km */
#define SYNC_KP_V 0.20f                   /* Cross-coupling sync Kp [V*s/rad] */
#define SYNC_KI_V 2.0f                   /* Cross-coupling sync Ki [V/rad] */
#define SPEED_KD_V 0.0f                 /* Inner wheel derivative gain [V*s^2/rad] */
#define SYNC_INTEGRAL_LIMIT_RAD 2.0f
#define SYNC_VOLT_LIMIT 3.0f
#define HEAVY_LOAD_THRESHOLD_G 1500.0f    /* >= 1.5 kg -> 2 kg class */
#define HEAVY_LOAD_GAIN_SCALE 1.25f       /* +25% inner PI gain for 2 kg load */

/* ============================================================================
 * 3. OUTER FULL STATE-FEEDBACK CONTROLLER (PDF Pages 3-5)
 *    w_ref = k2 * e2 + k3 * e3 + ki * integral(e2)
 *    e3 = asin(clip((e2_dot_f + d * omega) / v, -0.85, +0.85))
 * ============================================================================ */
#define FSF_K2_RAD_S_PER_M 34.0f          /* Lateral gain k2 [rad/(s*m)] */
#define FSF_K3_PER_S 2.2f                 /* Heading gain k3 [1/s] */
#define FSF_KI_RAD_PER_M_S2 4.0f         /* Integral gain ki [rad/(s^2*m)] for R500/R800 */
#define FSF_KD_RAD_PER_M 0.45f             /* Derivative gain kd [rad/m] on de2/dt */
#define FSF_E2_INT_LIMIT_M_S 0.015f       /* Anti-windup clamp on integral(e2) */
#define FSF_E2_DOT_TAU_S 0.035f           /* tau_f for e2_dot_f low-pass filter (Page 4) */
#define FSF_E2_FILT_TAU_S 0.015f          /* Lọc thông thấp 12ms làm phẳng nhiễu ADC của e2 */
#define FSF_MIN_V_FOR_E3_MPS 0.08f        /* Guard divide-by-zero when starting from 0 */
#define FSF_MAX_SIN_E3 0.85f              /* asin clamp (~58 deg) */
#define FSF_OMEGA_MAX_RAD_S 1.75f         /* Max yaw rate command [rad/s] */

/* Dynamic cornering speed profile (matched to verified 0.30 m/s sync speed) */
#define V_STRAIGHT_0KG_MPS 0.39f
#define V_STRAIGHT_1KG_MPS 0.36f
#define V_STRAIGHT_2KG_MPS 0.33f
#define V_LEAVE_LOADING_MPS 0.25f
#define V_MIN_CORNER_MPS 0.23f
#define V_DROP_PER_OMEGA 0.04f            /* Slow down with |omega_ref| */
#define V_DROP_PER_E2 0.6f                /* Slow down with |e2| [m] */

/* ============================================================================
 * 4. MISSION LOGIC (De bai 1: Start -> Load 1kg/2kg -> R500 -> Y-Branch -> Finish)
 * ============================================================================ */
#define LOAD_BAR_MIN_DIST_M 0.30f         /* Ignore cross-bar in first 300 mm from Start */
#define LOAD_BAR_MIN_SENSORS 4U           /* 50 mm bar triggers >= 4 consecutive sensors */
#define LOAD_BAR_MIN_WEIGHT 3.6f          /* Or sum(w_i) >= 3.6 */
#define LOAD_BAR_CONFIRM_TICKS 2U         /* 20 ms debounce */

#define LEAVE_LOADING_MIN_DIST_M 0.15f    /* Clear 26 mm bar completely before Y logic */
#define Y_WIDEN_ENABLE_DIST_M 1.30f       /* After R500 U-turn (~1.57 m) -> entering Y */
#define FINISH_ENABLE_DIST_M 3.40f        /* Near end of 1500 mm final straight (~4.2 m) */
#define FINISH_LINE_END_MS 60U           /* White floor for 60 ms after 3.4 m -> Finish */
#define LINE_LOST_GRACE_MS 250U           /* Brief hold on transient line loss */

/* HX711 Loadcell weighing parameters (set ENABLE_LOADCELL to 1 after calibrating) */
#define ENABLE_LOADCELL 0
#define LOADCELL_STALE_MS 750U
#define LOADCELL_MIN_DETECT_G 500.0f      /* >= 500 g means cargo has been placed */
#define LOADCELL_STABLE_BAND_G 80.0f      /* +/- 80 g stability band (hand removed) */
#define LOADCELL_STABLE_MS 1000U          /* Must remain stable for 1.0 s */
#define LOADCELL_CLASS_THRESHOLD_G 1500.0f /* < 1.5 kg -> 1 kg (LEFT); >= 1.5 kg -> 2 kg (RIGHT) */
#define UNCAIBRATED_WAIT_MS 3000U         /* Wait 3 s at loading bar if HX711 not yet calibrated */
#define UNCAIBRATED_DEFAULT_BRANCH APP_BRANCH_LEFT

/* Fill these from a no-load reading and a known 1 kg reference weight. */
#define LOADCELL_ZERO_RAW 0
#define LOADCELL_COUNTS_PER_GRAM 0.0f

/* Commissioning test macros */
#define WHEEL_TEST_ARM_MS 250U
#define WHEEL_TEST_DURATION_MS 2000U
#define WHEEL_TEST_ENCODER_CHECK_MS 500U
#define WHEEL_TEST_MIN_ENCODER_COUNTS 8
#define WHEEL_TEST_SPEED_CPS 5817.0f      /* 9.23 rad/s = 0.300 m/s for 3960 counts/rev */
#define WHEEL_TEST_MAX_DUTY_PERMILLE 1000.0f
#define INNER_SYNC_WAIT_MS 1000U
#define INNER_SYNC_DETECT_MS 500U
#define INNER_SYNC_COAST_MS 300U
#define INNER_SYNC_DETECT_DUTY_PERMILLE 450
#define INNER_SYNC_MIN_DETECT_COUNTS 5
#define INNER_SYNC_TARGET_RAD_S 9.23f     /* v = 9.23 * 0.0325 = 0.300 m/s */

#define Y_WIDEN_DISABLE_DIST_M 2.35f      /* Disable Y bias after exiting R800 onto final straight */

_Static_assert(BSP_MOTOR_LEFT_COUNTS_PER_WHEEL_REV > 0U &&
               BSP_MOTOR_RIGHT_COUNTS_PER_WHEEL_REV > 0U,
               "Wheel speed control requires positive counts per revolution");

/* ============================================================================
 * 5. TYPES & CALIBRATION TABLES
 * ============================================================================ */
typedef struct {
  uint16_t floor_adc;
  uint16_t line_adc;
  uint16_t release_adc;
  uint16_t detect_adc;
} SensorCalibration;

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
  float kd_v; /* V * s^2 / rad */
  float integral_v;
  float prev_w_meas;
} WheelState;

typedef struct {
  bool valid;
  uint8_t cluster_count;
  uint8_t max_cluster_width;
  float total_weight;
  float e2_m; /* Lateral error at sensor bar [m], + = line on right. */
} LineFrame;

/* Physical lateral coordinates x_i [m] of S1..S7 (PDF Pages 1 & 2, pitch 13 mm). */
static const float sensor_x_m[BSP_LINE_SENSOR_COUNT] = {
  -0.039f, -0.026f, -0.013f, 0.000f, +0.013f, +0.026f, +0.039f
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

/* Motor models mapped to verified hardware timers and measured forward signs
 * (verified from RAM dump 0x2000017C: phase=5, enc_id={0=TIM4, 1=TIM1}, sign={-1, +1}):
 * Left = PA15/PA11/PA10 + TIM4 (PB6/PB7), Right = PB3/PB4/PB5 + TIM1 (PA8/PA9). */
static const WheelConfig wheel_config[2] = {
  [BSP_MOTOR_LEFT] = {
    .duty_sign = 1, .encoder_sign = -1,
    .counts_per_wheel_rev = BSP_MOTOR_LEFT_COUNTS_PER_WHEEL_REV,
    .gain_cps_per_pwm_fraction = 7725.1911f, .time_constant_s = 0.1986906f,
  },
  [BSP_MOTOR_RIGHT] = {
    .duty_sign = 1, .encoder_sign = 1,
    .counts_per_wheel_rev = BSP_MOTOR_RIGHT_COUNTS_PER_WHEEL_REV,
    .gain_cps_per_pwm_fraction = 7895.8957f, .time_constant_s = 0.26450894f,
  },
};

/* ============================================================================
 * 6. MODULE STATE
 * ============================================================================ */
volatile App_LineFollowerStatus app_line_follower_status;
volatile uint32_t app_wheel_pid_test_command;
volatile App_WheelPidTestStatus app_wheel_pid_test_status;

static WheelState wheels[2];
static float sync_integral_rad;
static uint32_t sampled_ms;
static uint32_t wheel_test_started_ms;
static float max_wheel_speed_mps;
static uint8_t sensor_active_mask;
static uint8_t valid_samples;

/* Outer Full State-Feedback state */
static float fsf_e2_prev_m;
static float fsf_e2_filt_m;
static float fsf_e2_dot_f_mps;
static float fsf_e2_int_m_s;
static float fsf_de2_dt_f_mps;
static uint8_t fsf_initialized;
static float last_valid_e2_m;

/* Mission state machine */
static App_MissionState mission_state;
static App_BranchChoice selected_branch;
static uint32_t mission_state_started_ms;
static uint32_t line_lost_ms;
static uint8_t load_bar_ticks;
static float distance_m;
static float distance_at_load_m;
static uint8_t load_stable_active;
static uint32_t load_stable_started_ms;
static float load_stable_ref_g;
static float load_stable_sum_g;
static uint32_t load_stable_count;

/* Standalone inner-loop sync test state
 * 0=wait, 1=probe M0, 2=coast, 3=probe M1, 4=coast, 5=closed-loop sync, 6=open-loop fallback */
static uint32_t inner_sync_started_ms;
static uint32_t inner_sync_state_started_ms;
static uint8_t inner_sync_phase;
static uint8_t inner_sync_enc_id[2];
static int8_t inner_sync_enc_sign[2];
static uint16_t inner_sync_prev_raw[2];
static int32_t inner_sync_probe_counts[2];

/* ============================================================================
 * 7. HELPERS
 * ============================================================================ */
static float Clamp(float value, float minimum, float maximum)
{
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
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

static void UpdateMissionLed(uint32_t now_ms)
{
  switch (mission_state)
  {
    case APP_MISSION_TO_LOADING:
    case APP_MISSION_LEAVE_LOADING:
    case APP_MISSION_TO_BRANCH:
      StatusLedSet(true); /* Solid ON while actively tracking */
      break;
    case APP_MISSION_WAIT_LOAD:
    {
      uint32_t t = now_ms % 1000U;
      StatusLedSet((t < 100U) || (t >= 200U && t < 300U)); /* Double-blink waiting for load */
      break;
    }
    case APP_MISSION_FINISHED:
      StatusLedSet(((now_ms / 500U) & 1U) != 0U); /* Slow blink when finished */
      break;
    default:
      StatusLedSet(((now_ms / 100U) & 1U) != 0U); /* Fast blink waiting/lost */
      break;
  }
}

static void ResetOuterFsf(void)
{
  fsf_e2_prev_m = 0.0f;
  fsf_e2_filt_m = 0.0f;
  fsf_e2_dot_f_mps = 0.0f;
  fsf_de2_dt_f_mps = 0.0f;
  fsf_e2_int_m_s = 0.0f;
  fsf_initialized = 0U;
  app_line_follower_status.e2_dot_mps = 0.0f;
  app_line_follower_status.e3_rad = 0.0f;
  app_line_follower_status.omega_ref_rad_s = 0.0f;
  app_line_follower_status.v_ref_mps = 0.0f;
}

static void StopTracking(void)
{
  BSP_Motor_StopAll();
  ResetOuterFsf();
  valid_samples = 0U;
  app_line_follower_status.tracking = 0U;
  app_line_follower_status.line_error = 0.0f;
  app_line_follower_status.e2_mm = 0.0f;

  sync_integral_rad = 0.0f;
  for (unsigned i = 0; i < 2U; ++i)
    {
      wheels[i].integral_v = 0.0f;
      wheels[i].prev_w_meas = 0.0f;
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
    wheels[i].kd_v = SPEED_KD_V;
    wheels[i].integral_v = 0.0f;
    wheels[i].prev_w_meas = 0.0f;
  }
}

static void UpdateWheelSpeeds(float dt)
{
  float alpha = dt / (SPEED_FILTER_TAU_S + dt);
  float dist_step = 0.0f;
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
    dist_step += 0.5f * (float)wheel->delta * wheel->meters_per_count;
  }
  if (dist_step > 0.0f) distance_m += dist_step;
  app_line_follower_status.distance_m = distance_m;
  app_line_follower_status.distance_since_load_m =
      (distance_m > distance_at_load_m) ? (distance_m - distance_at_load_m) : 0.0f;
  app_line_follower_status.measured_vehicle_mps =
      0.5f * (app_line_follower_status.measured_wheel_mps[BSP_MOTOR_LEFT] +
              app_line_follower_status.measured_wheel_mps[BSP_MOTOR_RIGHT]);
}

#if ENABLE_LOADCELL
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
#endif

/* ============================================================================
 * 8. SENSOR NORMALIZATION, CLUSTER SPLITTING & e2 COMPUTATION (PDF Pages 1-3)
 * ============================================================================ */
static LineFrame ProcessLineSensors(const uint16_t adc[BSP_LINE_SENSOR_COUNT],
                                    App_BranchChoice branch,
                                    bool allow_widen_bias)
{
  LineFrame frame = {0};
  float w_ord[BSP_LINE_SENSOR_COUNT];
  uint8_t active_raw = 0U;
  uint8_t active_ord = 0U;

  for (unsigned i = 0; i < BSP_LINE_SENSOR_COUNT; ++i)
  {
    const SensorCalibration *cal = &sensor_calibration[i];
    int32_t span = (int32_t)cal->line_adc - cal->floor_adc;
    if (span == 0)
    {
      sensor_active_mask = 0U;
      return frame;
    }
    float scale = 1.0f / (float)span;
    float release = (float)((int32_t)cal->release_adc - cal->floor_adc) * scale;
    float detect = (float)((int32_t)cal->detect_adc - cal->floor_adc) * scale;
    if (release <= 0.0f || detect <= release || detect >= 1.0f)
    {
      sensor_active_mask = 0U;
      return frame;
    }

    /* PDF Page 1: w_i = clip((V_i - V_white) / (V_black - V_white), 0, 1) */
    float w = Clamp((float)((int32_t)adc[i] - cal->floor_adc) * scale, 0.0f, 1.0f);
    app_line_follower_status.sensor_strength[i] = w;

    uint8_t raw_bit = (uint8_t)(1U << i);
    float threshold = (sensor_active_mask & raw_bit) ? release : detect;
    bool is_black = (w > threshold);
    if (is_black) active_raw |= raw_bit;

    /* Order index 0..6 from physical LEFT (-39 mm) to physical RIGHT (+39 mm). */
    unsigned ord = SS1_IS_LEFT ? i : (BSP_LINE_SENSOR_COUNT - 1U - i);
    w_ord[ord] = w;
    frame.total_weight += w;
    if (is_black) active_ord |= (uint8_t)(1U << ord);
  }
  sensor_active_mask = active_raw;

  if (active_ord == 0U)
    return frame;

  /* Identify all contiguous black clusters [start, end] from left to right. */
  uint8_t c_start[4];
  uint8_t c_end[4];
  uint8_t c_count = 0U;
  uint8_t max_w = 0U;
  unsigned i = 0U;
  while (i < BSP_LINE_SENSOR_COUNT)
  {
    if ((active_ord & (1U << i)) != 0U)
    {
      uint8_t s = (uint8_t)i;
      while (i < BSP_LINE_SENSOR_COUNT && (active_ord & (1U << i)) != 0U) ++i;
      uint8_t e = (uint8_t)(i - 1U);
      uint8_t width = (uint8_t)(e - s + 1U);
      if (width > max_w) max_w = width;
      if (c_count < 4U)
      {
        c_start[c_count] = s;
        c_end[c_count] = e;
        ++c_count;
      }
    }
    else
    {
      ++i;
    }
  }
  frame.cluster_count = c_count;
  frame.max_cluster_width = max_w;

  /* Select which sensors contribute to e2:
   *  - 2+ clusters (Y-junction split): Left cluster for 1 kg, Right cluster for 2 kg.
   *  - Single widening cluster (>= 4 sensors) at Y entry: bias toward outer 2 sensors
   *    on the selected side so robot smoothly enters the chosen R800 branch.
   *  - Normal single cluster: all sensors in the cluster. */
  uint8_t sel_start = c_start[0];
  uint8_t sel_end = c_end[0];
  if (c_count >= 2U)
  {
    if (branch == APP_BRANCH_RIGHT)
    {
      sel_start = c_start[c_count - 1U];
      sel_end = c_end[c_count - 1U];
    }
    else
    {
      sel_start = c_start[0];
      sel_end = c_end[0];
    }
  }
  else if (allow_widen_bias && (sel_end - sel_start + 1U) >= 4U)
  {
    if (branch == APP_BRANCH_LEFT)
    {
      sel_end = (uint8_t)(sel_start + 1U);
    }
    else if (branch == APP_BRANCH_RIGHT)
    {
      sel_start = (uint8_t)(sel_end - 1U);
    }
  }

  /* Weighted average e2 = sum(x_i * w_i) / sum(w_i) [m] (PDF Page 3). */
  unsigned avg_start = sel_start;
  unsigned avg_end = sel_end;
  if (c_count == 1U && (sel_end - sel_start + 1U) <= 3U)
  {
    if (avg_start > 0U) --avg_start;
    if (avg_end + 1U < BSP_LINE_SENSOR_COUNT) ++avg_end;
  }

  float num = 0.0f;
  float den = 0.0f;
  if (c_count == 1U && !allow_widen_bias)
  {
    for (unsigned k = 0U; k < BSP_LINE_SENSOR_COUNT; ++k)
    {
      float w_clean = w_ord[k] - 0.08f;
      if (w_clean > 0.0f)
      {
        num += sensor_x_m[k] * w_clean;
        den += w_clean;
      }
    }
  }
  else
  {
    for (unsigned k = sel_start; k <= sel_end; ++k)
    {
      num += sensor_x_m[k] * w_ord[k];
      den += w_ord[k];
    }
  }
  if (den <= 1e-4f)
    return frame;

  frame.e2_m = Clamp(num / den, -0.039f, +0.039f);
  frame.valid = true;
  return frame;
}

/* ============================================================================
 * 9. INNER SYNCHRONIZED SPEED LOOP (PI + Feedforward + Cross-Coupling Sync)
 * ============================================================================ */
static void DriveWheelsSynchronized(float left_target_cps, float right_target_cps,
                                    float dt, float max_duty)
{
  const float targets_cps[2] = {left_target_cps, right_target_cps};
  const float u_max = MOTOR_SUPPLY_VOLTS * (max_duty / 1000.0f);
  float gain_scale = 1.0f;
  if (selected_branch == APP_BRANCH_RIGHT ||
      (app_line_follower_status.loadcell_calibrated &&
       app_line_follower_status.loadcell_ok &&
       app_line_follower_status.loadcell_grams >= HEAVY_LOAD_THRESHOLD_G))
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
      float kd = wheel->kd_v * gain_scale;
      float dw_dt = (w_meas[i] - wheel->prev_w_meas) / dt;
      wheel->prev_w_meas = w_meas[i];

      float u_ff = SPEED_FF_SCALE * (w_ref[i] / wheel->km_rad_s_per_v);
      float u_d = -kd * dw_dt;
      float u_unsat = u_ff + kp * err + wheel->integral_v + u_d;
      if (!((u_unsat > u_max && err > 0.0f) || (u_unsat < 0.0f && err < 0.0f)))
      {
        wheel->integral_v = Clamp(wheel->integral_v + ki * err * dt, -u_max, u_max);
      }
      u_base[i] = Clamp(u_ff + kp * err + wheel->integral_v + u_d, 0.0f, u_max);
    }
    else
    {
      wheel->integral_v = 0.0f;
      wheel->prev_w_meas = w_meas[i];
      u_base[i] = 0.0f;
    }
  }

  /* Saturation-aware Koren cross-coupling synchronization on differential
   * velocity tracking error: (w_L - w_L_ref) - (w_R - w_R_ref). */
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

/* ============================================================================
 * 10. OUTER FULL STATE-FEEDBACK CONTROL STEP (PDF Pages 3-5)
 * ============================================================================ */
static void StepFullStateFeedback(float e2_m, float v_straight_mps, float dt)
{
	/* 1. Tính vận tốc thực tế v_meas và omega_meas từ Encoder */
	  float w_L_meas = wheels[BSP_MOTOR_LEFT].speed * wheels[BSP_MOTOR_LEFT].rad_per_count;
	  float w_R_meas = wheels[BSP_MOTOR_RIGHT].speed * wheels[BSP_MOTOR_RIGHT].rad_per_count;
	  float v_meas = 0.5f * WHEEL_RADIUS_M * (w_L_meas + w_R_meas);
	  float omega_meas = (WHEEL_RADIUS_M / TRACK_WIDTH_B_M) * (w_L_meas - w_R_meas);

	  /* 2. Làm phẳng e2_m (12ms) + lọc đồng bộ đạo hàm tính góc lệch hướng e3 */
	  float e3_rad = 0.0f;
	  if (fsf_initialized)
	  {
	    float alpha_e2 = FSF_E2_FILT_TAU_S / (FSF_E2_FILT_TAU_S + dt);
	    fsf_e2_filt_m = alpha_e2 * fsf_e2_filt_m + (1.0f - alpha_e2) * e2_m;

	    float alpha_d = FSF_E2_DOT_TAU_S / (FSF_E2_DOT_TAU_S + dt);
	    float e2_dot_raw = (fsf_e2_filt_m - fsf_e2_prev_m) / dt;

	    fsf_de2_dt_f_mps = alpha_d * fsf_de2_dt_f_mps + (1.0f - alpha_d) * e2_dot_raw;
	    fsf_e2_dot_f_mps = fsf_de2_dt_f_mps;

	    if (v_meas > FSF_MIN_V_FOR_E3_MPS)
	    {
	      float sin_arg = Clamp(fsf_de2_dt_f_mps / v_meas, -FSF_MAX_SIN_E3, FSF_MAX_SIN_E3);
	      e3_rad = asinf(sin_arg);
	    }
	  }
	  else
	  {
	    fsf_e2_filt_m = e2_m;
	    fsf_e2_dot_f_mps = 0.0f;
	    fsf_de2_dt_f_mps = 0.0f;
	    fsf_initialized = 1U;
	  }

	  /* 3. Xả bớt tích phân khi cắt qua tâm line hoặc đã đi thẳng ổn định sau cua */
	  if ((fsf_e2_filt_m > 0.0f && fsf_e2_prev_m < 0.0f) ||
	      (fsf_e2_filt_m < 0.0f && fsf_e2_prev_m > 0.0f))
	  {
	    fsf_e2_int_m_s *= 0.5f;
	  }
	  else if (fabsf(fsf_e2_filt_m) < 0.004f && fabsf(e3_rad) < 0.05f)
	  {
	    fsf_e2_int_m_s *= 0.90f;
	  }
	  fsf_e2_prev_m = fsf_e2_filt_m;

	  /* 4. Full State-Feedback + Integral action */
	  fsf_e2_int_m_s = Clamp(fsf_e2_int_m_s + fsf_e2_filt_m * dt,
	                         -FSF_E2_INT_LIMIT_M_S, FSF_E2_INT_LIMIT_M_S);
	  float omega_ref = Clamp(FSF_K2_RAD_S_PER_M * fsf_e2_filt_m +
	                          FSF_K3_PER_S * e3_rad +
	                          FSF_KI_RAD_PER_M_S2 * fsf_e2_int_m_s +
	                          FSF_KD_RAD_PER_M * fsf_de2_dt_f_mps,
	                          -FSF_OMEGA_MAX_RAD_S, FSF_OMEGA_MAX_RAD_S);
  /* 5. Dynamic cornering speed scaling (reduces v on R500/R800 to prevent saturation) */
	float abs_w = omega_ref >= 0.0f ? omega_ref : -omega_ref;
	float abs_e2 = fsf_e2_filt_m >= 0.0f ? fsf_e2_filt_m : -fsf_e2_filt_m;
  float v_cap = v_straight_mps < max_wheel_speed_mps ? v_straight_mps : max_wheel_speed_mps;
  float v_ref = v_cap - V_DROP_PER_OMEGA * abs_w - V_DROP_PER_E2 * abs_e2;
  float v_outer_limit = max_wheel_speed_mps - 0.5f * TRACK_WIDTH_B_M * abs_w;
  if (v_ref > v_outer_limit) v_ref = v_outer_limit;
  if (v_ref < V_MIN_CORNER_MPS) v_ref = V_MIN_CORNER_MPS;
  if (v_ref > v_cap) v_ref = v_cap;

  /* 6. Inverse kinematics matching PDF Page 4 convention (omega > 0 -> wL > wR) */
  float v_L = Clamp(v_ref + 0.5f * TRACK_WIDTH_B_M * omega_ref, 0.0f, max_wheel_speed_mps);
  float v_R = Clamp(v_ref - 0.5f * TRACK_WIDTH_B_M * omega_ref, 0.0f, max_wheel_speed_mps);
  float left_cps = v_L / wheels[BSP_MOTOR_LEFT].meters_per_count;
  float right_cps = v_R / wheels[BSP_MOTOR_RIGHT].meters_per_count;

  /* 7. Inner synchronized speed loop */
  DriveWheelsSynchronized(left_cps, right_cps, dt, MAX_DUTY_PERMILLE);

  /* Telemetry */
  app_line_follower_status.e2_mm = e2_m * 1000.0f;
  app_line_follower_status.line_error = Clamp(e2_m / 0.039f, -1.0f, 1.0f);
  app_line_follower_status.e2_dot_mps = fsf_e2_dot_f_mps;
  app_line_follower_status.e3_rad = e3_rad;
  app_line_follower_status.omega_ref_rad_s = omega_ref;
  app_line_follower_status.v_ref_mps = v_ref;
  app_line_follower_status.tracking = 1U;
}

/* ============================================================================
 * 11. LIVE-EXPRESSION WHEEL PID TEST (Legacy debug trigger)
 * ============================================================================ */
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

/* ============================================================================
 * 12. MAIN LINE FOLLOWER + CARGO DISTRIBUTION MISSION (De bai 1)
 * ============================================================================ */
void App_LineFollower_Init(uint32_t now_ms)
{
  StatusLedInit();
  BSP_LineSensor_Init();
#if ENABLE_LOADCELL
  BSP_LoadCell_Init();
#endif
  app_line_follower_status = (App_LineFollowerStatus){0};
  app_wheel_pid_test_status = (App_WheelPidTestStatus){0};
  app_line_follower_status.loadcell_calibrated = (ENABLE_LOADCELL && LOADCELL_COUNTS_PER_GRAM != 0.0f);
  for (unsigned i = 0; i < BSP_LINE_SENSOR_COUNT; ++i)
      app_line_follower_status.sensor_adc_min[i] = UINT16_MAX;

  InitWheelControllers();

  float left_max = wheel_config[BSP_MOTOR_LEFT].gain_cps_per_pwm_fraction *
                   wheels[BSP_MOTOR_LEFT].meters_per_count;
  float right_max = wheel_config[BSP_MOTOR_RIGHT].gain_cps_per_pwm_fraction *
                    wheels[BSP_MOTOR_RIGHT].meters_per_count;
  max_wheel_speed_mps = (left_max < right_max ? left_max : right_max) *
                        (MAX_DUTY_PERMILLE / 1000.0f);
  app_line_follower_status.requested_cruise_mps = V_STRAIGHT_0KG_MPS;
  app_line_follower_status.limited_cruise_mps =
      Clamp(V_STRAIGHT_0KG_MPS, 0.0f, max_wheel_speed_mps);

  sensor_active_mask = 0U;
  mission_state = APP_MISSION_START_WAIT;
  selected_branch = APP_BRANCH_NONE;
  mission_state_started_ms = now_ms;
  line_lost_ms = 0U;
  load_bar_ticks = 0U;
  distance_m = 0.0f;
  distance_at_load_m = 0.0f;
  load_stable_active = 0U;
  load_stable_started_ms = now_ms;
  load_stable_ref_g = 0.0f;
  load_stable_sum_g = 0.0f;
  load_stable_count = 0U;
  last_valid_e2_m = 0.0f;
  app_line_follower_status.mission_state = mission_state;
  app_line_follower_status.selected_branch = selected_branch;

  StopTracking();
  ResetEncoderSamples();
  sampled_ms = now_ms;
}

void App_LineFollower_Update(uint32_t now_ms)
{
  UpdateMissionLed(now_ms);

  uint32_t elapsed_ms = now_ms - sampled_ms;
  if (elapsed_ms < CONTROL_PERIOD_MS) return;
  sampled_ms = now_ms;
  app_line_follower_status.sample_ms = now_ms;
#if ENABLE_LOADCELL
  UpdateLoadCell(now_ms);
#endif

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
  else
  {
    sensor_active_mask = 0U;
  }

  bool allow_widen_bias = (mission_state == APP_MISSION_TO_BRANCH) &&
                          (app_line_follower_status.distance_since_load_m >= Y_WIDEN_ENABLE_DIST_M) &&
                          (app_line_follower_status.distance_since_load_m <= Y_WIDEN_DISABLE_DIST_M);
  LineFrame frame = {0};
  if (adc_ok)
    frame = ProcessLineSensors(adc, selected_branch, allow_widen_bias);

  app_line_follower_status.sensor_mask = sensor_active_mask;
  app_line_follower_status.sensor_seen_mask |= sensor_active_mask;
  app_line_follower_status.cluster_count = frame.cluster_count;
  app_line_follower_status.mission_state = mission_state;
  app_line_follower_status.selected_branch = selected_branch;

  if (UpdateWheelTest(now_ms, dt)) return;

  /* Finished state: remain safely stopped until MCU reset. */
  if (mission_state == APP_MISSION_FINISHED)
  {
    StopTracking();
    return;
  }

  /* State 0: Startup wait (1.0 s) + 3 consecutive valid line frames. */
  if (mission_state == APP_MISSION_START_WAIT)
  {
    if ((now_ms - mission_state_started_ms) < START_WAIT_MS || !frame.valid)
    {
      StopTracking();
      return;
    }
    ++valid_samples;
    if (valid_samples >= LINE_CONFIRM_SAMPLES)
    {
      mission_state = APP_MISSION_TO_LOADING;
      mission_state_started_ms = now_ms;
      load_bar_ticks = 0U;
      line_lost_ms = 0U;
      ResetOuterFsf();
      app_line_follower_status.mission_state = mission_state;
    }
    return;
  }

  /* State 2: Stopped at Loading Zone (50x26 mm bar), waiting for 1 kg or 2 kg load. */
  if (mission_state == APP_MISSION_WAIT_LOAD)
  {
    StopTracking();
    if (app_line_follower_status.loadcell_calibrated)
    {
      if (app_line_follower_status.loadcell_ok &&
          app_line_follower_status.loadcell_grams >= LOADCELL_MIN_DETECT_G)
      {
        float g = app_line_follower_status.loadcell_grams;
        if (!load_stable_active)
        {
          load_stable_active = 1U;
          load_stable_started_ms = now_ms;
          load_stable_ref_g = g;
          load_stable_sum_g = g;
          load_stable_count = 1U;
        }
        else if (fabsf(g - load_stable_ref_g) <= LOADCELL_STABLE_BAND_G)
        {
          load_stable_sum_g += g;
          ++load_stable_count;
          if ((now_ms - load_stable_started_ms) >= LOADCELL_STABLE_MS)
          {
            float avg_g = load_stable_sum_g / (float)load_stable_count;
            selected_branch = (avg_g < LOADCELL_CLASS_THRESHOLD_G) ?
                              APP_BRANCH_LEFT : APP_BRANCH_RIGHT;
            distance_at_load_m = distance_m;
            mission_state = APP_MISSION_LEAVE_LOADING;
            mission_state_started_ms = now_ms;
            line_lost_ms = 0U;
            ResetOuterFsf();
          }
        }
        else
        {
          /* Weight still fluctuating (hand placing box) -> restart stability window. */
          load_stable_started_ms = now_ms;
          load_stable_ref_g = g;
          load_stable_sum_g = g;
          load_stable_count = 1U;
        }
      }
      else
      {
        load_stable_active = 0U;
      }
    }
    else
    {
      /* HX711 not calibrated yet: hold 3 s at loading bar then continue with default branch. */
      if ((now_ms - mission_state_started_ms) >= UNCAIBRATED_WAIT_MS)
      {
        selected_branch = UNCAIBRATED_DEFAULT_BRANCH;
        distance_at_load_m = distance_m;
        mission_state = APP_MISSION_LEAVE_LOADING;
        mission_state_started_ms = now_ms;
        line_lost_ms = 0U;
        ResetOuterFsf();
      }
    }
    app_line_follower_status.mission_state = mission_state;
    app_line_follower_status.selected_branch = selected_branch;
    return;
  }

  /* Handle line-lost / end-of-track detection during driving states. */
  if (!frame.valid)
  {
    line_lost_ms += elapsed_ms;

    /* Vùng đích cuối hành trình: giữ thẳng tay lái và phanh êm 2 bánh, KHÔNG bẻ lái cứu line */
    if (mission_state == APP_MISSION_TO_BRANCH &&
        app_line_follower_status.distance_since_load_m >= FINISH_ENABLE_DIST_M)
    {
      if (line_lost_ms >= FINISH_LINE_END_MS)
      {
        mission_state = APP_MISSION_FINISHED;
        app_line_follower_status.mission_state = mission_state;
        StopTracking();
      }
      else
      {
        ResetOuterFsf();
        DriveWheelsSynchronized(0.0f, 0.0f, dt, MAX_DUTY_PERMILLE);
      }
      return;
    }

    /* Brief recovery hold for transient glitch; stop safely if truly off-line. */
    if (line_lost_ms <= LINE_LOST_GRACE_MS && mission_state != APP_MISSION_LINE_LOST)
    {
      float hold_e2 = (last_valid_e2_m >= 0.0f) ? +0.039f : -0.039f;
      StepFullStateFeedback(hold_e2, V_MIN_CORNER_MPS, dt);
      return;
    }
    mission_state = APP_MISSION_LINE_LOST;
    app_line_follower_status.mission_state = mission_state;
    StopTracking();
    return;
  }

  line_lost_ms = 0U;
  last_valid_e2_m = frame.e2_m;

  /* Resume automatically if line re-enters sensor array after LINE_LOST. */
  if (mission_state == APP_MISSION_LINE_LOST)
  {
    mission_state = (selected_branch == APP_BRANCH_NONE) ?
                    APP_MISSION_TO_LOADING : APP_MISSION_TO_BRANCH;
    mission_state_started_ms = now_ms;
    ResetOuterFsf();
  }

  /* State 1: Start -> Loading Zone. Detect 50x26 mm cross-bar. */
  if (mission_state == APP_MISSION_TO_LOADING)
  {
    bool is_cross_bar = (distance_m >= LOAD_BAR_MIN_DIST_M) &&
                        (frame.max_cluster_width >= LOAD_BAR_MIN_SENSORS ||
                         frame.total_weight >= LOAD_BAR_MIN_WEIGHT);
    if (is_cross_bar)
    {
      ++load_bar_ticks;
      if (load_bar_ticks >= LOAD_BAR_CONFIRM_TICKS)
      {
        mission_state = APP_MISSION_WAIT_LOAD;
        mission_state_started_ms = now_ms;
        load_stable_active = 0U;
        app_line_follower_status.mission_state = mission_state;
        StopTracking();
        return;
      }
    }
    else
    {
      load_bar_ticks = 0U;
    }
    StepFullStateFeedback(frame.e2_m, V_STRAIGHT_0KG_MPS, dt);
    return;
  }

  /* State 3: Leave Loading Zone cleanly past the 50x26 mm cross-bar. */
  if (mission_state == APP_MISSION_LEAVE_LOADING)
  {
    if (app_line_follower_status.distance_since_load_m >= LEAVE_LOADING_MIN_DIST_M &&
        frame.max_cluster_width < LOAD_BAR_MIN_SENSORS)
    {
      mission_state = APP_MISSION_TO_BRANCH;
      mission_state_started_ms = now_ms;
      app_line_follower_status.mission_state = mission_state;
    }
    StepFullStateFeedback(frame.e2_m, V_LEAVE_LOADING_MPS, dt);
    return;
  }

  /* State 4: R500 U-turn -> Y-Branch (1 kg Left / 2 kg Right) -> Final Straight -> Finish. */
  if (app_line_follower_status.distance_since_load_m >= FINISH_ENABLE_DIST_M &&
      frame.max_cluster_width >= 5U)
  {
    /* Optional finish cross-bar if present at the goal zone. */
    mission_state = APP_MISSION_FINISHED;
    app_line_follower_status.mission_state = mission_state;
    StopTracking();
    return;
  }

  float v_straight = (selected_branch == APP_BRANCH_RIGHT) ?
                     V_STRAIGHT_2KG_MPS : V_STRAIGHT_1KG_MPS;
  StepFullStateFeedback(frame.e2_m, v_straight, dt);
}

/* ============================================================================
 * 13. STANDALONE INNER-LOOP SYNCHRONIZED SPEED TEST (APP_BOOT_INNER_SYNC)
 * ============================================================================ */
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
  inner_sync_enc_id[0] = 0U;
  inner_sync_enc_id[1] = 1U;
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
   *  - Phases 0..4 (Wait / auto-map M0 & M1): fast blink (100 ms)
   *  - Phase 5 (Closed-loop sync active):     solid ON
   *  - Phase 6 (Encoder missing fallback):    double-blink */
  if (inner_sync_phase < 5U)
  {
    StatusLedSet(((now_ms / 100U) & 1U) != 0U);
  }
  else if (inner_sync_phase == 5U)
  {
    StatusLedSet(true);
  }
  else
  {
    uint32_t t = now_ms % 1000U;
    StatusLedSet((t < 100U) || (t >= 200U && t < 300U));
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

  /* Always read both hardware encoder timers via BSP_Motor_ReadEncoder(0/1). */
  uint16_t raw_cnt[2];
  int32_t raw_delta[2];
  for (unsigned t = 0; t < 2U; ++t)
  {
    raw_cnt[t] = BSP_Motor_ReadEncoder((BSP_MotorId)t);
    raw_delta[t] = BSP_Motor_EncoderDelta(raw_cnt[t], inner_sync_prev_raw[t]);
    inner_sync_prev_raw[t] = raw_cnt[t];
  }

  /* Map each motor i to its auto-detected encoder channel inner_sync_enc_id[i]. */
  float alpha = dt / (SPEED_FILTER_TAU_S + dt);
  for (unsigned i = 0; i < 2U; ++i)
  {
    uint8_t tid = (inner_sync_enc_id[i] <= 1U) ? inner_sync_enc_id[i] : (uint8_t)i;
    WheelState *wheel = &wheels[i];
    wheel->previous_count = raw_cnt[tid];
    wheel->delta = raw_delta[tid] * inner_sync_enc_sign[i];
    app_line_follower_status.encoder_count[i] = raw_cnt[tid];
    float speed = (float)wheel->delta / dt;
    wheel->speed += alpha * (speed - wheel->speed);
    app_line_follower_status.measured_counts_per_second[i] = wheel->speed;
    app_line_follower_status.measured_wheel_mps[i] = wheel->speed * wheel->meters_per_count;
  }
  app_line_follower_status.measured_vehicle_mps =
      0.5f * (app_line_follower_status.measured_wheel_mps[BSP_MOTOR_LEFT] +
              app_line_follower_status.measured_wheel_mps[BSP_MOTOR_RIGHT]);

  /* Log up to 1200 samples (12 s) in App_MotorStepSample format. */
  uint32_t idx = app_motor_test_status.log_count;
  if (idx < 1200U && idx < APP_STEP_LOG_CAPACITY)
  {
    uint8_t tid0 = (inner_sync_enc_id[0] <= 1U) ? inner_sync_enc_id[0] : 0U;
    uint8_t tid1 = (inner_sync_enc_id[1] <= 1U) ? inner_sync_enc_id[1] : 1U;
    volatile App_MotorStepSample *s = &app_motor_step_log[idx];
    s->time_ms = now_ms - inner_sync_started_ms;
    s->elapsed_ms = elapsed_ms;
    s->duty_permille[0] = prev_duty[0];
    s->duty_permille[1] = prev_duty[1];
    s->encoder_delta[0] = raw_delta[tid0];
    s->encoder_delta[1] = raw_delta[tid1];
    s->encoder_count[0] = raw_cnt[tid0];
    s->encoder_count[1] = raw_cnt[tid1];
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

  /* Phase 1: Spin ONLY Motor 0 (PA15) at 45% to detect which encoder belongs to it. */
  if (inner_sync_phase == 1U)
  {
    int16_t d0 = (int16_t)(INNER_SYNC_DETECT_DUTY_PERMILLE * wheel_config[0].duty_sign);
    BSP_Motor_SetDuty(BSP_MOTOR_LEFT, d0);
    BSP_Motor_SetDuty(BSP_MOTOR_RIGHT, 0);
    app_line_follower_status.duty_permille[0] = d0;
    app_line_follower_status.duty_permille[1] = 0;
    inner_sync_probe_counts[0] += raw_delta[0];
    inner_sync_probe_counts[1] += raw_delta[1];

    if (phase_elapsed >= INNER_SYNC_DETECT_MS)
    {
      int32_t a0 = inner_sync_probe_counts[0] < 0 ? -inner_sync_probe_counts[0] : inner_sync_probe_counts[0];
      int32_t a1 = inner_sync_probe_counts[1] < 0 ? -inner_sync_probe_counts[1] : inner_sync_probe_counts[1];
      if (a0 >= a1 && a0 >= INNER_SYNC_MIN_DETECT_COUNTS)
      {
        inner_sync_enc_id[0] = 0U;
        inner_sync_enc_sign[0] = inner_sync_probe_counts[0] >= 0 ? 1 : -1;
      }
      else if (a1 > a0 && a1 >= INNER_SYNC_MIN_DETECT_COUNTS)
      {
        inner_sync_enc_id[0] = 1U;
        inner_sync_enc_sign[0] = inner_sync_probe_counts[1] >= 0 ? 1 : -1;
      }
      else
      {
        inner_sync_enc_id[0] = 0xFFU;
      }
      BSP_Motor_StopAll();
      app_line_follower_status.duty_permille[0] = 0;
      app_line_follower_status.duty_permille[1] = 0;
      inner_sync_phase = 2U;
      inner_sync_state_started_ms = now_ms;
    }
    return;
  }

  /* Phase 2: Brief coast stop between Motor 0 and Motor 1 probes. */
  if (inner_sync_phase == 2U)
  {
    if (phase_elapsed >= INNER_SYNC_COAST_MS)
    {
      inner_sync_probe_counts[0] = 0;
      inner_sync_probe_counts[1] = 0;
      inner_sync_phase = 3U;
      inner_sync_state_started_ms = now_ms;
    }
    return;
  }

  /* Phase 3: Spin ONLY Motor 1 (PB3) at 45% to detect which encoder belongs to it. */
  if (inner_sync_phase == 3U)
  {
    int16_t d1 = (int16_t)(INNER_SYNC_DETECT_DUTY_PERMILLE * wheel_config[1].duty_sign);
    BSP_Motor_SetDuty(BSP_MOTOR_LEFT, 0);
    BSP_Motor_SetDuty(BSP_MOTOR_RIGHT, d1);
    app_line_follower_status.duty_permille[0] = 0;
    app_line_follower_status.duty_permille[1] = d1;
    inner_sync_probe_counts[0] += raw_delta[0];
    inner_sync_probe_counts[1] += raw_delta[1];

    if (phase_elapsed >= INNER_SYNC_DETECT_MS)
    {
      int32_t a0 = inner_sync_probe_counts[0] < 0 ? -inner_sync_probe_counts[0] : inner_sync_probe_counts[0];
      int32_t a1 = inner_sync_probe_counts[1] < 0 ? -inner_sync_probe_counts[1] : inner_sync_probe_counts[1];
      if (a0 >= a1 && a0 >= INNER_SYNC_MIN_DETECT_COUNTS)
      {
        inner_sync_enc_id[1] = 0U;
        inner_sync_enc_sign[1] = inner_sync_probe_counts[0] >= 0 ? 1 : -1;
      }
      else if (a1 > a0 && a1 >= INNER_SYNC_MIN_DETECT_COUNTS)
      {
        inner_sync_enc_id[1] = 1U;
        inner_sync_enc_sign[1] = inner_sync_probe_counts[1] >= 0 ? 1 : -1;
      }
      else
      {
        inner_sync_enc_id[1] = 0xFFU;
      }
      BSP_Motor_StopAll();
      app_line_follower_status.duty_permille[0] = 0;
      app_line_follower_status.duty_permille[1] = 0;
      inner_sync_phase = 4U;
      inner_sync_state_started_ms = now_ms;
    }
    return;
  }

  /* Phase 4: Coast stop, then validate mapping and enter Phase 5 or Phase 6. */
  if (inner_sync_phase == 4U)
  {
    if (phase_elapsed >= INNER_SYNC_COAST_MS)
    {
      if (inner_sync_enc_id[0] <= 1U && inner_sync_enc_id[1] <= 1U &&
          inner_sync_enc_id[0] != inner_sync_enc_id[1])
      {
        sync_integral_rad = 0.0f;
        wheels[0].integral_v = 0.0f;
        wheels[1].integral_v = 0.0f;
        wheels[0].speed = 0.0f;
        wheels[1].speed = 0.0f;
        app_wheel_pid_test_status = (App_WheelPidTestStatus){ .state = APP_WHEEL_PID_RUNNING };
        inner_sync_phase = 5U;
      }
      else
      {
        inner_sync_enc_id[0] = 0U;
        inner_sync_enc_id[1] = 1U;
        app_wheel_pid_test_status = (App_WheelPidTestStatus){ .state = APP_WHEEL_PID_ENCODER_FAULT };
        inner_sync_phase = 6U;
      }
      inner_sync_state_started_ms = now_ms;
    }
    return;
  }

  /* Phase 6: Encoder missing/fault fallback — safe 50% open-loop (LED double-blink). */
  if (inner_sync_phase == 6U)
  {
    for (unsigned i = 0; i < 2U; ++i)
    {
      int16_t d = (int16_t)(500 * wheel_config[i].duty_sign);
      BSP_Motor_SetDuty((BSP_MotorId)i, d);
      app_line_follower_status.duty_permille[i] = d;
    }
    return;
  }

  /* Phase 5: Continuous closed-loop synchronized speed at 9.23 rad/s (0.30 m/s). */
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

/* ============================================================================
 * 14. CONTINUOUS LINE-SENSOR INTERACTION TEST (APP_BOOT_LINE_TEST)
 *     No start-line lock, no cross-bar stop, no line-lost stop.
 * ============================================================================ */
void App_LineTest_Init(uint32_t now_ms)
{
  App_LineFollower_Init(now_ms);
  mission_state_started_ms = now_ms;
  sampled_ms = now_ms;
}

void App_LineTest_Update(uint32_t now_ms)
{
  uint32_t elapsed_ms = now_ms - sampled_ms;
  if (elapsed_ms < CONTROL_PERIOD_MS) return;
  sampled_ms = now_ms;
  app_line_follower_status.sample_ms = now_ms;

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
  else
  {
    sensor_active_mask = 0U;
  }

  LineFrame frame = {0};
  if (adc_ok)
    frame = ProcessLineSensors(adc, APP_BRANCH_LEFT, false);

  app_line_follower_status.sensor_mask = sensor_active_mask;
  app_line_follower_status.sensor_seen_mask |= sensor_active_mask;
  app_line_follower_status.cluster_count = frame.cluster_count;

  /* Brief 1 s startup wait after reset */
  if ((now_ms - mission_state_started_ms) < START_WAIT_MS)
  {
    StatusLedSet(((now_ms / 100U) & 1U) != 0U);
    StopTracking();
    return;
  }

  if (frame.valid)
  {
    /* Black line detected -> LED solid ON, steer live with Full State-Feedback */
    StatusLedSet(true);
    StepFullStateFeedback(frame.e2_m, 0.26f, dt);
  }
  else
  {
    /* No line seen -> LED blinks (250 ms), keep both wheels running straight at 0.22 m/s */
    StatusLedSet(((now_ms / 250U) & 1U) != 0U);
    ResetOuterFsf();
    float target_cps_l = 0.22f / wheels[BSP_MOTOR_LEFT].meters_per_count;
    float target_cps_r = 0.22f / wheels[BSP_MOTOR_RIGHT].meters_per_count;
    DriveWheelsSynchronized(target_cps_l, target_cps_r, dt, MAX_DUTY_PERMILLE);
    app_line_follower_status.e2_mm = 0.0f;
    app_line_follower_status.line_error = 0.0f;
    app_line_follower_status.v_ref_mps = 0.22f;
    app_line_follower_status.tracking = 0U;
  }
}
