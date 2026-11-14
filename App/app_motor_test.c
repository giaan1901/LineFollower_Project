#include "app_motor_test.h"
#include "bsp_motor.h"
#include <stddef.h>

_Static_assert(sizeof(App_MotorStepSample) == 24, "Binary log format changed");
_Static_assert(offsetof(App_MotorStepSample, encoder_delta) == 12, "Log layout");
_Static_assert(APP_STEP_DUTY_PERMILLE > 0 &&
               APP_STEP_DUTY_PERMILLE <= 1000, "Step duty must be 1..1000");
_Static_assert(APP_RAMP_DURATION_MS > 0, "Ramp duration must be positive");
_Static_assert(APP_STEP_SAMPLE_MS > 0, "Sample interval must be positive");

volatile App_MotorTestConfig app_motor_test_config = {
  1, 2, APP_STEP_DUTY_PERMILLE, APP_STEP_HOLD_MS
};
volatile App_MotorTestStatus app_motor_test_status;

/* Breakpoint target reached only after PWM has been set to zero. */
__attribute__((noinline)) void App_MotorTest_Complete(void)
{
  __asm volatile ("nop");
}
volatile App_MotorStepSample app_motor_step_log[APP_STEP_LOG_CAPACITY];
static uint32_t started_ms, state_started_ms, sampled_ms;
static uint16_t previous_count[2];
static const int16_t multistep_duty[] = {400, 800, 300, 600};
static const uint32_t counts_per_rev[2] = {
  APP_LEFT_COUNTS_PER_REV, APP_RIGHT_COUNTS_PER_REV
};

static void SetMotors(int16_t duty)
{
  BSP_Motor_SetDuty(BSP_MOTOR_LEFT, duty);
  BSP_Motor_SetDuty(BSP_MOTOR_RIGHT, duty);
  app_motor_test_status.motor1_duty_permille = duty;
  app_motor_test_status.motor2_duty_permille = duty;
}

void App_MotorTest_Init(uint32_t now_ms)
{
  app_motor_test_status = (App_MotorTestStatus){0};
  SetMotors(0);
  started_ms = state_started_ms = sampled_ms = now_ms;
  app_motor_test_status.now_ms = now_ms;
  app_motor_test_status.state = APP_TEST_WAIT;
  for (unsigned i = 0; i < 2; ++i)
  {
    previous_count[i] = BSP_Motor_ReadEncoder((BSP_MotorId)i);
    app_motor_test_status.encoder_count[i] = previous_count[i];
  }
}

void App_MotorTest_Update(uint32_t now_ms)
{
  app_motor_test_status.now_ms = now_ms;
  ++app_motor_test_status.update_count;
  if (app_motor_test_status.state == APP_TEST_DONE) return;
  if (!app_motor_test_config.armed)
  {
    started_ms = state_started_ms = sampled_ms = now_ms;
    for (unsigned i = 0; i < 2; ++i)
      previous_count[i] = BSP_Motor_ReadEncoder((BSP_MotorId)i);
    return;
  }
  if (app_motor_test_config.duty_permille > 800U ||
      app_motor_test_config.duration_ms < 1000U ||
      app_motor_test_config.duration_ms > 10000U ||
      app_motor_test_config.mode > 2U ||
      (app_motor_test_config.mode == 2U &&
       (app_motor_test_config.duration_ms < 6000U ||
        app_motor_test_config.duration_ms > 8000U ||
        app_motor_test_config.duration_ms % 4U != 0U)))
  {
    SetMotors(0);
    app_motor_test_status.state = APP_TEST_DONE;
    App_MotorTest_Complete();
    return;
  }
  uint32_t dt = now_ms - sampled_ms;
  if (dt < APP_STEP_SAMPLE_MS) return;

  /* Measure BEFORE switching duty: each record has a constant command over
   * its interval. Do not fabricate missed samples after a delayed loop. */
  uint32_t index = app_motor_test_status.log_count;
  if (index >= APP_STEP_LOG_CAPACITY)
  {
    SetMotors(0);
    app_motor_test_status.log_full = 1;
    app_motor_test_status.state = APP_TEST_DONE;
    App_MotorTest_Complete();
    return;
  }
  volatile App_MotorStepSample *sample = &app_motor_step_log[index];
  sample->time_ms = now_ms - started_ms;
  sample->elapsed_ms = dt;
  sample->duty_permille[0] = app_motor_test_status.motor1_duty_permille;
  sample->duty_permille[1] = app_motor_test_status.motor2_duty_permille;
  app_motor_test_status.sample_elapsed_ms = dt;
  if (dt > APP_STEP_SAMPLE_MS) ++app_motor_test_status.late_samples;
  for (unsigned i = 0; i < 2; ++i)
  {
    uint16_t count = BSP_Motor_ReadEncoder((BSP_MotorId)i);
    uint16_t diff = (uint16_t)(count - previous_count[i]);
    int32_t delta = diff <= 32767U ? (int32_t)diff : (int32_t)diff - 65536;
    sample->encoder_delta[i] = delta;
    sample->encoder_count[i] = count;
    app_motor_test_status.encoder_count[i] = count;
    app_motor_test_status.encoder_delta[i] = delta;
    app_motor_test_status.encoder_counts_per_second[i] =
        (int32_t)((int64_t)delta * 1000 / dt);
    app_motor_test_status.encoder_rpm[i] = counts_per_rev[i] ?
        (float)delta * 60000.0f / ((float)dt * counts_per_rev[i]) : 0.0f;
    previous_count[i] = count;
  }
  sampled_ms = now_ms;
  app_motor_test_status.log_count = index + 1U;

  uint32_t elapsed = now_ms - state_started_ms;
  switch (app_motor_test_status.state)
  {
    case APP_TEST_WAIT:
      if (elapsed >= (app_motor_test_config.mode == 2U ?
                     APP_MULTISTEP_BASELINE_MS : APP_STEP_BASELINE_MS))
      {
        SetMotors(app_motor_test_config.mode == 2U ? multistep_duty[0] :
                  app_motor_test_config.mode == 0U ?
                  (int16_t)app_motor_test_config.duty_permille : 0);
        app_motor_test_status.step_started_ms = now_ms - started_ms;
        app_motor_test_status.state = APP_TEST_FORWARD;
        state_started_ms = now_ms;
      }
      break;
    case APP_TEST_FORWARD:
      if (app_motor_test_config.mode == 2U)
      {
        if (elapsed >= app_motor_test_config.duration_ms)
        {
          SetMotors(0);
          app_motor_test_status.step_stopped_ms = now_ms - started_ms;
          app_motor_test_status.state = APP_TEST_STOP;
          state_started_ms = now_ms;
        }
        else
          SetMotors(multistep_duty[elapsed /
                    (app_motor_test_config.duration_ms / 4U)]);
        break;
      }
      if (elapsed >= app_motor_test_config.duration_ms)
      {
        if (app_motor_test_config.mode == 0U)
        {
          SetMotors(0);
          app_motor_test_status.step_stopped_ms = now_ms - started_ms;
          app_motor_test_status.state = APP_TEST_STOP;
          state_started_ms = now_ms;
        }
        else
        {
          SetMotors((int16_t)app_motor_test_config.duty_permille);
          /* Log the ramp endpoint for one interval. */
          app_motor_test_status.state = APP_TEST_PEAK;
        }
      }
      else
      {
        SetMotors((int16_t)(app_motor_test_config.mode == 0U ?
            app_motor_test_config.duty_permille :
            (uint64_t)app_motor_test_config.duty_permille * elapsed /
            app_motor_test_config.duration_ms));
      }
      break;
    case APP_TEST_PEAK:
      SetMotors(0);
      app_motor_test_status.step_stopped_ms = now_ms - started_ms;
      app_motor_test_status.state = APP_TEST_STOP;
      state_started_ms = now_ms;
      break;
    case APP_TEST_STOP:
      if (elapsed >= (app_motor_test_config.mode == 2U ?
                     APP_MULTISTEP_STOP_MS : APP_STEP_STOP_MS))
      {
        SetMotors(0);
        app_motor_test_status.state = APP_TEST_DONE;
        App_MotorTest_Complete();
      }
      break;
    default:
      SetMotors(0);
      app_motor_test_status.state = APP_TEST_DONE;
      App_MotorTest_Complete();
      break;
  }
}





