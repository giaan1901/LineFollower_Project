# Line follower project walkthrough

The seven-channel line sensor is working correctly on the robot. Both motors
also ran in the 50% PWM bench test after the XY‑160D polarity correction. The
current firmware boots into line-following mode with calibrated sensors and
encoder feedback.

## 1. Bring up the motor driver

The initial push-pull GPIO configuration did not trigger the XY‑160D reliably.
The driver's inputs on this board are active-low, so the STM32 now uses
open-drain outputs with internal pulls disabled. It pulls an asserted input
low and releases an inactive input to high impedance. A stop command releases
both enable lines and all four direction lines. TIM2 generates 5 kHz PWM, with
duty defined as the fraction of each period for which the enable is held low.

| Function | Left | Right |
| --- | --- | --- |
| PWM enable | PA15, TIM2_CH1 | PB3, TIM2_CH2 |
| Direction inputs | PA11 and PA10 | PB4 and PB5 |
| Encoder A and B | PA8 and PA9, TIM1 | PB6 and PB7, TIM4 |

The 50% bench test waits one second after reset, runs both motors for eight
seconds, then stops. Its boot setting is `APP_BOOT_MOTOR_TEST_DUTY_PERMILLE`
in [main.c](Core/Src/main.c). Set it to `500U` for that test or `0U` for normal
line following. See the [motor wiring notes](MOTOR_PINOUT.md) for SWD wiring and
the PB5 voltage limit.

## 2. Calibrate the line sensor and estimate position

ADC1 reads SS1–SS7 on PA1–PA7 in order. The firmware samples every 10 ms and
uses the median of three ADC conversions per channel. Early troubleshooting
focused on SS2–SS6 because the two outer sensors appeared to be the only ones
responding. Eight white and eight black captures showed a clear response on
all seven channels.

1. For each sensor, fit a white-floor reference and a black-line reference with
   separate weighted averages. Samples farther from their group's median carry
   less weight. For example, the SS7 white reference is 294 ADC counts with the
   weighting and about 345 with a plain average that includes the 646 reading.
2. Set a detection threshold and a release threshold for each sensor. For a
   black line on a white floor, the thresholds sit 60% and 40% of the way from
   the highest white reading to the lowest black reading. The gap between
   them prevents repeated state changes near a single threshold.
3. Estimate position as `sum(position × weight) / sum(weight)` across the
   sensors detecting the line. The weights scale from the release level to
   the calibrated black level. SS4 is the center, with negative error to the
   left and positive error to the right.
4. Stop on an ADC timeout, a missing line, a fully dark frame, or separated
   groups of active sensors. Three consecutive valid frames are required to
   start or resume tracking.

The captures and fit are in [calibrate_line_sensor.py](Tools/calibrate_line_sensor.py).
The [calibration table](App/README.md#hiệu-chuẩn-adc-từ-ảnh-chụp) records the
constants applied in [app_line_follower.c](App/app_line_follower.c).

## 3. Close the speed and steering loops

The outer line-position PID runs every 40 ms and changes the left and right
wheel-speed targets. A positive line error commands the left wheel faster
than the right. Each inner speed PID runs every 10 ms and uses signed encoder
feedback to adjust its motor's PWM. The speed controllers use the motor models
below. The original capture labels were mapped to the current wheels by timer.

| Current wheel | Encoder timer | First-order model from PWM fraction to counts/s |
| --- | --- | --- |
| Left | TIM1 | `7895.8957 / (0.26450894*s + 1)` |
| Right | TIM4 | `7725.1911 / (0.1986906*s + 1)` |

With 65 mm wheels, the requested 0.400 m/s cruise speed requires about
117.5 RPM. The 111 RPM JGB37‑520 rating corresponds to about 0.378 m/s without
load. At the configured 60% PWM limit, the fitted models cap the straight-line
target at about 0.239 m/s. The firmware uses a nominal 3,960 encoder counts per
wheel revolution to convert counts/s to m/s. Actual loaded speed should be
measured on the robot. See the [controller design notes](App/README.md#mô-hình-động-cơ-và-pid-tốc-độ).

## 4. Build and check the robot

1. Import the project into STM32CubeIDE and build the **Debug** configuration.
   The build produces `Debug/LineFollower_Project.elf` and
   `Debug/LineFollower_Project.hex`. Use ST-LINK over SWD to load it.
2. In Live Expressions, inspect `app_line_follower_status.sensor_adc`,
   `sensor_mask`, and `line_error` as the line moves across the array. A line
   under SS4 should produce an error close to zero.
3. Check `target_wheel_mps`, `measured_wheel_mps`, `measured_vehicle_mps`, and
   `duty_permille` during a running test. Use these readings to compare the
   requested wheel response with what the encoders measure.

Debug builds, calibration replay across all 16 captures, and simulated
single-sensor and weighted-position checks passed. The remaining track work
is to verify loaded speed, steering on corners, and stop and resume behavior
when the line leaves and re-enters the array.
