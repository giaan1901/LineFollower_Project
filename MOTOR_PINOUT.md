# Motor wiring from guigiaan.pdf

Motor 1 / index 0 is LEFT; motor 2 / index 1 is RIGHT.

| Net | Pin | Function |
| --- | --- | --- |
| LPWM | PA15 | TIM2_CH1, AF1 → XY-160D ENA/ENA1 |
| LIN1 | PA11 | XY-160D IN1 |
| LIN2 | PA10 | XY-160D IN2 |
| LEA | PA8 | TIM1_CH1, AF1 |
| LEB | PA9 | TIM1_CH2, AF1 |
| RPWM | PB3 | TIM2_CH2, AF1 → XY-160D ENB/ENA2 |
| RIN1 | PB4 | XY-160D IN3 |
| RIN2 | PB5 | XY-160D IN4 |
| REA | PB6 | TIM4_CH1, AF2 |
| REB | PB7 | TIM4_CH2, AF2 |

The project targets STM32F411CEUx. Timer alternate functions are documented in
[ST's datasheet](https://www.st.com/resource/en/datasheet/stm32f411ce.pdf).
No CubeMX .ioc is present; BSP initializes all motor peripherals.

TIM2 uses the existing 16 MHz clock, prescaler 0, ARR 3199: 5 kHz PWM.
Both channels share the frequency and have independent duty.
TIM1 and TIM4 use encoder mode TI12 (quadrature x4), ARR 65535, no prescaler,
input filter 3, and no interrupts. GPIO inputs have no internal pulls.
Open-collector encoders require external pull-ups to 3.3 V.
The schematic shows 5 V encoder supplies. PA8, PA9, PB6 and PB7 are
5 V-tolerant digital inputs in the configured timer mode. The XY-160D block
shows a 5 V logic supply, 12 V motor supply, CGND and PGND.
[STM32F411CE datasheet](https://www.st.com/resource/en/datasheet/stm32f411ce.pdf)

All six motor control outputs use open-drain mode with internal pulls disabled.
The XY-160D inputs on this board are active-low. The STM32 sinks current to
assert a signal and releases it to high impedance to deactivate it. Use the
driver's floating inactive state. With the board powered, check the released
voltage on PB5 (`RIN2`). Keep PB5 at or below STM32 VDD. If the powered driver
biases `IN4` above VDD, use an external open-drain buffer for that input.
[STM32F411 errata §2.2.13](https://www.st.com/resource/en/errata_sheet/es0287-stm32f411xcxe-device-errata-stmicroelectronics.pdf#page=11)

Positive commands pull IN1 and IN3 low and release IN2 and IN4. Negative
commands pull IN2 and IN4 low and release IN1 and IN3. For each motor, PWM
duty is the fraction of the period for which its enable is pulled low. Zero
duty releases the enable and both direction inputs for that motor. Logic
signals and encoders share CGND with the STM32.

## Check the driver if both wheels stay stopped

1. With the wheels off the ground, measure the voltages at the driver's own
   terminals, about 5 V from `+5V` to the logic `GND` and about 12 V from the
   motor supply input to `PGND`. The STM32 ground connects to the driver's
   logic `GND`, and the motor supply negative connects to `PGND`.
2. While PWM is requested, check `ENA/ENA1` and `ENB/ENA2` at the driver
   against its logic `GND`. At 50% duty, each 5 kHz period consists of 100 µs
   driven low and 100 µs released. For positive commands, `IN1` and `IN3` are
   driven low and `IN2` and `IN4` are released.
3. Check `OUT1`–`OUT2` for M1 and `OUT3`–`OUT4` for M2. Measure across each
   output pair. If there is drive voltage at the pair, check the motor leads
   and the motor itself.

Use SWD (PA13/PA14); disable SWO/full JTAG because PB3/PB4/PA15 are used.
PA11 shares USB D− with LIN1. Use SWD for debugging with the motor driver connected.
Check optional onboard SPI flash connections for conflicts with PB4/PB5.

Read counters with BSP_Motor_ReadEncoder; they wrap at 65536.
Signed deltas require fewer than 32768 counts of displacement per sample.
Count sign and physical forward direction depend on motor/encoder wiring.
The schematic labels the encoders 11 ppr. RPM still requires actual x4 counts
per output-shaft revolution, which depend on the gearbox:
RPM = counts_per_second * 60 / counts_per_revolution.

