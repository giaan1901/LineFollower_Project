# Motor wiring from the supplied schematic

Motor 1 / index 0 is LEFT; motor 2 / index 1 is RIGHT.

| Net | Pin | Function |
| --- | --- | --- |
| LPWM | PB3 | TIM2_CH2, AF1 |
| RPWM | PA15 | TIM2_CH1, AF1 |
| LIN1 | PB4 | Direction output |
| LIN2 | PB5 | Direction output |
| RIN1 | PA11 | Direction output |
| RIN2 | PA10 | Direction output |
| LEA | PB6 | TIM4_CH1, AF2 |
| LEB | PB7 | TIM4_CH2, AF2 |
| REA | PA8 | TIM1_CH1, AF1 |
| REB | PA9 | TIM1_CH2, AF1 |

The project targets STM32F411CEUx. Timer alternate functions are documented in
[ST's datasheet](https://www.st.com/resource/en/datasheet/stm32f411ce.pdf).
No CubeMX .ioc is present; BSP initializes all motor peripherals.

TIM2 uses the existing 16 MHz clock, prescaler 0, ARR 3199: 5 kHz PWM.
Both channels share the frequency and have independent duty.
TIM1 and TIM4 use encoder mode TI12 (quadrature x4), ARR 65535, no prescaler,
input filter 3, and no interrupts. GPIO inputs have no internal pulls.
Open-collector encoders require external pull-ups to 3.3 V.
Verify encoder voltage levels and motor-driver logic compatibility.
The schematic does not identify the driver or encoder electrical characteristics.

Positive commands set IN1 high and IN2 low; negative commands do the opposite.
Zero sets PWM and both direction pins low. Brake/coast behavior depends on the
actual motor driver. Ensure any driver STBY/enable input is asserted externally.
Use a common ground and a suitable separate motor supply.

Use SWD (PA13/PA14); disable SWO/full JTAG because PB3/PB4/PA15 are used.
Do not connect USB data while PA11 drives RIN1; PA11 is also USB D-.
Check optional onboard SPI flash connections for conflicts with PB4/PB5.

Read counters with BSP_Motor_ReadEncoder; they wrap at 65536.
Signed deltas require fewer than 32768 counts of displacement per sample.
Count sign and physical forward direction depend on motor/encoder wiring.
RPM requires actual x4 counts per output-shaft revolution:
RPM = counts_per_second * 60 / counts_per_revolution.

