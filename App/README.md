# Motor identification firmware

For automatic flashing, measurement and transfer-function fitting, run python Tools/motor_lab/autorun.py. Or use the desktop app:

    python Tools/motor_lab/app.py

Or double-click launch_motor_lab.pyw. See the complete
[Motor Lab instructions](../Tools/motor_lab/README.md) for wiring and operation.

The firmware runs once after reset: 1 s stopped, 8 s at 80% PWM, 3 s stopped. Both encoders are sampled every 10 ms.
The app flashes the Debug ELF, selects a step or ramp input (maximum 80%,
1 to 10 seconds), runs both motors, captures encoders at 10 ms intervals,
then downloads RAM through ST-LINK and estimates separate first-order models.
No UART or USB data connection is needed.

Left is index 0; right is index 1.
Configuration and status are in app_motor_test.h.
app_motor_step_log contains 24-byte records with time, interval duration,
commands, signed encoder deltas and raw counters.
1500 records use 36000 bytes RAM. The longest run takes about 14.01 seconds
including a 1-second baseline and 3 seconds of stopped acquisition.
Counters wrap at 65536; fewer than 32768 counts displacement per sample
is required. Do not pause the MCU during recording.

The original App/analyze_step.py remains a command-line step-only analyzer;
use Tools/motor_lab/model.py through the desktop app for ramp captures.
Actual x4 counts per output-shaft revolution are required for RPM.
The 110 RPM motor rating is not encoder calibration.


