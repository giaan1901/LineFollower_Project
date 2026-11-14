# Motor Lab: ST-LINK capture and transfer function

## Multi-step experiment (default)

Firmware now defaults to a single 0/40/80/30/60/0 percent sequence on reset.
The initial and final zero stages last 2 seconds each. Each powered stage
lasts 2 seconds by default; encoders are sampled every 10 ms (1200 samples).
Build Debug after updating firmware, then capture with:

    python Tools/motor_lab/autorun.py --mode multistep --stage-ms 2000

Use `--stage-ms 1500` for 1.5 seconds per powered level. Multistep levels are
fixed; `--duty-percent` applies only to step/ramp. GUI also offers multistep;
its Duration is the total powered duration (6..8 seconds, divided by four),
and Duty is ignored in that mode. Reset repeats the sequence.
Run `plot_motor_response.m` in MATLAB for the newest CSV and model fit.
The fit uses all four powered levels and excludes the final stopped stage.
Single step remains available with `--mode step`.

Older step-only instructions below require `--mode step` explicitly.

## Export encoders for MATLAB

To change the rectangular PWM input pulse, for example to 50% for 1 second:

    python Tools/motor_lab/autorun.py --duty-percent 50 --duration-ms 1000

Both motors receive the same pulse after a 1 second stopped baseline, then
remain stopped for 3 seconds while encoder deceleration is recorded. Duty is
adjustable from 0.1 to 80 percent; pulse width from 1000 to 10000 ms.
No firmware rebuild is needed to change these run-time settings.
Run `plot_motor_response.m` in MATLAB to plot the newest successful CSV.

Connect and power the board and ST-LINK, close other debug sessions, and
secure the wheels before running:

    python Tools/motor_lab/autorun.py

This flashes the existing Debug ELF and runs BOTH motors: 1 second stopped,
8 seconds at 80% PWM, then 3 seconds stopped. Build Debug in CubeIDE first
if firmware sources have changed. The measured encoder data are saved to
`motor_captures/<timestamp>/response.csv`, even if the Python model fit fails.
An ST-LINK connection failure produces diagnostic logs but no measured CSV.

CSV columns include interval end time `time_ms`, interval length `dt_ms`,
PWM fractions `left_pwm`/`right_pwm`, signed encoder increments, raw 16-bit
counter values, and `left_counts_s`/`right_counts_s`. Speeds use actual interval
lengths and handle counter wraparound in firmware. RPM columns are empty
unless actual quadrature counts per output-shaft revolution are supplied:

    python Tools/motor_lab/autorun.py --left-cpr 1320 --right-cpr 1320

1320 is an example only; use your measured/specification value.
Without CPR, identify PWM fraction to counts/s directly.

In MATLAB, with System Identification Toolbox:

    addpath('Tools/motor_lab')
    models = identify_motor_csv; % Choose the measured response.csv

The script fits one continuous-time pole for each motor, displays measured
versus modeled response, and saves `matlab_models.mat` beside the CSV. It
removes baseline speed and excludes braking data. It requires uniform sampling
and rejects timing gaps rather than silently treating them as fixed-rate data.
Encoder speed is averaged over each measurement interval; a rise near the
10 ms sample period cannot resolve a reliable fast time constant.

To export an existing raw capture without moving motors:

    python Tools/motor_lab/autorun.py --input path/to/capture.bin

Run from the project folder:

    python Tools/motor_lab/app.py

Alternatively double-click launch_motor_lab.pyw in the project root.

Python 3.10+ with Tkinter is sufficient; no pip packages are required.
STM32CubeIDE and STM32CubeProgrammer must be installed for hardware capture.
The app finds their tools under C:/ST and C:/Program Files/STMicroelectronics.
For other installations set MOTOR_LAB_SERVER, MOTOR_LAB_GDB and
MOTOR_LAB_PROGRAMMER to the respective executable paths.

Build the project Debug configuration after firmware edits. The app flashes
Debug/LineFollower_Project.elf on each run, then configures the input through
debug symbols, runs both motors, stops, downloads RAM, and fits each motor.
Firmware runs the 80% step test once after reset. The app configures the selected test before acquisition.

## Wiring and use

- Connect ST-LINK SWDIO to PA13, SWCLK to PA14, and GND to GND.
- Connect target voltage reference as required by the exact probe. Clone V2
  pinouts differ; do not connect 5 V to a 3.3 V target supply.
- Power the MCU/driver logic appropriately and the motors from a suitable 12 V
  supply with common ground. ST-LINK cannot power the motors.
- Disconnect MCU USB data: PA11 is used as right motor IN1.
- Close CubeIDE debugging / other programmer sessions.
- Click Detect ST-LINK; then Flash + run both motors when the load is secured.
- Default: 0 to 80% step for 8 seconds, with 1 second baseline and 3 seconds
  stopped capture. Select ramp for the requested 0 to 80% rise in 10 seconds.
- A run is bounded by the firmware even if the PC disconnects. A hardware fault
  or halted CPU can prevent software shutdown: remove motor power if necessary.
  Do not pause debugging during acquisition.
- After completion the app shows two transfer functions and measured/fit plots.
- Demo uses synthetic encoders and never connects to hardware.
- Open saved capture reprocesses a binary log without connecting to hardware.

motor_captures/<timestamp>/ holds capture.bin, response.csv, model.json,
GDB commands and server/debug logs. Keep these for comparisons.
A failed motor fit does not discard the other motor or raw data.

## Meaning of the result

G(s) = K / (tau*s + 1), with input PWM fraction (80% = 0.8).
Unknown encoder resolution produces counts/second per PWM fraction.
Enter actual x4 counts per OUTPUT shaft revolution for RPM output.
The GB370-520 110 RPM/12 V nameplate cannot determine counts/revolution.

The fit simulates the actual logged, piecewise-constant command and predicts
average speed over each encoder interval. It searches positive tau and solves
gain by least squares, preserving sign. It uses powered data and baseline;
stop data are excluded because driver braking may have different dynamics.
Unlike the older step-only script, this fitter also supports ramp capture.
Ramps can poorly constrain fast time constants; use a step to validate.
This first-order approximation includes driver/load behavior, has no fitted
transport delay, and should be checked against the plotted residuals/RMSE.
No measured voltage model is claimed; supply sag, deadband and friction affect
the estimate. Both motors running together can share supply disturbances.

Tool interface: [ST GDB server manual](https://www.st.com/resource/en/user_manual/um2576-stm32cubeide-stlink-gdb-server-stmicroelectronics.pdf).

## Checks

    python -m unittest discover -s Tools/motor_lab -p "test_*.py"

The automated tests identify synthetic step/ramp captures with quantized,
opposite-sign encoders and validate malformed logs. Actual probe flashing,
motor behavior and measured model quality require the connected board.



## Restored automatic 80% step test
Firmware now runs once after reset: 1 s stopped, 8 s at 80%, 3 s stopped. Motor Lab defaults match this sequence. Run python Tools/motor_lab/autorun.py to flash, run, download and fit both motors automatically without a GUI or manual GDB export. Reset starts the motors again. 

