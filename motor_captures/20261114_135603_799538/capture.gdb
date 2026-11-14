set pagination off
set confirm off
set remotetimeout 10
file "D:/HCMUT_EDU/Semester_7/LineFollower_Project/LineFollower_Project/Debug/LineFollower_Project.elf"
target extended-remote 127.0.0.1:52062
monitor reset
load
compare-sections
monitor reset
tbreak App_MotorTest_Update
continue
set variable app_motor_test_config.armed = 0
set variable app_motor_test_config.mode = 0
set variable app_motor_test_config.duty_permille = 800
set variable app_motor_test_config.duration_ms = 8000
tbreak App_MotorTest_Complete
set variable app_motor_test_config.armed = 1
continue
printf "CAPTURE_DONE count=%u full=%u late=%u\n", app_motor_test_status.log_count, app_motor_test_status.log_full, app_motor_test_status.late_samples
if app_motor_test_status.log_full
  echo ERROR: Capture buffer full\n
  quit 2
end
if app_motor_test_status.log_count == 0
  quit 3
end
dump binary memory "D:/HCMUT_EDU/Semester_7/LineFollower_Project/LineFollower_Project/motor_captures/20261114_135603_799538/capture.bin" &app_motor_step_log[0] &app_motor_step_log[app_motor_test_status.log_count]
set variable app_motor_test_config.armed = 0
detach
quit
