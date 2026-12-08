# Chạy dò line trên STM32F411

Theo `guigiaan.pdf`, mỗi TCRT5000 có ngõ ra analog tại cực C của
phototransistor, kéo lên 3,3 V qua 2,7 kΩ và lọc bằng tụ 100 nF. STM32 đọc
bảy ngõ SS1–SS7 bằng ADC1 12 bit.

| Net | Chân STM32 | Kênh ADC1 | Bit trong `sensor_mask` |
| --- | --- | --- | --- |
| SS1 | PA1 | IN1 | 0 |
| SS2 | PA2 | IN2 | 1 |
| SS3 | PA3 | IN3 | 2 |
| SS4 | PA4 | IN4 | 3 |
| SS5 | PA5 | IN5 | 4 |
| SS6 | PA6 | IN6 | 5 |
| SS7 | PA7 | IN7 | 6 |

Khối chi tiết cảm biến ghi 3,3 V, còn sơ đồ tổng ghi +5 V ở đầu nối U4–U10.
Kiểm tra nguồn kéo lên trên PCB trước khi nối SS1–SS7. Tín hiệu đưa vào ADC
phải nằm trong khoảng 0 V đến VDDA, xấp xỉ 3,3 V trên Black Pill.
[Datasheet STM32F411CE](https://www.st.com/resource/en/datasheet/stm32f411ce.pdf)

Xem chân driver XY-160D và encoder trong [MOTOR_PINOUT.md](../MOTOR_PINOUT.md).

## Thuật toán cảm biến và bám vạch

1. Mỗi 10 ms, ADC1 đọc ba lần trên từng kênh theo thứ tự SS1–SS7 và lấy giá
   trị trung vị. Bỏ cả khung nếu một phép chuyển đổi bị timeout.
2. Chuẩn hóa từng mắt bằng `(ADC − floor_adc) / (line_adc − floor_adc)`,
   giới hạn kết quả trong `[0, 1]`. Mức 0 là nền và mức 1 là vạch. Công thức
   dùng được cho cả hai chiều tương phản.
3. Với vạch đen trên nền trắng, một mắt chuyển sang trạng thái thấy vạch
   khi ADC vượt `detect_adc`. Mắt đó giữ trạng thái đến khi ADC xuống
   `release_adc` hoặc thấp hơn. Các ngưỡng được tính riêng cho từng mắt.
4. Tính trung bình có trọng số `sum(x_i * w_i) / sum(w_i)` cho các mắt
   đang thấy vạch. Với các mắt đó, `w_i` là
   `(ADC_i − release_adc_i) / (line_adc_i − release_adc_i)` giới hạn
   trong `[0, 1]`. Vị trí `x_i` chạy từ −1 ở trái đến +1 ở phải, với SS4
   ở tâm. Mắt thấy vạch rõ hơn có ảnh hưởng lớn hơn đến vị trí.
   Khi mất vạch, cả bảy mắt thấy vạch, các mắt tạo nhiều cụm rời hoặc ADC lỗi,
   PWM về 0 và bộ điều khiển xóa trạng thái PID. Xe chạy lại sau ba khung hợp
   lệ liên tiếp.
5. PID vị trí cập nhật mỗi 40 ms và tạo mức chênh tốc độ. Với sai số dương,
   tốc độ đặt bánh trái tăng và tốc độ đặt bánh phải giảm. PID bên trong đọc
   encoder và cập nhật PWM mỗi 10 ms. PWM được giới hạn ở 60% khi bám vạch.

## Hiệu chuẩn ADC từ ảnh chụp

Với từng mắt, tính riêng trung bình có trọng số cho tám mẫu trắng và tám
mẫu đen. Gọi `m` là trung vị mẫu và `s = max(1, 2 * median(|ADC − m|))`.
Mỗi mẫu có trọng số `w = 1 / (1 + ((ADC − m) / s)^2)`. Giá trị hiệu chuẩn
là `sum(w * ADC) / sum(w)`, làm tròn đến một đếm ADC. Mẫu xa trung vị,
ví dụ SS7 đọc 646 trên nền trắng, có ít ảnh hưởng đến giá trị hiệu chuẩn.

Với từng mắt, khoảng tách là `đen_min − trắng_max`. Ngưỡng nhả nằm ở 40%
và ngưỡng phát hiện ở 60% của khoảng này, tính từ `trắng_max` và làm tròn
đến một đếm ADC. Chạy `python Tools/calibrate_line_sensor.py` để tính lại
các dòng cấu hình từ [các mẫu ADC và thuật toán](../Tools/calibrate_line_sensor.py).

| Mắt | TB trọng số trắng | TB trọng số đen | Trắng cao nhất | Đen thấp nhất | Ngưỡng nhả | Ngưỡng phát hiện |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| SS1 | 257 | 3381 | 277 | 3255 | 1468 | 2064 |
| SS2 | 285 | 3415 | 313 | 3324 | 1517 | 2120 |
| SS3 | 243 | 3295 | 253 | 3158 | 1415 | 1996 |
| SS4 | 229 | 3328 | 233 | 3225 | 1430 | 2028 |
| SS5 | 231 | 3216 | 243 | 3028 | 1357 | 1914 |
| SS6 | 228 | 3265 | 238 | 3095 | 1381 | 1952 |
| SS7 | 294 | 3479 | 646 | 3274 | 1697 | 2223 |

Các ảnh chụp cung cấp hai mức bề mặt tĩnh. Kiểm tra vạch hẹp ở độ cao lắp
thực tế để xác nhận vị trí ước lượng trước khi chỉnh PID theo đường chạy.

## Mô hình động cơ và PID tốc độ

Firmware đo cũ ghi TIM1 là phải và TIM4 là trái. Bảng sau ánh xạ theo timer
trong sơ đồ hiện tại. Đầu vào mô hình là tỷ lệ PWM `0..1` và đầu ra là
số đếm encoder/giây theo chiều tiến.

| Bánh hiện tại | Timer encoder | Hệ số dấu encoder | Mô hình `G(s)` |
| --- | --- | --- | --- |
| Trái | TIM1 | −1 | `7895.8957 / (0.26450894*s + 1)` |
| Phải | TIM4 | +1 | `7725.1911 / (0.1986906*s + 1)` |

Với `G(s) = K / (τ*s + 1)` và lọc tốc độ bậc một có `τf = 0,030 s`,
chọn hằng số thời gian vòng kín danh định `λ = 0,200 s`. Bộ PID liên tục
danh định có dạng `(τ*s + 1)*(τf*s + 1)/(K*λ*s)`. Firmware tính
`Ki = 1000/(K*λ)`, `Kp = Ki*(τ + τf)` và `Kd = Ki*τ*τf` để xuất PWM theo
phần nghìn. Đạo hàm lấy theo tốc độ đo và được lọc với hằng số thời gian
0,015 s. Bộ tích phân giới hạn tích lũy khi PWM bão hòa. Các hệ số PID vị trí
được tinh chỉnh theo đường chạy và cách lắp mảng cảm biến.

## Tốc độ đặt với bánh 65 mm

`REQUESTED_CRUISE_MPS` đặt 0,400 m/s, tương ứng khoảng 117,5 vòng/phút.
Firmware dùng 3.960 đếm/vòng bánh theo thông số danh định của JGB37-520
111 RPM, với encoder 11 xung/vòng trục động cơ, hộp số 90:1 và giải mã ×4.
Kiểm tra bằng một vòng quay thực tế của mỗi bánh và cập nhật hai hằng số
`BSP_MOTOR_*_COUNTS_PER_WHEEL_REV` trong `BSP/bsp_motor.h` nếu có sai lệch.
[Thông số JGB37-520 111 RPM](https://dientutuyetnga.com/products/dong-co-giam-toc-encoder-111rpm-jgb37-520)

111 RPM không tải tương ứng khoảng 0,378 m/s với bánh 65 mm. Tại giới hạn
PWM bám vạch 60%, mô hình động cơ ước tính tốc độ đặt tối đa của hai bánh
khoảng 0,239 m/s. `limited_cruise_mps` hiển thị tốc độ đặt sau khi giới hạn.
`measured_vehicle_mps` là trung bình tốc độ hai bánh từ encoder. Tốc độ đặt
giảm khi vào cua để giữ chênh lệch tốc độ bánh trong giới hạn.

## Hiệu chuẩn và kiểm tra trên xe

1. Nạp cấu hình `Debug` trong STM32CubeIDE. Cấp nguồn cho MCU và cảm biến, giữ
   nguồn động cơ tắt khi đo ADC.
2. Mở `app_line_follower_status.sensor_adc` trong Live Expressions. Đưa vạch
   qua từng mắt ở độ cao lắp thực tế. Nếu thay đổi bề mặt hoặc độ cao, đo
   lại cả hai nhóm và cập nhật bốn giá trị cho từng mắt trong
   `sensor_calibration` theo cách tính ở trên.
3. Kiểm tra `line_error` khi đưa vạch qua trái, giữa, phải. Giá trị lần lượt
   âm, gần 0 và dương. Firmware mặc định SS1 ở trái. Đặt `SS1_IS_LEFT` thành
   `0` nếu SS1 nằm phía phải sau khi lắp.
4. Nâng bánh và cấp nguồn động cơ. Với vạch ở giữa, cả hai bánh phải quay về
   phía trước và cả hai giá trị `measured_counts_per_second` phải dương. Chỉnh
   `duty_sign` theo chiều tiến và `encoder_sign` theo số đo khi tiến. Với vạch
   lệch phải, bánh trái phải có tốc độ đặt cao hơn bánh phải.
5. Tinh chỉnh `REQUESTED_CRUISE_MPS` và `line_gains` trên đường chạy. Khi đo lại
   mô hình động cơ, cập nhật `wheel_config` theo timer encoder tương ứng.

Nếu chỉ SS1 và SS7 phản hồi, giữ MCU và cảm biến có nguồn, tắt nguồn động cơ
và đưa vạch qua từng mắt tại độ cao chạy thực tế. So sánh
`sensor_adc_min[i]` và `sensor_adc_max[i]` sau lượt quét. Chỉ số 1–5 là
SS2–SS6. Nếu số ADC thay đổi giữa nền và vạch nhưng chưa vượt ngưỡng,
đo lại ở độ cao chạy và cập nhật `sensor_calibration`. Nếu một kênh gần như
đứng yên hoặc kẹt ở 0/4095, đo tín hiệu analog tại chân PA tương ứng trong
bảng và kiểm tra đường tín hiệu, nguồn cảm biến và GND. `sensor_seen_mask`
lưu các mắt đã từng vượt ngưỡng kể từ khi khởi động.

## Xem cảm biến và encoder trong Live Expressions

Theo sơ đồ `guigiaan.pdf`, nối `SCK` của HX711 vào PB0, `DT` vào PB1, cấp VCC
3,3 V và nối chung CGND. Nối loadcell vào `E+`, `E−`, `A+`, `A−` theo ký hiệu
của dây. HX711 đọc kênh A, gain 128, khi có mẫu sẵn. [Datasheet HX711](https://datasheet.lcsc.com/lcsc/Avia-Semicon-Xiamen-HX711_C43656.pdf#page=4)

Sau khi nạp bản Debug mới, bấm **Resume** rồi thêm `app_line_follower_status`
vào **Live Expressions**. Khi thử đọc cảm biến trên bàn, có thể tắt riêng
nguồn 12 V của động cơ và giữ nguồn cho MCU, cảm biến và encoder.

| Biến con | Giá trị |
| --- | --- |
| `sensor_adc[0..6]` | Trung vị ADC 12 bit của SS1–SS7. Xem khi `adc_ok = 1`. |
| `sensor_strength[0..6]` | Cường độ đã chuẩn hóa của từng mắt từ 0 đến 1. |
| `sensor_adc_min[0..6]`, `sensor_adc_max[0..6]` | Khoảng ADC của từng mắt kể từ khi khởi động. |
| `sensor_seen_mask` | Bit của các mắt từng vượt ngưỡng từ lúc khởi động. `0x41` chỉ có SS1 và SS7. |
| `encoder_count[0..1]` | Số đếm timer 16 bit, bánh trái rồi phải. |
| `measured_counts_per_second[0..1]` | Tốc độ encoder, đơn vị đếm/giây. |
| `target_wheel_mps[0..1]`, `measured_wheel_mps[0..1]` | Tốc độ đặt và tốc độ đo của từng bánh tính theo m/s. |
| `loadcell_raw` | Mẫu HX711 24 bit có dấu gần nhất. |
| `loadcell_ok`, `loadcell_samples` | Mẫu còn mới và tổng số mẫu đã nhận. `loadcell_ok` về 0 sau 750 ms thiếu mẫu. |
| `loadcell_grams` | Khối lượng tính theo gram khi `loadcell_ok = 1` và `loadcell_calibrated = 1`. |

Firmware cập nhật ADC dò line và encoder theo chu kỳ 10 ms. `loadcell_samples`
chỉ tăng khi HX711 trả về mẫu mới. Tốc độ hiển thị phụ thuộc vào IDE.

Để hiệu chuẩn gram, ghi `loadcell_raw` lúc bàn cân rỗng vào `LOADCELL_ZERO_RAW`
trong `app_line_follower.c`. Đặt quả cân đã biết khối lượng và lấy
`(raw_có_tải − raw_rỗng) / khối_lượng_gram` điền vào `LOADCELL_COUNTS_PER_GRAM`.
Giữ dấu của kết quả, rồi build và nạp lại.

## Thử PID tốc độ hai bánh

Nâng hai bánh lên và cấp nguồn động cơ. Trong phiên Debug, đặt
`app_wheel_pid_test_command = 1` ở breakpoint `main` rồi nhấn **Resume**.
Có thể chạy lại bằng cách đặt biến này thành `1` trong **Live Expressions**.

Bài thử giữ hai bánh dừng trong 250 ms, sau đó đặt 2.000 xung encoder/giây
cho mỗi bánh. PID cập nhật mỗi 10 ms, dùng encoder và giới hạn PWM ở 55%.
Bài thử chạy tối đa 2 giây, hoặc dừng sớm nếu sau 500 ms một bánh không có
đủ xung theo chiều tiến. Ghi `0` vào biến lệnh để hủy. Sau khi hoàn tất, xe
giữ PWM ở 0. Reset để quay về chế độ bám vạch.

Xem `target_counts_per_second`, `measured_counts_per_second` và `duty_permille`
trong `app_line_follower_status` khi chạy. `app_wheel_pid_test_status` lưu kết
quả, số đếm encoder và PWM cao nhất sau khi dừng. Giữ chương trình chạy liên
tục trong lúc thử để bộ điều khiển có thể ngắt PWM đúng hạn.

## Motor identification firmware

For automatic flashing, measurement and transfer-function fitting, run python Tools/motor_lab/autorun.py. Or use the desktop app:

    python Tools/motor_lab/app.py

Or double-click launch_motor_lab.pyw. See the complete
[Motor Lab instructions](../Tools/motor_lab/README.md) for wiring and operation.

Motor Lab selects motor-test mode through GDB at startup. In step mode with
the default settings, the run is 1 s stopped, 8 s at 80% PWM, then 3 s stopped.
Both encoders are sampled every 10 ms.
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
The firmware uses nominal x4 counts per output-shaft revolution from
`BSP/bsp_motor.h` for RPM. Motor Lab CSV exports use the counts/revolution
entered in the tool.


