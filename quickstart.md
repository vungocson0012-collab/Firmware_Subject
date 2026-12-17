# Quickstart — ESP32 Flight Controller

Firmware **ESP-IDF + FreeRTOS**, build/nạp bằng **PlatformIO trong VS Code**.
Chân dưới đây khớp với [`include/config.h`](include/config.h).

## 1. Linh kiện cần có

| Linh kiện | Số lượng | Chức năng / giao thức |
|---|---:|---|
| Module / Board `ESP32-WROOM-DA` | 1 | Bộ điều khiển chính; profile `esp32dev`, build `4 MB` (tương thích cả bản `ESP32-WROOM-DA-N8` `8 MB`) |
| Module `ICM-20602` | 1 | Gia tốc + gyro 6 trục; SPI Mode 0, `10 MHz` |
| Module `BMP388` | 1 | Áp suất / độ cao; I2C Fast Mode `400 kHz`, mặc định `0x76` |
| Bộ thu điều khiển không dây | Tích hợp | Bluetooth BLE (`NimBLE`) tên `ESP32_UAV`, Service `0xFFF0` / Characteristic `0xFFF1` (bản tin 16 byte) |
| Driver công suất `DRV8833` + 4× Motor Coreless `8520` | 1 + 4 | 4 nửa cầu Low-Side độc lập; LEDC PWM `20 kHz`, 10-bit (`0` dừng, bay `60..1000`) |
| Pin LiPo 1S `3,7 V` + mạch Buck-Boost `3,3 V` + tụ Low-ESR | 1 bộ | Pin xả cao cấp nguồn cho 4 motor; ổn áp `3,3 V >= 1 A` nuôi `ESP32` và cảm biến |
| Cáp USB-UART, dây nối | 1 bộ | Nạp chương trình và giám sát log `UART0` ở `500000 baud` |
| LED + điện trở nối tiếp `220–330 Ω` | 1 bộ | Báo hiệu chỉnh gyro / lỗi IMU trên `GPIO14` |

## 2. Đấu nối tín hiệu

**Các số bên dưới là số GPIO, không phải thứ tự chân trên hàng header.**

| Thiết bị | Chân trên thiết bị | Nối với `ESP32-WROOM-DA` / Nguồn |
|---|---|---|
| `ICM-20602` | `SCK` / `SCLK` | `GPIO18` |
| `ICM-20602` | `SDO` / `MISO` | `GPIO19` |
| `ICM-20602` | `SDI` / `MOSI` | `GPIO23` |
| `ICM-20602` | `CS` / `nCS` | `GPIO5` |
| `BMP388` | `SDA` / `SDI` | `GPIO21` |
| `BMP388` | `SCL` / `SCK` | `GPIO22` |
| `DRV8833` (Motor 1 — CCW) | `AIN2` → `AOUT1` | `GPIO27` → Dây âm (`−`) M1 (dây `+` lên `BAT+`) |
| `DRV8833` (Motor 2 — CCW) | `AIN1` → `AOUT2` | `GPIO26` → Dây âm (`−`) M2 (dây `+` lên `BAT+`) |
| `DRV8833` (Motor 3 — CW) | `BIN2` → `BOUT1` | `GPIO32` → Dây âm (`−`) M3 (dây `+` lên `BAT+`) |
| `DRV8833` (Motor 4 — CW) | `BIN1` → `BOUT2` | `GPIO33` → Dây âm (`−`) M4 (dây `+` lên `BAT+`) |
| `DRV8833` (Nguồn & Kích hoạt) | `EEP` (`nSLEEP`) / `AISEN` & `BISEN` | `EEP` lên `3V3`; `AISEN`/`BISEN` nối tắt xuống `GND` |
| LED trạng thái | Anode (`+`) | `GPIO14` qua điện trở `220–330 Ω`; cathode (`−`) về `GND` |
| Tất cả thiết bị | `GND` | Chung `GND` (tách nhánh công suất `DRV8833` và logic tại điểm chung gần cọc pin) |

- **Lưu ý chân `ESP32-WROOM-DA`:** Module dùng nội bộ `GPIO2` và `GPIO25` cho công tắc chuyển mạch 2 ăng-ten PCB (`RTC6603SP`) nên hai chân này không đưa ra ngoài; kênh `PIN_MOTOR_3` đã ánh xạ sang **`GPIO32`** (Pin 8) trong `include/config.h`.
- **Lưu ý `DRV8833` (`AISEN` / `BISEN`):** Một số module `DRV8833` bán sẵn hàn sẵn điện trở sense (ví dụ `0,2 Ω`) trên `AISEN`/`BISEN`. Vì 2 motor cùng một cầu chia chung chân sense, tổng dòng (`~2,36 A`) sẽ làm ngắt dòng sớm ở `~1 A` (`V_TRIP = 200 mV`). Cần kiểm tra và nối tắt `AISEN`/`BISEN` xuống `GND` (mục 7.3.3 datasheet `DRV8833`).
- **`BMP388`:** chọn chế độ I2C theo module; `CSB` ở mức `VDDIO` (`3,3 V`) khi cấp nguồn. `SDO` nối `GND` chọn `0x76`, nối `VDDIO` chọn `0x77`; nếu dùng `0x77`, sửa `BARO_I2C_ADDR` trong `include/config.h`. `SDA`/`SCL` cần điện trở kéo lên mức logic `3,3 V` (kiểm tra module đã có sẵn chưa). Tham khảo [datasheet BMP388 của Bosch](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp388-ds001.pdf).

## 3. Sơ đồ nguồn tổng quát

```text
Pin LiPo 1S (3,7 V) ── Tụ Low-ESR (470–1000 µF) ── DRV8833 (VM) & Dây (+) 4 Motor 8520
  └── Buck-Boost 3,3 V (>= 1 A) ── ESP32-WROOM-DA + ICM-20602 + BMP388 + DRV8833 (EEP)

PGND DRV8833 ──┐
               ├── Điểm mass chung sát cực âm pin (Star Ground)
DGND ESP32 / Cảm biến ──┘
```

- Không cấp pin trực tiếp hoặc nguồn `5 V` vào `ESP32-WROOM-DA`, `ICM-20602` hay `BMP388`. Nguồn cấp tới `ESP32` và cảm biến phải giữ ổn định `3,3 V` khi tăng ga đột ngột.
- Bốn dây dương (`+`) của động cơ đấu vào `BAT+`, bốn dây âm (`−`) nối qua các ngõ ra `AOUT1/2`, `BOUT1/2` của `DRV8833`; xem thêm sơ đồ chi tiết trong [`linhkien.md`](linhkien.md).

## 4. Build, nạp và chạy lần đầu

Mở thư mục `Fw_Subject` bằng VS Code, dùng terminal **PlatformIO Core CLI**:

```sh
pio run -e esp32_fc
pio run -e esp32_fc -t upload
pio device monitor -b 500000
```

Nếu có nhiều thiết bị USB, thêm `--upload-port <cổng>` vào lệnh nạp. Cấu hình hiện tại: `espressif32@6.9.0`, ESP-IDF 5.3.1, CPU 240 MHz, build flash `4 MB` QIO 80 MHz (chạy ổn định trên cả bản `ESP32-WROOM-DA-N8` `8 MB`). Firmware nằm ở `.pio/build/esp32_fc/firmware.bin`; lệnh Upload tự nạp cả bootloader và bảng phân vùng.

**Tháo cánh quạt khi kiểm tra trên bàn.** Đặt board nằm yên khi khởi động để hiệu chỉnh gyro; nếu không tìm thấy `ICM-20602`, firmware sẽ dừng khởi tạo. Kiểm tra riêng thứ tự motor `1–4`, chiều quay `CW/CCW` và chiều đo roll/pitch trước khi bay.

Ứng dụng/thiết bị điều khiển kết nối tới BLE tên **`ESP32_UAV`** (Service `0xFFF0`, Characteristic `0xFFF1`, bản tin 16 byte): **CH1 roll, CH2 pitch, CH3 ga, CH4 yaw, CH5 arm (`2000`), CH6 mode**. CH6 nấc thấp/giữa là ANGLE, nấc cao là ALT HOLD. Khi bật nguồn, gạt arm xuống trước rồi mới gạt lên để arm.

Chỉnh chân, PID, bù gia tốc và bật từng tùy chọn `DEBUG_*` tại
[`include/config.h`](include/config.h). Bản sửa luồng điều khiển ngày 08/11/2026
đã có test host; chưa xác nhận lại build ESP32 và chưa kiểm thử phần cứng thật.
Xem [FIRMWARE_FIXES.md](FIRMWARE_FIXES.md) để biết hành vi khi RC/baro/IMU lỗi
và các tham số mới. Khi baro không hợp lệ, yêu cầu ALT HOLD sẽ trở về ANGLE.

Chạy kiểm thử logic trên máy tính:

```sh
python3 tests/run_host_tests.py
```
