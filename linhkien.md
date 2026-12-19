Dưới đây là danh mục đầy đủ các linh kiện cần thiết cho dự án **Drone Mini 2–3 inch dùng động cơ Coreless điều khiển qua module `DRV8833`**, kèm **bảng thông số kỹ thuật cho từng linh kiện** và **hướng dẫn nối dây chuẩn theo đúng mã nguồn hiện tại ([include/config.h](include/config.h))**.

---

# PHẦN 1: DANH SÁCH LINH KIỆN & BẢNG THÔNG SỐ KỸ THUẬT

## 1. Vi điều khiển trung tâm: ESP32-WROOM-DA
Đóng vai trò bộ não xử lý đa nhiệm FreeRTOS: đọc cảm biến, chạy bộ lọc Kalman, tính toán PID xếp tầng ở tần số `500 Hz` và băm xung phần cứng LEDC `20 kHz`.

| Thông số | Giá trị kỹ thuật (Theo cấu hình Firmware) |
| :--- | :--- |
| **Model chip / Module** | **ESP32-WROOM-DA** (Anten kép mở rộng tầm thu phát) |
| **Vi xử lý (CPU)** | Dual-core Xtensa 32-bit LX6 (2 nhân độc lập) + Bộ xử lý số thực FPU |
| **Xung nhịp hoạt động** | **240 MHz** (`board_build.f_cpu = 240000000L`) |
| **Bộ nhớ Flash** | **4 MB** (cấu hình build mặc định, tương thích cả module `ESP32-WROOM-DA-N8` `8 MB`), chế độ **QIO @ 80 MHz** |
| **Điện áp hoạt động / Logic** | Nguồn nuôi lõi **3.3V DC** (`3.0V – 3.6V`), mức logic GPIO **3.3V** |
| **Ngoại vi sử dụng** | `SPI3` (10 MHz), `I2C0` (400 kHz), `Bluetooth BLE` (NimBLE, Core 0), `LEDC` (4 kênh PWM 20 kHz, 10-bit) |

---

## 2. Cảm biến quán tính 6 trục (IMU): InvenSense ICM-20602
Đo tốc độ góc 3 trục (Gyroscope) và gia tốc 3 trục (Accelerometer) để ước lượng góc nghiêng Roll/Pitch và gia tốc thẳng đứng.

| Thông số | Giá trị kỹ thuật (Theo cấu hình Firmware) |
| :--- | :--- |
| **Tên cảm biến** | **ICM-20602** (6-Axis MEMS MotionTracking: 3-Axis Gyro + 3-Axis Accel) |
| **Chuẩn giao tiếp** | **SPI Mode 0**, tốc độ xung nhịp **10 MHz** (`IMU_SPI_HZ = 10000000`) |
| **Mã định danh (`WHO_AM_I`)** | Thanh ghi `0x75` = **`0x12`** |
| **Thang đo Gyroscope** | **`±2000 °/s (dps)`** (`REG_GYRO_CONFIG = 0x18`, độ nhạy `16.4 LSB/dps`) |
| **Thang đo Accelerometer** | **`±16 g`** (`REG_ACCEL_CONFIG = 0x18`, độ nhạy `2048 LSB/g`) |
| **Bộ lọc thông thấp nội (DLPF)** | Gyro DLPF = **`5.1 Hz`** (`0x06`) \| Accel DLPF = **`10 Hz`** (`0x05`) |
| **Tần số lấy mẫu trong code** | **500 Hz** (đọc trực tiếp mỗi chu kỳ `2 ms` của `control_task`) |
| **Điện áp hoạt động** | **3.3V DC** (trên module breakout có LDO hoặc cấp thẳng `VDD = VDDIO = 3.3V`) |

---

## 3. Cảm biến áp suất khí quyển (Barometer): Bosch BMP280
Đo áp suất và nhiệt độ không khí để tính độ cao tương đối so với mặt đất, phục vụ chế độ giữ độ cao (`ALT_HOLD`) và tự hạ cánh (`FAILSAFE`).

| Thông số | Giá trị kỹ thuật (Theo cấu hình Firmware) |
| :--- | :--- |
| **Tên cảm biến** | **Bosch BMP280** (Digital Pressure Sensor) |
| **Chuẩn giao tiếp** | **I2C Fast Mode @ 400 kHz**, địa chỉ 7-bit **`0x76`** (`BARO_I2C_ADDR`) |
| **Mã định danh (`CHIP_ID`)** | Thanh ghi `0xD0` = **`0x58`** (hỗ trợ `0x56`/`0x57`/`0x58`/`0x60`) |
| **Chế độ & tốc độ mẫu** | **Forced Mode**, chu kỳ đo ~`19.5 – 22.5 ms` (**~33–50 Hz** khi đọc bởi `baro_task` 100 Hz) |
| **Hệ số lấy mẫu bội (OSR)** | Áp suất: **`x8`** (`BMP280_OSR_X8`) \| Nhiệt độ: **`x1`** (`BMP280_OSR_X1`) |
| **Bộ lọc nhiễu phần cứng (IIR)** | Hệ số lọc **`IIR = 4`** (`BMP280_FILTER_4`, giảm nhiễu luồng gió cánh quạt) |
| **Điện áp hoạt động** | **3.3V DC** |

---

## 4. Nhận lệnh điều khiển không dây: Bluetooth BLE tích hợp trên ESP32-WROOM-DA (NimBLE)
Không sử dụng mạch Receiver SBUS rời; toàn bộ quá trình thu sóng điều khiển sử dụng trực tiếp module **Bluetooth BLE tích hợp trên ESP32-WROOM-DA** (stack **NimBLE** chạy cố định trên Core 0).

| Thông số | Giá trị kỹ thuật (Theo cấu hình Firmware) |
| :--- | :--- |
| **Giao thức truyền** | **Bluetooth Low Energy (BLE)** — NimBLE GATT Server (`Core 0`) |
| **Tên thiết bị quảng cáo** | **`ESP32_UAV`** (`BLE_DEVICE_NAME`) |
| **GATT Service UUID** | **`0xFFF0`** (`BLE_RC_SVC_UUID16`) |
| **GATT Characteristic nhận lệnh (RX)** | **`0xFFF1`** (`BLE_RC_CHR_UUID16` — `Write` / `Write Without Response`) |
| **Cấu trúc bản tin lệnh (16 Byte)** | `0xAA 0x55` (Header) + `Flags` (1B) + `CH1..CH6` (6 × `uint16_t` LE) + `Checksum XOR` (1B) |
| **GATT Characteristic gửi log (TX)** | **`0xFFF2`** (`BLE_TLM_CHR_UUID16` — `Notify`, nhịp **`20 Hz`** khi client bật Subscribe) |
| **Cấu trúc bản tin Telemetry (38 Byte)** | `0xBB 0x66` + `t_ms` (`uint32_t`) + `Roll/Pitch/SP/Rate/Alt/Climb` (10 × `int16_t` ×10) + `M1..M4` + `loop_us` (5 × `uint16_t`) + `flags` (1B) + `XOR` (1B) |
| **Số kênh điều khiển sử dụng** | **6 kênh**: `CH1 (Roll)`, `CH2 (Pitch)`, `CH3 (Throttle)`, `CH4 (Yaw)`, `CH5 (Arm)`, `CH6 (Mode)` |
| **Dải giá trị & Failsafe** | Dải **`1000..2000`**; mất gói quá **`200 ms`** hoặc sự kiện ngắt kết nối BLE kích hoạt Failsafe ngay |

---

## 5. Khối Công suất lái động cơ: 1x Module Driver DRV8833
Dùng **1 module tích hợp `DRV8833`** thay cho mạch MOSFET rời. Bên trong IC `DRV8833` có 4 nửa cầu (half-bridge) công suất độc lập, tích hợp sẵn điện trở kéo xuống GND (`100 kΩ` nội) ở ngõ vào `IN`, diode dập xung ngược và mạch bảo vệ quá dòng/quá nhiệt — **không cần hàn thêm điện trở hay diode rời**.

| Thông số | Giá trị kỹ thuật |
| :--- | :--- |
| **Tên linh kiện (Số lượng)** | **1× Module Driver `DRV8833`** *(hoặc 2× module nếu dùng motor 1020 ăn dòng cao muốn chia tải nhiệt)* |
| **Điện áp cấp động cơ (`VCC`/`VM`)** | **`2.7V – 10.8V DC`** (hỗ trợ cả Pin 1S `3.7V` lẫn Pin 2S `7.4V`) |
| **Điện áp logic điều khiển (`IN`)** | **`3.3V`** (tương thích trực tiếp với GPIO của ESP32) |
| **Dòng chịu tải mỗi kênh** | **`1.5A`** liên tục / **`2.0A`** đỉnh (phù hợp motor coreless `716`, `8520`) |
| **Chế độ hoạt động (Low-Side)** | Sử dụng 4 nửa cầu `AOUT1`, `AOUT2`, `BOUT1`, `BOUT2` làm 4 khóa nối Mass (`GND`) độc lập cho 4 motor quay 1 chiều |
| **Tần số PWM hỗ trợ** | Tối đa `100 kHz` — tương thích hoàn toàn với xung **LEDC `20 kHz`** (`MOTOR_PWM_FREQ_HZ`) của firmware |

---

## 6. Động cơ Chổi than (Brushed Coreless Motor) & Cánh quạt 2–3 inch
Cung cấp lực nâng cho drone mini. Cần **2 động cơ chiều thuận (CW - dây Đỏ/Xanh)** và **2 động cơ chiều nghịch (CCW - dây Đen/Trắng)**.

| Thông số | Giá trị kỹ thuật khuyến nghị (Khung 2–3 inch) |
| :--- | :--- |
| **Loại động cơ** | **Brushed Coreless Motor** kích thước **8520** (`8.5 × 20 mm`) hoặc **1020** (`10 × 20 mm`) |
| **Điện áp định mức** | **1S LiPo (`3.7V – 4.2V`)** (hoặc loại motor 2S `7.4V` nếu dùng pin 2S) |
| **Dòng tiêu thụ mỗi motor** | Dòng bay treo (Hover): `~1.2A – 1.8A` \| Dòng tối đa (Full load): `~2.8A – 4.0A` |
| **Cánh quạt (Propellers)** | Đường kính **55 mm – 65 mm** (`~2.0 – 2.5 inch`), loại 2 lá hoặc 3 lá nhẹ (2 CW + 2 CCW) |
| **Tần số & Dải PWM điều khiển** | **20 kHz (`MOTOR_PWM_FREQ_HZ`)**, độ phân giải **10-bit** (`MOTOR_IDLE = 0`, `MOTOR_MIN_ARMED = 60`, `MOTOR_MAX = 1000`) |

---

## 7. Khối Nguồn (Pin LiPo & Mạch Ổn áp 3.3V chống sụt áp)
Động cơ coreless khi tăng ga sẽ kéo sụt áp pin. Để ESP32-WROOM-DA và IMU không bị reset giữa không trung, cần tách riêng mạch ổn áp cho phần điều khiển:

| Hạng mục | Thông số kỹ thuật khuyến nghị |
| :--- | :--- |
| **Pin chính (Battery)** | **LiPo 1S HV (`3.8V`, `450mAh – 650mAh`, dòng xả `>= 50C`)** hoặc **LiPo 2S (`7.4V`, `350mAh – 450mAh`)** |
| **Mạch nguồn nuôi ESP32 + Cảm biến** | - Nếu dùng **Pin 1S**: Dùng mạch **Buck-Boost 3.3V** (ví dụ `TPS63020` / `S7V8F3`, dòng ra `>= 1A`) để giữ cứng `3.3V` ngay cả khi pin sụt xuống `3.1V`.<br/>- Nếu dùng **Pin 2S**: Dùng mạch **Buck 3.3V** (hoặc Buck 5V + LDO 3.3V). |
| **Tụ lọc nguồn tổng** | **1× Tụ Low-ESR `470 µF / 10V`** (hoặc `1000 µF`) hàn ngay tại chân cọc pin để chống nhiễu gai điện áp từ 4 motor. |

---

# PHẦN 2: HƯỚNG DẪN NỐI DÂY CHUẨN THEO SOURCE CODE HIỆN TẠI

Toàn bộ sơ đồ chân dưới đây khớp chính xác với các định nghĩa trong [include/config.h](include/config.h#L26-L43). (Đã bỏ mạch Receiver SBUS rời; chân `GPIO 35` được giải phóng).

### 1. Bảng nối dây Cảm biến & LED với ESP32-WROOM-DA

| Linh kiện ngoại vi | Chân trên Linh kiện | Nối tới Chân trên ESP32-WROOM-DA | Ghi chú bắt buộc theo Code |
| :--- | :---: | :---: | :--- |
| **IMU ICM-20602**<br/>*(Giao tiếp SPI3)* | `VCC` / `VDD` / `VDDIO` | **`3V3`** | Cấp nguồn chuẩn 3.3V |
| | `GND` | **`GND`** | Mass chung hệ thống |
| | `SCL` / `SCLK` / `SPC` | **`GPIO 18`** (`PIN_IMU_SCLK`) | Xung nhịp SPI (10 MHz) |
| | `SDO` / `AD0` / `MISO` | **`GPIO 19`** (`PIN_IMU_MISO`) | Dữ liệu từ IMU về ESP32 |
| | `SDA` / `SDI` / `MOSI` | **`GPIO 23`** (`PIN_IMU_MOSI`) | Dữ liệu từ ESP32 sang IMU |
| | `CS` / `nCS` | **`GPIO 5`** (`PIN_IMU_CS`) | Chân chọn chip SPI |
| **Baro BMP280**<br/>*(Giao tiếp I2C0)* | `VCC` / `VIN` | **`3V3`** | Cấp nguồn chuẩn 3.3V |
| | `GND` | **`GND`** | Mass chung hệ thống |
| | `SDA` / `SDI` | **`GPIO 21`** (`PIN_I2C_SDA`) | Đường dữ liệu I2C |
| | `SCL` / `SCK` | **`GPIO 22`** (`PIN_I2C_SCL`) | Đường xung nhịp I2C (400 kHz) |
| | `SDO` *(Chọn địa chỉ)* | **`GND`** | **Nối xuống GND** để cố định địa chỉ I2C là **`0x76`** (`BARO_I2C_ADDR`, không để hở) |
| | `CSB` | **`3V3`** | Nối lên `3V3` để giữ BMP280 ở chế độ I2C |
| **LED Báo trạng thái** | Cực Dương (`Anode +`) | **`GPIO 14`** (`PIN_IMU_LED`) | Nối qua 1 điện trở hạn dòng `220 Ω – 330 Ω` |
| | Cực Âm (`Cathode -`) | **`GND`** | Sáng khi đang đo Gyro, nhấp nháy khi lỗi IMU |

#### Cấu trúc Bản tin điều khiển BLE (`16 Byte`, Little-Endian) gửi tới Characteristic `0xFFF1`:

| Byte | Trường | Kiểu | Giá trị | Mô tả |
| :---: | :--- | :---: | :---: | :--- |
| `0..1` | `header` | `uint8_t[2]` | `0xAA, 0x55` | Cặp byte đồng bộ đầu khung |
| `2` | `flags` | `uint8_t` | `0x00 / 0x04 / 0x08` | `0x08`: Failsafe, `0x04`: Frame-lost (4 bit cao phải bằng `0`) |
| `3..4` | `ch_roll` | `uint16_t` | `1000..2000` | Kênh 1 — Roll (`1500` ở giữa) |
| `5..6` | `ch_pitch` | `uint16_t` | `1000..2000` | Kênh 2 — Pitch (`1500` ở giữa) |
| `7..8` | `ch_throttle` | `uint16_t` | `1000..2000` | Kênh 3 — Ga (`1000` tắt, `1500` giữ độ cao) |
| `9..10` | `ch_yaw` | `uint16_t` | `1000..2000` | Kênh 4 — Yaw (`1500` ở giữa) |
| `11..12` | `ch_arm` | `uint16_t` | `1000 / 2000` | Kênh 5 — Công tắc Arm (`2000` = Arm) |
| `13..14` | `ch_mode` | `uint16_t` | `1000 / 2000` | Kênh 6 — Chế độ (`1000` = Angle, `2000` = Alt Hold) |
| `15` | `checksum` | `uint8_t` | `XOR(0..14)` | Byte kiểm tra lỗi `b[0] ^ b[1] ^ ... ^ b[14]` |

---

### 2. Hướng dẫn nối dây 1 Module `DRV8833` và 4 Động cơ Coreless với ESP32-WROOM-DA

#### A. Nguyên lý nối chế độ 4 nửa cầu Low-Side (Bảng chân lý Datasheet `DRV8833`)
Vì động cơ drone chỉ quay 1 chiều, ta đấu **toàn bộ dây Dương (`+`) của 4 motor lên `BAT+`**, còn **dây Âm (`-`) nối vào 4 đầu ra `AOUT1`, `AOUT2`, `BOUT1`, `BOUT2`** của **duy nhất 1 module `DRV8833`**:

| `xIN1` | `xIN2` | Trạng thái `xOUT1` | Trạng thái `xOUT2` | Hoạt động trong Firmware |
| :---: | :---: | :---: | :---: | :--- |
| `0` | `0` | Ngắt (`High-Z`) | Ngắt (`High-Z`) | `MOTOR_IDLE = 0`: Ngắt cả 4 motor hoàn toàn khi chưa Arm |
| `0` | **`1`** | **Nối `GND` (`0V`)** | Nối `VM` (`BAT+`) | **`xIN2` kích kéo `xOUT1` xuống `GND`** (chạy motor gắn ở `xOUT1`) |
| **`1`** | `0` | Nối `VM` (`BAT+`) | **Nối `GND` (`0V`)** | **`xIN1` kích kéo `xOUT2` xuống `GND`** (chạy motor gắn ở `xOUT2`) |
| **`1`** | **`1`** | **Nối `GND` (`0V`)** | **Nối `GND` (`0V`)** | Cả hai motor đều được kéo xuống `GND` độc lập nếu xung trùng pha |

#### B. Nối Nguồn & Chân kích hoạt cho Module `DRV8833`
| Chân trên Module `DRV8833` | Nối tới | Ghi chú |
| :--- | :---: | :--- |
| **`VCC`** *(hoặc `VM`)* | **Cực Dương Pin (`BAT+`)** | Nguồn công suất cấp cho 4 động cơ (`3.7V` hoặc `7.4V`) |
| **`GND`** | **Cực Âm Pin (`BAT-`) & `GND` ESP32** | Mass chung toàn hệ thống |
| **`EEP`** *(hoặc `SLP` / `STBY`)* | **`3V3` trên ESP32** | **BẮT BUỘC nối lên `3V3`** để đánh thức chip (bỏ trống sẽ không quay) |
| **`AISEN` / `BISEN`** | **Nối tắt xuống `GND` công suất** | **BẮT BUỘC kiểm tra trên module `DRV8833` bán sẵn:** nếu có hàn sẵn điện trở sense (thường `0,2 Ω`), tổng dòng 2 motor chung một cầu (`~2,36 A`) sẽ kích hoạt ngắt dòng sớm tại `~1 A` (`V_TRIP = 200 mV`). Theo mục 7.3.3 datasheet `DRV8833`, phải nối tắt `AISEN`/`BISEN` xuống `GND` để tắt giới hạn dòng này |
| **`ULT`** *(hoặc `FLT`)* | *Bỏ trống* | Chân báo lỗi quá tải, không dùng |

#### C. Sơ đồ trực quan (1 Module `DRV8833` lái 4 Motor)

```text
   [ ESP32-WROOM-DA ]                  [ 1x MODULE DRV8833 DUY NHẤT ]              [ 4 ĐỘNG CƠ CORELESS ]
  +------------------+                +------------------------------+
  |              3V3 |--------------->| EEP / STBY                   |          +--- (Dây +) [ MOTOR 1 ]
  |                  |                |                              |          |    (Dây -) <---+
  |          GPIO 27 |--------------->| AIN2                  AOUT1  |----------+----------------+
  |          GPIO 26 |--------------->| AIN1                  AOUT2  |--------------------+
  |          GPIO 32 |--------------->| BIN2                  BOUT1  |---------------+    |
  |          GPIO 33 |--------------->| BIN1                  BOUT2  |----------+    |    +-> (Dây -) [ MOTOR 2 ]
  |                  |                |                              |          |    |        (Dây +) ---+
  |              GND |----+---------->| GND / AISEN / BISEN   VCC/VM |------+   |    |                   |
  +------------------+    |           +------------------------------+      |   |    +------> (Dây -) [ MOTOR 3 ]
                          |                                                 |   |             (Dây +) ---+
                  Cực Âm Pin (BAT-)                                         |   +-----------> (Dây -) [ MOTOR 4 ]
                                                                            |                 (Dây +) ---+
                                                                            |                            |
                                                                 Cực Dương Pin (BAT+) -------------------+
```

#### D. Bảng phân bổ Chân GPIO ESP32, Chân `DRV8833`, Vị trí lắp và Chiều quay của 4 Động cơ
Để khớp đúng dấu của Bộ trộn xung (`mix_to_motor` trong [src/control_task.cpp](src/control_task.cpp#L193-L196)), lưu ý cặp chân chéo **`AIN2` $\rightarrow$ `AOUT1`**, **`AIN1` $\rightarrow$ `AOUT2`**, **`BIN2` $\rightarrow$ `BOUT1`**, **`BIN1` $\rightarrow$ `BOUT2`**:

| Thứ tự Motor | Chân GPIO ESP32 | Chân Input trên `DRV8833` | Dây Âm (`-`) Motor nối vào | Dây Dương (`+`) Motor nối vào | Vị trí lắp trên khung QuadX | Chiều quay cánh (Nhìn từ trên xuống) | Màu dây Motor Coreless thông dụng |
| :--- | :---: | :---: | :---: | :---: | :--- | :---: | :--- |
| **Motor 1** (`PIN_MOTOR_1`) | **`GPIO 27`** | **`AIN2`** | **`AOUT1`** | **`BAT+`** | **Trước - Phải** *(Front-Right)* | **Ngược chiều KĐH (`CCW`)** | Đen (`-`) / Trắng (`+`) |
| **Motor 2** (`PIN_MOTOR_2`) | **`GPIO 26`** | **`AIN1`** | **`AOUT2`** | **`BAT+`** | **Sau - Trái** *(Rear-Left)* | **Ngược chiều KĐH (`CCW`)** | Đen (`-`) / Trắng (`+`) |
| **Motor 3** (`PIN_MOTOR_3`) | **`GPIO 32`** | **`BIN2`** | **`BOUT1`** | **`BAT+`** | **Trước - Trái** *(Front-Left)* | **Cùng chiều KĐH (`CW`)** | Xanh (`-`) / Đỏ (`+`) |
| **Motor 4** (`PIN_MOTOR_4`) | **`GPIO 33`** | **`BIN1`** | **`BOUT2`** | **`BAT+`** | **Sau - Phải** *(Rear-Right)* | **Cùng chiều KĐH (`CW`)** | Xanh (`-`) / Đỏ (`+`) |

> **Lưu ý phần cứng `ESP32-WROOM-DA`:** Module sử dụng nội bộ `GPIO2` và `GPIO25` để điều khiển công tắc RF `RTC6603SP` chuyển mạch giữa 2 ăng-ten PCB nên 2 chân này không đưa ra hàng chân ngoài. Vì vậy `PIN_MOTOR_3` được cấu hình sang **`GPIO 32` (Pin 8)** thay cho `GPIO 25`.

> **Mẹo kiểm tra nhanh sau khi hàn xong (Tháo cánh quạt):**
> Bạn có thể mở tạm 5 dòng comment ở cuối hàm `motor_init()` trong [src/motor_output.cpp](src/motor_output.cpp#L67-L71) để 4 motor tự nhích quay nhẹ (`duty = 100`) lần lượt theo thứ tự `Motor 1 -> Motor 2 -> Motor 3 -> Motor 4`, giúp xác nhận đúng cặp chân `DRV8833` trước khi lắp cánh.
