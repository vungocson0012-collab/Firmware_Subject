// ============================================================================
//  KyThuatUAV FC - firmware bay ESP32 (FreeRTOS), che do Angle + Alt Hold
//
//  Copyright (C) 2026  Nguyễn Văn Quý (Ky Thuat UAV)
//
//  This program is free software: you can redistribute it and/or modify
//  it under the terms of the GNU General Public License as published by
//  the Free Software Foundation, either version 3 of the License, or
//  (at your option) any later version.
//
//  This program is distributed in the hope that it will be useful,
//  but WITHOUT ANY WARRANTY; without even the implied warranty of
//  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
//  GNU General Public License for more details.
//
//  You should have received a copy of the GNU General Public License
//  along with this program.  If not, see <https://www.gnu.org/licenses/>.
//
//  Giu nguyen phan ghi cong nay khi dung lai hoac chinh sua ma nguon.
//
//  Nguon tham khao va ghi cong day du: xem file LOI_NHAN_VA_GHI_CONG.md
//  Lien he: Nguyen Van Quy - 0817 550 271 (Zalo)
// ============================================================================
#include <cstdint>
#include <cstdio>
#include "fc_runtime.h"
#include <cmath>
#include "config.h"
#include "baro_bmp280.h"

// ============================================================================
//  BMP280 - driver thanh ghi, bus I2C, không dùng thư viện ngoài.
//  Thay thế cho BMP388 trên cùng giao diện API để giữ nguyên tầng KF/control.
//
//  API công khai:
//     bool  baro_init();              dò chip, cấu hình, đo cao độ gốc
//     bool  baro_update();            true khi có mẫu MỚI
//     float baro_get_altitude_m();    mét, đã trừ cao độ gốc lúc khởi động
//     bool  baro_is_present();
// ============================================================================

#include "driver/i2c_master.h"

static i2c_master_bus_handle_t baro_bus;
static i2c_master_dev_handle_t baro_device;

// Thanh ghi BMP280 (Bosch BST-BMP280-DS001)
#define BMP280_REG_CALIB        0x88   // 24 byte 0x88..0x9F, little-endian
#define BMP280_REG_CHIP_ID      0xD0
#define BMP280_REG_RESET        0xE0   // ghi 0xB6
#define BMP280_REG_STATUS       0xF3   // bit3 measuring, bit0 im_update
#define BMP280_REG_CTRL_MEAS    0xF4   // osrs_t[7:5] osrs_p[4:2] mode[1:0]
#define BMP280_REG_CONFIG       0xF5   // t_sb[7:5] filter[4:2] spi3w_en[0]
#define BMP280_REG_DATA         0xF7   // 6 byte: P msb,lsb,xlsb | T msb,lsb,xlsb

#define BMP280_CMD_SOFT_RESET   0xB6

// Bit của thanh ghi STATUS (0xF3)
#define BMP280_STATUS_MEASURING (1U << 3)
#define BMP280_STATUS_IM_UPDATE (1U << 0)

// Chế độ hoạt động trong CTRL_MEAS[1:0]
#define BMP280_MODE_SLEEP       0x00
#define BMP280_MODE_FORCED      0x01

// Hệ số lấy mẫu bội (oversampling)
#define BMP280_OSR_SKIP         0x00
#define BMP280_OSR_X1           0x01
#define BMP280_OSR_X2           0x02
#define BMP280_OSR_X4           0x03
#define BMP280_OSR_X8           0x04
#define BMP280_OSR_X16          0x05

// Bộ lọc IIR, nằm ở bit [4:2] của thanh ghi CONFIG
#define BMP280_FILTER_OFF       0x00
#define BMP280_FILTER_2         0x01
#define BMP280_FILTER_4         0x02
#define BMP280_FILTER_8         0x03
#define BMP280_FILTER_16        0x04

/* Cấu hình đang dùng: Forced Mode, OSR áp suất x8, OSR nhiệt độ x1, IIR = 4.
 *
 * Thời gian đo của BMP280 (mục 3.8.1 datasheet BST-BMP280-DS001):
 *     t_meas typ = 1 + 2*1 + (2*8 + 0.5) = 19.5 ms
 *     t_meas max = 1.25 + 2.3*1 + (2.3*8 + 0.575) ~= 22.5 ms
 * baro_task chạy ở 100 Hz (chu kỳ 10 ms) nên sẽ nhận được 1 mẫu mới mỗi
 * 20–30 ms (~33–50 Hz).
 *
 * Lý do dùng FORCED mode thay vì NORMAL mode: BMP280 không có cờ DRDY như
 * BMP388; khi đo xong ở chế độ forced, chip tự về sleep (mode = 00) và hạ
 * bit measuring. Nhờ vậy mỗi lần baro_update() trả về true chắc chắn là một
 * phép đo mới, tránh đưa mẫu trùng lặp vào bộ lọc Kalman độ cao.
 */
#define BARO_OSR_PRESS          BMP280_OSR_X8
#define BARO_OSR_TEMP           BMP280_OSR_X1
#define BARO_IIR_SETTING        BMP280_FILTER_4
#define BARO_SAMPLE_PERIOD_MS   25
#define BARO_CONV_TIMEOUT_MS    60
#define BARO_SEA_LEVEL_PA       101325.0

static float baro_temp_c    = 0.0f;
static float baro_press_pa  = 0.0f;
static float baro_alt_abs_m = 0.0f;   // cao độ tuyệt đối so với mực nước biển
static float baro_alt_ref_m = 0.0f;   // cao độ đo được lúc khởi động
static bool  baro_ready     = false;

static bool     baro_conv_pending  = false;
static uint32_t baro_conv_start_ms = 0;

// Hệ số hiệu chỉnh riêng của từng con chip, đọc từ thanh ghi CALIB (0x88..0x9F)
struct BaroCalib {
  double t1, t2, t3;
  double p1, p2, p3, p4, p5, p6, p7, p8, p9;
};
static BaroCalib calib;


// ============================================================================
//  I2C mức thấp
// ============================================================================
static bool baro_write_reg(uint8_t reg, uint8_t val) {
  const uint8_t data[] = {reg, val};
  return i2c_master_transmit(baro_device, data, sizeof(data), 20) == ESP_OK;
}

static bool baro_read_regs(uint8_t reg, uint8_t *buf, uint8_t len) {
  return i2c_master_transmit_receive(baro_device, &reg, 1, buf, len, 20) == ESP_OK;
}

static bool baro_read_reg(uint8_t reg, uint8_t &val) {
  return baro_read_regs(reg, &val, 1);
}

static inline uint16_t u16le(const uint8_t *b) {
  return (uint16_t)b[0] | ((uint16_t)b[1] << 8);
}
static inline int16_t s16le(const uint8_t *b) {
  return (int16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
}

static uint8_t baro_sample_period_ms() {
  return BARO_SAMPLE_PERIOD_MS;
}

static bool baro_chip_id_ok(uint8_t id) {
  return id == 0x56 || id == 0x57 || id == 0x58 || id == 0x60;
}


// ============================================================================
//  Đọc và giải mã hệ số hiệu chỉnh
// ============================================================================
static bool baro_read_calibration() {
  uint8_t buf[24];
  if (!baro_read_regs(BMP280_REG_CALIB, buf, sizeof(buf))) return false;

  uint16_t t1 = u16le(&buf[0]);
  int16_t  t2 = s16le(&buf[2]);
  int16_t  t3 = s16le(&buf[4]);
  uint16_t p1 = u16le(&buf[6]);
  int16_t  p2 = s16le(&buf[8]);
  int16_t  p3 = s16le(&buf[10]);
  int16_t  p4 = s16le(&buf[12]);
  int16_t  p5 = s16le(&buf[14]);
  int16_t  p6 = s16le(&buf[16]);
  int16_t  p7 = s16le(&buf[18]);
  int16_t  p8 = s16le(&buf[20]);
  int16_t  p9 = s16le(&buf[22]);

  if (t1 == 0 || p1 == 0) return false;

  calib.t1 = (double)t1;
  calib.t2 = (double)t2;
  calib.t3 = (double)t3;
  calib.p1 = (double)p1;
  calib.p2 = (double)p2;
  calib.p3 = (double)p3;
  calib.p4 = (double)p4;
  calib.p5 = (double)p5;
  calib.p6 = (double)p6;
  calib.p7 = (double)p7;
  calib.p8 = (double)p8;
  calib.p9 = (double)p9;

  return true;
}


// ============================================================================
//  Bù nhiệt và bù áp suất (floating-point), theo datasheet Bosch mục 8.1
// ============================================================================
static double baro_compensate_temp(int32_t adc_T, double &t_fine) {
  double v1 = ((double)adc_T / 16384.0 - calib.t1 / 1024.0) * calib.t2;
  double d  = (double)adc_T / 131072.0 - calib.t1 / 8192.0;
  double v2 = d * d * calib.t3;
  t_fine = v1 + v2;
  return t_fine / 5120.0;
}

static double baro_compensate_press(int32_t adc_P, double t_fine) {
  double v1 = t_fine / 2.0 - 64000.0;
  double v2 = v1 * v1 * calib.p6 / 32768.0;
  v2 = v2 + v1 * calib.p5 * 2.0;
  v2 = v2 / 4.0 + calib.p4 * 65536.0;
  v1 = (calib.p3 * v1 * v1 / 524288.0 + calib.p2 * v1) / 524288.0;
  v1 = (1.0 + v1 / 32768.0) * calib.p1;
  if (!(v1 != 0.0)) return NAN;      // tránh chia 0 (cũng bắt NaN)
  double p = 1048576.0 - (double)adc_P;
  p = (p - v2 / 4096.0) * 6250.0 / v1;
  v1 = calib.p9 * p * p / 2147483648.0;
  v2 = p * calib.p8 / 32768.0;
  return p + (v1 + v2 + calib.p7) / 16.0;
}

static double baro_press_to_altitude_m(double press_pa) {
  return 44330.0 * (1.0 - pow(press_pa / BARO_SEA_LEVEL_PA, 0.1902949571836346));
}


// ============================================================================
//  Cấu hình cảm biến & kích hoạt phép đo Forced
// ============================================================================
static bool baro_wait_nvm_ready(uint32_t timeout_ms = 30) {
  uint32_t t0 = fc_time_ms();
  uint8_t status = 0;
  while ((fc_time_ms() - t0) < timeout_ms) {
    if (baro_read_reg(BMP280_REG_STATUS, status)) {
      if (!(status & BMP280_STATUS_IM_UPDATE)) return true;
    }
    fc_delay_ms(1);
  }
  return false;
}

static bool baro_configure() {
  if (!baro_write_reg(BMP280_REG_CTRL_MEAS, BMP280_MODE_SLEEP)) return false;
  fc_delay_ms(2);

  uint8_t cfg = (uint8_t)(BARO_IIR_SETTING << 2);
  if (!baro_write_reg(BMP280_REG_CONFIG, cfg)) return false;
  return true;
}

static bool baro_start_conversion() {
  uint8_t ctrl = (uint8_t)((BARO_OSR_TEMP << 5) | (BARO_OSR_PRESS << 2) | BMP280_MODE_FORCED);
  if (!baro_write_reg(BMP280_REG_CTRL_MEAS, ctrl)) {
    baro_conv_pending = false;
    return false;
  }
  baro_conv_pending  = true;
  baro_conv_start_ms = fc_time_ms();
  return true;
}


// ============================================================================
//  Đọc một mẫu. Trả về false khi cảm biến CHƯA đo xong.
// ============================================================================
bool baro_update() {
  if (!baro_ready) return false;

  if (!baro_conv_pending) {
    baro_start_conversion();
    return false;
  }

  const uint32_t now = fc_time_ms();
  if ((uint32_t)(now - baro_conv_start_ms) > BARO_CONV_TIMEOUT_MS) {
    baro_start_conversion();
    return false;
  }

  // Đọc gộp STATUS (0xF3) và CTRL_MEAS (0xF4): ở forced mode, sau khi đo xong
  // bit measuring về 0 và mode[1:0] tự chuyển về sleep (00).
  uint8_t st[2];
  if (!baro_read_regs(BMP280_REG_STATUS, st, sizeof(st))) return false;
  if ((st[0] & BMP280_STATUS_MEASURING) || ((st[1] & 0x03) != 0)) return false;

  uint8_t data[6];
  if (!baro_read_regs(BMP280_REG_DATA, data, sizeof(data))) return false;

  // Kích phép đo kế tiếp ngay sau khi đọc xong dữ liệu thô
  baro_start_conversion();

  int32_t raw_press = ((int32_t)data[0] << 12) | ((int32_t)data[1] << 4) | ((int32_t)data[2] >> 4);
  int32_t raw_temp  = ((int32_t)data[3] << 12) | ((int32_t)data[4] << 4) | ((int32_t)data[5] >> 4);
  if (raw_press == 0x80000 || raw_temp == 0x80000) return false;

  double t_fine   = 0.0;
  double temp_c   = baro_compensate_temp(raw_temp, t_fine);
  double press_pa = baro_compensate_press(raw_press, t_fine);

  if (!std::isfinite(temp_c) || !std::isfinite(press_pa) ||
      press_pa <= 30000.0 || press_pa >= 110000.0) {
    return false;
  }
  const float altitude = static_cast<float>(baro_press_to_altitude_m(press_pa));
  if (!std::isfinite(altitude)) return false;

  baro_temp_c    = (float)temp_c;
  baro_press_pa  = (float)press_pa;
  baro_alt_abs_m = altitude;
  return true;
}


// Đo cao độ gốc lúc khởi động để sau này quy về "cao hơn điểm cất cánh"
static bool baro_measure_reference(uint16_t samples) {
  if (!baro_ready || samples == 0) return false;

  double sum = 0.0;
  uint8_t period = baro_sample_period_ms();

  for (uint8_t i = 0; i < 10; i++) { baro_update(); fc_delay_ms(period + 2); }

  uint16_t got = 0;
  for (uint16_t i = 0; i < samples * 3 && got < samples; i++) {
    if (baro_update()) { sum += baro_alt_abs_m; got++; }
    fc_delay_ms(period / 2 + 1);
  }
  if (got != samples) return false;

  baro_alt_ref_m = (float)(sum / got);
  printf("Cao do goc = %.3f\n", baro_alt_ref_m);
  return std::isfinite(baro_alt_ref_m);
}


static bool baro_detect(uint8_t &last_id) {
  uint8_t chip_id = 0;
  last_id = 0;
  // Đọc lại ba lần, đòi cả ba đều hợp lệ để chắc chắn đúng con chip
  for (uint8_t i = 0; i < 3; i++) {
    if (!baro_read_reg(BMP280_REG_CHIP_ID, chip_id)) return false;
    last_id = chip_id;
    if (!baro_chip_id_ok(chip_id)) return false;
    fc_delay_ms(1);
  }
  return true;
}


bool baro_init() {
  i2c_master_bus_config_t bus = {};
  bus.i2c_port = I2C_NUM_0;
  bus.sda_io_num = static_cast<gpio_num_t>(PIN_I2C_SDA);
  bus.scl_io_num = static_cast<gpio_num_t>(PIN_I2C_SCL);
  bus.clk_source = I2C_CLK_SRC_DEFAULT;
  bus.glitch_ignore_cnt = 7;
  bus.flags.enable_internal_pullup = true;
  ESP_ERROR_CHECK(i2c_new_master_bus(&bus, &baro_bus));
  i2c_device_config_t device = {};
  device.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  device.device_address = BARO_I2C_ADDR;
  device.scl_speed_hz = 400000;
  ESP_ERROR_CHECK(i2c_master_bus_add_device(baro_bus, &device, &baro_device));
  fc_delay_ms(10);

  baro_ready = false;
  baro_conv_pending = false;

  uint8_t detected_id = 0;
  if (!baro_detect(detected_id)) {
    printf("BMP280 khong tim thay (chip_id=0x%02X) - kiem tra day I2C va dia chi\n", detected_id);
    return false;
  }

  if (!baro_write_reg(BMP280_REG_RESET, BMP280_CMD_SOFT_RESET)) {
    puts("BMP280 reset that bai");
    return false;
  }
  fc_delay_ms(10);

  if (!baro_wait_nvm_ready(30)) { puts("BMP280 chua nap xong NVM"); return false; }
  if (!baro_read_calibration()) { puts("BMP280 doc he so hieu chinh that bai"); return false; }
  if (!baro_configure())        { puts("BMP280 cau hinh that bai"); return false; }

  baro_ready = true;

  for (uint8_t i = 0; i < 5; i++) { baro_update(); fc_delay_ms(baro_sample_period_ms() + 2); }
  if (!baro_measure_reference(50)) {
    baro_ready = false;
    puts("BMP280 khong du mau hop le de do cao do goc");
    return false;
  }
  return true;
}


float baro_get_altitude_m() { return baro_alt_abs_m - baro_alt_ref_m; }

bool baro_is_present() {
  uint8_t chip_id = 0;
  return (baro_read_reg(BMP280_REG_CHIP_ID, chip_id) && baro_chip_id_ok(chip_id));
}
