#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include "../../src/baro_bmp280.cpp"

uint32_t mock_ms = 10000;
static bool data_ready = false, bus_fail = false;

static void put16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)(v >> 8);
}

int i2c_master_transmit_receive(i2c_master_dev_handle_t, const uint8_t *tx, size_t,
                                uint8_t *rx, size_t n, int) {
  if (bus_fail) return 1;
  std::memset(rx, 0, n);
  if (*tx == BMP280_REG_CHIP_ID) {
    rx[0] = 0x58;
  } else if (*tx == BMP280_REG_STATUS) {
    rx[0] = data_ready ? 0 : BMP280_STATUS_MEASURING;
    if (n >= 2) rx[1] = 0;
  } else if (*tx == BMP280_REG_CALIB && n >= 24) {
    // Ví dụ hiệu chỉnh từ datasheet BMP280 (mục 8.2)
    put16(&rx[0],  27504);                 // dig_T1
    put16(&rx[2],  (uint16_t)(int16_t)26435);
    put16(&rx[4],  (uint16_t)(int16_t)-1000);
    put16(&rx[6],  36477);                 // dig_P1
    put16(&rx[8],  (uint16_t)(int16_t)-10685);
    put16(&rx[10], (uint16_t)(int16_t)3024);
    put16(&rx[12], (uint16_t)(int16_t)2855);
    put16(&rx[14], (uint16_t)(int16_t)140);
    put16(&rx[16], (uint16_t)(int16_t)-7);
    put16(&rx[18], (uint16_t)(int16_t)15500);
    put16(&rx[20], (uint16_t)(int16_t)-14600);
    put16(&rx[22], (uint16_t)(int16_t)6000);
  } else if (*tx == BMP280_REG_DATA && n >= 6) {
    // adc_P = 415148 (0x655AC), adc_T = 519888 (0x7EED0)
    rx[0] = 0x65; rx[1] = 0x5A; rx[2] = 0xC0;
    rx[3] = 0x7E; rx[4] = 0xED; rx[5] = 0x00;
  }
  return 0;
}

int main(int argc, char **argv) {
  assert(argc == 2);
  std::string test = argv[1];
  if (test == "no_samples") {
    data_ready = false;
    assert(!baro_init());
    assert(!baro_ready);
  } else {
    data_ready = true;
    assert(baro_init());
    fc_delay_ms(BARO_SAMPLE_PERIOD_MS);
    assert(baro_update());
    assert(std::isfinite(baro_get_altitude_m()) && fabsf(baro_get_altitude_m()) < 0.001f);
    float before = baro_get_altitude_m();
    if (test == "bus_error") {
      bus_fail = true;
      fc_delay_ms(BARO_SAMPLE_PERIOD_MS);
      assert(!baro_update());
      assert(baro_get_altitude_m() == before);
    } else if (test == "invalid_pressure") {
      calib.p1 = 0;
      fc_delay_ms(BARO_SAMPLE_PERIOD_MS);
      assert(!baro_update());
      assert(baro_get_altitude_m() == before);
    } else if (test == "nan") {
      calib.p1 = std::numeric_limits<double>::quiet_NaN();
      fc_delay_ms(BARO_SAMPLE_PERIOD_MS);
      assert(!baro_update());
      assert(baro_get_altitude_m() == before);
    } else if (test == "datasheet_example") {
      assert(fabsf(baro_temp_c - 25.08f) < 0.01f);
      assert(fabsf(baro_press_pa - 100653.27f) < 1.0f);
    } else if (test != "normal") {
      return 2;
    }
  }
  printf("PASS BARO %s\n", test.c_str());
}
