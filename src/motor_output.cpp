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
#include "motor_output.h"
#include "driver/ledc.h"

// ============================================================================
//  Xuất xung PWM 20 kHz (10-bit) điều khiển 4 động cơ Coreless qua DRV8833/MOSFET.
//  Giá trị 0 ngắt hoàn toàn động cơ, dải 60-1000 điều khiển công suất 2-3 inch.
// ============================================================================

static_assert(MOTOR_PWM_BITS == 10, "LEDC_TIMER_10_BIT requires MOTOR_PWM_BITS == 10");

static const int motor_pins[] = {PIN_MOTOR_1, PIN_MOTOR_2, PIN_MOTOR_3, PIN_MOTOR_4};

void motor_init() {
  ledc_timer_config_t timer = {};
  timer.speed_mode = LEDC_HIGH_SPEED_MODE;
  timer.duty_resolution = LEDC_TIMER_10_BIT;
  timer.timer_num = LEDC_TIMER_0;
  timer.freq_hz = MOTOR_PWM_FREQ_HZ;
  timer.clk_cfg = LEDC_USE_APB_CLK;
  ESP_ERROR_CHECK(ledc_timer_config(&timer));
  for (int i = 0; i < 4; ++i) {
    ledc_channel_config_t channel = {};
    channel.gpio_num = motor_pins[i];
    channel.speed_mode = LEDC_HIGH_SPEED_MODE;
    channel.channel = static_cast<ledc_channel_t>(i);
    channel.timer_sel = LEDC_TIMER_0;
    channel.duty = MOTOR_IDLE;
    channel.hpoint = 0;
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
  }

  motor_write(MOTOR_IDLE, MOTOR_IDLE, MOTOR_IDLE, MOTOR_IDLE);
  fc_delay_ms(100);
  motor_write(MOTOR_IDLE, MOTOR_IDLE, MOTOR_IDLE, MOTOR_IDLE);
  fc_delay_ms(100);

  // THÁO CÁNH rồi mở khối này để dò chân nào ra motor nào.
  // Mỗi motor sẽ quay nhẹ lần lượt theo đúng thứ tự 1 -> 2 -> 3 -> 4.
  //   motor_write(100, 0, 0, 0);  fc_delay_ms(200);
  //   motor_write(0, 100, 0, 0);  fc_delay_ms(200);
  //   motor_write(0, 0, 100, 0);  fc_delay_ms(200);
  //   motor_write(0, 0, 0, 100);  fc_delay_ms(200);
  //   motor_write(0, 0, 0, 0);    fc_delay_ms(1000);
}

void motor_write(int m1, int m2, int m3, int m4) {
  constexpr int max_duty = (1 << MOTOR_PWM_BITS) - 1;
  const int duty[] = {m1, m2, m3, m4};
  for (int i = 0; i < 4; ++i) {
    int d = duty[i];
    if (d < 0) d = 0;
    else if (d > max_duty) d = max_duty;
    const auto channel = static_cast<ledc_channel_t>(i);
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_HIGH_SPEED_MODE, channel, static_cast<uint32_t>(d)));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_HIGH_SPEED_MODE, channel));
  }
}
