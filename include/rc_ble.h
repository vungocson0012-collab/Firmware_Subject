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
#pragma once
#include <cstddef>
#include <cstdint>

constexpr size_t BLE_RC_FRAME_LEN = 16;
constexpr uint8_t BLE_RC_HEADER_1 = 0xAA;
constexpr uint8_t BLE_RC_HEADER_2 = 0x55;

constexpr size_t BLE_TLM_FRAME_LEN = 38;
constexpr uint8_t BLE_TLM_HEADER_1 = 0xBB;
constexpr uint8_t BLE_TLM_HEADER_2 = 0x66;

void rc_init();
bool rc_update();
uint32_t rc_last_valid_frame_ms();
int rc_get_channel(int index);
void rc_ble_receive(const uint8_t *data, size_t len);
void rc_ble_disconnect();
bool rc_ble_telemetry_ready();
bool rc_ble_send_telemetry(const uint8_t *data, size_t len);
