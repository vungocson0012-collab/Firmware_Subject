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
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "fc_runtime.h"
#include "config.h"
#include "rc_ble.h"

// ============================================================================
//  Giải mã bản tin điều khiển qua Bluetooth BLE (NimBLE GATT Server, Core 0).
//
//  Khung bản tin nhị phân dài 16 byte (Little-Endian):
//     [0]     : 0xAA (Header 1)
//     [1]     : 0x55 (Header 2)
//     [2]     : Flags (0x08 = Failsafe, 0x04 = Frame-lost; 4 bit cao = 0)
//     [3..14] : 6 kênh CH1..CH6 kiểu uint16_t (dải chuẩn 1000..2000)
//     [15]    : Checksum = XOR(Byte 0 .. Byte 14)
// ============================================================================

#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#define BLE_FRAME_TIMEOUT_MS 10U

static constexpr unsigned RX_BUF_SIZE = 256;
static uint8_t rx_buf[RX_BUF_SIZE];
static std::atomic<unsigned> rx_head{0};
static std::atomic<unsigned> rx_tail{0};
static std::atomic<bool> ble_disconnect_event{false};
static std::atomic<bool> ble_connected{false};
static std::atomic<bool> ble_tlm_notify_enabled{false};
static std::atomic<uint16_t> ble_conn_handle{BLE_HS_CONN_HANDLE_NONE};

static uint8_t  ble_frame[BLE_RC_FRAME_LEN];
static unsigned int ble_byte_index;
static unsigned int ble_raw_ch[17];
static unsigned int ble_ch_us[17];
static bool ble_have_valid_frame, ble_failsafe;
static uint32_t ble_last_byte_ms;
static uint32_t ble_last_frame_ms;

static bool ble_initialized = false;
static uint8_t ble_own_addr_type = 0;
static uint16_t ble_rc_chr_val_handle = 0;
static uint16_t ble_tlm_chr_val_handle = 0;

static int ble_rc_gap_event(struct ble_gap_event *event, void *arg);
static int ble_rc_gatt_access(uint16_t conn_handle, uint16_t attr_handle,
                              struct ble_gatt_access_ctxt *ctxt, void *arg);
static int ble_tlm_gatt_access(uint16_t conn_handle, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg);

static const ble_uuid16_t ble_rc_svc_uuid = {{BLE_UUID_TYPE_16}, BLE_RC_SVC_UUID16};
static const ble_uuid16_t ble_rc_chr_uuid = {{BLE_UUID_TYPE_16}, BLE_RC_CHR_UUID16};
static const ble_uuid16_t ble_tlm_chr_uuid = {{BLE_UUID_TYPE_16}, BLE_TLM_CHR_UUID16};

static const struct ble_gatt_chr_def ble_rc_chrs[] = {
  {
    &ble_rc_chr_uuid.u,
    ble_rc_gatt_access,
    nullptr,
    nullptr,
    BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
    0,
    &ble_rc_chr_val_handle,
    nullptr,
  },
  {
    &ble_tlm_chr_uuid.u,
    ble_tlm_gatt_access,
    nullptr,
    nullptr,
    BLE_GATT_CHR_F_NOTIFY,
    0,
    &ble_tlm_chr_val_handle,
    nullptr,
  },
  {},
};

static const struct ble_gatt_svc_def ble_rc_svcs[] = {
  {
    BLE_GATT_SVC_TYPE_PRIMARY,
    &ble_rc_svc_uuid.u,
    nullptr,
    ble_rc_chrs,
  },
  {},
};


void rc_ble_receive(const uint8_t *data, size_t len) {
  if (!data || len == 0) return;
  unsigned head = rx_head.load(std::memory_order_relaxed);
  const unsigned tail = rx_tail.load(std::memory_order_acquire);
  for (size_t i = 0; i < len; ++i) {
    const unsigned next = (head + 1U) % RX_BUF_SIZE;
    if (next == tail) break; // Hàng đợi đầy, giữ phần dữ liệu trước đó không ghi đè
    rx_buf[head] = data[i];
    head = next;
  }
  rx_head.store(head, std::memory_order_release);
}

void rc_ble_disconnect() {
  ble_disconnect_event.store(true, std::memory_order_release);
}

static int ble_rc_gatt_access(uint16_t conn_handle, uint16_t attr_handle,
                              struct ble_gatt_access_ctxt *ctxt, void *arg) {
  (void)conn_handle;
  (void)arg;
  if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR || attr_handle != ble_rc_chr_val_handle) {
    return BLE_ATT_ERR_UNLIKELY;
  }
  const uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
  if (len == 0 || len > 64) {
    return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
  }
  uint8_t buf[64];
  uint16_t copied = 0;
  if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &copied) != 0) {
    return BLE_ATT_ERR_UNLIKELY;
  }
  rc_ble_receive(buf, copied);
  return 0;
}

static int ble_tlm_gatt_access(uint16_t conn_handle, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg) {
  (void)conn_handle;
  (void)attr_handle;
  (void)ctxt;
  (void)arg;
  return 0;
}

static void ble_rc_advertise() {
  struct ble_hs_adv_fields fields = {};
  fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
  fields.tx_pwr_lvl_is_present = 1;
  fields.tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO;

  const char *name = ble_svc_gap_device_name();
  fields.name = reinterpret_cast<const uint8_t *>(name);
  fields.name_len = static_cast<uint8_t>(std::strlen(name));
  fields.name_is_complete = 1;

  static const ble_uuid16_t svc_uuids[] = {{{BLE_UUID_TYPE_16}, BLE_RC_SVC_UUID16}};
  fields.uuids16 = svc_uuids;
  fields.num_uuids16 = 1;
  fields.uuids16_is_complete = 1;

  if (ble_gap_adv_set_fields(&fields) != 0) return;

  struct ble_gap_adv_params adv_params = {};
  adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
  adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
  ble_gap_adv_start(ble_own_addr_type, nullptr, BLE_HS_FOREVER,
                    &adv_params, ble_rc_gap_event, nullptr);
}

static int ble_rc_gap_event(struct ble_gap_event *event, void *arg) {
  (void)arg;
  switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
      if (event->connect.status == 0) {
        ble_conn_handle.store(event->connect.conn_handle, std::memory_order_release);
        ble_tlm_notify_enabled.store(false, std::memory_order_release);
        ble_connected.store(true, std::memory_order_release);
      } else {
        ble_rc_advertise();
      }
      return 0;
    case BLE_GAP_EVENT_DISCONNECT:
      ble_connected.store(false, std::memory_order_release);
      ble_tlm_notify_enabled.store(false, std::memory_order_release);
      ble_conn_handle.store(BLE_HS_CONN_HANDLE_NONE, std::memory_order_release);
      rc_ble_disconnect();
      ble_rc_advertise();
      return 0;
    case BLE_GAP_EVENT_SUBSCRIBE:
      if (event->subscribe.attr_handle == ble_tlm_chr_val_handle) {
        ble_tlm_notify_enabled.store(event->subscribe.cur_notify != 0, std::memory_order_release);
      }
      return 0;
    case BLE_GAP_EVENT_ADV_COMPLETE:
      ble_rc_advertise();
      return 0;
    default:
      return 0;
  }
}

static void ble_rc_on_reset(int reason) {
  (void)reason;
}

static void ble_rc_on_sync() {
  if (ble_hs_util_ensure_addr(0) != 0) return;
  if (ble_hs_id_infer_auto(0, &ble_own_addr_type) != 0) return;
  ble_rc_advertise();
}

static void ble_rc_host_task(void *param) {
  (void)param;
  nimble_port_run();
  nimble_port_freertos_deinit();
}


void rc_init() {
  ble_byte_index = 0;
  ble_have_valid_frame = false;
  ble_failsafe = false;
  ble_last_frame_ms = ble_last_byte_ms = 0;
  rx_tail.store(rx_head.load(std::memory_order_acquire), std::memory_order_release);
  ble_disconnect_event.store(false, std::memory_order_release);
  ble_connected.store(false, std::memory_order_release);
  ble_tlm_notify_enabled.store(false, std::memory_order_release);
  ble_conn_handle.store(BLE_HS_CONN_HANDLE_NONE, std::memory_order_release);
  for (int i = 1; i <= 16; ++i) ble_ch_us[i] = 1500;
  ble_ch_us[CH_THROTTLE] = 1000;
  ble_ch_us[CH_ARM] = ble_ch_us[CH_MODE] = 1000;

  if (ble_initialized) return;
  ble_initialized = true;

  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }
  ESP_ERROR_CHECK(ret);

  ESP_ERROR_CHECK(nimble_port_init());

  ble_hs_cfg.reset_cb = ble_rc_on_reset;
  ble_hs_cfg.sync_cb = ble_rc_on_sync;

  ble_svc_gap_init();
  ble_svc_gatt_init();
  if (ble_gatts_count_cfg(ble_rc_svcs) != 0) std::abort();
  if (ble_gatts_add_svcs(ble_rc_svcs) != 0) std::abort();
  if (ble_svc_gap_device_name_set(BLE_DEVICE_NAME) != 0) std::abort();

  nimble_port_freertos_init(ble_rc_host_task);
}


static bool ble_read_byte(uint8_t &out) {
  const unsigned tail = rx_tail.load(std::memory_order_relaxed);
  const unsigned head = rx_head.load(std::memory_order_acquire);
  if (tail == head) return false;
  out = rx_buf[tail];
  rx_tail.store((tail + 1U) % RX_BUF_SIZE, std::memory_order_release);
  return true;
}

static bool ble_frame_valid() {
  if ((ble_frame[2] & 0xF0) != 0) return false;
  uint8_t xor_sum = 0;
  for (size_t i = 0; i < BLE_RC_FRAME_LEN - 1; ++i) xor_sum ^= ble_frame[i];
  return xor_sum == ble_frame[BLE_RC_FRAME_LEN - 1];
}

static bool ble_read_frame() {
  if (ble_byte_index && fc_time_ms() - ble_last_byte_ms > BLE_FRAME_TIMEOUT_MS)
    ble_byte_index = 0;
  uint8_t byte;
  // Giới hạn công việc mỗi vòng dù BLE nhận liên tục nhiều byte nhiễu.
  for (unsigned budget = 0; budget < 64; ++budget) {
    if (!ble_read_byte(byte)) break;
    ble_last_byte_ms = fc_time_ms();
    if (ble_byte_index == 0) {
      if (byte != BLE_RC_HEADER_1) continue;
      ble_frame[ble_byte_index++] = byte;
      continue;
    }
    if (ble_byte_index == 1) {
      if (byte == BLE_RC_HEADER_1) continue;
      if (byte != BLE_RC_HEADER_2) {
        ble_byte_index = 0;
        continue;
      }
      ble_frame[ble_byte_index++] = byte;
      continue;
    }
    ble_frame[ble_byte_index++] = byte;
    if (ble_byte_index != BLE_RC_FRAME_LEN) continue;
    if (ble_frame_valid()) {
      ble_byte_index = 0;
      return true;
    }
    // Chỉ tìm lại cặp header 0xAA 0x55 sau khi cả khung 16 byte đã bị xác định hỏng.
    unsigned next = 1;
    while (next + 1 < BLE_RC_FRAME_LEN &&
           !(ble_frame[next] == BLE_RC_HEADER_1 && ble_frame[next + 1] == BLE_RC_HEADER_2)) {
      ++next;
    }
    if (next + 1 >= BLE_RC_FRAME_LEN) {
      if (ble_frame[BLE_RC_FRAME_LEN - 1] == BLE_RC_HEADER_1) {
        ble_frame[0] = BLE_RC_HEADER_1;
        ble_byte_index = 1;
      } else {
        ble_byte_index = 0;
      }
    } else {
      ble_byte_index = BLE_RC_FRAME_LEN - next;
      std::memmove(ble_frame, ble_frame + next, ble_byte_index);
    }
  }
  return false;
}

// Giải mã 6 kênh uint16_t Little-Endian từ byte 3..14; các kênh 7..16 giữ trung tính 1500.
static void ble_decode_channels() {
  ble_raw_ch[0] = ble_frame[2];
  for (int chan = 1; chan <= 6; ++chan) {
    const size_t offset = 3 + static_cast<size_t>(chan - 1) * 2;
    ble_raw_ch[chan] = static_cast<unsigned int>(ble_frame[offset]) |
                       (static_cast<unsigned int>(ble_frame[offset + 1]) << 8);
  }
  for (int chan = 7; chan <= 16; ++chan) {
    ble_raw_ch[chan] = 1500;
  }
}


// Trả về true khi vẫn còn kết nối và nhận gói hợp lệ đều đặn, false khi mất sóng/timeout.
bool rc_update() {
  if (ble_disconnect_event.exchange(false, std::memory_order_acq_rel)) {
    ble_failsafe = true;
    ble_byte_index = 0;
  }
  // Đọc tối đa 8 khung trong backlog hữu hạn, không lặp vô hạn.
  for (unsigned frames = 0; frames < 8 && ble_read_frame(); ++frames) {
    const uint8_t flags = ble_frame[2];
    if (flags & 0x08) { ble_failsafe = true; continue; }
    // Frame-lost không được gia hạn tuổi mẫu hoặc ghi đè lệnh tốt trước đó.
    if (flags & 0x04) continue;
    ble_decode_channels();
    for (int i = 1; i <= 6; ++i) {
      const unsigned int ch = ble_raw_ch[i];
      ble_ch_us[i] = ch < 1000U ? 1000U : ch > 2000U ? 2000U : ch;
    }
    for (int i = 7; i <= 16; ++i) {
      ble_ch_us[i] = 1500U;
    }
    ble_last_frame_ms = fc_time_ms();
    ble_have_valid_frame = true;
    ble_failsafe = false;
  }
  return ble_have_valid_frame && !ble_failsafe &&
         fc_time_ms() - ble_last_frame_ms <= RC_TIMEOUT_MS;
}

uint32_t rc_last_valid_frame_ms() { return ble_last_frame_ms; }
int rc_get_channel(int index) {
  return index >= 1 && index <= 16 ? static_cast<int>(ble_ch_us[index]) : 1500;
}

bool rc_ble_telemetry_ready() {
  return ble_connected.load(std::memory_order_acquire) &&
         ble_tlm_notify_enabled.load(std::memory_order_acquire) &&
         ble_conn_handle.load(std::memory_order_acquire) != BLE_HS_CONN_HANDLE_NONE;
}

bool rc_ble_send_telemetry(const uint8_t *data, size_t len) {
  if (!data || len == 0 || len > 240 || !rc_ble_telemetry_ready()) return false;
  const uint16_t conn = ble_conn_handle.load(std::memory_order_acquire);
  if (conn == BLE_HS_CONN_HANDLE_NONE || ble_tlm_chr_val_handle == 0) return false;
  struct os_mbuf *om = ble_hs_mbuf_from_flat(data, static_cast<uint16_t>(len));
  if (!om) return false;
  return ble_gatts_notify_custom(conn, ble_tlm_chr_val_handle, om) == 0;
}
