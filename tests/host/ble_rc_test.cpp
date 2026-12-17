#include <array>
#include <cassert>
#include <cstdio>
#include <string>
#include "../../src/rc_ble.cpp"

uint32_t mock_ms = 10000;

static std::array<uint8_t, BLE_RC_FRAME_LEN> build_frame(const std::array<int, 6> &channels, uint8_t flags = 0) {
  std::array<uint8_t, BLE_RC_FRAME_LEN> frame{};
  frame[0] = BLE_RC_HEADER_1;
  frame[1] = BLE_RC_HEADER_2;
  frame[2] = flags;
  for (int c = 0; c < 6; ++c) {
    const uint16_t v = static_cast<uint16_t>(channels[c]);
    frame[3 + c * 2] = static_cast<uint8_t>(v & 0xFFU);
    frame[4 + c * 2] = static_cast<uint8_t>((v >> 8) & 0xFFU);
  }
  uint8_t xor_sum = 0;
  for (size_t i = 0; i < BLE_RC_FRAME_LEN - 1; ++i) xor_sum ^= frame[i];
  frame[BLE_RC_FRAME_LEN - 1] = xor_sum;
  return frame;
}

static void append(const std::array<int, 6> &channels, uint8_t flags = 0) {
  const auto frame = build_frame(channels, flags);
  rc_ble_receive(frame.data(), frame.size());
}

int main(int argc, char **argv) {
  assert(argc == 2);
  const std::string test = argv[1];
  rc_init();
  std::array<int, 6> neutral = {1500, 1500, 1000, 1500, 1000, 1000};
  if (test == "normal") {
    append(neutral);
    assert(rc_update());
    assert(rc_get_channel(1) == 1500 && rc_get_channel(3) == 1000 && rc_get_channel(7) == 1500);
    mock_ms += 201;
    assert(!rc_update());
  } else if (test == "startup") {
    mock_ms = 0;
    assert(!rc_update());
  } else if (test == "flags") {
    append(neutral);
    assert(rc_update());
    for (int i = 0; i < 100; ++i) {
      append(neutral, 0x08);
      assert(!rc_update());
      mock_ms += 10;
    }
    append(neutral, 0x04);
    assert(!rc_update());
    append(neutral);
    assert(rc_update());
    rc_ble_disconnect();
    assert(!rc_update());
    append(neutral);
    assert(rc_update());
  } else if (test == "lost_frame") {
    append(neutral);
    assert(rc_update());
    const auto timestamp = rc_last_valid_frame_ms();
    for (int i = 0; i < 20; ++i) {
      mock_ms += 10;
      append(neutral, 0x04);
      assert(rc_update());
    }
    mock_ms += 1;
    append(neutral, 0x04);
    assert(!rc_update());
    assert(rc_last_valid_frame_ms() == timestamp);
  } else if (test == "payload_header") {
    const std::array<int, 6> tricky = {1450, 1365, 1706, 1450, 1365, 1706};
    for (int i = 0; i < 100; ++i) {
      append(tricky);
      assert(rc_update());
      mock_ms += 10;
    }
    assert(ble_raw_ch[1] == 1450 && ble_raw_ch[2] == 1365 && ble_raw_ch[6] == 1706);
  } else if (test == "partial") {
    const auto frame = build_frame(neutral);
    rc_ble_receive(frame.data(), 8);
    assert(!rc_update());
    mock_ms += 2;
    rc_ble_receive(frame.data() + 8, BLE_RC_FRAME_LEN - 8);
    assert(rc_update());
  } else if (test == "partial_timeout") {
    const uint8_t dither[] = {BLE_RC_HEADER_1, BLE_RC_HEADER_2, 0x00};
    rc_ble_receive(dither, sizeof(dither));
    assert(!rc_update());
    mock_ms += 11;
    append(neutral);
    assert(rc_update());
  } else if (test == "bad_footer") {
    auto bad = build_frame(neutral);
    bad[BLE_RC_FRAME_LEN - 1] ^= 0xFFU;
    rc_ble_receive(bad.data(), bad.size());
    append(neutral);
    assert(rc_update());
  } else if (test == "noise") {
    std::array<uint8_t, 30> noise{};
    noise.fill(0x55);
    rc_ble_receive(noise.data(), noise.size());
    append(neutral);
    assert(rc_update());
  } else if (test == "wrap") {
    mock_ms = UINT32_MAX - 100;
    append(neutral);
    assert(rc_update());
    mock_ms += 201;
    assert(!rc_update());
  } else if (test == "bounds") {
    neutral[0] = 500;
    neutral[1] = 2500;
    append(neutral);
    assert(rc_update());
    assert(rc_get_channel(1) == 1000 && rc_get_channel(2) == 2000);
  } else if (test == "telemetry_notify") {
    const uint8_t sample[3] = {0xBB, 0x66, 0x01};
    assert(!rc_ble_telemetry_ready());
    assert(!rc_ble_send_telemetry(sample, sizeof(sample)));

    struct ble_gap_event ev = {};
    ev.type = BLE_GAP_EVENT_CONNECT;
    ev.connect.status = 0;
    ev.connect.conn_handle = 42;
    assert(ble_rc_gap_event(&ev, nullptr) == 0);
    assert(!rc_ble_telemetry_ready());

    // Subscribe to RC characteristic should not enable telemetry notify
    ev = {};
    ev.type = BLE_GAP_EVENT_SUBSCRIBE;
    ev.subscribe.conn_handle = 42;
    ev.subscribe.attr_handle = ble_rc_chr_val_handle;
    ev.subscribe.cur_notify = 1;
    assert(ble_rc_gap_event(&ev, nullptr) == 0);
    assert(!rc_ble_telemetry_ready());

    // Subscribe to telemetry characteristic enables Notify
    ev = {};
    ev.type = BLE_GAP_EVENT_SUBSCRIBE;
    ev.subscribe.conn_handle = 42;
    ev.subscribe.attr_handle = ble_tlm_chr_val_handle;
    ev.subscribe.cur_notify = 1;
    assert(ble_rc_gap_event(&ev, nullptr) == 0);
    assert(rc_ble_telemetry_ready());
    assert(rc_ble_send_telemetry(sample, sizeof(sample)));
    assert(stub_notify_count == 1 && stub_notify_conn_handle == 42);
    assert(stub_notify_attr_handle == ble_tlm_chr_val_handle && stub_notify_len == 3);
    assert(stub_notify_payload[0] == 0xBB && stub_notify_payload[2] == 0x01);

    // Unsubscribe disables Notify
    ev.subscribe.cur_notify = 0;
    assert(ble_rc_gap_event(&ev, nullptr) == 0);
    assert(!rc_ble_telemetry_ready());
    assert(!rc_ble_send_telemetry(sample, sizeof(sample)));

    // Re-subscribe then disconnect clears both flags
    ev.subscribe.cur_notify = 1;
    assert(ble_rc_gap_event(&ev, nullptr) == 0);
    assert(rc_ble_telemetry_ready());
    ev = {};
    ev.type = BLE_GAP_EVENT_DISCONNECT;
    assert(ble_rc_gap_event(&ev, nullptr) == 0);
    assert(!rc_ble_telemetry_ready());
    assert(!rc_ble_send_telemetry(sample, sizeof(sample)));
  } else {
    return 2;
  }
  std::printf("PASS BLE_RC %s\n", test.c_str());
}
