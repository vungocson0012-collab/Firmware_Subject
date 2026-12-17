#include <cassert>
#include <string>
#include <vector>
#include "../../src/main.cpp"
uint32_t mock_ms=10000;
static bool deny=false,receiver_ok=true,baro_new=true,ble_tlm_ready=false;
static uint32_t frame_time=9900;
static std::vector<std::string> calls;
static int mutex_count=0,task_count=0;
static std::vector<uint8_t> sent_tlm;
static int sent_tlm_count=0;
struct StepDone {};
int xSemaphoreTake(SemaphoreHandle_t,TickType_t) { return !deny; }
int xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
SemaphoreHandle_t xSemaphoreCreateMutex() { ++mutex_count;return &mutex_count; }
int xTaskCreatePinnedToCore(void (*fn)(void*),const char*name,uint32_t stack,void*,unsigned priority,void*,int core) {
  assert(mutex_count==3 && mtx_rc && mtx_baro && mtx_tlm);
  if(std::string(name)=="RC")assert(fn==rc_task && stack==3072 && priority==4 && core==0);
  else if(std::string(name)=="BARO")assert(fn==baro_task && stack==4096 && priority==2 && core==0);
  else { assert(std::string(name)=="CTRL");assert(fn==control_task && stack==8192 && priority==5 && core==1); }
  ++task_count;return pdPASS;
}
void vTaskDelayUntil(TickType_t*,TickType_t t) { mock_ms+=t;throw StepDone{}; }
void motor_init() { calls.push_back("motor"); }
void motor_write(int a,int b,int c,int d) { assert(a==MOTOR_IDLE && b==a && c==a && d==a);calls.push_back("idle"); }
void imu_init_bus() { calls.push_back("imu_bus"); }
bool imu_is_present() { return true; }
void imu_init() { calls.push_back("imu_calibration"); }
bool baro_init() { calls.push_back("baro_calibration");return true; }
void alt_kf_init() { calls.push_back("kalman"); }
void rc_init() { calls.push_back("rc"); }
bool rc_update() { return receiver_ok; }
uint32_t rc_last_valid_frame_ms() { return frame_time; }
int rc_get_channel(int index) { return 1000+index; }
bool rc_ble_telemetry_ready() { return ble_tlm_ready; }
bool rc_ble_send_telemetry(const uint8_t *data, size_t len) {
  if (!data || len == 0 || !ble_tlm_ready) return false;
  sent_tlm.assign(data, data + len);
  ++sent_tlm_count;
  return true;
}
bool baro_update() { return baro_new; }
float baro_get_altitude_m() { return 2.5f; }
void control_task(void*) {}
void run_one(void(*task)(void*)) { try { task(nullptr); } catch(const StepDone&) {} }
int main(int argc,char**argv) {
  assert(argc==2);const std::string test=argv[1];
  if(test=="startup_order") {
    app_main();
    const std::vector<std::string> expected={"motor","idle","imu_bus","imu_calibration","baro_calibration","kalman","rc"};
    assert(calls==expected && task_count==3);
  } else if(test=="rc_publish") {
    run_one(rc_task);assert(shared_rc_ok && shared_rc_frame_ms==9900 && shared_rc_ch[16]==1016);
    receiver_ok=false;run_one(rc_task);assert(!shared_rc_ok && shared_rc_frame_ms==9900);
    receiver_ok=true;frame_time=mock_ms;deny=true;run_one(rc_task);assert(!shared_rc_ok && shared_rc_frame_ms==9900);
  } else if(test=="baro_publish") {
    sensor_present.baro=true;run_one(baro_task);
    assert(shared_baro_valid && shared_baro_alt_m==2.5f && shared_baro_sample_ms==10000);
    baro_new=false;run_one(baro_task);assert(shared_baro_sample_ms==10000);
    baro_new=true;deny=true;run_one(baro_task);assert(shared_baro_sample_ms==10000);
  } else if(test=="ble_telemetry") {
    auto i16le = [](const uint8_t *p) -> int16_t {
      return static_cast<int16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
    };
    auto u16le = [](const uint8_t *p) -> uint16_t {
      return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
    };
    sensor_present.baro = false;
    tlm_roll_deg = -12.3f; tlm_pitch_deg = 4.6f;
    tlm_roll_sp_deg = 10.0f; tlm_pitch_sp_deg = -5.5f;
    tlm_rate_roll_dps = 30.2f; tlm_rate_pitch_dps = -15.4f; tlm_rate_yaw_dps = 45.0f;
    tlm_alt_cm = 123.4f; tlm_climb_cms = -25.6f; tlm_climb_sp_cms = 50.0f;
    tlm_motor[1] = 200; tlm_motor[2] = 350; tlm_motor[3] = 410; tlm_motor[4] = 520;
    tlm_armed = true; tlm_rc_ok = true; tlm_flight_mode = MODE_ALT_HOLD;
    tlm_loop_us = 2005;

    // 4 ticks: not yet on 5th tick
    ble_tlm_ready = true;
    for (int i = 0; i < 4; ++i) run_one(baro_task);
    assert(sent_tlm_count == 0);

    // 5th tick: sends 38-byte frame at 20 Hz
    run_one(baro_task);
    assert(sent_tlm_count == 1 && sent_tlm.size() == BLE_TLM_FRAME_LEN);
    assert(sent_tlm[0] == BLE_TLM_HEADER_1 && sent_tlm[1] == BLE_TLM_HEADER_2);
    assert(i16le(&sent_tlm[6]) == -123 && i16le(&sent_tlm[8]) == 46);
    assert(i16le(&sent_tlm[20]) == 1234 && i16le(&sent_tlm[22]) == -256);
    assert(u16le(&sent_tlm[26]) == 200 && u16le(&sent_tlm[32]) == 520);
    assert(u16le(&sent_tlm[34]) == 2005);
    assert(sent_tlm[36] == (0x01U | 0x02U | (MODE_ALT_HOLD << 2)));
    uint8_t xor_sum = 0;
    for (size_t i = 0; i < BLE_TLM_FRAME_LEN - 1; ++i) xor_sum ^= sent_tlm[i];
    assert(sent_tlm[37] == xor_sum);

    // When mutex busy on 10th tick or client not ready on 15th tick: skipped
    deny = true;
    for (int i = 0; i < 5; ++i) run_one(baro_task);
    assert(sent_tlm_count == 1);
    deny = false; ble_tlm_ready = false;
    for (int i = 0; i < 5; ++i) run_one(baro_task);
    assert(sent_tlm_count == 1);
  } else return 2;
  printf("PASS TASKS %s\n",test.c_str());
}
