#pragma once
#include <cstdint>
#include <cstring>

#define BLE_HS_FOREVER              0x7FFFFFFF
#define BLE_HS_CONN_HANDLE_NONE     0xFFFF
#define BLE_HS_ADV_F_DISC_GEN       0x02
#define BLE_HS_ADV_F_BREDR_UNSUP    0x04
#define BLE_HS_ADV_TX_PWR_LVL_AUTO  (-128)

#define BLE_UUID_TYPE_16            16
#define BLE_GATT_SVC_TYPE_PRIMARY   1
#define BLE_GATT_CHR_F_WRITE        0x0008
#define BLE_GATT_CHR_F_WRITE_NO_RSP 0x0004
#define BLE_GATT_CHR_F_NOTIFY       0x0010
#define BLE_GATT_ACCESS_OP_WRITE_CHR 1

#define BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN 0x0d
#define BLE_ATT_ERR_UNLIKELY               0x0e

#define BLE_GAP_CONN_MODE_UND       2
#define BLE_GAP_DISC_MODE_GEN       2
#define BLE_GAP_EVENT_CONNECT       0
#define BLE_GAP_EVENT_DISCONNECT    1
#define BLE_GAP_EVENT_ADV_COMPLETE  9
#define BLE_GAP_EVENT_SUBSCRIBE     12

struct os_mbuf {
  uint16_t omp_len;
  const uint8_t *data;
};
#define OS_MBUF_PKTLEN(om) ((om)->omp_len)

typedef struct {
  uint8_t type;
} ble_uuid_t;

typedef struct {
  ble_uuid_t u;
  uint16_t value;
} ble_uuid16_t;

struct ble_gatt_dsc_def;
struct ble_gatt_cpfd;
typedef uint16_t ble_gatt_chr_flags;

struct ble_gatt_access_ctxt {
  uint8_t op;
  struct os_mbuf *om;
};

typedef int ble_gatt_access_fn(uint16_t conn_handle, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg);

struct ble_gatt_chr_def {
  const ble_uuid_t *uuid;
  ble_gatt_access_fn *access_cb;
  void *arg;
  struct ble_gatt_dsc_def *descriptors;
  ble_gatt_chr_flags flags;
  uint8_t min_key_size;
  uint16_t *val_handle;
  struct ble_gatt_cpfd *cpfd;
};

struct ble_gatt_svc_def {
  uint8_t type;
  const ble_uuid_t *uuid;
  const struct ble_gatt_svc_def **includes;
  const struct ble_gatt_chr_def *characteristics;
};

struct ble_hs_adv_fields {
  uint8_t flags;
  const ble_uuid16_t *uuids16;
  uint8_t num_uuids16;
  unsigned uuids16_is_complete : 1;
  const uint8_t *name;
  uint8_t name_len;
  unsigned name_is_complete : 1;
  int8_t tx_pwr_lvl;
  unsigned tx_pwr_lvl_is_present : 1;
};

struct ble_gap_adv_params {
  uint8_t conn_mode;
  uint8_t disc_mode;
};

struct ble_gap_event {
  uint8_t type;
  union {
    struct {
      int status;
      uint16_t conn_handle;
    } connect;
    struct {
      int reason;
    } disconnect;
    struct {
      int reason;
    } adv_complete;
    struct {
      uint16_t conn_handle;
      uint16_t attr_handle;
      uint8_t cur_notify;
    } subscribe;
  };
};

typedef int ble_gap_event_fn(struct ble_gap_event *event, void *arg);

struct ble_hs_cfg_t {
  void (*reset_cb)(int reason);
  void (*sync_cb)(void);
};

inline ble_hs_cfg_t ble_hs_cfg{};

inline int ble_hs_mbuf_to_flat(const struct os_mbuf *om, void *flat,
                               uint16_t max_len, uint16_t *out_copy_len) {
  if (!om || !flat) return 1;
  uint16_t n = om->omp_len < max_len ? om->omp_len : max_len;
  if (n > 0 && om->data) std::memcpy(flat, om->data, n);
  if (out_copy_len) *out_copy_len = n;
  return om->omp_len > max_len ? 4 : 0;
}

inline int ble_hs_id_infer_auto(int, uint8_t *out_addr_type) {
  if (out_addr_type) *out_addr_type = 0;
  return 0;
}

inline int ble_gap_adv_set_fields(const struct ble_hs_adv_fields *) { return 0; }

inline int ble_gap_adv_start(uint8_t, const void *, int32_t,
                             const struct ble_gap_adv_params *,
                             ble_gap_event_fn *, void *) {
  return 0;
}

inline uint32_t stub_notify_count = 0;
inline uint16_t stub_notify_conn_handle = BLE_HS_CONN_HANDLE_NONE;
inline uint16_t stub_notify_attr_handle = 0;
inline uint16_t stub_notify_len = 0;
inline uint8_t  stub_notify_payload[256] = {};
inline uint8_t  stub_mbuf_storage[256] = {};
inline struct os_mbuf stub_mbuf{};

inline int ble_gatts_count_cfg(const struct ble_gatt_svc_def *) { return 0; }
inline int ble_gatts_add_svcs(const struct ble_gatt_svc_def *svcs) {
  uint16_t next_handle = 10;
  if (!svcs) return 0;
  for (size_t s = 0; svcs[s].type != 0; ++s) {
    const struct ble_gatt_chr_def *chrs = svcs[s].characteristics;
    if (!chrs) continue;
    for (size_t c = 0; chrs[c].uuid != nullptr; ++c) {
      if (chrs[c].val_handle) *chrs[c].val_handle = next_handle++;
    }
  }
  return 0;
}

inline struct os_mbuf *ble_hs_mbuf_from_flat(const void *buf, uint16_t len) {
  if (!buf || len > sizeof(stub_mbuf_storage)) return nullptr;
  if (len > 0) std::memcpy(stub_mbuf_storage, buf, len);
  stub_mbuf.omp_len = len;
  stub_mbuf.data = stub_mbuf_storage;
  return &stub_mbuf;
}

inline int ble_gatts_notify_custom(uint16_t conn_handle, uint16_t att_handle,
                                   struct os_mbuf *om) {
  if (!om) return 1;
  stub_notify_conn_handle = conn_handle;
  stub_notify_attr_handle = att_handle;
  stub_notify_len = om->omp_len < sizeof(stub_notify_payload)
                        ? om->omp_len
                        : static_cast<uint16_t>(sizeof(stub_notify_payload));
  if (stub_notify_len > 0 && om->data) {
    std::memcpy(stub_notify_payload, om->data, stub_notify_len);
  }
  ++stub_notify_count;
  return 0;
}
