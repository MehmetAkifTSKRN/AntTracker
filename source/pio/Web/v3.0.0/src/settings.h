#pragma once
#include <Arduino.h>

//=================================================================================================
//  Runtime settings. One X-macro table drives the struct, defaults, JSON (web UI) and NVS storage.
//  Flags:  R = change needs a reboot,  L = applied live
//=================================================================================================

// Telemetry media
enum Medium : int32_t {
  MED_UART = 1, MED_WIFI_UDP = 2, MED_BT = 3, MED_BLE = 4, MED_ESPNOW = 5, MED_ELRS_BACKPACK = 6
};
// Telemetry protocols (numbers kept from the original firmware)
enum Protocol : int32_t {
  PROTO_AUTO = 0, PROTO_MAVLINK = 1, PROTO_MAVLINK2 = 2, PROTO_SPORT = 3, PROTO_FPORT1 = 4,
  PROTO_FPORT2 = 5, PROTO_LTM = 6, PROTO_NMEA = 8, PROTO_CRSF = 9
};

#define SETTINGS_FIELDS(B, I, F, S)                                                        \
  /* ---------- telemetry in ---------- */                                                 \
  I(medium,          MED_ELRS_BACKPACK, R)                                                 \
  I(protocol,        PROTO_AUTO,  R)                                                       \
  I(uart_baud,       0,       R)  /* 0 = default for the protocol */                       \
  B(uart_invert,     false,   R)                                                           \
  I(in_rx,           DEF_IN_RX, R)                                                         \
  I(in_tx,           DEF_IN_TX, R)                                                         \
  S(elrs_phrase,     64, "",  R)  /* binding phrase; if set, overrides elrs_uid */         \
  S(elrs_uid,        32, "0,0,0,0,0,0", R)  /* set in web UI */                                       \
  I(udp_port,        14550,   R)  /* port we listen on for MAVLink / backpack UDP */       \
  B(gcs_relay,       false,   R)  /* relay backpack UDP to GCS apps on our AP */           \
  I(gcs_port,        14550,   R)  /* port GCS apps listen on (QGC / Mission Planner) */    \
  I(bp_uplink_port,  14555,   R)  /* backpack MAVLink listen port (GCS -> aircraft) */     \
  I(mav_fix_min,     3,       L)  /* min GPS_RAW_INT fix type accepted */                  \
  B(data_streams,    false,   L)  /* request MAVLink data streams from the FC */           \
  B(qlrs,            false,   L)                                                           \
  S(bt_name,         32, "TX16S", R)                                                       \
  B(bt_master,       true,    R)                                                           \
  S(ble_name,        32, "Hello", R)                                                       \
  I(telem_timeout_s, 12,      L)                                                           \
  /* ---------- join the backpack's own WiFi (no changes on backpack / GCS) ---------- */ \
  B(bp_join,         false,   R)  /* tracker joins the backpack AP as a client */          \
  S(bp_ssid,         33, "",  R)  /* empty = find "ExpressLRS TX Backpack ..." */          \
  S(bp_pass,         64, "expresslrs", R)                                                  \
  B(bp_sniff,        true,    R)  /* decode backpack->GCS traffic (WPA2, known pw) */      \
  S(bp_static_ip,    16, "10.0.0.250", R) /* tracker address on backpack WiFi; empty=DHCP */ \
  /* ---------- home & heading ---------- */                                               \
  I(heading_source,  2,       R)  /* 1 FC GPS, 2 FC compass, 3 box compass, 4 box GPS+compass */ \
  I(compass_type,    0,       R)  /* 0 QMC5883L, 1 HMC5883L */                             \
  F(declination,     6.2f,    L)                                                           \
  I(compass_align,   0,       L)                                                           \
  I(boxgps_baud,     115200,  R)                                                           \
  I(boxgps_rx,       DEF_BOXGPS_RX, R)                                                     \
  I(boxgps_tx,       DEF_BOXGPS_TX, R)                                                     \
  B(set_home_on_arm, false,   L)                                                           \
  I(home_decay_s,    60,      L)                                                           \
  I(min_dist,        4,       L)                                                           \
  B(close_damp,      true,    L)  /* damp elevation close to home (poor GPS altitude) */   \
  /* ---------- WiFi ---------- */                                                         \
  S(ap_ssid,         33, "AAT-Tracker", R)                                                 \
  S(ap_pw,           64, "",  R)  /* empty = open network */                                                 \
  I(ap_channel,      1,       R)  /* keep 1 for ESPNOW with the ELRS backpack */           \
  S(hostname,        32, "tracker", R)                                                     \
  B(sta_enable,      false,   R)                                                           \
  S(sta_ssid,        33, "",  R)                                                           \
  S(sta_pw,          64, "",  R)                                                           \
  /* ---------- motors ---------- */                                                       \
  B(az360,           false,   L)                                                           \
  B(rev_az,          false,   L)                                                           \
  B(rev_el,          false,   L)                                                           \
  I(min_az,          0,       L)                                                           \
  I(max_az,          180,     L)                                                           \
  I(min_el,          0,       L)                                                           \
  I(max_el,          180,     L)                                                           \
  I(az_min_us,       500,     L)                                                           \
  I(az_max_us,       2400,    L)                                                           \
  I(el_min_us,       500,     L)                                                           \
  I(el_max_us,       2400,    L)                                                           \
  I(az_mid_front,    90,      L)                                                           \
  I(el_start,        0,       L)                                                           \
  I(servo_speed,     100,     L)  /* MobaTools speed as in the original, 0 = no limit */                       \
  B(test_motors,     true,    L)  /* sweep motors at boot */                               \
  I(st_steps_rev,    3200,    R)                                                           \
  I(st_speed,        1000,    L)                                                           \
  I(st_accel,        2000,    L)                                                           \
  /* ---------- pins ---------- */                                                         \
  I(az_pin,          DEF_AZ_PIN, R)                                                        \
  I(el_pin,          DEF_EL_PIN, R)                                                        \
  I(set_pin,         DEF_SET_PIN, R)                                                       \
  I(led_pin,         DEF_STATUS_LED, R)                                                    \
  I(sda_pin,         DEF_SDA, R)                                                           \
  I(scl_pin,         DEF_SCL, R)                                                           \
  I(up_pin,          DEF_UP_PIN, R)                                                        \
  I(dn_pin,          DEF_DN_PIN, R)                                                        \
  I(adj_pin,         DEF_ADJ_PIN, R)                                                       \
  I(az_pulse_pin,    DEF_AZ_PULSE, R)                                                      \
  I(az_dir_pin,      DEF_AZ_DIR, R)                                                        \
  I(el_pulse_pin,    DEF_EL_PULSE, R)                                                      \
  I(el_dir_pin,      DEF_EL_DIR, R)                                                        \
  /* ---------- prediction / smoothing ---------- */                                       \
  B(pred_enable,     true,    L)                                                           \
  F(pred_alpha,      0.6f,    L)  /* position gain of the alpha-beta filter */             \
  F(pred_beta,       0.2f,    L)  /* velocity gain */                                      \
  F(pred_vel_trust,  0.7f,    L)  /* weight of telemetry-reported velocity, 0..1 */        \
  I(pred_max_ms,     1500,    L)  /* stop extrapolating after this long without data */    \
  I(out_hz,          50,      L)  /* motor update rate */                                  \
  F(deadband_deg,    0.3f,    L)                                                           \
  F(flip_hyst,       5.0f,    L)  /* 180 deg servo flip hysteresis */

struct Settings {
#define S_B(n, d, f)      bool    n;
#define S_I(n, d, f)      int32_t n;
#define S_F(n, d, f)      float   n;
#define S_S(n, sz, d, f)  char    n[sz];
  SETTINGS_FIELDS(S_B, S_I, S_F, S_S)
#undef S_B
#undef S_I
#undef S_F
#undef S_S
};

extern Settings cfg;
extern uint8_t  elrsUID[6];       // effective ESPNOW UID (from phrase or elrs_uid)

void settingsDefaults(Settings &s);
bool settingsLoad();              // from NVS; returns false if defaults were used
bool settingsSave();
void settingsFactoryReset();
String settingsToJson(const Settings &s);
// Apply JSON (partial allowed). Returns true on success; sets rebootNeeded if a R field changed.
bool settingsFromJson(const char *json, Settings &s, bool &rebootNeeded, String &err);
void settingsComputeUID();
