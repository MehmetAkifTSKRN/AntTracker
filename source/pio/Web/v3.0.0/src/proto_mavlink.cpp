//=================================================================================================
//  MAVLink v1/v2 telemetry (ArduPilot, PX4, iNav-MAVLink)
//  chan 0 = byte stream (UART/BT), chan 1 = packet media (UDP / ESPNOW)
//=================================================================================================
#include "aat.h"
#undef F
#include <ardupilotmega/mavlink.h>
#define F(string_literal) (FPSTR(PSTR(string_literal)))

static void (*uplinkFn)(const uint8_t *buf, uint16_t len) = nullptr;
static uint8_t  fcSys = 1, fcComp = 1;
static uint8_t  fixType = 0;
static bool     gpsRawSeen = false;
static uint32_t lastHbOut = 0, lastStreamReq = 0;

void mavInit() {}
void mavSetUplink(void (*fn)(const uint8_t *, uint16_t)) { uplinkFn = fn; }

static void sendMsg(mavlink_message_t &m)
{
  if (!uplinkFn) return;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  uint16_t len = mavlink_msg_to_send_buffer(buf, &m);
  uplinkFn(buf, len);
}

static void handleMessage(const mavlink_message_t &msg)
{
  ts.telem_millis = millis();
  ts.telemGood = true;
  ts.lastProto = PROTO_MAVLINK;
  ts.packets++;

  switch (msg.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT: {
      mavlink_heartbeat_t hb;
      mavlink_msg_heartbeat_decode(&msg, &hb);
      if (hb.autopilot == MAV_AUTOPILOT_INVALID || hb.type == MAV_TYPE_GCS) break;   // GCS, radios, backpack
      fcSys = msg.sysid;
      fcComp = msg.compid;
      ts.motArmed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
      ts.mavGood = true;
      ts.hb_millis = millis();
      break;
    }
    case MAVLINK_MSG_ID_SYS_STATUS:
      ts.bat_v = mavlink_msg_sys_status_get_voltage_battery(&msg) * 0.001f;
      ts.bat_a = mavlink_msg_sys_status_get_current_battery(&msg) * 0.01f;
      break;
    case MAVLINK_MSG_ID_SYSTEM_TIME: {
      uint64_t us = mavlink_msg_system_time_get_time_unix_usec(&msg);
      if (us > 1000000000ULL * 1000000ULL) {      // sane (after 2001)
        ts.epochSync = (uint32_t)(us / 1000000ULL);
        ts.millisSync = millis();
        ts.timeGood = true;
      }
      break;
    }
    case MAVLINK_MSG_ID_GPS_RAW_INT: {
      gpsRawSeen = true;
      fixType = mavlink_msg_gps_raw_int_get_fix_type(&msg);
      uint8_t sats = mavlink_msg_gps_raw_int_get_satellites_visible(&msg);
      ts.sats = (sats == 255) ? 0 : sats;
      ts.gpsfixGood = fixType >= cfg.mav_fix_min;
      break;
    }
    case MAVLINK_MSG_ID_ATTITUDE: {
      ts.roll = mavlink_msg_attitude_get_roll(&msg) * RAD_TO_DEG;
      ts.pitch = mavlink_msg_attitude_get_pitch(&msg) * RAD_TO_DEG;
      break;
    }
    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
      mavlink_global_position_int_t g;
      mavlink_msg_global_position_int_decode(&msg, &g);
      if (g.hdg != UINT16_MAX) {
        uint16_t hdg = g.hdg;
        if (cfg.qlrs) hdg *= 100;
        cur.hdg = hdg / 100.0f;
        ts.hdgGood = true;
      }
      // Some links (e.g. bandwidth-limited ELRS MAVLink) don't stream GPS_RAW_INT: then trust #33
      if (!gpsRawSeen) ts.gpsfixGood = !(g.lat == 0 && g.lon == 0);
      if (ts.gpsfixGood && !(g.lat == 0 && g.lon == 0)) {
        // relative_alt is above the FC's home: smooth (baro) and the same frame for tracker home
        trackingOnFix(g.lat / 1e7, g.lon / 1e7, g.relative_alt / 1000.0f, true,
                      g.vx / 100.0f, g.vy / 100.0f, -g.vz / 100.0f);
      }
      break;
    }
    case MAVLINK_MSG_ID_VFR_HUD:
      ts.gspd = mavlink_msg_vfr_hud_get_groundspeed(&msg);
      ts.climb = mavlink_msg_vfr_hud_get_climb(&msg);
      break;
    case MAVLINK_MSG_ID_RC_CHANNELS: {
      uint8_t r = mavlink_msg_rc_channels_get_rssi(&msg);
      if (r != 255) ts.rssi = r * 100 / 254;
      break;
    }
    case MAVLINK_MSG_ID_RADIO_STATUS: {
      uint8_t r = mavlink_msg_radio_status_get_rssi(&msg);
      if (r != 255 && r != 0) ts.rssi = r * 100 / 254;
      break;
    }
    case MAVLINK_MSG_ID_BATTERY_STATUS: {
      int32_t c = mavlink_msg_battery_status_get_current_consumed(&msg);
      if (c >= 0) ts.bat_mah = c;
      break;
    }
    default:
      break;
  }
}

bool mavParseByte(uint8_t c, uint8_t chan)
{
  static mavlink_message_t msg;
  static mavlink_status_t status;
  if (mavlink_parse_char(chan ? MAVLINK_COMM_1 : MAVLINK_COMM_0, c, &msg, &status)) {
    handleMessage(msg);
    return true;
  }
  return false;
}

void mavTick()
{
  if (!uplinkFn) return;
  if (millis() - lastHbOut > 2000) {   // our heartbeat (tracker = GCS type peripheral)
    lastHbOut = millis();
    mavlink_message_t m;
    mavlink_msg_heartbeat_pack(DEVICE_SYSID, DEVICE_COMPID, &m, MAV_TYPE_ANTENNA_TRACKER,
                               MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
    sendMsg(m);
  }
  if (cfg.data_streams && ts.mavGood && millis() - lastStreamReq > 30000) {
    lastStreamReq = millis();
    const uint8_t streams[] = {MAV_DATA_STREAM_EXTENDED_STATUS, MAV_DATA_STREAM_POSITION,
                               MAV_DATA_STREAM_EXTRA1, MAV_DATA_STREAM_EXTRA2};
    const uint8_t rates[] = {2, 5, 4, 2};
    for (int i = 0; i < 4; i++) {
      mavlink_message_t m;
      mavlink_msg_request_data_stream_pack(DEVICE_SYSID, DEVICE_COMPID, &m, fcSys, fcComp, streams[i], rates[i], 1);
      sendMsg(m);
    }
  }
}
