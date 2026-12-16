//=================================================================================================
//  CRSF (ELRS / Crossfire) telemetry decoder - Betaflight / iNav / ArduPilot-CRSF
//  Frame: sync(0xC8/0xEA/0xEE) len type payload[len-2] crc8(DVB-S2 over type+payload)
//=================================================================================================
#include "aat.h"

static uint8_t crc8_dvb_s2(uint8_t crc, uint8_t a)
{
  crc ^= a;
  for (int i = 0; i < 8; i++) crc = (crc & 0x80) ? (crc << 1) ^ 0xD5 : (crc << 1);
  return crc;
}

static inline int32_t be32(const uint8_t *p) { return (int32_t)((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]); }
static inline uint16_t be16(const uint8_t *p) { return (uint16_t)(p[0] << 8 | p[1]); }

static float    lastVario = NAN;     // m/s, from VARIO or BARO frames
static uint32_t lastVarioMs = 0;

void crsfHandleFrame(const uint8_t *f, int len)
{
  if (len < 4) return;
  uint8_t flen = f[1];
  if (flen < 2 || flen + 2 > len) return;
  uint8_t crc = 0;
  for (int i = 2; i < flen + 1; i++) crc = crc8_dvb_s2(crc, f[i]);
  if (crc != f[flen + 1]) return;

  const uint8_t type = f[2];
  const uint8_t *p = f + 3;
  const int plen = flen - 2;

  ts.telem_millis = millis();
  ts.telemGood = true;
  ts.lastProto = PROTO_CRSF;
  ts.packets++;

  switch (type) {
    case 0x02: {   // GPS
      if (plen < 15) break;
      int32_t lat = be32(p), lon = be32(p + 4);
      float spd = be16(p + 8) * 0.1f / 3.6f;   // km/h*10 -> m/s
      float course = be16(p + 10) * 0.01f;      // deg
      float alt = (float)be16(p + 12) - 1000.0f;
      uint8_t sats = p[14];
      ts.sats = sats;
      ts.gspd = spd;
      ts.gpsfixGood = (sats >= 5) && !(lat == 0 && lon == 0);   // with 4 sats altitude can be bad
      if (ts.gpsfixGood) {
        float c = course * DEG_TO_RAD;
        float vu = (millis() - lastVarioMs < 1500) ? lastVario : NAN;
        trackingOnFix(lat / 1e7, lon / 1e7, alt, true, spd * cosf(c), spd * sinf(c), vu);
      }
      break;
    }
    case 0x07:     // Vario: int16 cm/s
      if (plen >= 2) {
        lastVario = (int16_t)be16(p) * 0.01f;
        lastVarioMs = millis();
        ts.climb = lastVario;
      }
      break;
    case 0x08:     // Battery: dV, dA, mAh(24), %
      if (plen >= 8) {
        ts.bat_v = be16(p) * 0.1f;
        ts.bat_a = be16(p + 2) * 0.1f;
        ts.bat_mah = (float)((uint32_t)p[4] << 16 | (uint32_t)p[5] << 8 | p[6]);
      }
      break;
    case 0x09:     // Baro altitude (+ optional vario)
      if (plen >= 4) {
        lastVario = (int16_t)be16(p + 2) * 0.01f;
        lastVarioMs = millis();
        ts.climb = lastVario;
      }
      break;
    case 0x14:     // Link statistics
      if (plen >= 3) ts.rssi = p[2];             // uplink LQ %
      break;
    case 0x1E: {   // Attitude: rad * 10000
      if (plen < 6) break;
      ts.pitch = (int16_t)be16(p) * 0.0001f * RAD_TO_DEG;
      ts.roll = (int16_t)be16(p + 2) * 0.0001f * RAD_TO_DEG;
      float yaw = (int16_t)be16(p + 4) * 0.0001f * RAD_TO_DEG;
      if (yaw < 0) yaw += 360.0f;
      cur.hdg = yaw;
      ts.hdgGood = true;
      break;
    }
    case 0x21: {   // Flight mode string
      char mode[20] = {0};
      int n = min(plen, (int)sizeof(mode) - 1);
      memcpy(mode, p, n);
      size_t l = strnlen(mode, sizeof(mode));
      bool disarmed = (l > 0 && mode[l - 1] == '*') || !strcmp(mode, "WAIT") || !strcmp(mode, "OK") ||
                      !strcmp(mode, "!ERR") || !strcmp(mode, "!FS!");
      ts.motArmed = !disarmed;
      break;
    }
    default:
      break;
  }
}

//-------------------------------------------------------------------------------------------------
// Byte stream parser (UART / BT)
static uint8_t sbuf[66];
static uint8_t sidx = 0;

bool crsfParseByte(uint8_t c)
{
  if (sidx == 0) {
    if (c == 0xC8 || c == 0xEA || c == 0xEE) sbuf[sidx++] = c;
    return false;
  }
  if (sidx == 1) {
    if (c < 2 || c > 62) { sidx = 0; return false; }
    sbuf[sidx++] = c;
    return false;
  }
  sbuf[sidx++] = c;
  if (sidx >= sbuf[1] + 2) {
    int len = sidx;
    sidx = 0;
    uint8_t crc = 0;
    for (int i = 2; i < len - 1; i++) crc = crc8_dvb_s2(crc, sbuf[i]);
    if (crc != sbuf[len - 1]) return false;
    crsfHandleFrame(sbuf, len);
    return true;
  }
  return false;
}
