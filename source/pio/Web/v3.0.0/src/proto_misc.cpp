//=================================================================================================
//  LTM (iNav lightweight telemetry) and NMEA GPS - non-blocking byte parsers
//=================================================================================================
#include "aat.h"
#include <TinyGPS++.h>

//------------------------------------- L T M -----------------------------------------------------
// '$' 'T' type payload crc(xor of payload)
static uint8_t ltmBuf[32];
static uint8_t ltmIdx = 0, ltmLen = 0;

static int ltmPayloadLen(uint8_t t)
{
  switch (t) {
    case 'G': return 14;
    case 'A': return 6;
    case 'S': return 7;
    case 'O': return 14;
    case 'N': return 6;
    case 'X': return 6;
  }
  return -1;
}
static inline int32_t le32s(const uint8_t *p) { return (int32_t)((uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24); }
static inline int16_t le16s(const uint8_t *p) { return (int16_t)(p[0] | p[1] << 8); }

bool ltmParseByte(uint8_t c)
{
  if (ltmIdx == 0) { if (c == '$') ltmBuf[ltmIdx++] = c; return false; }
  if (ltmIdx == 1) { if (c == 'T') ltmBuf[ltmIdx++] = c; else ltmIdx = 0; return false; }
  if (ltmIdx == 2) {
    int pl = ltmPayloadLen(c);
    if (pl < 0) { ltmIdx = 0; return false; }
    ltmBuf[ltmIdx++] = c;
    ltmLen = 3 + pl + 1;
    return false;
  }
  ltmBuf[ltmIdx++] = c;
  if (ltmIdx < ltmLen) return false;
  ltmIdx = 0;
  uint8_t crc = 0;
  for (int i = 3; i < ltmLen - 1; i++) crc ^= ltmBuf[i];
  if (crc != ltmBuf[ltmLen - 1]) return false;

  const uint8_t *p = ltmBuf + 3;
  ts.telem_millis = millis();
  ts.telemGood = true;
  ts.lastProto = PROTO_LTM;
  ts.packets++;
  switch (ltmBuf[2]) {
    case 'G': {
      int32_t lat = le32s(p), lon = le32s(p + 4);
      ts.gspd = p[8];
      float alt = le32s(p + 9) / 100.0f;
      uint8_t sf = p[13];
      ts.sats = sf >> 2;
      ts.gpsfixGood = ((sf & 0x03) >= 2) && !(lat == 0 && lon == 0);
      if (ts.gpsfixGood) trackingOnFix(lat / 1e7, lon / 1e7, alt, false, 0, 0, NAN);
      break;
    }
    case 'A': {
      ts.pitch = le16s(p);
      ts.roll = le16s(p + 2);
      int16_t h = le16s(p + 4);
      if (h < 0) h += 360;
      cur.hdg = h;
      ts.hdgGood = true;
      break;
    }
    case 'S':
      ts.bat_v = (uint16_t)le16s(p) / 1000.0f;
      ts.bat_mah = (uint16_t)le16s(p + 2);
      ts.rssi = p[4];
      ts.motArmed = p[6] & 0x01;
      break;
  }
  return true;
}

//------------------------------------- N M E A ---------------------------------------------------
static TinyGPSPlus nmea;

static uint32_t makeEpoch(int y, int mo, int d, int h, int mi, int s)
{
  // days since 1970-01-01 (civil from days, Howard Hinnant)
  y -= mo <= 2;
  int era = (y >= 0 ? y : y - 399) / 400;
  unsigned yoe = (unsigned)(y - era * 400);
  unsigned doy = (153 * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  int32_t days = era * 146097 + (int32_t)doe - 719468;
  return (uint32_t)days * 86400UL + h * 3600UL + mi * 60UL + s;
}

bool nmeaParseByte(uint8_t c)
{
  if (!nmea.encode(c)) return false;
  ts.telem_millis = millis();
  ts.telemGood = true;
  ts.lastProto = PROTO_NMEA;
  ts.packets++;
  if (nmea.satellites.isValid()) ts.sats = nmea.satellites.value();
  if (nmea.date.isValid() && nmea.time.isValid() && nmea.date.year() > 2000 && nmea.time.isUpdated()) {
    ts.epochSync = makeEpoch(nmea.date.year(), nmea.date.month(), nmea.date.day(),
                             nmea.time.hour(), nmea.time.minute(), nmea.time.second());
    ts.millisSync = millis();
    ts.timeGood = true;
  }
  if (nmea.location.isValid() && nmea.location.isUpdated()) {
    ts.gpsfixGood = ts.sats >= 6;
    if (nmea.course.isValid()) { cur.hdg = nmea.course.deg(); ts.hdgGood = true; }
    bool haveVel = nmea.speed.isValid() && nmea.course.isValid();
    float spd = haveVel ? nmea.speed.mps() : 0;
    float crs = haveVel ? nmea.course.deg() * DEG_TO_RAD : 0;
    ts.gspd = spd;
    if (ts.gpsfixGood)
      trackingOnFix(nmea.location.lat(), nmea.location.lng(), nmea.altitude.isValid() ? nmea.altitude.meters() : 0,
                    haveVel, spd * cosf(crs), spd * sinf(crs), NAN);
  }
  return true;
}
