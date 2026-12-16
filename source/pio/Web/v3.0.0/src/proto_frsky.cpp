//=================================================================================================
//  FrSky S.Port / F.Port1 / F.Port2 telemetry (D-hub, X/S-port, iNav and ArduPilot passthrough)
//  Non-blocking byte parsers; sensor decoding ported from the original frsky.cpp
//=================================================================================================
#include "aat.h"

static inline uint32_t le32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static inline uint32_t bits(uint32_t v, uint8_t from, uint8_t n) { return (v >> from) & ((1UL << n) - 1); }
static inline uint32_t tenPow(uint8_t p) { uint32_t r = 1; while (p--) r *= 10; return r; }

static uint8_t frsCrc(const uint8_t *b, int n)
{
  uint16_t crc = 0;
  for (int i = 0; i < n; i++) { crc += b[i]; crc += crc >> 8; crc &= 0xFF; }
  return 0xFF - crc;
}

// decoding state
static double latD = 0, lonD = 0;
static bool   latOk = false, lonOk = false, altOk = false, fixStatusSeen = false;
static float  altM = 0;
static uint16_t latDDMM = 0, lonDDMM = 0;
static char NS = 'N', EW = 'E';

static void maybeFix(bool lonArrived)
{
  if (!fixStatusSeen) ts.gpsfixGood = latOk && lonOk && !(latD == 0 && lonD == 0);
  if (lonArrived && latOk && lonOk && ts.gpsfixGood)
    trackingOnFix(latD, lonD, altOk ? altM : 0.0f, false, 0, 0, NAN);
}

static void frsDecode(uint16_t appID, uint32_t pl)
{
  ts.telem_millis = millis();
  ts.telemGood = true;
  ts.lastProto = PROTO_SPORT;
  ts.packets++;

  switch (appID) {
    // ---- legacy D-hub ----
    case 0x01: altM = (int16_t)(pl & 0xFFFF); altOk = true; break;
    case 0x12: lonDDMM = pl & 0xFFFF; break;
    case 0x13: latDDMM = pl & 0xFFFF; break;
    case 0x14: cur.hdg = pl & 0xFFFF; ts.hdgGood = true; break;
    case 0x1A: {
      uint16_t DD = lonDDMM / 100, MM = lonDDMM - DD * 100;
      lonD = DD + (MM + (pl & 0xFFFF) / 1e4) / 60.0;
      if (EW == 'W') lonD = -lonD;
      lonOk = true;
      maybeFix(true);
      break;
    }
    case 0x1B: {
      uint16_t DD = latDDMM / 100, MM = latDDMM - DD * 100;
      latD = DD + (MM + (pl & 0xFFFF) / 1e4) / 60.0;
      if (NS == 'S') latD = -latD;
      latOk = true;
      break;
    }
    case 0x22: EW = (char)(pl & 0xFF); break;
    case 0x23: NS = (char)(pl & 0xFF); break;
    // ---- X / S.Port ----
    case 0x100: case 0x820:   // altitude cm
      altM = (int32_t)pl / 100.0f;
      altOk = true;
      break;
    case 0x110: ts.climb = (int32_t)pl / 100.0f; break;
    case 0x400: {             // iNav flight mode, last digit 5 = armed (observed)
      uint32_t d = pl % 10;
      ts.motArmed = (d == 5) || (d & 4);
      break;
    }
    case 0x410: {             // iNav GPS status ABCD
      fixStatusSeen = true;
      uint32_t a = (pl / 1000) % 10;
      ts.sats = pl % 100;
      ts.gpsfixGood = (a & 1) && ts.sats >= 5;
      break;
    }
    case 0x430: ts.pitch = (int32_t)pl / 10.0f; break;
    case 0x440: ts.roll = (int32_t)pl / 10.0f; break;
    case 0x800: {             // lat/lon, minutes / 10000
      uint8_t ms2 = pl >> 30;
      double v = (pl & 0x3FFFFFFF) / 6e5;
      if (ms2 == 0) { latD = v; latOk = true; }
      else if (ms2 == 1) { latD = -v; latOk = true; }
      else if (ms2 == 2) { lonD = v; lonOk = true; maybeFix(true); }
      else { lonD = -v; lonOk = true; maybeFix(true); }
      break;
    }
    case 0x830: ts.gspd = pl / 10.0f * 0.5144f; break;   // knots*10? (iNav sends knots) -> m/s
    case 0x840: cur.hdg = pl / 100.0f; ts.hdgGood = true; break;
    case 0xF101: ts.rssi = pl; break;
    // ---- ArduPilot passthrough ----
    case 0x5002: {
      fixStatusSeen = true;
      uint8_t sats = bits(pl, 0, 4);
      uint8_t st = bits(pl, 4, 2) + bits(pl, 14, 2);
      ts.sats = sats;
      ts.gpsfixGood = (st >= 3);
      break;
    }
    case 0x5003:
      ts.bat_v = bits(pl, 0, 9) / 10.0f;
      ts.bat_a = bits(pl, 10, 7) * tenPow(bits(pl, 9, 1)) / 10.0f;
      ts.bat_mah = bits(pl, 17, 15);
      break;
    case 0x5004: {            // home: alt (dm)
      int32_t a = bits(pl, 14, 10) * tenPow(bits(pl, 12, 2));
      if (bits(pl, 24, 1)) a = -a;
      altM = a / 10.0f;
      altOk = true;
      break;
    }
    case 0x5005:
      cur.hdg = bits(pl, 17, 11) * 0.2f;
      ts.hdgGood = true;
      break;
    case 0x5006: {
      ts.roll = ((int)bits(pl, 0, 11) - 900) * 0.2f;
      ts.pitch = ((int)bits(pl, 11, 10) - 450) * 0.2f;
      break;
    }
    default: break;
  }
}

//-------------------------------------------------------------------------------------------------
// S.Port: 0x7E phys 0x10 idL idH p0 p1 p2 p3 crc   (byte stuffed 0x7D)
// F.Port1: 0x7E len type ... crc 0x7E               (byte stuffed 0x7D)
static uint8_t buf[40];
static uint8_t idx = 0;
static bool    esc = false;
// F.Port2: 0x08 0x1B prime idL idH p0..p3 crc  (sliding window)
static uint8_t win[10];

bool frskyParseByte(uint8_t c, int proto)
{
  if (proto == PROTO_FPORT2) {
    memmove(win, win + 1, 9);
    win[9] = c;
    if (win[0] == 0x08 && win[1] == 0x1B && frsCrc(win + 1, 8) == win[9]) {
      frsDecode(win[3] | win[4] << 8, le32(win + 5));
      memset(win, 0, sizeof(win));
      return true;
    }
    return false;
  }

  bool done = false;
  if (c == 0x7E) {
    // end of previous frame (F.Port1 has an end delimiter; S.Port starts each frame with 0x7E)
    if (proto == PROTO_FPORT1 && idx >= 10 && buf[0] == 0x08 && buf[1] == 0x01 && frsCrc(buf, 9) == buf[9]) {
      frsDecode(buf[3] | buf[4] << 8, le32(buf + 5));
      done = true;
    }
    idx = 0;
    esc = false;
    return done;
  }
  if (c == 0x7D) { esc = true; return false; }
  if (esc) { c ^= 0x20; esc = false; }
  if (idx < sizeof(buf)) buf[idx++] = c;

  if (proto == PROTO_SPORT && idx == 9) {
    // buf: phys 0x10 idL idH p0..p3 crc
    if (buf[1] == 0x10 && frsCrc(buf + 1, 7) == buf[8]) {
      frsDecode(buf[2] | buf[3] << 8, le32(buf + 4));
      return true;
    }
  }
  return false;
}
