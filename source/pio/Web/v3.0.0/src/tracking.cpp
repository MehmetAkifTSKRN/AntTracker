//=================================================================================================
//  Home handling, position prediction and antenna pointing
//
//  Prediction: every telemetry fix is converted to a local East/North/Up frame (metres, relative
//  to home) and fed to an alpha-beta filter per axis. Where the telemetry reports velocity
//  (MAVLink GLOBAL_POSITION_INT vx/vy/vz, CRSF ground speed + course + vario, NMEA speed+course)
//  it is blended in. Between fixes the motors are driven at cfg.out_hz from the extrapolated
//  position  p(t) = x + v * min(t - t_fix, pred_max_ms), so the antenna moves smoothly instead of
//  stepping every time a packet arrives.
//=================================================================================================
#include "aat.h"
#include <Preferences.h>

TelemStatus ts = {};
Location    cur = {};
Location    hom = {};
Vector3     rawVec = {90, 0, 0};
Vector3     outVec = {90, 0, 0};
Phase       phase = PH_STARTUP;
bool        firstHomeStored = false;
bool        finalHomeStored = false;
bool        boxmagGood = false, boxhdgGood = false, boxgpsGood = false;

static const double R_EARTH = 6371000.0;

// predictor state (ENU metres relative to home)
static double   px[3] = {0, 0, 0};
static double   pv[3] = {0, 0, 0};
static uint32_t pFixMs = 0;
static bool     pValid = false;
static bool     newFix = false;
static uint32_t lastOut = 0;
static bool     lostPowerCheckDone = false;
static uint32_t lastEpochStore = 0;

uint32_t epochNow() { return ts.timeGood ? ts.epochSync + (millis() - ts.millisSync) / 1000 : 0; }

float altAboveHome(float alt) { return finalHomeStored ? alt - hom.alt : 0.0f; }

static void toENU(double lat, double lon, float alt, double out[3])
{
  out[0] = (lon - hom.lon) * DEG_TO_RAD * R_EARTH * cos(hom.lat * DEG_TO_RAD);
  out[1] = (lat - hom.lat) * DEG_TO_RAD * R_EARTH;
  out[2] = alt - hom.alt;
}

static float limitCloseToHomeError(float dist, float alt)
{
  // ported from the original azEl.cpp: damp elevation when close to home and low
  float h = (dist / 10.0f) * (dist / 10.0f);
  float v = (alt / 5.0f) * (alt / 5.0f);
  float t = h * v;
  return t > 1.0f ? 1.0f : t;
}

static Vector3 azElFromENU(const double p[3])
{
  Vector3 r;
  double d = sqrt(p[0] * p[0] + p[1] * p[1]);
  double az = atan2(p[0], p[1]) * RAD_TO_DEG;
  if (az < 0) az += 360.0;
  float altRel = p[2];
  if (cfg.close_damp && cfg.heading_source != 4) altRel *= limitCloseToHomeError(d, altRel);
  r.az = az;
  r.el = (d < 0.1) ? 0 : atan2(altRel, d) * RAD_TO_DEG;
  r.dist = d;
  return r;
}

static bool packetGood(double lat, double lon, float alt)
{
  if (!finalHomeStored) return true;
  if (fabs(lat - hom.lat) > 1.0 || fabs(lon - hom.lon) > 1.0) return false;   // ~100 km
  float d = alt - hom.alt;
  if (d < -300.0f || d > 5000.0f) return false;
  return true;
}

static void predictorReset() { pValid = false; }

//-------------------------------------------------------------------------------------------------
void trackingOnFix(double lat, double lon, float alt, bool haveVel, float vn, float ve, float vu)
{
  if (!packetGood(lat, lon, alt)) return;
  cur.lat = lat;
  cur.lon = lon;
  cur.alt = alt;
  cur.alt_ag = altAboveHome(alt);
  ts.gpsGood = true;
  ts.gps_millis = millis();
  ts.fixes++;
  newFix = true;

  if (!finalHomeStored) return;

  double z[3];
  toENU(lat, lon, alt, z);
  rawVec = azElFromENU(z);

  uint32_t now = millis();
  double vm[3] = {ve, vn, vu};
  if (!pValid || now - pFixMs > 3000) {
    for (int i = 0; i < 3; i++) {
      px[i] = z[i];
      pv[i] = (haveVel && !(i == 2 && isnan(vu))) ? vm[i] : 0.0;
    }
    pValid = true;
  } else {
    double dt = (now - pFixMs) / 1000.0;
    if (dt < 0.02) dt = 0.02;
    double jump = 0;
    for (int i = 0; i < 3; i++) {
      double xp = px[i] + pv[i] * dt;
      double r = z[i] - xp;
      jump = max(jump, fabs(r));
      px[i] = xp + cfg.pred_alpha * r;
      pv[i] += (cfg.pred_beta / dt) * r;
      bool measured = haveVel && !(i == 2 && isnan(vu));
      if (measured) pv[i] += cfg.pred_vel_trust * (vm[i] - pv[i]);
      if (pv[i] > 150) pv[i] = 150;          // ~540 km/h sanity clamp
      if (pv[i] < -150) pv[i] = -150;
    }
    if (jump > 300) {                         // teleport / glitch: restart the filter
      for (int i = 0; i < 3; i++) { px[i] = z[i]; pv[i] = haveVel ? vm[i] : 0; }
      if (isnan(pv[2])) pv[2] = 0;
    }
  }
  pFixMs = now;
}

//-------------------------------------------------------------------------------------------------
//                                         H O M E
//-------------------------------------------------------------------------------------------------
static void saveHome()
{
  Preferences p;
  if (!p.begin("aathome", false)) return;
  p.putDouble("lat", hom.lat);
  p.putDouble("lon", hom.lon);
  p.putFloat("alt", hom.alt);
  p.putFloat("hdg", hom.hdg);
  p.putUInt("ep", epochNow());
  p.end();
}

static bool loadHome(uint32_t *epoch)
{
  Preferences p;
  if (!p.begin("aathome", true)) return false;
  if (!p.isKey("lat")) { p.end(); return false; }
  Location h = hom;
  h.lat = p.getDouble("lat", 0);
  h.lon = p.getDouble("lon", 0);
  h.alt = p.getFloat("alt", 0);
  h.hdg = p.getFloat("hdg", 0);
  if (epoch) *epoch = p.getUInt("ep", 0);
  p.end();
  if (fabs(h.lat) > 90 || fabs(h.lon) > 180 || h.hdg < 0 || h.hdg > 360 || (h.lat == 0 && h.lon == 0)) return false;
  hom = h;
  return true;
}

static void homeIsSet(const char *how)
{
  finalHomeStored = true;
  phase = PH_SET_DONE;
  predictorReset();
  Serial.printf("Home set (%s): lat %.7f lon %.7f alt %.1f hdg %.1f\n", how, hom.lat, hom.lon, hom.alt, hom.hdg);
  logScreenPrintln("Home set - tracking!");
}

bool restoreLastHome()
{
  if (!loadHome(nullptr)) return false;
  homeIsSet("restored");
  return true;
}

void clearHome()
{
  finalHomeStored = false;
  firstHomeStored = false;
  phase = PH_SET_HOME;
  predictorReset();
  logScreenPrintln("Home cleared");
}

bool setHomeNow(String &msg)
{
  if (cfg.heading_source == 4) { msg = "Heading source 4: home follows the tracker GPS automatically"; return false; }
  if (!ts.gpsGood || !ts.gpsfixGood) { msg = "No good aircraft GPS fix yet"; return false; }
  switch (cfg.heading_source) {
    case 1: {   // FC GPS: bearing from first location to current location
      if (!firstHomeStored) { msg = "First location not stored yet"; return false; }
      double la1 = hom.lat * DEG_TO_RAD, lo1 = hom.lon * DEG_TO_RAD;
      double la2 = cur.lat * DEG_TO_RAD, lo2 = cur.lon * DEG_TO_RAD;
      double a = atan2(sin(lo2 - lo1) * cos(la2), cos(la1) * sin(la2) - sin(la1) * cos(la2) * cos(lo2 - lo1));
      float hdg = a * RAD_TO_DEG;
      if (hdg < 0) hdg += 360;
      hom.lat = cur.lat; hom.lon = cur.lon; hom.alt = cur.alt; hom.hdg = hdg;
      break;
    }
    case 2:     // FC compass: craft nose points along the antenna rest direction
      if (!ts.hdgGood) { msg = "No heading from flight controller yet"; return false; }
      hom.lat = cur.lat; hom.lon = cur.lon; hom.alt = cur.alt; hom.hdg = cur.hdg;
      break;
    case 3:     // tracker compass
      if (!boxhdgGood) { msg = "Tracker compass not ready"; return false; }
      hom.lat = cur.lat; hom.lon = cur.lon; hom.alt = cur.alt;   // hdg updated continuously
      break;
    default:
      msg = "Unknown heading source";
      return false;
  }
  saveHome();
  homeIsSet("set");
  msg = "Home set";
  return true;
}

static void homeLogic()
{
  // tracker compass heading (sources 3 and 4)
  static uint32_t boxMs = 0;
  if ((cfg.heading_source == 3 || cfg.heading_source == 4) && millis() - boxMs > 500) {
    boxMs = millis();
    if (boxmagGood) { hom.hdg = compassHeading(); boxhdgGood = true; }
  }
  if (cfg.heading_source == 4) {      // moving home: box GPS + compass
    boxGpsLoop();
    bool ok = boxgpsGood && boxmagGood;
    if (ok && !finalHomeStored) { finalHomeStored = true; phase = PH_SET_DONE; logScreenPrintln("Dynamic home ok"); }
    if (!ok && finalHomeStored) { finalHomeStored = false; }
    return;
  }

  // restore home after a power glitch if time is known and within decay
  if (!lostPowerCheckDone && ts.timeGood && epochNow() > 0) {
    lostPowerCheckDone = true;
    uint32_t ep = 0;
    Location keep = hom;
    if (!finalHomeStored && loadHome(&ep) && ep > 0 && epochNow() - ep <= (uint32_t)cfg.home_decay_s) {
      homeIsSet("restored after power loss");
    } else {
      hom = keep;
    }
  }
  if (finalHomeStored && ts.timeGood && millis() - lastEpochStore > 60000) {
    lastEpochStore = millis();
    Preferences p;
    if (p.begin("aathome", false)) { p.putUInt("ep", epochNow()); p.end(); }
  }

  if (finalHomeStored || phase != PH_SET_HOME) return;
  if (cfg.heading_source == 1 && ts.gpsGood && ts.gpsfixGood && !firstHomeStored) {
    hom.lat = cur.lat; hom.lon = cur.lon; hom.alt = cur.alt;
    firstHomeStored = true;
    Serial.println("First location stored. Carry craft ~10 m straight ahead of the antenna, then press Set Home");
    logScreenPrintln("Carry craft 10m fwd");
    logScreenPrintln("then Set Home");
  }
  if (cfg.set_home_on_arm && ts.motArmed && ts.gpsGood && ts.gpsfixGood) {
    String m;
    if (setHomeNow(m)) Serial.println("Home set at arming");
  }
  static bool told = false;
  if (!told && ts.gpsGood && ts.gpsfixGood && cfg.heading_source != 1) {
    told = true;
    logScreenPrintln("GPS good. Set Home");
  }
}

//-------------------------------------------------------------------------------------------------
void trackingSetup()
{
  phase = PH_SET_HOME;
}

void trackingLoop()
{
  // timeouts
  uint32_t to = (uint32_t)cfg.telem_timeout_s * 1000;
  if (millis() - ts.telem_millis > to) ts.telemGood = false;
  if (millis() - ts.gps_millis > to) { ts.gpsGood = false; predictorReset(); }
  if (millis() - ts.hb_millis > 2 * to) ts.mavGood = false;

  homeLogic();

  if (!finalHomeStored || !ts.gpsGood) { newFix = false; return; }

  if (cfg.heading_source == 4 && newFix) {   // home moves: recompute raw vector each fix
    double z[3];
    toENU(cur.lat, cur.lon, cur.alt, z);
    rawVec = azElFromENU(z);
  }

  uint32_t now = millis();
  bool doOut = false;
  if (cfg.pred_enable && pValid && cfg.heading_source != 4) {
    if (now - lastOut >= 1000UL / cfg.out_hz) {
      lastOut = now;
      double dt = min((uint32_t)(now - pFixMs), (uint32_t)cfg.pred_max_ms) / 1000.0;
      double p[3];
      for (int i = 0; i < 3; i++) p[i] = px[i] + pv[i] * dt;
      outVec = azElFromENU(p);
      doOut = true;
    }
  } else if (newFix) {
    outVec = rawVec;
    doOut = true;
  }
  newFix = false;
  if (doOut && outVec.dist >= cfg.min_dist) pointMotors(outVec.az, outVec.el, hom.hdg);
}

void trackingStatusJson(String &out)
{
  char b[900];
  snprintf(b, sizeof(b),
           "\"telem\":%s,\"gps\":%s,\"fix\":%s,\"hdg_ok\":%s,\"armed\":%s,\"mav_hb\":%s,\"time\":%s,"
           "\"packets\":%u,\"fixes\":%u,\"sats\":%u,\"rssi\":%u,"
           "\"lat\":%.7f,\"lon\":%.7f,\"alt\":%.1f,\"alt_ag\":%.1f,\"hdg\":%.1f,\"gspd\":%.1f,\"climb\":%.1f,"
           "\"bat_v\":%.2f,\"bat_a\":%.1f,\"bat_mah\":%.0f,\"pitch\":%.1f,\"roll\":%.1f,"
           "\"home_set\":%s,\"first_home\":%s,\"phase\":%d,\"hom_lat\":%.7f,\"hom_lon\":%.7f,\"hom_alt\":%.1f,\"hom_hdg\":%.1f,"
           "\"raw_az\":%.2f,\"raw_el\":%.2f,\"dist\":%.1f,\"out_az\":%.2f,\"out_el\":%.2f,"
           "\"ve\":%.2f,\"vn\":%.2f,\"vu\":%.2f,\"fix_age\":%d,\"motor_az\":%.2f,\"motor_el\":%.2f,"
           "\"box_mag\":%s,\"box_gps\":%s",
           ts.telemGood ? "true" : "false", ts.gpsGood ? "true" : "false", ts.gpsfixGood ? "true" : "false",
           ts.hdgGood ? "true" : "false", ts.motArmed ? "true" : "false", ts.mavGood ? "true" : "false",
           ts.timeGood ? "true" : "false", ts.packets, ts.fixes, ts.sats, ts.rssi,
           cur.lat, cur.lon, cur.alt, cur.alt_ag, cur.hdg, ts.gspd, ts.climb,
           ts.bat_v, ts.bat_a, ts.bat_mah, ts.pitch, ts.roll,
           finalHomeStored ? "true" : "false", firstHomeStored ? "true" : "false", (int)phase,
           hom.lat, hom.lon, hom.alt, hom.hdg,
           rawVec.az, rawVec.el, rawVec.dist, outVec.az, outVec.el,
           pv[0], pv[1], pv[2], ts.gps_millis ? (int)(millis() - ts.gps_millis) : -1, motorAz, motorEl,
           boxmagGood ? "true" : "false", boxgpsGood ? "true" : "false");
  out += b;
}
