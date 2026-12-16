#include "config.h"
#include "settings.h"
#include <Preferences.h>
#include <ArduinoJson.h>
#include <MD5Builder.h>

Settings cfg;
uint8_t  elrsUID[6] = {0};

static const char *NVS_NS  = "aat";
static const char *NVS_KEY = "cfg";
static const uint32_t SCHEMA_VERSION = 1;

#define D_B(n, d, f)      s.n = d;
#define D_I(n, d, f)      s.n = d;
#define D_F(n, d, f)      s.n = d;
#define D_S(n, sz, d, f)  strlcpy(s.n, d, sz);
void settingsDefaults(Settings &s)
{
  memset(&s, 0, sizeof(s));
  SETTINGS_FIELDS(D_B, D_I, D_F, D_S)
}

String settingsToJson(const Settings &s)
{
  JsonDocument doc;
#define J_B(n, d, f)      doc[#n] = s.n;
#define J_I(n, d, f)      doc[#n] = s.n;
#define J_F(n, d, f)      doc[#n] = serialized(String(s.n, 4));
#define J_S(n, sz, d, f)  doc[#n] = s.n;
  SETTINGS_FIELDS(J_B, J_I, J_F, J_S)
  doc["_v"] = SCHEMA_VERSION;
  String out;
  serializeJson(doc, out);
  return out;
}

bool settingsFromJson(const char *json, Settings &s, bool &rebootNeeded, String &err)
{
  JsonDocument doc;
  DeserializationError e = deserializeJson(doc, json);
  if (e) { err = e.c_str(); return false; }
  rebootNeeded = false;
#define R_FLAG_R true
#define R_FLAG_L false
#define P_B(n, d, f)  if (doc[#n].is<bool>() || doc[#n].is<int>()) { bool v = doc[#n].is<bool>() ? doc[#n].as<bool>() : (doc[#n].as<int>() != 0); \
                          if (v != s.n) { s.n = v; if (R_FLAG_##f) rebootNeeded = true; } }
#define P_I(n, d, f)  if (doc[#n].is<long>() || doc[#n].is<float>() || doc[#n].is<const char*>()) { \
                          int32_t v = doc[#n].is<const char*>() ? atol(doc[#n].as<const char*>()) : (int32_t)lround(doc[#n].as<double>()); \
                          if (v != s.n) { s.n = v; if (R_FLAG_##f) rebootNeeded = true; } }
#define P_F(n, d, f)  if (doc[#n].is<float>() || doc[#n].is<long>() || doc[#n].is<const char*>()) { \
                          float v = doc[#n].is<const char*>() ? atof(doc[#n].as<const char*>()) : doc[#n].as<float>(); \
                          if (fabsf(v - s.n) > 1e-6f) { s.n = v; if (R_FLAG_##f) rebootNeeded = true; } }
#define P_S(n, sz, d, f) if (doc[#n].is<const char*>()) { const char *v = doc[#n].as<const char*>(); \
                          if (strcmp(v, s.n) != 0) { strlcpy(s.n, v, sz); if (R_FLAG_##f) rebootNeeded = true; } }
  SETTINGS_FIELDS(P_B, P_I, P_F, P_S)

  // sanity checks
  if (strlen(s.ap_pw) > 0 && strlen(s.ap_pw) < 8) { err = "AP password must be empty or at least 8 characters"; return false; }
  if (strlen(s.ap_ssid) == 0) { err = "AP SSID must not be empty"; return false; }
  if (s.ap_channel < 1 || s.ap_channel > 13) s.ap_channel = 1;
  if (s.out_hz < 5) s.out_hz = 5;
  if (s.out_hz > 100) s.out_hz = 100;
  s.pred_alpha = constrain(s.pred_alpha, 0.05f, 1.0f);
  s.pred_beta  = constrain(s.pred_beta, 0.0f, 1.0f);
  s.pred_vel_trust = constrain(s.pred_vel_trust, 0.0f, 1.0f);
  if (s.pred_max_ms < 0) s.pred_max_ms = 0;
  if (s.pred_max_ms > 5000) s.pred_max_ms = 5000;
  if (s.bp_join && s.gcs_relay) { err = "'Join backpack WiFi' and 'GCS relay' cannot be used together"; return false; }
  if (s.bp_join && s.sta_enable) { err = "'Join backpack WiFi' and 'Also join another WiFi' cannot be used together"; return false; }
  if (s.bp_join && s.medium != MED_ELRS_BACKPACK && s.medium != MED_WIFI_UDP) { err = "'Join backpack WiFi' needs input medium 'ELRS Backpack' or 'WiFi UDP'"; return false; }
  if (strlen(s.bp_static_ip) && !IPAddress().fromString(s.bp_static_ip)) { err = "Backpack WiFi static IP is not a valid address"; return false; }
  if (s.gcs_relay && s.gcs_port == s.udp_port) {
    err = "GCS relay needs different ports: set the backpack MAVLink send port (and 'UDP listen port' here) to e.g. 14560";
    return false;
  }
  return true;
}

void settingsComputeUID()
{
  if (strlen(cfg.elrs_phrase) > 0) {
    // ExpressLRS: UID = first 6 bytes of MD5("-DMY_BINDING_PHRASE=\"<phrase>\"")
    String in = String("-DMY_BINDING_PHRASE=\"") + cfg.elrs_phrase + "\"";
    MD5Builder md5;
    md5.begin();
    md5.add(in);
    md5.calculate();
    uint8_t out[16];
    md5.getBytes(out);
    memcpy(elrsUID, out, 6);
  } else {
    int v[6] = {0};
    sscanf(cfg.elrs_uid, "%d,%d,%d,%d,%d,%d", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
    for (int i = 0; i < 6; i++) elrsUID[i] = (uint8_t)v[i];
  }
}

bool settingsLoad()
{
  settingsDefaults(cfg);
  Preferences p;
  bool ok = false;
  if (p.begin(NVS_NS, true)) {
    String js = p.getString(NVS_KEY, "");
    p.end();
    if (js.length() > 2) {
      Settings tmp = cfg;
      bool rb; String err;
      if (settingsFromJson(js.c_str(), tmp, rb, err)) {
        cfg = tmp;
        ok = true;
      } else {
        Serial.printf("Stored settings rejected (%s), using defaults\n", err.c_str());
      }
    }
  }
  settingsComputeUID();
  return ok;
}

bool settingsSave()
{
  Preferences p;
  if (!p.begin(NVS_NS, false)) return false;
  String js = settingsToJson(cfg);
  size_t n = p.putString(NVS_KEY, js);
  p.end();
  settingsComputeUID();
  return n == js.length();
}

void settingsFactoryReset()
{
  Preferences p;
  if (p.begin(NVS_NS, false)) {
    p.remove(NVS_KEY);
    p.end();
  }
  settingsDefaults(cfg);
  settingsComputeUID();
}
