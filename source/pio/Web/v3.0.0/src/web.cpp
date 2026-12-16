//=================================================================================================
//  WiFi (AP at 10.0.0.2 + optional STA), captive DNS, web UI, JSON API and OTA update
//=================================================================================================
#include "aat.h"
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Update.h>
#include "web_page.h"

static WebServer server(80);
static DNSServer dns;
static IPAddress AP_IP(10, 0, 0, 2);
static char apIpStr[16] = AAT_IP_STR;
const char *trackerApIp() { return apIpStr; }
static const IPAddress AP_MASK(255, 255, 255, 0);
volatile bool rebootRequested = false;
static uint32_t rebootAt = 0;

static void sendJson(int code, const String &body) { server.send(code, "application/json", body); }

static void handleStatus()
{
  String s = "{";
  linkStatusJson(s);
  s += ",";
  trackingStatusJson(s);
  bpJoinStatusJson(s);
  char b[160];
  snprintf(b, sizeof(b), ",\"ver\":\"%d.%d.%d\",\"uptime\":%lu,\"heap\":%u,\"steppers\":%s}",
           MAJOR_VERSION, MINOR_VERSION, PATCH_LEVEL, (unsigned long)(millis() / 1000), ESP.getFreeHeap(),
#if defined(STEPPERS)
           "true"
#else
           "false"
#endif
  );
  s += b;
  sendJson(200, s);
}

static void handleGetSettings() { sendJson(200, settingsToJson(cfg)); }

static void handlePostSettings()
{
  if (!server.hasArg("plain")) { sendJson(400, "{\"ok\":false,\"error\":\"no body\"}"); return; }
  Settings tmp = cfg;
  bool reboot = false;
  String err;
  if (!settingsFromJson(server.arg("plain").c_str(), tmp, reboot, err)) {
    err.replace("\"", "'");
    sendJson(200, "{\"ok\":false,\"error\":\"" + err + "\"}");
    return;
  }
  cfg = tmp;
  bool saved = settingsSave();
  Serial.printf("Settings saved (%s), reboot needed: %d\n", saved ? "ok" : "FAILED", reboot);
  sendJson(200, String("{\"ok\":") + (saved ? "true" : "false") + ",\"reboot\":" + (reboot ? "true" : "false") +
                     (saved ? "" : ",\"error\":\"NVS write failed\"") + "}");
}

static void handleAction()
{
  String a = server.arg("do");
  String msg = "ok";
  bool ok = true;
  if (a == "sethome") ok = setHomeNow(msg);
  else if (a == "clearhome") { clearHome(); msg = "Home cleared"; }
  else if (a == "restorehome") { ok = restoreLastHome(); msg = ok ? "Last home restored" : "No stored home"; }
  else if (a == "testmotors") { startMotorTest(); msg = "Motor test started"; }
  else if (a == "jog") { jogMotors(server.arg("az").toFloat(), server.arg("el").toFloat()); }
  else if (a == "adjust_on") midfrontAdjust(true);
  else if (a == "adjust_off") midfrontAdjust(false);
  else if (a == "midfront") { midfrontSet(); msg = "Mid-front set"; }
  else if (a == "reboot") { rebootAt = millis() + 500; msg = "Rebooting..."; }
  else if (a == "factory") { settingsFactoryReset(); settingsSave(); rebootAt = millis() + 500; msg = "Defaults restored, rebooting..."; }
  else { ok = false; msg = "unknown action"; }
  msg.replace("\"", "'");
  sendJson(200, String("{\"ok\":") + (ok ? "true" : "false") + ",\"msg\":\"" + msg + "\"}");
}

static void handleBackpack()
{
  if (backpackIP == IPAddress(0, 0, 0, 0)) {
    server.send(200, "text/plain", "No ELRS backpack seen on this WiFi yet. Set its Telemetry to WiFi and its home network to this tracker.");
    return;
  }
  server.sendHeader("Location", "http://" + backpackIP.toString() + "/");
  server.send(302, "text/plain", "");
}

static void handleNotFound()
{
  // captive portal: send everything else to the UI
  server.sendHeader("Location", "http://" + server.client().localIP().toString() + "/");
  server.send(302, "text/plain", "");
}

static void handleUpdateDone()
{
  bool ok = !Update.hasError();
  server.send(200, "text/plain", ok ? "Update OK, rebooting..." : "Update FAILED");
  if (ok) rebootAt = millis() + 1000;
}

static void handleUpdateUpload()
{
  HTTPUpload &up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    Serial.printf("OTA: %s\n", up.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (Update.write(up.buf, up.currentSize) != up.currentSize) Update.printError(Serial);
  } else if (up.status == UPLOAD_FILE_END) {
    if (Update.end(true)) Serial.printf("OTA ok: %u bytes\n", up.totalSize);
    else Update.printError(Serial);
  }
}

//-------------------------------------------------------------------------------------------------
void webSetup()
{
  // ---------- WiFi ----------
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  linkPreWifi();                                   // ESPNOW: set STA MAC before anything connects
  if (bpJoinActive()) {                            // backpack network is 10.0.0.x: move our AP off it
    AP_IP = IPAddress(10, 0, 1, 2);
    strlcpy(apIpStr, AAT_IP_JOIN_STR, sizeof(apIpStr));
  }
  WiFi.softAPConfig(AP_IP, AP_IP, AP_MASK);       // DHCP hands out 10.0.0.3 onward
  const char *pw = strlen(cfg.ap_pw) >= 8 ? cfg.ap_pw : nullptr;
  bool apOk = WiFi.softAP(cfg.ap_ssid, pw, cfg.ap_channel, 0, 8);
  WiFi.softAPsetHostname(cfg.hostname);
  Serial.printf("AP \"%s\" on channel %d: %s, IP %s\n", cfg.ap_ssid, cfg.ap_channel, apOk ? "ok" : "FAILED",
                WiFi.softAPIP().toString().c_str());
  logScreenPrintln(String("WiFi: ") + cfg.ap_ssid);
  logScreenPrintln(pw ? "WiFi password set" : "WiFi open, no pw");
  logScreenPrintln(String("Web: ") + apIpStr);
  if (cfg.sta_enable && strlen(cfg.sta_ssid)) {
    WiFi.setHostname(cfg.hostname);
    WiFi.begin(cfg.sta_ssid, cfg.sta_pw);
    Serial.printf("STA: joining \"%s\"\n", cfg.sta_ssid);
  }
  bpJoinSetup();
  dns.setErrorReplyCode(DNSReplyCode::NoError);
  dns.start(53, "*", AP_IP);

  // ---------- HTTP ----------
  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", WEB_PAGE); });
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/settings", HTTP_GET, handleGetSettings);
  server.on("/api/settings", HTTP_POST, handlePostSettings);
  server.on("/api/action", HTTP_POST, handleAction);
  server.on("/backpack", HTTP_GET, handleBackpack);
  server.on("/update", HTTP_POST, handleUpdateDone, handleUpdateUpload);
  server.onNotFound(handleNotFound);
  server.begin();
  Serial.printf("Web UI at http://%s/\n", apIpStr);
}

void webLoop()
{
  dns.processNextRequest();
  server.handleClient();
  if (rebootAt && millis() > rebootAt) {
    delay(100);
    ESP.restart();
  }
}
