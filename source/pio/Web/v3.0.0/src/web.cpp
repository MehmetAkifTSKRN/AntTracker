//=================================================================================================
//  WiFi (AP at 10.0.0.2 + optional STA), captive DNS, web UI, JSON API and OTA update
//=================================================================================================
#include "aat.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Update.h>
#include <Preferences.h>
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
void wifiScan()
{
  Serial.println("Scanning for WiFi networks (the tracker's own WiFi pauses for ~3 s)...");
  int n = WiFi.scanNetworks(false, true);
  Serial.printf("Found %d networks:\n", n);
  for (int i = 0; i < n; i++)
    Serial.printf("  %-32s %s ch %2d  %4d dBm\n", WiFi.SSID(i).c_str(), WiFi.BSSIDstr(i).c_str(),
                  WiFi.channel(i), WiFi.RSSI(i));
  WiFi.scanDelete();
}

void wifiReport()
{
  wifi_config_t ap = {};
  esp_wifi_get_config(WIFI_IF_AP, &ap);
  int8_t pwr = 0;
  esp_wifi_get_max_tx_power(&pwr);
  Serial.printf("AP config: ssid \"%s\" hidden %d auth %d channel %d max_conn %d beacon %d | tx power %.1f dBm\n",
                (const char *)ap.ap.ssid, ap.ap.ssid_hidden, (int)ap.ap.authmode, ap.ap.channel,
                ap.ap.max_connection, ap.ap.beacon_interval, pwr * 0.25f);
  // radio settings that can survive reflashing (stored by earlier firmware)
  uint8_t pAp = 0, pSta = 0;
  esp_wifi_get_protocol(WIFI_IF_AP, &pAp);
  esp_wifi_get_protocol(WIFI_IF_STA, &pSta);
  wifi_bandwidth_t bwAp = WIFI_BW_HT20;
  esp_wifi_get_bandwidth(WIFI_IF_AP, &bwAp);
  wifi_country_t cc = {};
  esp_wifi_get_country(&cc);
  Serial.printf("Radio: AP protocol 0x%02X STA protocol 0x%02X (1=b 2=g 4=n 8=LR) | AP bandwidth %s | country %.2s ch %d-%d max %d dBm policy %d\n",
                pAp, pSta, bwAp == WIFI_BW_HT40 ? "HT40" : "HT20", cc.cc, cc.schan, cc.schan + cc.nchan - 1,
                cc.max_tx_power, (int)cc.policy);
  Serial.printf("WiFi mode %d | AP \"%s\" IP %s ch %d clients %d | AP MAC %s | STA MAC %s\n",
                (int)WiFi.getMode(), WiFi.softAPSSID().c_str(), WiFi.softAPIP().toString().c_str(), WiFi.channel(),
                WiFi.softAPgetStationNum(), WiFi.softAPmacAddress().c_str(), WiFi.macAddress().c_str());
}

static void onWifiEvent(WiFiEvent_t e, WiFiEventInfo_t info)
{
  switch (e) {
    case ARDUINO_EVENT_WIFI_AP_START: Serial.println("WiFi: AP started"); break;
    case ARDUINO_EVENT_WIFI_AP_STOP: Serial.println("WiFi: AP stopped"); break;
    case ARDUINO_EVENT_WIFI_AP_STACONNECTED: {
      const uint8_t *m = info.wifi_ap_staconnected.mac;
      Serial.printf("WiFi: device %02X:%02X:%02X:%02X:%02X:%02X joined the tracker WiFi\n", m[0], m[1], m[2], m[3], m[4], m[5]);
      break;
    }
    case ARDUINO_EVENT_WIFI_AP_STADISCONNECTED: Serial.println("WiFi: a device left the tracker WiFi"); break;
    case ARDUINO_EVENT_WIFI_AP_STAIPASSIGNED:
      Serial.printf("WiFi: gave address %s to the device\n", IPAddress(info.wifi_ap_staipassigned.ip.addr).toString().c_str());
      break;
    default: break;
  }
}

void webSetup()
{
  // ---------- WiFi ----------
  WiFi.persistent(false);
  WiFi.onEvent(onWifiEvent);
  WiFi.mode(WIFI_AP_STA);
  // Older firmware can leave WiFi settings in flash that make our access point invisible.
  // Wipe them once (we never store WiFi settings ourselves) and restart: the WiFi stack is only
  // in a clean state after a fresh boot. Then set the modes we need explicitly.
  {
    Preferences p;
    if (p.begin("aat", false)) {
      bool clean = p.getBool("wifiClean", false);
      if (!clean) p.putBool("wifiClean", true);
      p.end();
      if (!clean) {
        esp_wifi_restore();
        Serial.println("WiFi: cleared WiFi settings left by older firmware, restarting once");
        delay(200);
        ESP.restart();
      }
    }
  }
  esp_wifi_set_protocol(WIFI_IF_AP, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
  esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);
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
  wifiReport();
}

void webLoop()
{
  static uint32_t statusMs = 0;
  if (millis() - statusMs > 30000) {   // heartbeat on serial: is our WiFi still up?
    statusMs = millis();
    Serial.printf("[status] WiFi mode %d, AP \"%s\" ch %d, devices connected %d, heap %u\n", (int)WiFi.getMode(),
                  WiFi.softAPSSID().c_str(), WiFi.channel(), WiFi.softAPgetStationNum(), ESP.getFreeHeap());
  }
  dns.processNextRequest();
  server.handleClient();
  if (rebootAt && millis() > rebootAt) {
    delay(100);
    ESP.restart();
  }
}
