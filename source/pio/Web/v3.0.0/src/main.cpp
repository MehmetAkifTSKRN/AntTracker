/*=================================================================================================

    Antenna Tracker - web-configurable fork of ZS6BUJ's AntTracker (v2.22)

    Original code: Eric Stockenstrom (ZS6BUJ) 2017-2024, GNU GPL v2.0.
    This version:  - every setting is a runtime setting, edited at http://10.0.0.2 (open WiFi "AAT-Tracker")
                   - ELRS backpack via ESPNOW *and* WiFi at the same time, CRSF and MAVLink auto-detected
                   - position prediction between telemetry packets for smooth tracking

    The original sources are kept, unchanged, in /original.

    License and Disclaimer
    This software is provided under the GNU v2.0 License. All relevant restrictions apply. This
    software is provided as-is in the hope that it will be useful, but WITHOUT ANY WARRANTY;
    without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.

=================================================================================================*/
#include "aat.h"
#include <Wire.h>
#include <Preferences.h>
#include <esp_wifi.h>
#include <esp_phy_init.h>

static uint32_t ledMs = 0;
static bool     ledState = false;

void logScreenPrintln(const String &s)
{
  displayLog(s);
}

//-------------------------------------------------------------------------------------------------
static void serviceLed()
{
  if (cfg.led_pin < 0) return;
  bool on;
  if (ts.gpsGood) {
    if (finalHomeStored) on = true;                    // solid: tracking
    else { if (millis() - ledMs > 400) { ledMs = millis(); ledState = !ledState; } on = ledState; }
  } else if (ts.telemGood) {
    if (millis() - ledMs > 1200) { ledMs = millis(); ledState = !ledState; }
    on = ledState;
  } else on = false;
  digitalWrite(cfg.led_pin, on);
}

static void reportChanges()
{
  static bool pTelem = false, pGps = false, pArm = false;
  if (ts.telemGood != pTelem) {
    pTelem = ts.telemGood;
    Serial.println(pTelem ? "Good telemetry stream" : "Telemetry timeout");
    logScreenPrintln(pTelem ? "Telemetry good" : "Telemetry timeout");
  }
  if (ts.gpsGood != pGps) {
    pGps = ts.gpsGood;
    Serial.println(pGps ? "Aircraft GPS good" : "Aircraft GPS timeout");
    logScreenPrintln(pGps ? "FC GPS good" : "FC GPS timeout");
  }
  if (ts.motArmed != pArm) {
    pArm = ts.motArmed;
    logScreenPrintln(pArm ? "Motors armed" : "Motors disarmed");
  }
}

//-------------------------------------------------------------------------------------------------
// Set button: short press = Set Home (or mid-front for steppers). Debounced, active LOW.
static void serviceButtons()
{
  static bool prev = true;
  static uint32_t chg = 0;
  if (cfg.set_pin < 0) return;
  bool b = digitalRead(cfg.set_pin);
  if (b != prev && millis() - chg > 50) {
    chg = millis();
    prev = b;
    if (!b) {   // pressed
      if (phase == PH_SET_MIDFRONT) midfrontSet();
      else {
        String m;
        setHomeNow(m);
        Serial.println(m);
        logScreenPrintln(m);
      }
    }
  }
#if defined(STEPPERS)
  if (phase == PH_SET_MIDFRONT && cfg.adj_pin >= 0) {
    static bool pa = true;
    bool a = digitalRead(cfg.adj_pin);
    if (a != pa) { pa = a; midfrontAdjust(!a); }
  }
#endif
}

static void serialConsole()
{
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') { if (line.length() < 120) line += c; continue; }
    line.trim();
    if (line == "cfg reset") { settingsFactoryReset(); settingsSave(); Serial.println("Defaults restored, rebooting"); delay(200); ESP.restart(); }
    else if (line == "cfg show") Serial.println(settingsToJson(cfg));
    else if (line == "reboot") ESP.restart();
    else if (line == "wifi") wifiReport();
    else if (line == "bpj") bpJoinReport();
    else if (line == "scan") wifiScan();
    else if (line == "phy reset") {      // drop stored RF calibration; the chip recalibrates fully on next boot
      esp_err_t e = esp_phy_erase_cal_data_in_nvs();
      Serial.printf("RF calibration data erased: %s - rebooting\n", e == ESP_OK ? "ok" : esp_err_to_name(e));
      delay(200);
      ESP.restart();
    }
    else if (line.startsWith("tx ")) {   // diagnostic: WiFi transmit power in dBm (2..20)
      float dbm = constrain(line.substring(3).toFloat(), 2.0f, 20.0f);
      esp_wifi_set_max_tx_power((int8_t)(dbm * 4));
      wifiReport();
    }
    else if (line == "stat") {
      static const char *src[] = {"none", "UART", "WiFi-UDP", "ESPNOW", "BT", "BLE", "WiFi-decoded"};
      Serial.printf("STAT telem=%d proto=%s src=%s pkts=%u fixes=%u | gpsFix=%d gps=%d sats=%u hdgOk=%d armed=%d | "
                    "home=%d lat=%.6f lon=%.6f alt_ag=%.1f | raw az=%.1f el=%.1f  out az=%.1f el=%.1f dist=%.1f  motor az=%.1f el=%.1f\n",
                    ts.telemGood, protoName(ts.lastProto), src[ts.lastSource <= 6 ? ts.lastSource : 0], ts.packets, ts.fixes,
                    ts.gpsfixGood, ts.gpsGood, ts.sats, ts.hdgGood, ts.motArmed,
                    finalHomeStored, cur.lat, cur.lon, cur.alt_ag, rawVec.az, rawVec.el, outVec.az, outVec.el, outVec.dist,
                    motorAz, motorEl);
    }
    else if (line.startsWith("set ")) {   // set <json> e.g. set {"elrs_phrase":"abc","bp_join":false} ; then save+reboot
      bool rb; String err;
      if (settingsFromJson(line.substring(4).c_str(), cfg, rb, err)) {
        settingsSave();
        Serial.printf("saved (%s change needs reboot) - rebooting\n", rb ? "a" : "no");
        delay(200);
        ESP.restart();
      } else Serial.printf("set failed: %s\n", err.c_str());
    }
    else if (line == "sethome") { String m; bool ok = setHomeNow(m); Serial.printf("sethome: %s (%s)\n", ok ? "OK" : "failed", m.c_str()); }
    else if (line == "clearhome") { clearHome(); Serial.println("home cleared"); }
    else if (line.length()) Serial.println("Commands: cfg show | cfg reset | wifi | scan | tx <dBm> | stat | sethome | clearhome | reboot");
    line = "";
  }
}

//-------------------------------------------------------------------------------------------------
void setup()
{
  Serial.begin(115200);
  delay(500);
  Serial.printf("\nAntenna Tracker v%d.%d.%d (web config)\n", MAJOR_VERSION, MINOR_VERSION, PATCH_LEVEL);

  // First boot of this firmware: drop RF calibration saved by earlier firmware. A stale copy was
  // found to leave the transmitter mis-tuned (board receives fine, nobody hears its WiFi).
  // The chip recalibrates on the next boot; this runs once per board.
  {
    Preferences p;
    if (p.begin("aatsys", false)) {
      if (!p.getBool("phycal", false)) {
        p.putBool("phycal", true);
        p.end();
        esp_phy_erase_cal_data_in_nvs();
        Serial.println("First boot: cleared old RF calibration, restarting once");
        delay(100);
        ESP.restart();
      }
      p.end();
    }
  }

  bool stored = settingsLoad();
  Serial.println(stored ? "Settings loaded from NVS" : "Using default settings");

  // Hold the Set button for 5 s right after boot = factory reset
  if (cfg.set_pin >= 0) {
    pinMode(cfg.set_pin, INPUT_PULLUP);
    delay(20);
    if (!digitalRead(cfg.set_pin)) {
      Serial.println("Set button held - keep holding 5 s for factory reset");
      uint32_t t = millis();
      while (!digitalRead(cfg.set_pin) && millis() - t < 5000) delay(20);
      if (millis() - t >= 5000) {
        settingsFactoryReset();
        settingsSave();
        Serial.println("Factory reset done");
      }
    }
  }
  if (cfg.led_pin >= 0) { pinMode(cfg.led_pin, OUTPUT); digitalWrite(cfg.led_pin, LOW); }
#if defined(STEPPERS)
  if (cfg.adj_pin >= 0) pinMode(cfg.adj_pin, INPUT_PULLUP);
#endif

  bool needI2C = (cfg.heading_source == 3 || cfg.heading_source == 4);
#if defined(SSD1306_DISPLAY)
  needI2C = true;
#endif
  if (needI2C && cfg.sda_pin >= 0 && cfg.scl_pin >= 0) Wire.begin(cfg.sda_pin, cfg.scl_pin);

  displaySetup();
  logScreenPrintln("AntTracker zs6buj");
  logScreenPrintln(String("v") + MAJOR_VERSION + "." + MINOR_VERSION + "." + PATCH_LEVEL + " web");

  if (cfg.heading_source == 3 || cfg.heading_source == 4) {
    boxmagGood = compassSetup();
    logScreenPrintln(boxmagGood ? "Compass ok" : "No compass!");
  }
  if (cfg.heading_source == 4) boxGpsSetup();

  webSetup();       // WiFi AP 10.0.0.2 (+STA), DNS, HTTP
  linkSetup();      // telemetry in
  motorsSetup();
  trackingSetup();
#if defined(STEPPERS)
  phase = PH_SET_MIDFRONT;
  logScreenPrintln("Adjust midfront");
#endif
  Serial.printf("Heading source %d. Free heap %u\n", cfg.heading_source, ESP.getFreeHeap());
}

void loop()
{
  linkLoop();
  bpJoinLoop();
  trackingLoop();
  motorsLoop();
  serviceButtons();
  webLoop();
  displayLoop();
  serviceLed();
  reportChanges();
  serialConsole();
  delay(1);
}
