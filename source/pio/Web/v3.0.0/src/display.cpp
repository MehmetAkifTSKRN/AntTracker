//=================================================================================================
//  Optional display: SSD1306 OLED or ST7789 TFT (build-time choice in config.h)
//  Shows a scrolling log after boot / events, then the flight info page.
//=================================================================================================
#include "aat.h"

#if defined(DISPLAY_PRESENT)
#include <Wire.h>
#if defined(SSD1306_DISPLAY)
  #include <Adafruit_GFX.h>
  #include <Adafruit_SSD1306.h>
  static Adafruit_SSD1306 display(128, 64, &Wire, -1);
  #define BG BLACK
  #define FG WHITE
  static const int ROWS = 8, COLS = 21, CH = 8;
#elif defined(ST7789_DISPLAY)
  #include <TFT_eSPI.h>
  static TFT_eSPI display = TFT_eSPI();
  #define BG TFT_BLACK
  #define FG TFT_SKYBLUE
  static const int ROWS = 8, COLS = 26, CH = 16;
#endif

static String   lines[ROWS];
static int      nLines = 0;
static bool     showLog = true;
static uint32_t lastLogMs = 0, lastInfoMs = 0;
static bool     ready = false;
static bool     dirty = false;

static void flush()
{
#if defined(SSD1306_DISPLAY)
  display.display();
#endif
}

static void paintLog()
{
  display.fillScreen(BG);
  display.setCursor(0, 0);
  for (int i = 0; i < nLines; i++) display.println(lines[i]);
  flush();
}

void displayLog(const String &s)
{
  if (!ready) return;
  String l = s.substring(0, COLS);
  if (nLines < ROWS) lines[nLines++] = l;
  else {
    for (int i = 1; i < ROWS; i++) lines[i - 1] = lines[i];
    lines[ROWS - 1] = l;
  }
  showLog = true;
  lastLogMs = millis();
  dirty = true;
}

void displaySetup()
{
#if defined(SSD1306_DISPLAY)
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) { Serial.println("SSD1306 not found"); return; }
  display.setTextSize(1);
  display.setTextColor(FG);
#elif defined(ST7789_DISPLAY)
  display.init();
  display.setRotation(3);
  display.setTextSize(2);
  display.setTextColor(FG, BG);
#endif
  ready = true;
  display.fillScreen(BG);
  flush();
  if (cfg.up_pin >= 0) pinMode(cfg.up_pin, INPUT_PULLUP);
}

static void paintInfo()
{
  char b[48];
  display.fillScreen(BG);
  display.setCursor(0, 0);
  snprintf(b, sizeof(b), "%s S%u %s", ts.telemGood ? protoName(ts.lastProto) : "NO TELEM", ts.sats, ts.motArmed ? "ARM" : "");
  display.println(b);
  // always show that we broadcast WiFi and where the web UI is
  if (bpJoinActive()) {
    String sta = bpJoinStaIp();   // tracker address on the backpack's WiFi
    if (sta.length()) snprintf(b, sizeof(b), "BP WiFi %s", sta.c_str());
    else snprintf(b, sizeof(b), "BP srch AP %s", trackerApIp());
  } else {
    snprintf(b, sizeof(b), "%s %s%s", trackerApIp(), cfg.ap_ssid, strlen(cfg.ap_pw) >= 8 ? "" : " open");
  }
  display.println(String(b).substring(0, COLS));
  snprintf(b, sizeof(b), "Home:%s Dist:%.0fm", finalHomeStored ? "Y" : "N", outVec.dist);
  display.println(b);
  snprintf(b, sizeof(b), "Az %5.1f El %4.1f", outVec.az, outVec.el);
  display.println(b);
  snprintf(b, sizeof(b), "Alt %.0f Hdg %.0f", cur.alt_ag, cur.hdg);
  display.println(b);
  snprintf(b, sizeof(b), "Spd %.1f Clm %.1f", ts.gspd, ts.climb);
  display.println(b);
  snprintf(b, sizeof(b), "%.1fV %.1fA %.0fmAh", ts.bat_v, ts.bat_a, ts.bat_mah);
  display.println(b);
  snprintf(b, sizeof(b), "%.5f %.5f", cur.lat, cur.lon);
  display.println(String(b).substring(0, COLS));
  flush();
}

void displayLoop()
{
  if (!ready) return;
  // optional button toggles log / info
  static bool prevBtn = true;
  if (cfg.up_pin >= 0) {
    bool b = digitalRead(cfg.up_pin);
    if (!b && prevBtn) { showLog = !showLog; lastLogMs = millis(); dirty = true; }
    prevBtn = b;
  }
  if (showLog && millis() - lastLogMs > 15000) showLog = false;
  if (showLog) {
    if (dirty) { paintLog(); dirty = false; }
  } else if (millis() - lastInfoMs > 1000) {
    lastInfoMs = millis();
    paintInfo();
  }
}

#else   // no display
void displaySetup() {}
void displayLoop() {}
void displayLog(const String &) {}
#endif
