//=================================================================================================
//  Tracker-box compass (QMC5883L / HMC5883L) and tracker-box GPS (heading sources 3 and 4)
//=================================================================================================
#include "aat.h"
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_HMC5883_U.h>
#include <QMC5883LCompass.h>
#include <TinyGPS++.h>

static Adafruit_HMC5883_Unified hmc(12345);
static QMC5883LCompass qmc;

static float applyCompassAlignment(float hdg, int rotation)
{
  // ported from the original utilities.cpp (0 = default)
  float res;
  switch (rotation) {
    default: case 0: case 1: case 7: res = (360 - hdg) + 180; break;
    case 2: res = hdg + 90; break;
    case 3: res = hdg + 180; break;
    case 4: res = hdg + 270; break;
    case 5: res = 360 - hdg; break;
    case 6: res = (360 - hdg) + 90; break;
    case 8: res = (360 - hdg) + 270; break;
  }
  while (res >= 360.0f) res -= 360.0f;
  return res;
}

bool compassSetup()
{
  if (cfg.compass_type == 1) {
    if (!hmc.begin()) { Serial.println("HMC5883L not found"); return false; }
    sensors_event_t e;
    if (!hmc.getEvent(&e)) return false;
  } else {
    qmc.init();
  }
  Serial.printf("Compass %s ready\n", cfg.compass_type == 1 ? "HMC5883L" : "QMC5883L");
  return true;
}

float compassHeading()
{
  float val;
  if (cfg.compass_type == 1) {
    sensors_event_t e;
    hmc.getEvent(&e);
    val = atan2f(e.magnetic.y, e.magnetic.x) * RAD_TO_DEG;
  } else {
    qmc.read();
    val = qmc.getAzimuth();
  }
  val += cfg.declination;
  while (val < 0) val += 360.0f;
  while (val >= 360.0f) val -= 360.0f;
  if (cfg.compass_align != 0) val = applyCompassAlignment(val, cfg.compass_align);
  return val;
}

//-------------------------------------------------------------------------------------------------
#if SOC_UART_NUM > 2
static HardwareSerial boxSerial(2);
#else
static HardwareSerial boxSerial(0);
#endif
static TinyGPSPlus boxGps;
static uint32_t boxGpsMs = 0;

void boxGpsSetup()
{
  boxSerial.begin(cfg.boxgps_baud, SERIAL_8N1, cfg.boxgps_rx, cfg.boxgps_tx);
  Serial.printf("Box GPS: baud %d rx %d tx %d\n", cfg.boxgps_baud, cfg.boxgps_rx, cfg.boxgps_tx);
}

void boxGpsLoop()
{
  while (boxSerial.available()) {
    if (!boxGps.encode(boxSerial.read())) continue;
    if (boxGps.location.isValid() && boxGps.location.isUpdated()) {
      hom.lat = boxGps.location.lat();
      hom.lon = boxGps.location.lng();
      if (boxGps.altitude.isValid()) hom.alt = boxGps.altitude.meters();
      float hdop = boxGps.hdop.isValid() ? boxGps.hdop.hdop() : 99;
      boxgpsGood = hdop < 2.0f;
      boxGpsMs = millis();
    }
  }
  if (millis() - boxGpsMs > (uint32_t)cfg.telem_timeout_s * 1000) boxgpsGood = false;
}
