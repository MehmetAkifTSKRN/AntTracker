#pragma once
#include <Arduino.h>
#include "config.h"
#include "settings.h"

//=================================================================================================
//                                    S H A R E D   S T A T E
//=================================================================================================

struct Location {
  double lat;     // degrees
  double lon;     // degrees
  float  alt;     // metres (protocol frame; same frame for home and craft)
  float  hdg;     // degrees
  float  alt_ag;  // metres above home
};

struct Vector3 { float az, el, dist; };

enum Phase { PH_STARTUP = 0, PH_SET_MIDFRONT = 1, PH_SET_HOME = 2, PH_SET_DONE = 3 };

struct TelemStatus {
  bool     telemGood;
  bool     gpsGood;        // fresh, valid craft position
  bool     gpsfixGood;     // FC reports a good fix
  bool     hdgGood;        // FC heading valid
  bool     motArmed;
  bool     mavGood;        // MAVLink heartbeat seen
  bool     timeGood;       // epoch time known
  uint32_t telem_millis;
  uint32_t gps_millis;
  uint32_t hb_millis;
  uint32_t epochSync;      // unix secs at millisSync
  uint32_t millisSync;
  uint32_t packets;        // total packets decoded
  uint32_t fixes;          // total position fixes
  uint8_t  lastProto;      // Protocol enum of last decoded packet
  uint8_t  lastSource;     // 0 none, 1 UART, 2 UDP, 3 ESPNOW, 4 BT, 5 BLE, 6 WiFi decoded
  // HUD
  uint8_t  sats;
  uint8_t  rssi;
  float    pitch, roll;
  float    gspd;           // m/s
  float    climb;          // m/s
  float    bat_v, bat_a, bat_mah;
};

extern TelemStatus ts;
extern Location    cur;       // craft (latest raw telemetry)
extern Location    hom;       // home / tracker
extern Vector3     rawVec;    // home->craft from the latest raw fix
extern Vector3     outVec;    // home->craft actually commanded (predicted)
extern Phase       phase;
extern bool        firstHomeStored;
extern bool        finalHomeStored;
extern bool        boxmagGood, boxhdgGood, boxgpsGood;
extern float       motorAz, motorEl;   // last commanded servo-frame angles
extern IPAddress   backpackIP;
extern uint32_t    backpackSeen;

//=================================================================================================
//                                    F U N C T I O N S
//=================================================================================================

// Tracker address. The ELRS backpack keeps its own default AP address 10.0.0.1.
#define AAT_IP_STR "10.0.0.2"
// In "join backpack WiFi" mode the tracker's own AP moves off the backpack's 10.0.0.x subnet
#define AAT_IP_JOIN_STR "10.0.1.2"

// main.cpp
void logScreenPrintln(const String &s);
uint32_t epochNow();

// link.cpp - telemetry media
void linkPreWifi();               // after WiFi.mode(), before AP/STA start (ESPNOW MAC)
void linkSetup();
void linkLoop();
void linkStatusJson(String &out);
const char *mediumName(int m);
const char *protoName(int p);
void handlePacket(const uint8_t *data, int len, uint8_t source);   // classifier

// protocol handlers (proto_*.cpp)
void mavInit();
bool mavParseByte(uint8_t c, uint8_t chan);      // returns true when a message was handled
void mavTick();                                  // heartbeat / data streams
void mavSetUplink(void (*fn)(const uint8_t *buf, uint16_t len));
bool crsfParseByte(uint8_t c);
void crsfHandleFrame(const uint8_t *frame, int len);
bool frskyParseByte(uint8_t c, int proto);
bool ltmParseByte(uint8_t c);
bool nmeaParseByte(uint8_t c);

// tracking.cpp
void trackingOnFix(double lat, double lon, float alt, bool haveVel, float vn, float ve, float vu);
void trackingSetup();
void trackingLoop();
bool setHomeNow(String &msg);      // web / button
void clearHome();
bool restoreLastHome();
void trackingStatusJson(String &out);
float altAboveHome(float alt);

// motors.cpp
void motorsSetup();
void motorsLoop();
void moveMotors(float az, float el);                  // servo frame, degrees
void pointMotors(float worldAz, float el, float boxHdg);
void testMotors();
void jogMotors(float az, float el);                   // manual, from web
void startMotorTest();
bool motorsBusy();                                    // test / jog in progress
void midfrontAdjust(bool active);                     // steppers
void midfrontSet();

// sensors.cpp
bool compassSetup();
float compassHeading();
void boxGpsSetup();
void boxGpsLoop();

// display.cpp
void displaySetup();
void displayLoop();
void displayLog(const String &s);

// bpjoin.cpp - join the backpack's own WiFi + passive decode of backpack->GCS traffic
bool bpJoinActive();
void bpJoinSetup();
void bpJoinLoop();
void bpJoinStatusJson(String &out);
void bpJoinReport();
String bpJoinStaIp();

// web.cpp
void wifiReport();
void wifiScan();
const char *trackerApIp();
void webSetup();
void webLoop();
extern volatile bool rebootRequested;
