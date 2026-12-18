//=================================================================================================
//  Telemetry media: UART, WiFi UDP (incl. ELRS backpack WiFi), ESPNOW (ELRS backpack), BT, BLE.
//  All packet based media go through one classifier that understands MSPv2-wrapped CRSF / MAVLink,
//  bare MAVLink and bare CRSF, so Betaflight/iNav (CRSF) and ArduPilot (MAVLink) work without
//  changing any setting.
//=================================================================================================
#include "aat.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <freertos/queue.h>
#if defined(AAT_BT)
  #include <BluetoothSerial.h>
#endif
#if defined(AAT_BLE)
  #include <BLEDevice.h>
#endif

IPAddress backpackIP(0, 0, 0, 0);
uint32_t  lastEspnowMs = 0;
uint32_t  backpackSeen = 0;

static HardwareSerial inSerial(1);
static WiFiUDP udpIn;        // telemetry in (cfg.udp_port)
static WiFiUDP udpGcs;       // relay to/from GCS apps (cfg.gcs_port)
static bool    udpUp = false;
static bool    gcsUp = false;
static bool    espnowUp = false;
static IPAddress gcsIP(0, 0, 0, 0);
static uint32_t gcsSeen = 0;

// counters for the status page
static uint32_t cntUart = 0, cntUdp = 0, cntEspnow = 0, cntRelayUp = 0, cntRelayDown = 0;

// auto-detect for stream media
static int lockedProto = PROTO_AUTO;
static uint8_t autoScore[10] = {0};

//-------------------------------------------------------------------------------------------------
const char *mediumName(int m)
{
  switch (m) {
    case MED_UART: return "UART";
    case MED_WIFI_UDP: return "WiFi UDP";
    case MED_BT: return "Bluetooth";
    case MED_BLE: return "BLE";
    case MED_ESPNOW: return "ESPNOW";
    case MED_ELRS_BACKPACK: return "ELRS Backpack (ESPNOW + WiFi)";
  }
  return "?";
}
const char *protoName(int p)
{
  switch (p) {
    case PROTO_AUTO: return "Auto";
    case PROTO_MAVLINK: case PROTO_MAVLINK2: return "MAVLink";
    case PROTO_SPORT: return "FrSky S.Port";
    case PROTO_FPORT1: return "FrSky F.Port1";
    case PROTO_FPORT2: return "FrSky F.Port2";
    case PROTO_LTM: return "LTM";
    case PROTO_NMEA: return "NMEA GPS";
    case PROTO_CRSF: return "CRSF";
  }
  return "?";
}

//=================================================================================================
//                                  S T R E A M   P A R S I N G
//=================================================================================================
static bool feedStreamProto(int proto, uint8_t c)
{
  switch (proto) {
    case PROTO_MAVLINK: case PROTO_MAVLINK2: return mavParseByte(c, 0);
    case PROTO_SPORT: case PROTO_FPORT1: case PROTO_FPORT2: return frskyParseByte(c, proto);
    case PROTO_LTM: return ltmParseByte(c);
    case PROTO_NMEA: return nmeaParseByte(c);
    case PROTO_CRSF: return crsfParseByte(c);
  }
  return false;
}

static void feedStreamByte(uint8_t c)
{
  int p = (cfg.protocol != PROTO_AUTO) ? cfg.protocol : lockedProto;
  if (p != PROTO_AUTO) {
    feedStreamProto(p, c);
    return;
  }
  // auto: feed every parser that has a checksum, lock onto the first that decodes 3 packets
  static const int cands[] = {PROTO_MAVLINK, PROTO_CRSF, PROTO_LTM, PROTO_NMEA, PROTO_SPORT};
  for (int cp : cands) {
    if (feedStreamProto(cp, c)) {
      if (++autoScore[cp] >= 3) {
        lockedProto = cp;
        Serial.printf("Auto-detected protocol: %s\n", protoName(cp));
        logScreenPrintln(String("Proto: ") + protoName(cp));
      }
    }
  }
}

//=================================================================================================
//                                  P A C K E T   C L A S S I F I E R
//=================================================================================================
static bool isCrsfSync(uint8_t b) { return b == 0xC8 || b == 0xEA || b == 0xEE || b == 0xEC; }

void handlePacket(const uint8_t *data, int len, uint8_t source)
{
  if (len <= 0) return;
  ts.lastSource = source;

  // 1. MSP v2 wrapper(s) as used by the ELRS backpack: '$' 'X' dir flag func(2) size(2) payload crc
  //    A single UDP/ESP-NOW datagram may carry several MSP frames back to back.
  if (len >= 8 && data[0] == '$' && data[1] == 'X') {
    int i = 0;
    while (i + 9 <= len && data[i] == '$' && data[i + 1] == 'X') {
      uint16_t size = data[i + 6] | (data[i + 7] << 8);
      if (i + 8 + size + 1 > len) size = len - i - 9;   // clamp a truncated last frame
      if (size > 0) handlePacket(data + i + 8, size, source);
      i += 8 + size + 1;                                 // header + payload + crc
    }
    return;
  }
  // 2. MAVLink v1/v2 frames
  if (data[0] == 0xFD || data[0] == 0xFE) {
    for (int i = 0; i < len; i++) mavParseByte(data[i], 1);
    return;
  }
  // 3. One or more CRSF frames: sync, len, type, payload..., crc
  if (len >= 4 && isCrsfSync(data[0]) && data[1] >= 2 && data[1] + 2 <= len) {
    int i = 0;
    while (i + 4 <= len && isCrsfSync(data[i]) && data[i + 1] >= 2 && i + data[i + 1] + 2 <= len) {
      crsfHandleFrame(data + i, data[i + 1] + 2);
      i += data[i + 1] + 2;
    }
    return;
  }
  // 4. Anything else: continuation of a MAVLink stream, or a configured stream protocol (FrSky UDP)
  for (int i = 0; i < len; i++) {
    mavParseByte(data[i], 1);
    if (cfg.protocol != PROTO_AUTO && cfg.protocol != PROTO_MAVLINK && cfg.protocol != PROTO_MAVLINK2)
      feedStreamProto(cfg.protocol, data[i]);
  }
}

//=================================================================================================
//                                         E S P N O W
//=================================================================================================
struct EspNowPkt { uint8_t len; uint8_t data[250]; };
static QueueHandle_t espnowQ = nullptr;

static void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int len)
{
  if (!espnowQ || len <= 0) return;
  EspNowPkt p;
  p.len = (len > 250) ? 250 : len;
  memcpy(p.data, data, p.len);
  xQueueSend(espnowQ, &p, 0);   // never block the WiFi task
}

static void espnowSetup()
{
  // The backpack sends to the MAC derived from the binding phrase, so our STA MAC must be that UID
  uint8_t mac[6];
  memcpy(mac, elrsUID, 6);
  mac[0] &= ~0x01;              // must be unicast
  bool allZero = true;
  for (int i = 0; i < 6; i++) if (elrsUID[i]) allZero = false;
  if (allZero) {
    Serial.println("ESPNOW: UID is zero - set binding phrase or UID in the web UI");
    logScreenPrintln("ESPNOW: no UID!");
    return;
  }
  espnowQ = xQueueCreate(16, sizeof(EspNowPkt));
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESPNOW: init failed");
    return;
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, mac, 6);
  peer.channel = 0;
  peer.encrypt = false;
  peer.ifidx = WIFI_IF_STA;
  esp_now_add_peer(&peer);
  esp_now_register_recv_cb(onEspNowRecv);
  espnowUp = true;
  Serial.printf("ESPNOW listening, MAC %02X:%02X:%02X:%02X:%02X:%02X, channel %d\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], WiFi.channel());
}

// Must run after WiFi.mode(WIFI_AP_STA) and before the STA connects
void linkPreWifi()
{
  if (cfg.medium != MED_ESPNOW && cfg.medium != MED_ELRS_BACKPACK) return;
  bool allZero = true;
  for (int i = 0; i < 6; i++) if (elrsUID[i]) allZero = false;
  if (allZero) return;          // no UID yet: leave the WiFi MAC alone (a zero MAC breaks WiFi)
  uint8_t mac[6];
  memcpy(mac, elrsUID, 6);
  mac[0] &= ~0x01;
  // The original firmware enabled Espressif Long Range (LR) here. In AP+STA mode LR also ends up on
  // our own access point, and phones cannot receive LR beacons - "AAT-Tracker" disappears.
  // Keep our AP on plain b/g/n; if the chip still applies LR to the AP, drop LR completely
  // (ESPNOW from the backpack uses normal 802.11b rates by default).
  const uint8_t bgn = WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N;
  esp_wifi_set_protocol(WIFI_IF_STA, bgn | WIFI_PROTOCOL_LR);
  esp_wifi_set_protocol(WIFI_IF_AP, bgn);
  uint8_t pAp = 0;
  esp_wifi_get_protocol(WIFI_IF_AP, &pAp);
  if (pAp & WIFI_PROTOCOL_LR) {
    esp_wifi_set_protocol(WIFI_IF_STA, bgn);
    esp_wifi_set_protocol(WIFI_IF_AP, bgn);
    esp_wifi_get_protocol(WIFI_IF_AP, &pAp);
    Serial.println("ESPNOW: LR mode disabled so phones can see the tracker WiFi");
  }
  Serial.printf("Radio protocol: AP 0x%02X (must not include LR 0x08)\n", pAp);
  if (esp_wifi_set_mac(WIFI_IF_STA, mac) != ESP_OK) Serial.println("ESPNOW: failed to set STA MAC");
}

//=================================================================================================
//                                         U D P
//=================================================================================================
static void udpSendUplink(const uint8_t *buf, uint16_t len)
{
  // MAVLink from the tracker (heartbeats, stream requests) towards the aircraft
  if (!udpUp) return;
  if (backpackIP != IPAddress(0, 0, 0, 0)) {
    udpIn.beginPacket(backpackIP, cfg.bp_uplink_port);
    udpIn.write(buf, len);
    udpIn.endPacket();
  }
}

static IPAddress apBroadcast() { return IPAddress(10, 0, 0, 255); }

static void udpLoop()
{
  static uint8_t buf[600];
  // ---- telemetry in ----
  for (int n = 0; n < 8; n++) {
    int sz = udpIn.parsePacket();
    if (sz <= 0) break;
    int len = udpIn.read(buf, sizeof(buf));
    if (len <= 0) continue;
    IPAddress rip = udpIn.remoteIP();
    if (rip == WiFi.softAPIP() || rip == WiFi.localIP()) continue;   // our own broadcast
    backpackIP = rip;
    backpackSeen = millis();
    cntUdp++;
    if (gcsUp) {   // relay to GCS apps on our AP (and STA network)
      if (gcsIP != IPAddress(0, 0, 0, 0) && millis() - gcsSeen < 10000) {
        udpGcs.beginPacket(gcsIP, cfg.gcs_port);
      } else {
        udpGcs.beginPacket(apBroadcast(), cfg.gcs_port);
      }
      udpGcs.write(buf, len);
      udpGcs.endPacket();
      cntRelayDown++;
    }
    handlePacket(buf, len, 2);
  }
  // ---- GCS uplink (relay mode) ----
  if (gcsUp) {
    for (int n = 0; n < 4; n++) {
      int sz = udpGcs.parsePacket();
      if (sz <= 0) break;
      int len = udpGcs.read(buf, sizeof(buf));
      if (len <= 0) continue;
      IPAddress rip = udpGcs.remoteIP();
      if (rip == WiFi.softAPIP() || rip == WiFi.localIP()) continue;  // our own relayed broadcast
      gcsIP = rip;
      gcsSeen = millis();
      if (backpackIP != IPAddress(0, 0, 0, 0)) {
        // send from udpIn so the backpack learns *us* as its GCS and keeps unicasting to us
        udpIn.beginPacket(backpackIP, cfg.bp_uplink_port);
        udpIn.write(buf, len);
        udpIn.endPacket();
        cntRelayUp++;
      }
    }
  }
}

//=================================================================================================
//                                     B T   /   B L E
//=================================================================================================
#if defined(AAT_BT)
static BluetoothSerial btSerial;
static bool btConnected = false;
static uint32_t btRetry = 0;
#endif

#if defined(AAT_BLE)
static QueueHandle_t bleQ = nullptr;
struct BlePkt { uint8_t len; uint8_t data[64]; };
static bool bleDoConnect = false, bleConnected = false;
static BLEAddress *bleAddr = nullptr;
static BLEUUID bleSvc("0000fff0-0000-1000-8000-00805f9b34fb");
static BLEUUID bleChr("0000fff6-0000-1000-8000-00805f9b34fb");

class AdvCb : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice d) override {
    if (d.getName() == std::string(cfg.ble_name)) {
      d.getScan()->stop();
      bleAddr = new BLEAddress(d.getAddress());
      bleDoConnect = true;
    }
  }
};
static void bleNotify(BLERemoteCharacteristic *, uint8_t *data, size_t len, bool)
{
  BlePkt p;
  p.len = len > 64 ? 64 : len;
  memcpy(p.data, data, p.len);
  if (bleQ) xQueueSend(bleQ, &p, 0);
}
static void bleConnect()
{
  BLEClient *c = BLEDevice::createClient();
  if (!c->connect(*bleAddr)) return;
  BLERemoteService *s = c->getService(bleSvc);
  if (!s) return;
  BLERemoteCharacteristic *ch = s->getCharacteristic(bleChr);
  if (!ch) return;
  ch->registerForNotify(bleNotify);
  bleConnected = true;
  logScreenPrintln("BLE connected");
}
#endif

//=================================================================================================
static uint32_t defaultBaud(int proto)
{
  switch (proto) {
    case PROTO_MAVLINK: return 57600;
    case PROTO_MAVLINK2: return 115200;
    case PROTO_SPORT: return 57600;
    case PROTO_FPORT1: case PROTO_FPORT2: return 115200;
    case PROTO_LTM: return 2400;
    case PROTO_NMEA: return 9600;
    case PROTO_CRSF: return 420000;
  }
  return 57600;
}

static void uartSend(const uint8_t *buf, uint16_t len) { inSerial.write(buf, len); }
#if defined(AAT_BT)
static void btSend(const uint8_t *buf, uint16_t len) { if (btConnected) btSerial.write(buf, len); }
#endif

void linkSetup()
{
  mavInit();
  int m = cfg.medium;
  Serial.printf("Telemetry medium: %s, protocol: %s\n", mediumName(m), protoName(cfg.protocol));
  logScreenPrintln(String("In: ") + mediumName(m));

  if (m == MED_UART) {
    uint32_t baud = cfg.uart_baud ? cfg.uart_baud : defaultBaud(cfg.protocol);
    bool inv = cfg.uart_invert;   // FrSky S.Port normally needs invert = on
    inSerial.setRxBufferSize(1024);
    inSerial.begin(baud, SERIAL_8N1, cfg.in_rx, cfg.in_tx, inv);
    Serial.printf("UART in: baud %u rx %d tx %d invert %d\n", baud, cfg.in_rx, cfg.in_tx, inv);
    mavSetUplink(uartSend);
  }
  if (m == MED_WIFI_UDP || m == MED_ELRS_BACKPACK) {
    udpUp = udpIn.begin(cfg.udp_port);
    Serial.printf("UDP listening on port %d: %s\n", cfg.udp_port, udpUp ? "ok" : "FAILED");
    if (cfg.gcs_relay) {
      gcsUp = udpGcs.begin(cfg.gcs_port);
      Serial.printf("GCS relay on port %d: %s (backpack uplink port %d)\n", cfg.gcs_port, gcsUp ? "ok" : "FAILED", cfg.bp_uplink_port);
      mavSetUplink(udpSendUplink);   // we are the backpack's GCS now: keep it unicasting to us
    }
  }
  if (m == MED_ESPNOW || m == MED_ELRS_BACKPACK) {
    espnowSetup();
  }
#if defined(AAT_BT)
  if (m == MED_BT) {
    if (cfg.bt_master) {
      btSerial.begin("AAT-Tracker", true);
      btConnected = btSerial.connect(cfg.bt_name);
    } else {
      btSerial.begin(cfg.bt_name);
    }
    mavSetUplink(btSend);
  }
#endif
#if defined(AAT_BLE)
  if (m == MED_BLE) {
    bleQ = xQueueCreate(16, sizeof(BlePkt));
    BLEDevice::init("");
    BLEScan *scan = BLEDevice::getScan();
    scan->setAdvertisedDeviceCallbacks(new AdvCb());
    scan->setActiveScan(true);
    scan->start(5, false);
  }
#endif
}

void linkLoop()
{
  int m = cfg.medium;
  if (m == MED_UART) {
    int n = 0;
    while (inSerial.available() && n++ < 512) {
      feedStreamByte(inSerial.read());
      cntUart++;
    }
  }
  if (udpUp) udpLoop();
  if (espnowQ) {
    EspNowPkt p;
    while (xQueueReceive(espnowQ, &p, 0) == pdTRUE) {
      cntEspnow++;
      lastEspnowMs = millis();
      handlePacket(p.data, p.len, 3);
    }
  }
#if defined(AAT_BT)
  if (m == MED_BT) {
    if (cfg.bt_master && !btSerial.hasClient() && millis() - btRetry > 5000) {
      btRetry = millis();
      btConnected = btSerial.connect(cfg.bt_name);
    } else if (!cfg.bt_master) {
      btConnected = btSerial.hasClient();
    }
    int n = 0;
    while (btSerial.available() && n++ < 512) feedStreamByte(btSerial.read());
  }
#endif
#if defined(AAT_BLE)
  if (m == MED_BLE) {
    if (bleDoConnect) { bleDoConnect = false; bleConnect(); }
    BlePkt p;
    while (bleQ && xQueueReceive(bleQ, &p, 0) == pdTRUE)
      for (int i = 0; i < p.len; i++) feedStreamByte(p.data[i]);
    static uint32_t rescan = 0;
    if (!bleConnected && millis() - rescan > 10000) {
      rescan = millis();
      BLEDevice::getScan()->start(5, false);
    }
  }
#endif
  mavTick();
}

void linkStatusJson(String &out)
{
  char b[512];
  snprintf(b, sizeof(b),
           "\"medium\":\"%s\",\"proto_cfg\":\"%s\",\"proto_seen\":\"%s\",\"source\":%u,"
           "\"cnt_uart\":%u,\"cnt_udp\":%u,\"cnt_espnow\":%u,\"relay_up\":%u,\"relay_down\":%u,"
           "\"espnow\":%s,\"udp\":%s,\"relay\":%s,\"backpack_ip\":\"%s\",\"backpack_age\":%d,"
           "\"gcs_ip\":\"%s\",\"wifi_ch\":%d,\"sta_ip\":\"%s\",\"ap_clients\":%d",
           mediumName(cfg.medium), protoName(cfg.protocol), protoName(ts.lastProto), ts.lastSource,
           cntUart, cntUdp, cntEspnow, cntRelayUp, cntRelayDown,
           espnowUp ? "true" : "false", udpUp ? "true" : "false", gcsUp ? "true" : "false",
           backpackIP.toString().c_str(), backpackSeen ? (int)((millis() - backpackSeen) / 1000) : -1,
           gcsIP.toString().c_str(), WiFi.channel(),
           WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "",
           WiFi.softAPgetStationNum());
  out += b;
}
