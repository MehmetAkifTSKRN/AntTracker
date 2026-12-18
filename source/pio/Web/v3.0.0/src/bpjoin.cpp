//=================================================================================================
//  "Join backpack WiFi" mode
//
//  The tracker joins the ELRS TX backpack's own access point as an ordinary client - nothing is
//  changed on the backpack or on the ground station (GCS), and the tracker never transmits
//  MAVLink to the backpack, so the GCS stays the backpack's only partner.
//
//  While no GCS is connected the backpack broadcasts MAVLink and the normal UDP socket gets it.
//  Once a GCS talks to the backpack, the backpack sends MAVLink to that GCS only (WPA2 unicast).
//  To keep tracking, the tracker listens in promiscuous mode, captures the GCS's WPA2 4-way
//  handshake and - because the backpack password is known (default "expresslrs") - derives
//  that station's session key and decrypts the backpack -> GCS UDP packets (exactly what
//  Wireshark does with a known WPA2 passphrase). Requirements: WPA2-PSK with CCMP, and the
//  tracker must see the GCS connect (if the GCS connected first, reconnect its WiFi once).
//
//  Crypto (PBKDF2, PRF, CCMP nonce/AAD) checked against the IEEE 802.11 test vectors.
//=================================================================================================
#include "aat.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <freertos/queue.h>
#include <mbedtls/md.h>
#include <mbedtls/pkcs5.h>
#include <mbedtls/ccm.h>
#include <Preferences.h>

extern uint32_t lastEspnowMs;      // link.cpp

enum JoinState { JS_OFF, JS_IDLE, JS_SCANNING, JS_CONNECTING, JS_CONNECTED };
static JoinState js = JS_OFF;
static uint32_t  jsMs = 0;
static char      joinSsid[33] = "";
static uint8_t   joinBssid[6] = {0};
static int       joinChannel = 0;
static uint8_t   ownMac[6] = {0};

// ---- sniffer ----
static bool     sniffOn = false;
static uint8_t  pmk[32];
static char     pmkSsid[33] = "";
static bool     pmkReady = false;

struct SniffFrame { uint16_t len; uint8_t d[600]; };
static QueueHandle_t sniffQ = nullptr;
static volatile uint32_t qDrops = 0;

struct Station {
  bool     used;
  uint8_t  mac[6];
  uint8_t  anonce[32];     // from msg1 or msg3 (same value within a handshake)
  uint8_t  snonce[32];     // from msg2
  uint8_t  micPkt[512];    // the msg2 EAPOL frame, for MIC verification
  int      micLen;
  uint8_t  mic[16];
  uint8_t  keyver;
  uint32_t aMs, sMs;       // capture times, to pair ANonce and SNonce from the same handshake
  bool     haveA, haveS;
  uint8_t  tk[16];
  bool     keyOk;
  bool     preloaded;      // key came from NVS (last session); unconfirmed until it decrypts once
  uint32_t decrypted, failed, noKey, lastSeen;
};
static const int MAX_STA = 6;
static Station sta[MAX_STA];
static uint32_t micFail = 0, unsupported = 0, decryptedTotal = 0;
static volatile uint32_t rawFrames = 0, bssFrames = 0, eapolSeen = 0, protSeen = 0;

static const uint16_t KI_KEYVER = 0x0007, KI_PAIRWISE = 0x0008, KI_ACK = 0x0080, KI_MIC = 0x0100, KI_SECURE = 0x0200;

static inline uint16_t be16(const uint8_t *p) { return (uint16_t)(p[0] << 8 | p[1]); }
static inline bool macEq(const uint8_t *a, const uint8_t *b) { return memcmp(a, b, 6) == 0; }

static Station *findSta(const uint8_t *mac, bool create)
{
  for (auto &s : sta) if (s.used && macEq(s.mac, mac)) return &s;
  if (!create) return nullptr;
  Station *victim = nullptr;
  for (auto &s : sta) if (!s.used) { victim = &s; break; }
  if (!victim) {   // replace the least recently seen
    victim = &sta[0];
    for (auto &s : sta) if (s.lastSeen < victim->lastSeen) victim = &s;
  }
  memset(victim, 0, sizeof(Station));
  victim->used = true;
  memcpy(victim->mac, mac, 6);
  return victim;
}

//-------------------------------------------------------------------------------------------------
// crypto helpers (mbedtls)
static bool hmacSha1(const uint8_t *key, size_t klen, const uint8_t *in, size_t ilen, uint8_t out[20])
{
  return mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA1), key, klen, in, ilen, out) == 0;
}

static bool computePmk(const char *pass, const char *ssid)
{
  mbedtls_md_context_t ctx;
  mbedtls_md_init(&ctx);
  bool ok = mbedtls_md_setup(&ctx, mbedtls_md_info_from_type(MBEDTLS_MD_SHA1), 1) == 0 &&
            mbedtls_pkcs5_pbkdf2_hmac(&ctx, (const uint8_t *)pass, strlen(pass), (const uint8_t *)ssid, strlen(ssid),
                                      4096, 32, pmk) == 0;
  mbedtls_md_free(&ctx);
  return ok;
}

// IEEE 802.11 PRF-384: PTK = KCK(16) | KEK(16) | TK(16)
static void derivePtk(const uint8_t *aa, const uint8_t *spa, const uint8_t *an, const uint8_t *sn, uint8_t ptk[48])
{
  static const char label[] = "Pairwise key expansion";
  uint8_t buf[sizeof(label) - 1 + 1 + 76 + 1];
  size_t n = 0;
  memcpy(buf, label, sizeof(label) - 1); n += sizeof(label) - 1;
  buf[n++] = 0;
  bool aFirst = memcmp(aa, spa, 6) < 0;
  memcpy(buf + n, aFirst ? aa : spa, 6); n += 6;
  memcpy(buf + n, aFirst ? spa : aa, 6); n += 6;
  bool anFirst = memcmp(an, sn, 32) < 0;
  memcpy(buf + n, anFirst ? an : sn, 32); n += 32;
  memcpy(buf + n, anFirst ? sn : an, 32); n += 32;
  uint8_t out[60];
  for (int i = 0; i < 3; i++) {
    buf[n] = (uint8_t)i;
    hmacSha1(pmk, 32, buf, n + 1, out + 20 * i);
  }
  memcpy(ptk, out, 48);
}

//-------------------------------------------------------------------------------------------------
// 802.11 header helpers
struct Hdr { int len; bool qos, toDS, fromDS; };
static Hdr parseHdr(const uint8_t *f)
{
  Hdr h;
  uint8_t sub = (f[0] >> 4) & 0x0F;
  h.toDS = f[1] & 0x01;
  h.fromDS = f[1] & 0x02;
  h.len = 24 + ((h.toDS && h.fromDS) ? 6 : 0);
  h.qos = sub & 0x08;
  if (h.qos) h.len += 2;
  if (h.qos && (f[1] & 0x80)) h.len += 4;   // HT control
  return h;
}

static bool isEapol(const uint8_t *b, int blen)
{
  static const uint8_t snap[8] = {0xAA, 0xAA, 0x03, 0x00, 0x00, 0x00, 0x88, 0x8E};
  return blen > 8 + 99 && memcmp(b, snap, 8) == 0;
}

// A ground station that stays connected keeps the same session key, so a tracker reboot alone does
// not change it. We save the last derived key (per backpack SSID + GCS MAC) and reload it on boot,
// so after a reboot the tracker can decrypt the GCS's traffic immediately, without waiting to
// witness another handshake. A stale key (the GCS did re-handshake) just fails to decrypt and is
// dropped, after which a fresh handshake replaces it.
static const char *KEY_NS = "aatbpk";

static void saveGcsKey(const uint8_t *mac, const uint8_t *tk)
{
  Preferences p;
  if (!p.begin(KEY_NS, false)) return;
  p.putString("ssid", joinSsid);
  p.putBytes("mac", mac, 6);
  p.putBytes("tk", tk, 16);
  p.end();
}

static void loadGcsKey()
{
  Preferences p;
  if (!p.begin(KEY_NS, true)) return;
  String ssid = p.getString("ssid", "");
  uint8_t mac[6], tk[16];
  bool ok = ssid == joinSsid &&
            p.getBytes("mac", mac, 6) == 6 && p.getBytes("tk", tk, 16) == 16;
  p.end();
  if (!ok) return;
  Station *s = findSta(mac, true);
  memcpy(s->tk, tk, 16);
  s->keyOk = true;
  s->preloaded = true;
  s->lastSeen = millis();
  Serial.printf("Backpack WiFi: reusing saved key for GCS %02X:%02X:%02X:%02X:%02X:%02X (will verify on first packet)\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

// Derive and verify once both ANonce (msg1/3) and SNonce+MIC (msg2) of the SAME handshake are held.
// Same handshake is enforced by a short time window: within one (re)connect all EAPOL frames arrive
// within ~100 ms; different associations are seconds apart.
static void tryDerive(Station *s)
{
  if (s->keyOk || !s->haveA || !s->haveS || !pmkReady) return;
  uint32_t dt = (s->aMs > s->sMs) ? s->aMs - s->sMs : s->sMs - s->aMs;
  if (dt > 2000) return;                         // ANonce and SNonce from different handshakes
  if (s->keyver != 2) { unsupported++; return; } // 1 = TKIP, 3 = 802.11w SHA256: not supported
  uint8_t ptk[48];
  derivePtk(joinBssid, s->mac, s->anonce, s->snonce, ptk);
  uint8_t mic[20];
  hmacSha1(ptk, 16, s->micPkt, s->micLen, mic);
  if (memcmp(mic, s->mic, 16) != 0) {
    micFail++;
    if (cfg.bp_sniff) Serial.println("EAPOL MIC mismatch (wrong password?)");
    return;
  }
  memcpy(s->tk, ptk + 32, 16);
  s->keyOk = true;
  s->preloaded = false;
  s->failed = 0;
  saveGcsKey(s->mac, s->tk);        // remember it for the next boot
  Serial.printf("Backpack WiFi: key for station %02X:%02X:%02X:%02X:%02X:%02X ready\n",
                s->mac[0], s->mac[1], s->mac[2], s->mac[3], s->mac[4], s->mac[5]);
}

static void handleEapol(const uint8_t *f, const Hdr &h, int len)
{
  const uint8_t *e = f + h.len + 8;              // EAPOL header
  int elen = len - h.len - 8;
  if (e[1] != 3 || elen < 99) return;            // EAPOL-Key
  uint16_t ki = be16(e + 5);

  // ANonce: msg1 (AP->STA, ACK, no MIC) or msg3 (AP->STA, ACK+MIC). Same value within a handshake.
  if (h.fromDS && (ki & KI_ACK) && (ki & KI_PAIRWISE)) {
    Station *s = findSta(f + 4, true);
    memcpy(s->anonce, e + 17, 32);
    s->aMs = millis();
    s->haveA = true;
    s->lastSeen = s->aMs;
    if (cfg.bp_sniff) Serial.printf("EAPOL msg%s (ANonce) for %02X:%02X:%02X:%02X:%02X:%02X\n",
                                    (ki & KI_MIC) ? "3" : "1", f[4],f[5],f[6],f[7],f[8],f[9]);
    tryDerive(s);
    return;
  }
  // SNonce + MIC: msg2 (STA->AP, MIC, no ACK, no SECURE). Keep the frame for MIC verification.
  if (h.toDS && (ki & KI_MIC) && !(ki & KI_ACK) && !(ki & KI_SECURE) && (ki & KI_PAIRWISE)) {
    Station *s = findSta(f + 10, true);
    s->lastSeen = millis();
    int eapolLen = 4 + be16(e + 2);
    if (eapolLen < 99 || eapolLen > elen || eapolLen > (int)sizeof(s->micPkt)) return;
    memcpy(s->snonce, e + 17, 32);
    memcpy(s->micPkt, e, eapolLen);
    memcpy(s->mic, e + 81, 16);
    memset(s->micPkt + 81, 0, 16);     // MIC field zeroed for verification
    s->micLen = eapolLen;
    s->keyver = ki & KI_KEYVER;
    s->sMs = millis();
    s->haveS = true;
    if (cfg.bp_sniff) Serial.printf("EAPOL msg2 (SNonce) from %02X:%02X:%02X:%02X:%02X:%02X haveA=%d pmk=%d\n",
                                    s->mac[0],s->mac[1],s->mac[2],s->mac[3],s->mac[4],s->mac[5], s->haveA, pmkReady);
    tryDerive(s);
  }
}

static void handleProtected(const uint8_t *f, const Hdr &h, int len)
{
  if (!h.fromDS || h.toDS) return;                   // only AP -> station
  Station *s = findSta(f + 4, true);
  s->lastSeen = millis();
  if (!s->keyOk) { s->noKey++; return; }
  const uint8_t *b = f + h.len;
  int blen = len - h.len;
  if (blen < 8 + 8 + 28 || !(b[3] & 0x20)) return;   // CCMP header with ExtIV
  // AAD
  uint8_t aad[32];
  int an = 0;
  aad[an++] = f[0] & 0x8F;
  uint8_t fc1 = (f[1] & ~0x38) | 0x40;
  if (h.qos) fc1 &= 0x7F;
  aad[an++] = fc1;
  memcpy(aad + an, f + 4, 18); an += 18;
  aad[an++] = f[22] & 0x0F;
  aad[an++] = 0;
  uint8_t tid = 0;
  if (h.qos) {
    tid = f[24] & 0x0F;                               // toDS&&fromDS excluded above
    aad[an++] = tid;
    aad[an++] = 0;
  }
  // nonce: priority | A2 | PN5..PN0
  uint8_t nonce[13] = {tid, f[10], f[11], f[12], f[13], f[14], f[15], b[7], b[6], b[5], b[4], b[1], b[0]};
  int clen = blen - 16;
  static uint8_t plain[600];
  mbedtls_ccm_context ccm;
  mbedtls_ccm_init(&ccm);
  bool ok = mbedtls_ccm_setkey(&ccm, MBEDTLS_CIPHER_ID_AES, s->tk, 128) == 0 &&
            mbedtls_ccm_auth_decrypt(&ccm, clen, nonce, 13, aad, an, b + 8, plain, b + 8 + clen, 8) == 0;
  mbedtls_ccm_free(&ccm);
  if (!ok) {
    s->failed++;
    // a reused (preloaded) key that never decrypts is stale: the GCS re-handshook. Drop it and
    // fall back to waiting for a fresh handshake.
    if (s->preloaded && s->decrypted == 0 && s->failed > 20) {
      s->keyOk = false;
      s->preloaded = false;
      if (cfg.bp_sniff) Serial.println("Backpack WiFi: saved key is stale, waiting for a new handshake");
    }
    return;
  }
  if (s->preloaded) { s->preloaded = false; Serial.println("Backpack WiFi: saved key confirmed, decoding GCS telemetry"); }

  // LLC/SNAP + IPv4 + UDP from the backpack
  static const uint8_t snapIp[8] = {0xAA, 0xAA, 0x03, 0x00, 0x00, 0x00, 0x08, 0x00};
  if (clen < 8 + 20 + 8 || memcmp(plain, snapIp, 8) != 0) return;
  const uint8_t *ip = plain + 8;
  if ((ip[0] >> 4) != 4 || ip[9] != 17) return;      // IPv4 / UDP
  if ((ip[6] & 0x3F) || ip[7]) return;                 // fragmented
  int ihl = (ip[0] & 0x0F) * 4;
  const uint8_t *udp = ip + ihl;
  if (udp + 8 > plain + clen) return;
  uint16_t sport = be16(udp);
  if (sport == 53 || sport == 67) return;              // backpack's DNS / DHCP server
  int plen = (int)be16(udp + 4) - 8;
  if (plen <= 0 || udp + 8 + plen > plain + clen) return;
  IPAddress src(ip[12], ip[13], ip[14], ip[15]);
  if (src != WiFi.gatewayIP()) return;                 // only the backpack itself
  s->decrypted++;
  decryptedTotal++;
  handlePacket(udp + 8, plen, 6);
}

// WiFi task context: keep it short, copy relevant frames to the queue
static void promiscCb(void *buf, wifi_promiscuous_pkt_type_t type)
{
  rawFrames++;
  if (type != WIFI_PKT_DATA || !sniffQ) return;
  const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
  int len = p->rx_ctrl.sig_len - 4;                    // strip FCS
  if (len < 24 + 8 || len > 600) return;
  const uint8_t *f = p->payload;
  uint8_t ds = f[1] & 0x03;
  // count frames to/from the backpack BSSID regardless of who the other party is
  if ((ds == 2 && macEq(f + 10, joinBssid)) || (ds == 1 && macEq(f + 4, joinBssid))) {
    bssFrames++;
    bool prot = f[1] & 0x40;
    if (!prot) { const uint8_t *b = f + 24; if (b[6] == 0x88 && b[7] == 0x8E) eapolSeen++; }
    else protSeen++;
  }
  if (ds == 2) {                                       // from AP
    if (!macEq(f + 10, joinBssid) || macEq(f + 4, ownMac) || (f[4] & 0x01)) return;
  } else if (ds == 1) {                                // to AP: only EAPOL message 2
    if (!macEq(f + 4, joinBssid) || macEq(f + 10, ownMac) || (f[1] & 0x40)) return;
  } else return;
  SniffFrame sf;
  sf.len = len;
  memcpy(sf.d, f, len);
  if (xQueueSend(sniffQ, &sf, 0) != pdTRUE) qDrops++;
}

static void sniffStart()
{
  if (!cfg.bp_sniff || sniffOn) return;
  if (!sniffQ) sniffQ = xQueueCreate(8, sizeof(SniffFrame));
  wifi_promiscuous_filter_t flt = {.filter_mask = WIFI_PROMIS_FILTER_MASK_DATA};
  esp_wifi_set_promiscuous_filter(&flt);
  esp_wifi_set_promiscuous_rx_cb(promiscCb);
  sniffOn = esp_wifi_set_promiscuous(true) == ESP_OK;
  Serial.printf("Backpack WiFi: passive decode %s\n", sniffOn ? "on" : "FAILED");
}

static void sniffStop()
{
  if (!sniffOn) return;
  esp_wifi_set_promiscuous(false);
  sniffOn = false;
}

static void sniffProcess()
{
  if (!sniffQ) return;
  static SniffFrame sf;
  for (int n = 0; n < 8 && xQueueReceive(sniffQ, &sf, 0) == pdTRUE; n++) {
    Hdr h = parseHdr(sf.d);
    if (h.len >= sf.len) continue;
    if (!(sf.d[1] & 0x40)) {
      if (isEapol(sf.d + h.len, sf.len - h.len)) handleEapol(sf.d, h, sf.len);
    } else {
      handleProtected(sf.d, h, sf.len);
    }
  }
}

//=================================================================================================
bool bpJoinActive() { return cfg.bp_join && (cfg.medium == MED_ELRS_BACKPACK || cfg.medium == MED_WIFI_UDP); }

String bpJoinStaIp() { return js == JS_CONNECTED ? WiFi.localIP().toString() : String(""); }

void bpJoinSetup()
{
  if (!bpJoinActive()) return;
  WiFi.setAutoReconnect(false);
  js = JS_IDLE;
  jsMs = 0;
  logScreenPrintln("Join backpack WiFi");
}

void bpJoinLoop()
{
  if (js == JS_OFF) return;
  uint32_t now = millis();
  bool espnowActive = lastEspnowMs && now - lastEspnowMs < 10000;   // backpack is in ESPNOW mode

  switch (js) {
    case JS_IDLE: {
      // scanning hops channels and would disturb ESPNOW; when ESPNOW data flows there is no AP anyway
      if (espnowActive || (jsMs && now - jsMs < 15000)) break;
      jsMs = now;
      // Blocking scan: the async scan fails (-2) while our own SoftAP is up on this chip.
      // This briefly pauses our AP (~1.5 s) but only while hunting for the backpack, every 15 s.
      int n = WiFi.scanNetworks(false, false, false, 150);
      int best = -1;
      for (int i = 0; i < n; i++) {
        String s = WiFi.SSID(i);
        bool match = strlen(cfg.bp_ssid) ? s == cfg.bp_ssid : s.startsWith("ExpressLRS TX Backpack");
        if (match && (best < 0 || WiFi.RSSI(i) > WiFi.RSSI(best))) best = i;
      }
      Serial.printf("Backpack WiFi: scan found %d networks, backpack %s\n", n, best >= 0 ? WiFi.SSID(best).c_str() : "(not found)");
      if (best < 0) { WiFi.scanDelete(); break; }
      strlcpy(joinSsid, WiFi.SSID(best).c_str(), sizeof(joinSsid));
      memcpy(joinBssid, WiFi.BSSID(best), 6);
      joinChannel = WiFi.channel(best);
      WiFi.scanDelete();
      js = JS_SCANNING;   // fall through to the connect setup on the next iteration
      break;
    }

    case JS_SCANNING: {   // joinSsid/joinBssid/joinChannel are set; derive the key and connect
      if (cfg.bp_sniff && strcmp(pmkSsid, joinSsid) != 0) {
        uint32_t t = millis();
        pmkReady = computePmk(cfg.bp_pass, joinSsid);
        strlcpy(pmkSsid, joinSsid, sizeof(pmkSsid));
        Serial.printf("Backpack WiFi: key material ready in %lu ms\n", (unsigned long)(millis() - t));
      }
      IPAddress ip;
      if (strlen(cfg.bp_static_ip) && ip.fromString(cfg.bp_static_ip)) {
        IPAddress gw(ip[0], ip[1], ip[2], 1);
        WiFi.config(ip, gw, IPAddress(255, 255, 255, 0), gw);
      } else {
        WiFi.config(INADDR_NONE, INADDR_NONE, INADDR_NONE);
      }
      Serial.printf("Backpack WiFi: joining \"%s\" ch %d\n", joinSsid, joinChannel);
      WiFi.begin(joinSsid, cfg.bp_pass, joinChannel, joinBssid);
      js = JS_CONNECTING;
      jsMs = now;
      break;
    }

    case JS_CONNECTING:
      if (WiFi.status() == WL_CONNECTED) {
        js = JS_CONNECTED;
        esp_wifi_get_mac(WIFI_IF_STA, ownMac);
        Serial.printf("Backpack WiFi: connected, tracker IP %s, backpack %s\n",
                      WiFi.localIP().toString().c_str(), WiFi.gatewayIP().toString().c_str());
        logScreenPrintln("Backpack WiFi ok");
        logScreenPrintln(WiFi.localIP().toString());
        sniffStart();
        loadGcsKey();   // reuse last session's GCS key for instant decode if it is still valid
      } else if (now - jsMs > 15000) {
        WiFi.disconnect(false);
        js = JS_IDLE;
        jsMs = now;
      }
      break;

    case JS_CONNECTED:
      if (WiFi.status() != WL_CONNECTED) {
        Serial.println("Backpack WiFi: lost");
        logScreenPrintln("Backpack WiFi lost");
        sniffStop();
        WiFi.disconnect(false);
        js = JS_IDLE;
        jsMs = now;
        break;
      }
      sniffProcess();
      break;

    default: break;
  }
}

static const char *bpjNames[] = {"off", "searching", "scanning", "connecting", "connected"};

void bpJoinReport()
{
  int withKey = 0;
  uint32_t dec = 0, fail = 0;
  for (auto &s : sta) { if (s.used && s.keyOk) withKey++; dec += s.decrypted; fail += s.failed; }
  Serial.printf("BPJ active=%d state=%s ssid=\"%s\" ip=%s rssi=%d sniff=%d keys=%d dec=%u micfail=%u unsup=%u fail=%u drops=%u | raw=%u bss=%u eapol=%u prot=%u\n",
                bpJoinActive(), bpjNames[js], joinSsid, bpJoinStaIp().c_str(),
                js == JS_CONNECTED ? WiFi.RSSI() : 0, sniffOn, withKey, decryptedTotal, micFail, unsupported, fail, (unsigned)qDrops,
                (unsigned)rawFrames, (unsigned)bssFrames, (unsigned)eapolSeen, (unsigned)protSeen);
}

void bpJoinStatusJson(String &out)
{
  static const char *const *names = bpjNames;
  int withKey = 0, waiting = 0;
  uint32_t failed = 0;
  for (auto &s : sta) {
    if (!s.used) continue;
    if (s.keyOk) withKey++;
    else if (s.noKey && millis() - s.lastSeen < 15000) waiting++;
    failed += s.failed;
  }
  char b[420];
  snprintf(b, sizeof(b),
           ",\"bpj\":%s,\"bpj_state\":\"%s\",\"bpj_ssid\":\"%s\",\"bpj_ip\":\"%s\",\"bpj_rssi\":%d,"
           "\"bpj_sniff\":%s,\"bpj_keys\":%d,\"bpj_nokey\":%d,\"bpj_dec\":%u,\"bpj_fail\":%u,\"bpj_micfail\":%u,"
           "\"bpj_unsup\":%u,\"bpj_drops\":%u",
           js != JS_OFF ? "true" : "false", names[js], joinSsid, bpJoinStaIp().c_str(),
           js == JS_CONNECTED ? WiFi.RSSI() : 0, sniffOn ? "true" : "false", withKey, waiting,
           decryptedTotal, failed, micFail, unsupported, (unsigned)qDrops);
  out += b;
}
