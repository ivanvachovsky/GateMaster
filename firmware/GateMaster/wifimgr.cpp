#include "wifimgr.h"
#include "params.h"
#include "config.h"
#include "eventlog.h"
#include <WiFi.h>
#include <ESPmDNS.h>
#include <DNSServer.h>
#include <time.h>
#include <algorithm>

namespace wifimgr {
static DNSServer dns;
static bool ap = false, everConnected = false, wasConnected = false, mdnsUp = false, sntpUp = false;
static uint32_t apSince = 0, connectedSince = 0, bootAt = 0, lostSince = 0;

static constexpr uint32_t AP_AFTER_MS = 60000;               // not joined within 60 s of boot -> setup AP
static constexpr uint32_t AP_AFTER_LOST_MS = 5UL * 60 * 1000; // home Wi-Fi gone for 5 min -> setup AP again
static constexpr uint32_t AP_CLOSE_MS = 30000;               // joined: the setup AP closes 30 s later
static constexpr uint32_t TRY_TIMEOUT_MS = 20000;            // one join attempt
static constexpr uint32_t RETRY_MS = 10000;                  // pause between attempts
static constexpr uint32_t RETRY_SETUP_MS = 30000;            // ... while a phone is on the setup network: every
                                                             // attempt makes the setup network change channel
static constexpr uint32_t RELOG_MS = 10UL * 60 * 1000;       // the same failure is logged again at most every 10 min

// ------------------------------------------------------------------ joining the home network
enum Conn : uint8_t { C_IDLE, C_TRYING, C_WAIT, C_UP };
static Conn conn = C_IDLE;
static uint32_t tryAt = 0, nextTryAt = 0, tries = 0, loggedAt = 0;
static uint8_t loggedReason = 0;
static String lastError;                                     // plain reason of the last failed attempt
static volatile bool evDisc = false;                         // set by the core's Wi-Fi event task
static volatile uint8_t evReason = 0;

static bool due(uint32_t at) { return (int32_t)(millis() - at) >= 0; }

static const char* reasonText(uint8_t r) {
  switch (r) {
    case 0: return "no answer (timed out)";
    case WIFI_REASON_NO_AP_FOUND: return "network not found";
    case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
    case WIFI_REASON_HANDSHAKE_TIMEOUT: return "wrong password?";
    case WIFI_REASON_AUTH_FAIL: return "rejected - wrong password?";
    case WIFI_REASON_AUTH_EXPIRE: return "no answer - weak signal?";
    case WIFI_REASON_BEACON_TIMEOUT: return "signal lost";
    case WIFI_REASON_ASSOC_FAIL:
    case WIFI_REASON_ASSOC_TOOMANY:
    case WIFI_REASON_NOT_AUTHED:
    case WIFI_REASON_NOT_ASSOCED: return "refused by the access point";
    case WIFI_REASON_AUTH_LEAVE: return "dropped by the access point";
    default: {
      static char b[16];
      snprintf(b, sizeof b, "error %u", (unsigned)r);
      return b;
    }
  }
}

static void onDisconnect(arduino_event_id_t, arduino_event_info_t info) {
  uint8_t r = info.wifi_sta_disconnected.reason;
  if (r == WIFI_REASON_ASSOC_LEAVE) return;                  // our own disconnect()
  evReason = r ? r : (uint8_t)WIFI_REASON_UNSPECIFIED;
  evDisc = true;
}

static void startTry() {
  const DeviceCfg& d = dev::cfg();
  if (!d.wifiSsid.length()) { conn = C_IDLE; return; }
  WiFi.disconnect(false, false);                             // drop a half-finished attempt
  WiFi.mode(ap ? WIFI_AP_STA : WIFI_STA);
  evDisc = false;
  WiFi.begin(d.wifiSsid.c_str(), d.wifiPass.c_str());
  conn = C_TRYING; tryAt = millis(); tries++;
}

static void tryFailed(uint8_t r) {
  WiFi.disconnect(false, false);                             // radio free for a scan until the next attempt
  lastError = reasonText(r);
  bool phoneOnSetup = ap && WiFi.softAPgetStationNum() > 0;
  conn = C_WAIT;
  nextTryAt = millis() + (phoneOnSetup ? RETRY_SETUP_MS : RETRY_MS);
  if (r != loggedReason || millis() - loggedAt > RELOG_MS) {
    eventlog::add("Wi-Fi: %s not joined: %s (try %lu)", dev::cfg().wifiSsid.c_str(), lastError.c_str(), (unsigned long)tries);
    loggedReason = r; loggedAt = millis();
  }
}

// ------------------------------------------------------------------ setup access point
static void startAp() {
  if (ap) return;
  String name = "GateMaster-" + dev::chipId();
  WiFi.mode(WIFI_AP_STA);                                    // station side stays on: scans and joining need it
  WiFi.softAP(name.c_str());                                 // open: the setup page only takes Wi-Fi details
  dns.start(53, "*", WiFi.softAPIP());                       // phones show the setup page by themselves
  ap = true; apSince = millis();
  eventlog::add("setup network %s open at %s", name.c_str(), WiFi.softAPIP().toString().c_str());
}

static void stopAp() {
  if (!ap) return;
  dns.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  ap = false;
  eventlog::add("setup network closed");
}

// ------------------------------------------------------------------ scan
static ScanState sState = SCAN_NONE;
static std::vector<Net> nets;
static uint32_t scanBegan = 0, kickAt = 0, scanDoneAt = 0;
static uint8_t kicks = 0;
static bool kicked = false, resumeAfterScan = false;
static constexpr uint32_t SCAN_MAX_MS = 20000;

static void scanFinish(ScanState s) {
  sState = s; scanDoneAt = millis();
  WiFi.scanDelete();
  if (resumeAfterScan && !connected() && dev::cfg().wifiSsid.length()) { conn = C_WAIT; nextTryAt = millis() + 1000; }
  resumeAfterScan = false;
}

static void scanLoop() {
  if (sState != SCAN_RUNNING) return;
  if (millis() - scanBegan > SCAN_MAX_MS) { eventlog::add("Wi-Fi scan failed (timed out)"); scanFinish(SCAN_FAILED); return; }
  if (!kicked) {
    if (!due(kickAt)) return;
    int16_t r = WiFi.scanNetworks(true, false, false, 300);  // async; the core turns the station side on
    kicks++;
    if (r == WIFI_SCAN_RUNNING || r >= 0) { kicked = true; return; }
    if (kicks >= 3) { eventlog::add("Wi-Fi scan failed (radio busy)"); scanFinish(SCAN_FAILED); return; }
    kickAt = millis() + 700;
    return;
  }
  // The core reports "failed" 6 s after the start (20 x 300 ms), but while the board is connected a scan
  // also serves the home channel and takes longer. The radio still finishes it and the result then shows
  // up here, so keep waiting for it (up to SCAN_MAX_MS) instead of starting over.
  int16_t n = WiFi.scanComplete();
  if (n < 0) return;
  nets.clear();
  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    if (!s.length()) continue;                               // hidden network
    int r = WiFi.RSSI(i);
    bool open = WiFi.encryptionType(i) == WIFI_AUTH_OPEN;
    auto it = std::find_if(nets.begin(), nets.end(), [&](const Net& x) { return x.ssid == s; });
    if (it == nets.end()) nets.push_back({s, r, open});
    else if (r > it->rssi) { it->rssi = r; it->open = open; }   // several access points, one name: keep the strongest
  }
  std::sort(nets.begin(), nets.end(), [](const Net& a, const Net& b) { return a.rssi > b.rssi; });
  if (nets.size() > 30) nets.resize(30);
  eventlog::add("Wi-Fi scan: %u networks found (%.1f s)", (unsigned)nets.size(), (millis() - scanBegan) / 1000.0);
  scanFinish(SCAN_DONE);
}

void scanStart() {
  if (sState == SCAN_RUNNING) return;
  bool waitRadio = false;
  if (!connected() && dev::cfg().wifiSsid.length()) {        // a join attempt keeps the radio busy: pause them
    if (conn == C_TRYING) { WiFi.disconnect(false, false); waitRadio = true; }
    conn = C_WAIT;
    resumeAfterScan = true;
  }
  sState = SCAN_RUNNING; scanBegan = millis(); kicks = 0; kicked = false;
  kickAt = millis() + (waitRadio ? 300 : 0);
  scanLoop();
}

ScanState scanState() { return sState; }
const std::vector<Net>& scanResults() { return nets; }

static String jq(const String& s) {
  String o = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((uint8_t)c >= 0x20) o += c;
  }
  return o + "\"";
}

String scanJson() {
  const char* st = sState == SCAN_RUNNING ? "scanning" : sState == SCAN_DONE ? "done" : sState == SCAN_FAILED ? "failed" : "none";
  String j = String("{\"state\":\"") + st + "\"";
  if (sState == SCAN_DONE) {
    j += ",\"age\":" + String((millis() - scanDoneAt) / 1000) + ",\"networks\":[";
    for (size_t i = 0; i < nets.size(); i++) {
      if (i) j += ",";
      j += "{\"ssid\":" + jq(nets[i].ssid) + ",\"rssi\":" + String(nets[i].rssi) + ",\"open\":" + (nets[i].open ? "true" : "false") + "}";
    }
    j += "]";
  }
  return j + "}";
}

ScanState scanBlocking(uint32_t timeoutMs) {
  scanStart();
  uint32_t t0 = millis();
  while (sState == SCAN_RUNNING && millis() - t0 < timeoutMs) { scanLoop(); delay(20); }
  return sState;
}

// ------------------------------------------------------------------ main
void begin() {
  bootAt = millis();
  WiFi.persistent(false);                                    // our own NVS keeps the credentials
  WiFi.setHostname(dev::hostName().c_str());
  WiFi.setAutoReconnect(false);                              // attempts are made here (see wifimgr.h)
  WiFi.onEvent(onDisconnect, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.mode(WIFI_STA);
  if (dev::cfg().wifiSsid.length()) {
    eventlog::add("Wi-Fi: trying %s", dev::cfg().wifiSsid.c_str());
    startTry();
  } else startAp();
}

static void connLoop() {
  bool c = WiFi.status() == WL_CONNECTED;
  bool disc = evDisc;
  uint8_t reason = evReason;
  evDisc = false;

  if (c && !wasConnected) {
    connectedSince = millis();
    everConnected = true;
    conn = C_UP; tries = 0; lastError = ""; loggedReason = 0; lostSince = 0;
    eventlog::add("Wi-Fi connected to %s (%d dBm), IP %s", WiFi.SSID().c_str(), WiFi.RSSI(), WiFi.localIP().toString().c_str());
    if (!mdnsUp) {
      mdnsUp = MDNS.begin(dev::hostName().c_str());
      if (mdnsUp) {
        MDNS.addService("http", "tcp", 80);
        MDNS.addServiceTxt("http", "tcp", "name", dev::cfg().name.c_str());
        MDNS.addServiceTxt("http", "tcp", "fw", FW_VERSION);
      }
    }
    if (!sntpUp) { configTzTime(dev::cfg().tz.c_str(), "pool.ntp.org", "time.google.com", "time.nist.gov"); sntpUp = true; }
  }
  if (!c && wasConnected && conn == C_UP) {                  // lost (not left on purpose for new settings)
    eventlog::add("Wi-Fi lost: %s", disc ? reasonText(reason) : "disconnected");
    lostSince = millis();
    conn = C_WAIT; nextTryAt = millis() + 1000;
  }
  wasConnected = c;
  if (c && conn != C_UP) { conn = C_UP; lastError = ""; }  // re-joined without a visible drop (new settings)

  if (conn == C_TRYING && !c) {
    if (disc) tryFailed(reason);
    else if (millis() - tryAt > TRY_TIMEOUT_MS) tryFailed(0);
  }
  if (conn == C_WAIT && sState != SCAN_RUNNING && due(nextTryAt)) startTry();
}

void loop() {
  scanLoop();
  connLoop();
  bool c = connected();
  // setup AP: no Wi-Fi saved; not joined within 60 s of boot (e.g. wrong password); or home Wi-Fi gone 5 min.
  // It stays open until the board is on the home network.
  bool want = !dev::cfg().wifiSsid.length() ||
              (!c && ((!everConnected && millis() - bootAt > AP_AFTER_MS) ||
                      (everConnected && lostSince && millis() - lostSince > AP_AFTER_LOST_MS)));
  if (!ap && want) startAp();
  if (ap) {
    dns.processNextRequest();
    if (c && millis() - connectedSince > AP_CLOSE_MS) stopAp();   // joined the home network
  }
}

bool connected() { return WiFi.status() == WL_CONNECTED; }
bool apActive() { return ap; }
String ip() { return connected() ? WiFi.localIP().toString() : ap ? WiFi.softAPIP().toString() : String("0.0.0.0"); }
String ssid() { return connected() ? WiFi.SSID() : String(""); }
int rssi() { return connected() ? WiFi.RSSI() : 0; }
String mac() { return WiFi.macAddress(); }
bool timeValid() { return time(nullptr) > 1700000000; }

String stateJson() {
  bool c = connected();
  const char* st = c ? "connected" : sState == SCAN_RUNNING ? "scanning" : conn == C_TRYING ? "trying" : conn == C_WAIT ? "waiting" : "idle";
  String j = "{\"ssid\":" + jq(dev::cfg().wifiSsid) + ",\"connected\":" + (c ? "true" : "false") + ",\"state\":\"" + st + "\"";
  j += ",\"ip\":\"" + (c ? WiFi.localIP().toString() : String("")) + "\",\"rssi\":" + String(c ? WiFi.RSSI() : 0);
  j += ",\"error\":" + jq(lastError) + ",\"tries\":" + String(tries);
  int closeIn = -1;                                          // seconds until the setup network closes
  if (ap && c) {
    uint32_t since = (uint32_t)(millis() - connectedSince);
    closeIn = since >= AP_CLOSE_MS ? 0 : (int)((AP_CLOSE_MS - since) / 1000);
  }
  j += ",\"host\":" + jq(dev::hostName()) + ",\"apCloseIn\":" + String(closeIn) + "}";
  return j;
}

// Improv (USB): try these details now; saved only when they work
bool connectNow(const String& s, const String& p, uint32_t timeoutMs) {
  eventlog::add("Wi-Fi: trying %s (USB)", s.c_str());
  uint32_t t0 = millis();
  while (sState == SCAN_RUNNING && millis() - t0 < 8000) { scanLoop(); delay(20); }
  t0 = millis();
  uint8_t r = 0;
  if (connected()) lostSince = millis();                     // leaving the network: setup AP after 5 min if no luck
  WiFi.disconnect(false, false);
  for (int i = 0; i < 20 && WiFi.status() == WL_CONNECTED; i++) delay(50);   // really off the old network first
  WiFi.mode(ap ? WIFI_AP_STA : WIFI_STA);
  evDisc = false;
  WiFi.begin(s.c_str(), p.c_str());
  conn = C_TRYING; tryAt = millis();
  while (millis() - t0 < timeoutMs) {
    if (WiFi.status() == WL_CONNECTED && WiFi.SSID() == s) {
      DeviceCfg& d = dev::cfg();
      d.wifiSsid = s; d.wifiPass = p; dev::save();
      wasConnected = false;                                  // log "connected" even when it moved from another network
      loop();
      return true;
    }
    if (evDisc) {                                            // failed: try again while time is left
      evDisc = false; r = evReason;
      if (millis() - t0 + 5000 < timeoutMs) { delay(500); WiFi.begin(s.c_str(), p.c_str()); tryAt = millis(); }
    }
    delay(100);
  }
  eventlog::add("Wi-Fi: %s not joined: %s (USB)", s.c_str(), reasonText(r));
  WiFi.disconnect(false, false);
  conn = C_WAIT; nextTryAt = millis() + 500;                 // back to the saved network, if any
  return false;
}

void reconnect(const char* why) {
  tries = 0; loggedReason = 0; lastError = "";
  if (!dev::cfg().wifiSsid.length()) return;
  if (connected()) lostSince = millis();                     // leaving the network: setup AP after 5 min if no luck
  eventlog::add("Wi-Fi: trying %s (%s)", dev::cfg().wifiSsid.c_str(), why);
  if (sState == SCAN_RUNNING) { conn = C_WAIT; resumeAfterScan = true; nextTryAt = millis(); return; }   // right after the scan
  startTry();
}
}  // namespace wifimgr
