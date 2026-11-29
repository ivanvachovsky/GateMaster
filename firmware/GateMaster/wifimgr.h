// Wi-Fi station, setup access point (fallback), mDNS name gatemaster-xxxx.local, SNTP time.
// (Not called wifi.h: that would clash with the core's WiFi.h on Windows and macOS.)
//
// Reconnecting is done here, not by the core: the core's auto-reconnect retries "network not found"
// back to back (the radio is then never free for a scan) and gives up for good after some failures
// such as a rejected password. Here every attempt is timed, its result is logged with a plain reason,
// and a scan pauses the attempts so it can run.
#pragma once
#include <Arduino.h>
#include <vector>

namespace wifimgr {
struct Net { String ssid; int rssi; bool open; };
enum ScanState : uint8_t { SCAN_NONE, SCAN_RUNNING, SCAN_DONE, SCAN_FAILED };

void begin();
void loop();
bool connected();
bool apActive();
String ip();                         // station IP, or the setup AP's IP
String ssid();
int rssi();
String mac();
bool connectNow(const String& ssid, const String& pass, uint32_t timeoutMs);   // Improv: try, save on success
void reconnect(const char* why);     // after the Wi-Fi settings changed: try the saved network now
bool timeValid();
String stateJson();                  // {"ssid","connected","state","ip","rssi","error","tries"} for the setup page

// scan: start, then poll scanState(); networks are merged by name (strongest kept), strongest first
void scanStart();
ScanState scanState();
const std::vector<Net>& scanResults();
String scanJson();                   // {"state":"scanning|done|failed|none","networks":[...]}
ScanState scanBlocking(uint32_t timeoutMs);   // Improv: start and wait
}
