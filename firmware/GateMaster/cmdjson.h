// GateMaster JSON commands, received on <base>/cmd (MQTT). Strict: an unknown command or field, a wrong
// type or a value out of range is refused with a reason - never guessed. The plain-text commands
// ("open", "close", "stop", ...) keep working next to it.
//
//   {"cmd":"open"}                          open fully
//   {"cmd":"open","to":30}                  move to 30 % this once (either direction; 100 = fully open)
//   {"cmd":"open","minutes":120}            open fully and stay open 120 min, then close
//   {"cmd":"open","to":30,"minutes":60}     move to 30 % and stay there 60 min
//   {"cmd":"close"}  {"cmd":"stop"}  {"cmd":"reset"}
//   {"cmd":"release"}                       end an "open for" early (normal auto-close again)
//   {"cmd":"lockout","on":true}             Lock out on / off
//   "id": any string or number, echoed in the result on <base>/cmd/result
#pragma once
#include <Arduino.h>
#include "gate.h"

namespace cmdjson {
struct Request {
  String name;          // "open", "close", ... ("" until known)
  Cmd cmd = CMD_NONE;   // what is sent to the gate
  uint16_t arg = 0, arg2 = 0;
  int to = -1;          // as given, -1 = not given
  int minutes = 0;      // as given, 0 = not given
  int on = -1;          // lockout: 1 / 0, -1 = not given
  String id;            // the raw JSON value of "id", "" = none
};
bool parse(const String& payload, Request& r, String& err);
String result(const Request& r, bool ok, const String& text);   // {"id":..,"ok":true,"msg":..} or "error"
String apiJson(const String& base);                              // published retained on <base>/api
}
