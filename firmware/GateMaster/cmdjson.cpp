#include "cmdjson.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

namespace cmdjson {
namespace {
enum VType : uint8_t { V_STR, V_NUM, V_BOOL };
struct Field { String key; VType t; String raw; String str; double num = 0; bool b = false; };
constexpr int MAX_FIELDS = 8;
constexpr size_t MAX_LEN = 512;

struct Reader {
  const char* s; size_t n; size_t i;
  String err;
  Reader(const char* str, size_t len) : s(str), n(len), i(0) {}
  void ws() { while (i < n && (s[i] == ' ' || s[i] == '\t' || s[i] == '\r' || s[i] == '\n')) i++; }
  bool fail(const char* m) { if (!err.length()) err = m; return false; }
  bool str(String& out) {                              // at the opening quote
    if (i >= n || s[i] != '"') return fail("expected a quoted name or text");
    i++;
    while (i < n && s[i] != '"') {
      char c = s[i++];
      if ((uint8_t)c < 0x20) return fail("control character in text");
      if (c == '\\') {
        if (i >= n) break;
        char e = s[i++];
        if (e == '"' || e == '\\' || e == '/') out += e;
        else if (e == 'n') out += '\n';
        else if (e == 't') out += '\t';
        else return fail("unsupported escape in text");
      } else out += c;
    }
    if (i >= n) return fail("unterminated text");
    i++;                                               // closing quote
    return true;
  }
  bool value(Field& f) {
    if (i >= n) return fail("value missing");
    size_t start = i;
    char c = s[i];
    if (c == '"') { f.t = V_STR; if (!str(f.str)) return false; }
    else if (c == '-' || (c >= '0' && c <= '9')) {
      f.t = V_NUM;
      if (s[i] == '-') i++;
      size_t d0 = i;
      while (i < n && s[i] >= '0' && s[i] <= '9') i++;
      if (i == d0) return fail("bad number");
      if (i < n && s[i] == '.') { i++; size_t f0 = i; while (i < n && s[i] >= '0' && s[i] <= '9') i++; if (i == f0) return fail("bad number"); }
      if (i < n && (s[i] == 'e' || s[i] == 'E')) return fail("numbers with exponents are not accepted");
      String t; for (size_t k = start; k < i; k++) t += s[k];
      f.num = atof(t.c_str());
    } else if (n - i >= 4 && !strncmp(s + i, "true", 4)) { f.t = V_BOOL; f.b = true; i += 4; }
    else if (n - i >= 5 && !strncmp(s + i, "false", 5)) { f.t = V_BOOL; f.b = false; i += 5; }
    else if (c == '{' || c == '[') return fail("nested objects or lists are not accepted");
    else if (n - i >= 4 && !strncmp(s + i, "null", 4)) return fail("null is not accepted");
    else return fail("bad value");
    for (size_t k = start; k < i; k++) f.raw += s[k];
    return true;
  }
};

String esc(const String& in) {
  String o = "\"";
  for (size_t k = 0; k < in.length(); k++) {
    char c = in[k];
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if (c == '\n') o += "\\n";
    else if ((uint8_t)c >= 0x20) o += c;
  }
  return o + "\"";
}

bool wholeIn(const Field& f, int lo, int hi, int& out) {
  if (f.t != V_NUM || floor(f.num) != f.num || f.num < lo || f.num > hi) return false;
  out = (int)f.num;
  return true;
}
}  // namespace

bool parse(const String& payload, Request& r, String& err) {
  r = Request();
  if (payload.length() > MAX_LEN) { err = "command too long"; return false; }
  Reader rd(payload.c_str(), payload.length());
  Field fs[MAX_FIELDS];
  int nf = 0;
  rd.ws();
  if (rd.i >= rd.n || rd.s[rd.i] != '{') { err = "not a JSON object"; return false; }
  rd.i++;
  rd.ws();
  if (rd.i < rd.n && rd.s[rd.i] == '}') rd.i++;
  else for (;;) {
    rd.ws();
    if (nf >= MAX_FIELDS) { err = "too many fields"; return false; }
    Field& f = fs[nf];
    if (!rd.str(f.key)) { err = String("not JSON: ") + rd.err; return false; }
    for (int k = 0; k < nf; k++) if (fs[k].key == f.key) { err = "field \"" + f.key + "\" given twice"; return false; }
    rd.ws();
    if (rd.i >= rd.n || rd.s[rd.i] != ':') { err = "not JSON: expected ':' after \"" + f.key + "\""; return false; }
    rd.i++;
    rd.ws();
    if (!rd.value(f)) { err = String("not JSON: ") + rd.err + " in \"" + f.key + "\""; return false; }
    nf++;
    rd.ws();
    if (rd.i < rd.n && rd.s[rd.i] == ',') { rd.i++; continue; }
    if (rd.i < rd.n && rd.s[rd.i] == '}') { rd.i++; break; }
    err = "not JSON: expected ',' or '}'";
    return false;
  }
  rd.ws();
  if (rd.i != rd.n) { err = "not JSON: text after the closing '}'"; return false; }

  // id first, so even a refusal can be matched to its request
  for (int k = 0; k < nf; k++) if (fs[k].key == "id") {
    if (fs[k].t == V_BOOL || (fs[k].t == V_STR && fs[k].str.length() > 40)) { err = "\"id\" must be text (up to 40 characters) or a number"; return false; }
    r.id = fs[k].t == V_STR ? esc(fs[k].str) : fs[k].raw;
  }
  const Field* cmd = nullptr;
  for (int k = 0; k < nf; k++) if (fs[k].key == "cmd") cmd = &fs[k];
  if (!cmd) { err = "\"cmd\" missing: use open, close, stop, release, reset or lockout"; return false; }
  if (cmd->t != V_STR) { err = "\"cmd\" must be text"; return false; }
  String c = cmd->str;
  static const char* const NAMES[] = {"open", "close", "stop", "release", "reset", "lockout"};
  bool known = false;
  for (const char* nm : NAMES) if (c == nm) known = true;
  if (!known) { err = "unknown cmd \"" + c + "\": use open, close, stop, release, reset or lockout"; return false; }
  r.name = c;

  for (int k = 0; k < nf; k++) {
    const Field& f = fs[k];
    if (f.key == "cmd" || f.key == "id") continue;
    bool allowed = (c == "open" && (f.key == "to" || f.key == "minutes")) || (c == "lockout" && f.key == "on");
    if (!allowed) {
      bool knownKey = f.key == "to" || f.key == "minutes" || f.key == "on";
      err = knownKey ? "\"" + f.key + "\" is not used with " + c : "unknown field \"" + f.key + "\"";
      return false;
    }
    if (f.key == "to" && !wholeIn(f, 1, 100, r.to)) { err = "\"to\" must be a whole number from 1 to 100 (percent open)"; return false; }
    if (f.key == "minutes" && !wholeIn(f, 1, 1440, r.minutes)) { err = "\"minutes\" must be a whole number from 1 to 1440 (24 h)"; return false; }
    if (f.key == "on") { if (f.t != V_BOOL) { err = "\"on\" must be true or false"; return false; } r.on = f.b ? 1 : 0; }
  }

  if (c == "open") {
    if (r.to > 0 && r.to < 100) { r.cmd = CMD_GOTO; r.arg = (uint16_t)r.to; r.arg2 = (uint16_t)r.minutes; }
    else if (r.minutes) { r.cmd = CMD_HOLD_ON; r.arg = (uint16_t)r.minutes; }
    else r.cmd = CMD_OPEN;
  } else if (c == "close") r.cmd = CMD_CLOSE;
  else if (c == "stop") r.cmd = CMD_STOP;
  else if (c == "release") r.cmd = CMD_HOLD_OFF;
  else if (c == "reset") r.cmd = CMD_RESET;
  else {
    if (r.on < 0) { err = "lockout needs \"on\": true or false"; return false; }
    r.cmd = r.on ? CMD_LOCKOUT_ON : CMD_LOCKOUT_OFF;
  }
  return true;
}

String result(const Request& r, bool ok, const String& text) {
  String j = "{";
  if (r.id.length()) j += "\"id\":" + r.id + ",";
  j += String("\"ok\":") + (ok ? "true" : "false");
  if (r.name.length()) j += ",\"cmd\":" + esc(r.name);
  j += String(ok ? ",\"msg\":" : ",\"error\":") + esc(text) + "}";
  return j;
}

String apiJson(const String& base) {
  String j = "{\"format\":\"GateMaster JSON commands\",\"fw\":\"" FW_VERSION "\"";
  j += ",\"cmd_topic\":" + esc(base + "/cmd") + ",\"result_topic\":" + esc(base + "/cmd/result");
  j += ",\"commands\":["
       "{\"cmd\":\"open\",\"fields\":{\"to\":\"1-100: percent open, this time only (100 or none = fully open)\","
       "\"minutes\":\"1-1440: stay open this long, then close (none = normal auto-close)\"}},"
       "{\"cmd\":\"close\",\"does\":\"closes; always ends a running open-for, even when a loop, the edge or the manual switch makes the close wait\"},{\"cmd\":\"stop\"},"
       "{\"cmd\":\"release\",\"does\":\"ends an open with minutes early; normal auto-close again\"},"
       "{\"cmd\":\"reset\",\"does\":\"Reset alarm: clears a lockout or motor fault\"},"
       "{\"cmd\":\"lockout\",\"fields\":{\"on\":\"true or false: ignore EXIT and radio\"}}]";
  j += ",\"id\":\"optional text or number, echoed in the result\"";
  j += ",\"rules\":\"strict: unknown commands or fields and out-of-range values are refused with a reason. "
       "Saved defaults (Partial open %, Open for minutes) are never changed by these commands. "
       "Hours: send minutes (2 h = 120).\"";
  j += ",\"examples\":[{\"cmd\":\"open\",\"to\":30},{\"cmd\":\"open\",\"minutes\":120},"
       "{\"cmd\":\"open\",\"to\":30,\"minutes\":60,\"id\":\"r1\"},{\"cmd\":\"lockout\",\"on\":true}]";
  j += ",\"result_examples\":[{\"id\":\"r1\",\"ok\":true,\"cmd\":\"open\",\"msg\":\"moving to 30 %, stays there 60 min (until 19:45)\"},"
       "{\"ok\":false,\"cmd\":\"close\",\"error\":\"photo-eye active\"}]}";
  return j;
}
}  // namespace cmdjson
