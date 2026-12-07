#pragma once
// StartTimer - v12.5 SCHEDULED MISSION START (2026-11-17). Header-only.
//
// The page sets a start time; the BOX counts down by itself and starts the mission at that time - also with no phone
// connected. Nothing here drives: at the start time update() returns true once, and the sketch then makes the same start
// request as the "Start mission" button (all start checks and the start orient run as usual).
//
//   CLOCK   UTC seconds. Set from the GPS (date + time of the u-blox, checked in GpsManager::utc) on every valid reading and
//           counted on with millis() in between, so a GPS dropout does not stop the countdown. No GPS time yet (indoors, just
//           switched on): the phone's clock, sent with the request, is used and shown as "phone time".
//   ZONE    The page sends the start time as UTC seconds plus the phone's offset to UTC (minutes). The offset is only used to
//           show the local time on the BOX display - no time zone or summer time rules here.
//   RULES   Set only while the mission is ready / finished, 5 s to 24 h ahead. Cancelled by: Abort, STOP (the page sends
//           both), a start by hand, manual driving. At the start time the rover must be connected and IMU + LiDAR ready;
//           if not, it keeps trying for 30 s, then gives up ("MISSED"). Not stored: after a restart no countdown is active.
//   ROUTES  /tmr/set?at=<UTC s>&tz=<min>&now=<phone UTC s>    /tmr/off    /tmr/status
// Threads: the web task only writes the request fields; everything else happens in update() (loop task). The status
// reads 32-bit values and pointers to fixed texts only.
#include <Arduino.h>
#include <ESPAsyncWebServer.h>

class StartTimer {
public:
  void begin(AsyncWebServer* server) {
    if (!server) return;
    server->on("/tmr/set", HTTP_GET, [this](AsyncWebServerRequest* q) {
      if (q->hasParam("in") || q->hasParam("hm")) {                // [v25] relative ("in" seconds) or Europe local "HH:MM" - computed on the BOX clock
        _reqIn = q->hasParam("in") ? strtoul(q->getParam("in")->value().c_str(), nullptr, 10) : 0;
        _reqHm = 0;
        if (q->hasParam("hm")) { const String v = q->getParam("hm")->value(); const int c = v.indexOf(':'); if (c > 0) _reqHm = (uint16_t)(v.substring(0, c).toInt() * 60 + v.substring(c + 1).toInt()) + 1; }
        _reqNow = q->hasParam("now") ? strtoul(q->getParam("now")->value().c_str(), nullptr, 10) : 0;
        _reqRel = true;
      } else if (q->hasParam("at")) {
        _reqAt = strtoul(q->getParam("at")->value().c_str(), nullptr, 10);
        _reqTz = q->hasParam("tz") ? (int16_t)q->getParam("tz")->value().toInt() : 0;
        _reqNow = q->hasParam("now") ? strtoul(q->getParam("now")->value().c_str(), nullptr, 10) : 0;
        _reqSet = true;
      }
      q->send(200, "application/json", "{\"ok\":true}");
    });
    server->on("/tmr/off", HTTP_GET, [this](AsyncWebServerRequest* q) { _reqOff = true; q->send(200, "application/json", "{\"ok\":true}"); });
    server->on("/tmr/status", HTTP_GET, [this](AsyncWebServerRequest* q) {
      char j[320];
      const uint32_t at = _at, n = now();
      char loc[12] = "--:--:--", atl[12] = "";
      if (_src) hms(euLocal(n), loc);
      if (at) hms(euLocal(at), atl);
      snprintf(j, sizeof(j), "{\"on\":%d,\"at\":%lu,\"now\":%lu,\"left\":%ld,\"src\":%d,\"rdy\":%d,\"why\":\"%s\",\"msg\":\"%s\",\"loc\":\"%s\",\"zone\":\"%s\",\"atl\":\"%s\",\"sats\":%d}",
               at ? 1 : 0, (unsigned long)at, (unsigned long)n, at ? (long)(int32_t)(at - n) : 0L, (int)_src, _why[0] ? 0 : 1, _why, _msg,
               loc, _src ? (euDst(n) ? "CEST" : "CET") : "", atl, (int)_sats);
      q->send(200, "application/json", j);
    });
  }

  // Every loop pass. gpsOk / gpsEpoch / gpsAgeMs: checked GPS time (UTC s) and its age. idle: mission ready or finished.
  // roverOk, sensOk: what "Start mission" needs. Returns true ONCE: start the mission now.
  bool update(bool gpsOk, uint32_t gpsEpoch, uint32_t gpsAgeMs, bool idle, bool roverOk, bool sensOk) {
    const uint32_t ms = millis();
    if (gpsOk) { _base = gpsEpoch; _baseMs = ms - gpsAgeMs; _src = 2; }
    _why = !roverOk ? "rover not connected" : (!sensOk ? "IMU / LiDAR not ready" : "");
    if (_reqOff) { _reqOff = false; if (_at) { _at = 0; _msg = "countdown aborted"; } }
    if (_reqRel) {                                                   // [v25] "in N s" / "at HH:MM Europe time" -> UTC start time
      _reqRel = false;
      if (_src != 2 && _reqNow) { _base = _reqNow; _baseMs = ms; _src = 1; }
      const uint32_t n = now();
      if (_reqIn) _reqAt = n + _reqIn;
      else if (_reqHm) {
        const uint32_t l = euLocal(n), day0 = l - l % 86400UL;
        uint32_t t = day0 + (uint32_t)(_reqHm - 1) * 60UL;
        if (t <= l + 4) t += 86400UL;                                    // that time has passed today -> tomorrow
        _reqAt = n + (t - l);
      } else _reqAt = 0;
      _reqTz = (int16_t)((euLocal(n) - n) / 60); _reqSet = _reqAt != 0;
      if (!_reqSet) _msg = "not set: give minutes / seconds or HH:MM";
    }
    if (_reqSet) {
      _reqSet = false;
      if (_src != 2 && _reqNow) { _base = _reqNow; _baseMs = ms; _src = 1; }   // no GPS time: the phone's clock
      const uint32_t n = now(), at = _reqAt;
      if (!idle) _msg = "not set: the mission is running";
      else if (!_src) _msg = "not set: the box has no clock yet";
      else if (at < n + 5) _msg = "not set: that time has passed";
      else if (at > n + 86400UL) _msg = "not set: more than 24 h ahead";
      else { _at = at; _tz = _reqTz; _endMs = 0; _msg = "start time set"; }
    }
    if (!_at) return false;
    if (!idle) { _at = 0; _msg = "countdown cancelled: started or driven by hand"; return false; }
    const uint32_t n = now();
    if (n < _at) return false;
    if (roverOk && sensOk) { _at = 0; _msg = "started by the timer"; return true; }
    if (n - _at > 30) { _at = 0; _endMs = ms ? ms : 1;   /* v14: never "| 1" (wraps "ms - _endMs") */ _msg = "start MISSED: not ready 30 s after the start time"; }
    return false;
  }

  bool armed() const { return _at != 0; }

  // Text for the BOX display (small line: 20 characters, big line: 10). false = show the normal screen.
  // Countdown 3 s, normal screen 2 s; in the last 30 s the countdown only. A missed start is shown for 60 s.
  bool screen(char* small, size_t ns, char* big, size_t nb) const {
    const uint32_t ms = millis(), at = _at;
    const bool turn = (ms / 1000) % 5 < 3;
    if (!at) {
      if (!_endMs || ms - _endMs > 60000 || !turn) return false;
      strlcpy(small, _why[0] ? _why : "start time missed", ns); strlcpy(big, "MISSED", nb);
      return true;
    }
    const int32_t left = (int32_t)(at - now());
    if (left > 30 && !turn) return false;
    if (left <= 0) { strlcpy(small, _why, ns); strlcpy(big, "NOT READY", nb); return true; }
    const uint32_t loc = (uint32_t)(((int64_t)at + (int64_t)_tz * 60) % 86400);
    snprintf(small, ns, "Start %02lu:%02lu:%02lu %s", (unsigned long)(loc / 3600), (unsigned long)(loc / 60 % 60), (unsigned long)(loc % 60), _src == 2 ? "GPS" : "PHONE");
    snprintf(big, nb, "T-%02ld:%02ld:%02ld", (long)(left / 3600), (long)(left / 60 % 60), (long)(left % 60));
    return true;
  }

private:
  uint32_t now() const { return _src ? _base + (millis() - _baseMs) / 1000 : 0; }
public:
  void setSats(int n) { _sats = (int16_t)n; }
  // [v25] Central European time from UTC: CET = UTC+1, CEST = UTC+2 from the last Sunday of March 01:00 UTC to the last Sunday
  // of October 01:00 UTC (EU rule since 1996). No phone needed: the GPS gives UTC, the box computes Berlin / Paris / Rome time.
  static void civil(uint32_t days, int& y, int& m, int& d) {         // days since 1970-01-01 -> date (H. Hinnant)
    const int32_t z = (int32_t)days + 719468; const int32_t era = z / 146097; const uint32_t doe = z - era * 146097;
    const uint32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365; const uint32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const uint32_t mp = (5 * doy + 2) / 153; d = doy - (153 * mp + 2) / 5 + 1; m = mp < 10 ? mp + 3 : mp - 9; y = yoe + era * 400 + (m <= 2);
  }
  static uint32_t daysOf(int y, int m, int d) {
    y -= m <= 2; const int32_t era = y / 400; const uint32_t yoe = y - era * 400;
    const uint32_t doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1; const uint32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
  }
  static uint32_t lastSunday(int y, int m) {                         // day number of the last Sunday of month m (31 days: March, October)
    const uint32_t d31 = daysOf(y, m, 31); const uint32_t wd = (d31 + 4) % 7;   // 1970-01-01 was a Thursday (4); 0 = Sunday
    return d31 - wd;
  }
  static bool euDst(uint32_t utc) {
    int y, m, d; civil(utc / 86400UL, y, m, d);
    const uint32_t a = lastSunday(y, 3) * 86400UL + 3600UL, b = lastSunday(y, 10) * 86400UL + 3600UL;
    return utc >= a && utc < b;
  }
  static uint32_t euLocal(uint32_t utc) { return utc + (euDst(utc) ? 7200UL : 3600UL); }
  static void hms(uint32_t t, char* o) { t %= 86400UL; snprintf(o, 12, "%02lu:%02lu:%02lu", (unsigned long)(t / 3600), (unsigned long)(t / 60 % 60), (unsigned long)(t % 60)); }
private:

  volatile uint32_t _reqIn = 0; volatile uint16_t _reqHm = 0; volatile bool _reqRel = false; int16_t _sats = 0;
  volatile uint32_t _reqAt = 0, _reqNow = 0; volatile int16_t _reqTz = 0; volatile bool _reqSet = false, _reqOff = false;
  volatile uint32_t _at = 0, _base = 0, _baseMs = 0;   // start time (UTC s, 0 = none); clock = _base at millis() _baseMs
  volatile uint8_t _src = 0;                           // clock source: 0 none, 1 phone, 2 GPS
  int16_t _tz = 0; uint32_t _endMs = 0;
  const char* volatile _why = "";                      // why it could not start now ("" = ready)
  const char* volatile _msg = "";                      // last result, for the page
};
