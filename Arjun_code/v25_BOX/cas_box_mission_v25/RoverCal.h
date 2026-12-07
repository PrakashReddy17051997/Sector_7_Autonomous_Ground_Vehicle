#pragma once
// [v25] RoverCal - self-calibration kept in the ESP32 flash (Preferences, namespace "rovercal"), one firmware for any rover.
//   FIRST RUN on a box (no valid record): the mission runs on the compile defaults; during LEG 1 (corridor, before Open Sea)
//   the firmware already learns the straight-drive wheel trim (DriveStraight) and the LiDAR crab angle against the corridor
//   wall (_crabEst). When leg 1 ends with enough good data (>= minDriveS straight driving, >= minCrabN crab samples, values
//   inside the limits) the record is written ONCE: trim, crab, start pitch (level offset), date (ms since boot + run count).
//   LATER RUNS: setup() loads it -> DriveStraight starts with that trim, the crab prior = stored crab; learning still runs
//   on top (small ground differences). Drift check: |learned on top| > driftTrim at the end of leg 1 -> "recalibrate" flag;
//   the next leg-1 end then overwrites the record. /cal page: GET shows the record, ?reset=1 erases it (recalibrate).
//   Record: version + crc8; a bad crc / version = no record. Keyed by this box's MAC (box = rover pairing).
#ifndef HOST_BUILD
#include <Arduino.h>
#endif
#ifndef HOST_BUILD
#include <Preferences.h>
#include <WiFi.h>
#endif
struct RoverCalRec { uint8_t ver = 0; float trim = 0, crab = 0, pitch0 = 0; uint32_t runs = 0; uint8_t crc = 0; };
class RoverCal {
public:
  static const uint8_t kVer = 1;
  float minDriveS = 20.0f, driftTrim = 0.15f, maxTrim = 0.6f, maxCrab = 12.0f; int minCrabN = 10;
  bool valid() const { return _ok; }
  const RoverCalRec& rec() const { return _r; }
  bool wantRecal() const { return _recal; }
  static uint8_t crc(const RoverCalRec& r) { const uint8_t* p = (const uint8_t*)&r; uint8_t c = 0x5A; for (size_t i = 0; i < offsetof(RoverCalRec, crc); i++) c = (uint8_t)((c << 1) ^ p[i] ^ (c >> 7 ? 0x07 : 0)); return c; }
  void begin() {
#ifndef HOST_BUILD
    _key = "c" + WiFi.macAddress().substring(9); _key.replace(":", "");
    Preferences p; p.begin("rovercal", true); RoverCalRec r; const size_t n = p.getBytes(_key.c_str(), &r, sizeof(r)); p.end();
    _ok = n == sizeof(r) && r.ver == kVer && r.crc == crc(r) && fabsf(r.trim) <= maxTrim && fabsf(r.crab) <= maxCrab;
    if (_ok) _r = r;
    Serial.printf("[cal] %s %s trim %+.3f crab %+.1f pitch0 %+.1f runs %lu\n", _key.c_str(), _ok ? "loaded" : "none -> calibrating on leg 1", _r.trim, _r.crab, _r.pitch0, (unsigned long)_r.runs);
#endif
  }
  // end of leg 1: returns true when a record was written
  bool leg1End(float totalTrim, float learnedOnTop, float crab, int crabN, float driveS, float pitch0) {
    if (_done) return false; _done = true;
    if (_ok && fabsf(learnedOnTop) > driftTrim) { _recal = true; Serial.printf("[cal] drift: learned %+.3f on top of the record -> recalibrating\n", learnedOnTop); }
    if (_ok && !_recal) { _r.runs++; _save(); return false; }
    if (driveS < minDriveS || crabN < minCrabN || fabsf(totalTrim) > maxTrim || fabsf(crab) > maxCrab) { Serial.printf("[cal] not enough leg-1 data (%.0f s, %d crab) - next run\n", driveS, crabN); return false; }
    _r.ver = kVer; _r.trim = totalTrim; _r.crab = crab; _r.pitch0 = pitch0; _r.runs = _ok ? _r.runs + 1 : 1; _ok = true; _recal = false; _save();
    Serial.printf("[cal] SAVED trim %+.3f crab %+.1f pitch0 %+.1f\n", _r.trim, _r.crab, _r.pitch0); return true;
  }
  void reset() {
#ifndef HOST_BUILD
    Preferences p; p.begin("rovercal", false); p.remove(_key.c_str()); p.end();
#endif
    _ok = false; _r = RoverCalRec(); _done = false; _recal = false;
  }
  String json() const { char b[160]; snprintf(b, sizeof(b), "{\"calibrated\":%s,\"id\":\"%s\",\"trim\":%.3f,\"crab\":%.1f,\"pitch0\":%.1f,\"runs\":%lu,\"recal\":%s}",
    _ok ? "true" : "false", _key.c_str(), _r.trim, _r.crab, _r.pitch0, (unsigned long)_r.runs, _recal ? "true" : "false"); return String(b); }
private:
  void _save() {
    _r.crc = crc(_r);
#ifndef HOST_BUILD
    Preferences p; p.begin("rovercal", false); p.putBytes(_key.c_str(), &_r, sizeof(_r)); p.end();
#endif
  }
  RoverCalRec _r; bool _ok = false, _done = false, _recal = false; String _key = "host";
};
