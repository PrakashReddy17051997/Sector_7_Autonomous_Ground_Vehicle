#include "LandmarkLeg.h"

using LineFeat::wrap180;

const char* LandmarkLeg::typeName() const {
  static const char* kNames[] = {"hold", "anchor", "side PID", "edge", "?", "?", "stop wall"};
  if (!_ph || _p >= _n) return "end";
  const uint8_t t = _ph[_p].type;
  return t <= STOP ? kNames[t] : "?";
}

LineFeat::Line LandmarkLeg::_line(const uint16_t* scan, float footExp, float dMin, float dMax, float minLen) const {
  LineFeat::Cfg c;
  c.centerDeg = footExp;
  c.halfDeg = 45;
  c.footExp = footExp;
  c.footTol = 30;                  // rover heading error + line course; the course check is below
  c.rMin = fmaxf(0.3f, dMin * 0.9f);
  c.rMax = fminf(11.0f, dMax * 1.45f + 0.5f);   // the sector edges are ~1.4 x farther than d
  c.minLen = minLen;
  LineFeat::Line L = LineFeat::extract(scan, c);
  if (L.ok && (L.d < dMin || L.d > dMax)) L.ok = false;
  return L;
}

// PID on the distance error -> turn (deg). D on the measured distance (no kick when dRef is latched),
// integral only while not saturated (anti-windup) and limited so that ki * I <= sat.
float LandmarkLeg::_pid(float e, float dt, float sat, const LmkPhase& P) {
  float de = 0;
  if (_dPrev >= 0 && dt > 0.05f && dt < 1.0f) de = (_lastD - _dPrev) / dt;
  _deF = 0.7f * _deF + 0.3f * de;
  const float u = P.kp * e + P.ki * _I + P.kd * _deF;
  if (fabsf(u) < sat || (e > 0) != (_I > 0)) _I += e * dt;
  if (P.ki > 0) _I = _clamp(_I, -sat / P.ki, sat / P.ki);
  return _clamp(u, -sat, sat);
}

LandmarkLeg::Out LandmarkLeg::step(const uint16_t* scan, float ry, float ref, float s, float dt, bool tilted, bool rolled) {
  Out o;
  o.yawDes = ref;
  if (!_ph || _done) { o.done = true; o.why = "done"; return o; }

  // ---- phase change by distance
  while (_p < _n && s >= _ph[_p].sTo) { _p++; _resetPhase(); }
  if (_p >= _n) { _done = true; o.done = true; o.why = "distance end"; return o; }
  const LmkPhase& P = _ph[_p];
  if (s < P.sFrom || P.type == HOLD) { _dPrev = -1; o.hold = true; o.why = "hold"; return o; }
  const bool aheadBehind = P.type == ANCHOR || P.type == STOP;
  if (rolled || (tilted && aheadBehind)) { _dPrev = -1; _gap(o, ref, dt); o.why = rolled ? "side slope: hold" : "on slope: hold"; return o; }

  const LineFeat::Line L = _line(scan, P.footExp, P.dMin, P.dMax, P.minLen);
  // course the line stands for, and is it parallel to the leg course? (a bike rack is not)
  const float lineYaw = wrap180(ry - wrap180(P.footExp - L.foot));
  const float refLine = wrap180(ref + P.lineOff);          // where the line runs when on course
  const float para = P.paraDeg + ((P.type == ANCHOR || P.type == STOP) ? 0.0f : sideParaExtraDeg);
  const bool ok = L.ok && fabsf(wrap180(lineYaw - refLine)) <= para;
  const float courseFromLine = wrap180(lineYaw - P.lineOff);  // the leg course as this line sees it
  const float sideSign = P.footExp > 0 ? 1.0f : -1.0f;   // + yaw = towards a LEFT line
  if (ok) _lastD = L.d;

  switch (P.type) {
    case ANCHOR:
      if (ok) { o.line = true; o.dOff = P.anchorGain * wrap180(refLine - lineYaw); o.why = "anchor"; }
      else o.why = "anchor: no line";
      return o;

    case SIDE: case EDGE: {
      // a reading far off the latched distance is the recess / a gap, not the line to steer on
      const bool steerOk = ok && !(_latch > 0 && fabsf(L.d - _latch) > 0.6f * (P.a > 0 ? P.a : 1.0f) + 0.2f);
      if (!steerOk) { _dPrev = -1; _gap(o, ref, dt); if (!o.why[0]) o.why = "no line: hold"; return o; }
      if (_latch < 0) _latch = L.d;
      const float dSet = (P.type == SIDE && P.dRef > 0) ? P.dRef : (P.dRef > 0 ? P.dRef : _latch);
      const float e = L.d - dSet;
      _turn = _pid(e, dt, P.satDeg, P);
      _dPrev = L.d;
      _lastE = e;
      o.yawDes = wrap180(courseFromLine + sideSign * _turn);
      o.line = true;
      _onHit(o, ref);
      if (P.anchorGain > 0) o.dOff = P.anchorGain * wrap180(refLine - lineYaw);
      if (!o.why[0]) o.why = P.type == SIDE ? "side PID" : "edge keep";
      return o;
    }

    case STOP: {
      // crowd rule: long + straight + 3 of 5 scans + fixed in space (d + s constant)
      _hit = (uint8_t)(((_hit << 1) | (ok ? 1 : 0)) & 31);
      if (ok) { _w[_wN % 5] = L.d + s; _wN++; }
      uint8_t k = 0; for (uint8_t b = 0; b < 5; b++) k += (_hit >> b) & 1;
      bool fixed = false;
      if (_wN >= 3) {
        const uint8_t m = _wN < 5 ? _wN : 5;
        float lo = 1e9f, hi = -1e9f;
        for (uint8_t q = 0; q < m; q++) { lo = fminf(lo, _w[q]); hi = fmaxf(hi, _w[q]); }
        fixed = hi - lo < 0.4f;
      }
      if (k >= 3 && fixed) {
        o.line = ok;
        if (ok) {
          o.yawDes = courseFromLine;          // the course as the wall ahead sees it
          _onHit(o, ref);
          if (P.anchorGain > 0) o.dOff = P.anchorGain * wrap180(refLine - lineYaw);
          if (L.d <= P.dRef) { _done = true; o.done = true; o.why = "end wall reached"; return o; }
        }
        if (!ok) _gap(o, ref, dt);
        o.why = "end wall confirmed";
      } else {
        _gap(o, ref, dt);
        o.why = ok ? "end wall?" : "looking for end wall";
      }
      return o;
    }
  }
  return o;
}
