#pragma once
#ifndef V236_NO_RATIO_CAP
#define V236_NO_RATIO_CAP 1   // [v23.6] user 05.12.: no 0.8 split cap - only a true arc (same sign, inner >= 0.05)
#endif
#ifndef V236_SHAPER
#define V236_SHAPER 1         // [v23.6] Prakash MotorShaper turn slew: wUp 0.35/s; turn-mode wheel rise 1.0/s (was 0 -> 0.5 in 0.1 s)
#endif
#if V236_NO_RATIO_CAP
#define GD_SPLIT 1.0f
#define GD_WMAX(v) fmaxf(0.0f, (v) - 0.05f)   // inner wheel >= 0.05 always (also before the pole)
#else
#define GD_SPLIT 0.8f
#define GD_WMAX(v) (0.8f * (v))
#endif
// GentleDrive - the LAST stage before rover.setDrive(): every change of the wheel commands is gradual
// (gearbox rule of the team, 2026-11-06). Works on speed v = (l + r) / 2 and turn w = (r - l) / 2.
//
//   speed up     from standstill: first step vStart (0.05), then linear to the target in riseS (2.5 s)
//   slow down    normal: vSoft per second (0.25 -> 0 in ~0.8 s)
//                emergency (obstacle very close, tilt): vHard per second (0.25 -> 0 in ~0.3 s) -
//                faster, but still a ramp, NEVER a jump to 0
//   reverse      always passes through 0 first
//   turn         rises wUp per second (0 -> 0.50 in ~0.6 s: the rover only turns at full pivot),
//                falls wDown per second
//
//   TURN MODE (wheels = true, 07.11. campus_2): each wheel ramped ON ITS OWN - up wheelUp per second (0 -> 0.50 in
//                0.25 s: the rover only turns with a quick full-power push), down wheelDown per second, through 0 on a
//                change of direction. Without it a swing turn (0.50 / 0) came out as 0.42 / -0.07 (the v/w split mixed
//                the wheels) and a pivot needed 0.6 s to reach full power.
//
//   gentle.apply(l, r, emergency, wheels);   // l / r in: target, out: what may go to the rover now
#include "BuildConfig.h"   // [v23.1] build switches from ONE place (see BuildConfig.h)
#include <Arduino.h>
#include <math.h>
#ifndef WHEEL_FLOOR
#define WHEEL_FLOOR 1      // [v21 C1] see RouteMission.h
#endif
#ifndef CAS_FULL_DASH
#define CAS_FULL_DASH 0
#endif
#ifndef AR_FLASH_CONST
#define AR_FLASH_CONST 1
#endif

class GentleDrive {
public:
  float vStart = 0.05f;   // first step from standstill
  float riseS = 2.5f;     // vStart -> target in this time
#ifndef V17A_FIX
#define V17A_FIX 1
#endif
#ifndef GD_RISE_REV
#define GD_RISE_REV 1.2f
#endif
#ifndef GD_RISE_ARC
#define GD_RISE_ARC 1.2f
#endif
  float riseArcS = GD_RISE_ARC;   // [v17A] forward turn arc (|l - r| >= 0.30, same sign): vStart -> target in this time
  bool wheelFloor = true;         // [v23.2] set every loop from mission.wheelFloorNow(): false until the I pole = v20 drive
  bool turnCtx = true;            // [v20 A8] set every pass by the caller (RouteMission::gdTurn()): the v17A rises only in turns / manoeuvres
#define GD_TURNCTX 1
  float riseRevS = GD_RISE_REV;   // [v17A] reverse: vStart -> target in this time (campus 16 reverse pieces were over before full speed)
  float vSoft = 0.30f;    // normal slow-down / stop, per second
  float vHard = 0.80f;    // emergency slow-down, per second (still a ramp)
  float wUp = V236_SHAPER ? 0.35f : 0.80f;      // turn rise per second
  float wDown = 1.00f;    // turn fall per second
#ifndef GD_WHEEL_UP
#define GD_WHEEL_UP 2.5f   // [v16.1] was 5.0 (0 -> 0.5 in 0.2 s instead of 0.1 s): max step 0.11 -> 0.07 per tick, T1-T3 unchanged in the sim
#endif
  float wheelUp = V236_SHAPER ? 1.0f : GD_WHEEL_UP;   // [Kethan] turn mode: one wheel rises per second (0 -> 0.5 in 0.1 s = Kethan's step to full power)
  float wheelDown = 1.0f; // turn mode: one wheel falls per second

#ifndef GD_NEG_EPS
#define GD_NEG_EPS 0.05f
#endif
  // Final gearbox gate. A target sign change first ramps BOTH wheels to zero, then
  // requires 600 ms with both final outputs at zero before allowing the new direction.
  // Clamp the final same-sign arc split after the independent wheel ramps.
  void apply(float& l, float& r, bool emergency, bool wheels = false) {
    const float wantL = l, wantR = r;
    const uint32_t now = millis();
    const bool signChange = wheelFloor && ((_lastSignL * wantL < -0.0001f) || (_lastSignR * wantR < -0.0001f));   // [v23.2] gearbox gate only after the I pole (v20 turns have their own rest)
    if (!_reversePending && signChange) { _reversePending = true; _zeroSince = 0; }

    if (_reversePending) {
      l = r = 0;
      applyCore(l, r, emergency, wheels);
      if (fabsf(l) < 0.005f && fabsf(r) < 0.005f) {
        l = r = 0;
        if (!_zeroSince) _zeroSince = now ? now : 1;
        else if ((uint32_t)(now - _zeroSince) >= 600) {
          _reversePending = false;
          _zeroSince = 0;
          _lastSignL = _lastSignR = 0;
        }
      } else _zeroSince = 0;
    } else {
      applyCore(l, r, emergency, wheels);
    }
#if WHEEL_FLOOR
    const float finalOuter = fmaxf(fabsf(l), fabsf(r));
    if (wheelFloor && finalOuter > 0.005f && l * r >= 0) {
      const float finalInner = fmaxf(0.05f, 0.22f * finalOuter);
      const float sign = (l + r) >= 0 ? 1.0f : -1.0f;
      if (fabsf(l) < fabsf(r) && fabsf(l) < finalInner) l = sign * finalInner;
      else if (fabsf(r) < fabsf(l) && fabsf(r) < finalInner) r = sign * finalInner;
    }
#endif
    _lastOutL = l; _lastOutR = r;
    if (fabsf(l) >= 0.005f) _lastSignL = l > 0 ? 1.0f : -1.0f;
    if (fabsf(r) >= 0.005f) _lastSignR = r > 0 ? 1.0f : -1.0f;
  }

  void applyCore(float& l, float& r, bool emergency, bool wheels = false) {
    const uint32_t now = millis();
    float dt = _ms ? (now - _ms) / 1000.0f : 0.0f;
    _ms = now;
    if (dt > 0.1f) dt = 0.1f;
    if (wheels) {                                   // turn mode: per wheel
      float cl = _v - _w, cr = _v + _w;             // what goes out now (continuous with the v/w mode)
      _wheel(cl, constrain(l, -0.5f, 0.5f), dt, emergency);
      _wheel(cr, constrain(r, -0.5f, 0.5f), dt, emergency);
      _v = 0.5f * (cl + cr); _w = 0.5f * (cr - cl);
      if (fabsf(_v) < 0.002f && l == 0 && r == 0) _v = 0;
      if (fabsf(_w) < 0.002f && l == 0 && r == 0) _w = 0;
      l = fabsf(cl) < 0.005f ? 0 : cl;
      r = fabsf(cr) < 0.005f ? 0 : cr;
#if WHEEL_FLOOR
      _floor(l, r);
#endif
      return;
    }
    float vT = constrain(0.5f * (l + r), -0.5f, 0.5f);
    float wT = constrain(0.5f * (r - l), -0.5f, 0.5f);

    // speed
    if (_v != 0 && vT != 0 && (_v > 0) != (vT > 0)) vT = 0;   // reverse: through 0 first
    if (fabsf(vT) > fabsf(_v)) {
      if (_v == 0) _v = vT > 0 ? fminf(vStart, vT) : fmaxf(-vStart, vT);
#if V17A_FIX
      const bool arc = l * r > 0 && fabsf(r - l) >= 0.30f;   // [v17A] a turn arc: not a leg start
      // [v20 A8] only inside turn states / manoeuvres (turnCtx); ordinary following (e.g. pulling away after a HOLD) = v19 ramp
      const float rate = fmaxf(0.02f, (fabsf(vT) - vStart) / (!turnCtx ? riseS : vT < 0 ? riseRevS : arc ? riseArcS : riseS));
#else
      const float rate = fmaxf(0.02f, (fabsf(vT) - vStart) / riseS);
#endif
      _v += constrain(vT - _v, -rate * dt, rate * dt);
    } else {
      const float rate = emergency ? vHard : vSoft;
      _v += constrain(vT - _v, -rate * dt, rate * dt);
    }
    if (fabsf(_v) < 0.002f && vT == 0) _v = 0;

    // turn
    float wt = wT;
    if (_w != 0 && wt != 0 && (_w > 0) != (wt > 0)) wt = 0;   // other direction: through 0
    const float wr = (fabsf(wt) > fabsf(_w) ? wUp : (emergency ? 2.0f * wDown : wDown)) * dt;
    _w += constrain(wt - _w, -wr, wr);
    if (fabsf(_w) < 0.002f && wT == 0) _w = 0;

    // [Arjun] v13 (D5): both targets forward -> no wheel below 0. From standstill w rose at wUp (0.8/s) while v crept up
    // from vStart over riseS: with the trim split (0.12 / 0.48) the inner wheel ran backwards for ~1 s after every stop
    // (Campus12: 32 times on leg 4, 10 in the bypass). Now the inner wheel waits at 0 and the turn grows with the speed.
    if (l >= -GD_NEG_EPS && r >= -GD_NEG_EPS && _v >= 0) _w = constrain(_w, -GD_WMAX(_v), GD_WMAX(_v));   // [v16c] a target a hair below 0 (-0.004 from the heading hold) is no reverse wish: same clamp (else the inner wheel ran -0.13 while the other drove)   // [v16] was +-_v (inner could reach 0)
    else if (l * r >= 0) _w = constrain(_w, -GD_WMAX(fabsf(_v)), GD_WMAX(fabsf(_v)));   // [v16] not a commanded pivot: both sides keep the same direction, the inner one never 0 while the other drives
#if WHEEL_FLOOR
    // [v21 C1] all wheels drive: while pulling away the inner wheel was 0.2*v (0.015-0.03 at leg starts, A13 tr_l4) ->
    // the split grows only once both wheels can stay >= 0.05 (|w| <= |v| - 0.05); below that the wheels run equal.
    if (wheelFloor && l * r >= 0) { const float av = fabsf(_v), wl = av > 0.05f ? fminf(GD_SPLIT * av, av - 0.05f) : 0.0f; _w = constrain(_w, -wl, wl); }
#endif
    l = constrain(_v - _w, -0.5f, 0.5f);
    r = constrain(_v + _w, -0.5f, 0.5f);
    if (fabsf(l) < 0.005f) l = 0;
    if (fabsf(r) < 0.005f) r = 0;
#if WHEEL_FLOOR
    _floor(l, r);
#endif
  }
#if WHEEL_FLOOR
  // [v21 C1] output only (ramp state untouched): while one wheel drives (> 0.05) the other one never runs slower than 0.05
  // in the same direction - per-wheel ramps let the inner wheel reach 0 long before the outer one (stop before a reversal).
  void _floor(float& l, float& r) const {
    if (!wheelFloor) return;
    const float al = fabsf(l), ar = fabsf(r);
    if (al > ar && al > 0.05f && (r * l >= 0) && ar < 0.05f) r = l > 0 ? 0.05f : -0.05f;
    else if (ar > al && ar > 0.05f && (r * l >= 0) && al < 0.05f) l = r > 0 ? 0.05f : -0.05f;
  }
#endif

  float v() const { return _v; }
  float w() const { return _w; }
  bool still() const { return _v == 0 && _w == 0; }

private:
  void _wheel(float& c, float t, float dt, bool emergency) {
    if (c != 0 && t != 0 && (c > 0) != (t > 0)) t = 0;           // other direction: through 0
    const float rate = (fabsf(t) > fabsf(c) ? wheelUp : (emergency ? 2.0f * wheelDown : wheelDown)) * dt;
    c += constrain(t - c, -rate, rate);
  }
  float _v = 0, _w = 0;
  uint32_t _ms = 0;
  float _lastOutL = 0, _lastOutR = 0;
  float _lastSignL = 0, _lastSignR = 0;
  uint32_t _zeroSince = 0;
  bool _reversePending = false;
};
