#pragma once
// Adaptive three-tap mission start. Uses gravity-removed BNO055 linear acceleration.
#include <stdint.h>
#include <math.h>
#ifndef TAP_WINDOW_MS
#define TAP_WINDOW_MS 2500
#endif

class TapStart {
public:
  static const uint32_t kMaxTapMs = 250, kMinGapMs = 200, kWindowMs = TAP_WINDOW_MS, kCountMs = 1000;
  enum Phase : uint8_t { OFF = 0, LISTEN = 1, COUNT = 2 };

  // Maximum allowed trigger threshold; the live threshold adapts above the measured idle noise.
  float thrG = 6.0f;

  bool update(uint32_t ms, bool newSample, float amag, bool allowed, bool cancel) {
    _spkDone = false;
    if (newSample) {
      if (amag > kLogThr) { if (!_spk) { _spk = true; _spkMs = ms; _spkPk = 0; } if (amag > _spkPk) _spkPk = amag; }
      else if (_spk) { _spk = false; _spkDone = true; _spkW = ms - _spkMs; }
    }
    if (!allowed || cancel) { _reset(); _ph = OFF; return false; }
    if (_ph == OFF) { _reset(); _ph = LISTEN; }

    bool tap = false;
    if (newSample && _ph == LISTEN) {
      const float th = threshold();
      // Learn stationary box noise only below the trigger band; taps do not raise the baseline.
      if (!_high && amag < th * 0.70f) {
        const float delta = amag - _noiseMean;
        _noiseMean += 0.025f * delta;
        _noiseDev += 0.025f * (fabsf(delta) - _noiseDev);
      }
      if (_longPulse) {
        if (amag <= _pulseThr * 0.45f) _longPulse = false;
      } else if (!_high && amag >= th) {
        _high = true; _riseMs = ms; _pulsePeak = amag; _pulseThr = th;
      } else if (_high) {
        if (amag > _pulsePeak) _pulsePeak = amag;
        const uint32_t width = ms - _riseMs;
        if (amag <= _pulseThr * 0.45f) {
          _high = false;
          tap = width <= kMaxTapMs && _pulsePeak >= _pulseThr;
        } else if (width > kMaxTapMs) {
          _high = false; _longPulse = true; // sustained movement/shaking is not a train of taps
        }
      }
    }

    if (_ph == COUNT) {
      // Extra knocks during the visible countdown do not silently cancel a valid start.
      if (ms - _cntMs >= kCountMs) { _reset(); _ph = OFF; return true; }
      return false;
    }
    if (_n && ms - _firstMs > kWindowMs) _n = 0;
    if (tap) {
      if (_bounceLock && (int32_t)(ms - _bounceUntil) < 0) {
        _bounceUntil = ms + kMinGapMs; return false;
      }
      if (_haveLast && _riseMs - _lastMs < kMinGapMs) {
        // A continuing vibration train must not become three taps just because
        // every fourth pulse clears the minimum gap. Sliding quiet period blocks it.
        _bounceLock = true; _bounceUntil = ms + kMinGapMs; return false;
      }
      if (!_n || _riseMs - _firstMs > kWindowMs) { _n = 0; _firstMs = _riseMs; }
      _lastMs = _riseMs; _haveLast = true; _n++;
      if (_n >= 3) { _ph = COUNT; _cntMs = ms; }
    }
    return false;
  }

  float threshold() const {
    float t = _noiseMean + fmaxf(1.4f, 4.0f * _noiseDev);
    if (t < 2.0f) t = 2.0f;
    if (t > thrG) t = thrG;
    return t;
  }
  static constexpr float kLogThr = 2.5f;
  bool spikeDone() const { return _spkDone; }
  uint32_t spikeMs() const { return _spkMs; }
  float spikePeak() const { return _spkPk; }
  uint32_t spikeWidthMs() const { return _spkW; }
  uint8_t phase() const { return _ph; }
  uint8_t taps() const { return _ph == COUNT ? 3 : _n; }
  uint8_t leftS(uint32_t ms) const { return _ph == COUNT ? (uint8_t)((kCountMs - (ms - _cntMs) + 999) / 1000) : 0; }

private:
  void _reset() { _n = 0; _high = false; _longPulse = false; _haveLast = false; _bounceLock = false; }
  uint8_t _ph = OFF, _n = 0;
  bool _high = false, _longPulse = false, _haveLast = false, _bounceLock = false;
  bool _spk = false, _spkDone = false; float _spkPk = 0; uint32_t _spkMs = 0, _spkW = 0;
  float _noiseMean = 0.35f, _noiseDev = 0.20f, _pulsePeak = 0, _pulseThr = 0;
  uint32_t _riseMs = 0, _firstMs = 0, _lastMs = 0, _cntMs = 0, _bounceUntil = 0;
};
