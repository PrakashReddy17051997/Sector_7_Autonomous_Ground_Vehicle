#include "ImuManager.h"
#include <Wire.h>
#include <math.h>
#include <Adafruit_BNO055.h>

static const uint8_t kBnoAddr = 0x28;
static const uint32_t kUpdatePeriodMs = 10;   // up to 100 Hz (RouteFollow steers on the live yaw)

static Adafruit_BNO055 bno(55, kBnoAddr, &Wire);

// Reads `length` registers and CHECKS the transfer (Adafruit's getVector() returns zeros on failure).
static bool readBno(uint8_t reg, uint8_t* data, uint8_t length) {
  Wire.beginTransmission(kBnoAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(kBnoAddr, length) != length) return false;
  for (uint8_t i = 0; i < length; ++i) data[i] = Wire.read();
  return true;
}

// 11.12. (logs 105 / 107: the BNO055 gave no valid sample for 30-70 s, restarts kept failing): I2C BUS RECOVERY -
// if SDA is held low (a slave stopped mid-byte, e.g. after a supply dip or a clock-stretch timeout), clock SCL up to
// 9 times until SDA is released, send a STOP, then start the bus again. Pins as Sensors::begin (SDA 21, SCL 22).
void ImuManager::_busRecover() {
  const int sda = 21, scl = 22;
  Wire.end();
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, OUTPUT_OPEN_DRAIN);
  digitalWrite(scl, HIGH);
  delayMicroseconds(10);
  uint8_t n = 0;
  while (digitalRead(sda) == LOW && n < 9) {
    digitalWrite(scl, LOW); delayMicroseconds(10);
    digitalWrite(scl, HIGH); delayMicroseconds(10);
    n++;
  }
  // STOP: SDA low -> high while SCL is high
  pinMode(sda, OUTPUT_OPEN_DRAIN);
  digitalWrite(sda, LOW); delayMicroseconds(10);
  digitalWrite(scl, HIGH); delayMicroseconds(10);
  digitalWrite(sda, HIGH); delayMicroseconds(10);
  Wire.begin(sda, scl);
  Serial.printf("[imu] I2C bus recovery: %u clock pulses, SDA %s\n", (unsigned)n, digitalRead(sda) ? "free" : "STILL LOW");
}

// Wraps an angle to -180..180 degrees.
static float wrap180(float a) {
  a = fmodf(a + 180.0f, 360.0f);
  if (a < 0) a += 360.0f;
  return a - 180.0f;
}

bool ImuManager::begin() {
  _ready = false; _sampleValid = false; _zeroSet = false;
  _lastAttemptMs = _lastUpdateMs = 0;
  for (uint8_t i = 0; i < 4; ++i) _cal[i] = 0;
  if (!bno.begin(OPERATION_MODE_IMUPLUS)) return false;
  bno.setExtCrystalUse(true);
  _ready = true;
  Serial.println("[imu] IMUPLUS: yaw 0 = first valid reading, checked reads up to 100 Hz");
  return true;
}

void ImuManager::update() {
  if (!_ready) return;
  const uint32_t now = millis();
  if (now - _lastAttemptMs < kUpdatePeriodMs) return;
  _lastAttemptMs = now;

  uint8_t health[9] = {};  // 0x35..0x3D: calibration, self-test, interrupt, clock, status, error, unit, (res), mode
  uint8_t angles[6] = {};  // 0x1A..0x1F: Euler heading, roll, pitch (1/16 deg)
  const bool received = readBno(0x35, health, sizeof(health)) && readBno(0x1A, angles, sizeof(angles));
  _sampleValid = received && health[4] == 5 && health[5] == 0 && health[8] == OPERATION_MODE_IMUPLUS;

  static uint32_t lastReportMs = 0;
  if (now - lastReportMs >= 5000) {
    lastReportMs = now;
    Serial.printf("[imu] read=%s mode=%u status=%u error=%u cal=%u/%u/%u/%u bad=%lu\n",
                  received ? "OK" : "FAIL", health[8], health[4], health[5],
                  (health[0] >> 6) & 3, (health[0] >> 4) & 3, (health[0] >> 2) & 3, health[0] & 3,
                  (unsigned long)_bad);
  }
  if (!_sampleValid) {
    _bad++;   // keep the last good values
    // 19.11.: stuck invalid (reset by a knock / supply dip, I2C error) -> start the chip again, keep the yaw
    // 11.12. (log_105: 70 s without a valid sample, a restart every 5 s slowed loop() - link 40 -> 110 ms):
    // restarts that do not help come less often: 5, 10, 15 s, then every 15 s
    const uint32_t gap = _failStreak >= 2 ? 15000u : (_failStreak == 1 ? 10000u : 5000u);
    if (_lastUpdateMs != 0 && now - _lastUpdateMs > 1500 && now - _reinitMs > gap) {
      _reinitMs = now; _reinits++; if (_failStreak < 255) _failStreak++;
      if (_zeroSet) { _keepYawDeg = yawDeg(); _keepYaw = true; }
      Serial.printf("[imu] no valid sample for %lu ms (status %u, error %u, mode %u) -> restart BNO055 (#%lu)\n",
                    (unsigned long)(now - _lastUpdateMs), health[4], health[5], health[8], (unsigned long)_reinits);
      _busRecover();                                   // 11.12.: a slave holding SDA low blocks every restart (log_105: 70 s)
      if (bno.begin(OPERATION_MODE_IMUPLUS)) { bno.setExtCrystalUse(true); _zeroSet = false; }
    }
    return;
  }

  // Euler angles from the fusion, sensor frame: x = heading (clockwise), y = roll, z = pitch
  const float sensorRoll = (int16_t)(angles[2] | (angles[3] << 8)) / 16.0f;
  const float sensorPitch = (int16_t)(angles[4] | (angles[5] << 8)) / 16.0f;
  _fusionYawDeg = wrap180((int16_t)(angles[0] | (angles[1] << 8)) / 16.0f);
  if (!_zeroSet) {
    // yawDeg() = -(fusion - zero): after a restart the zero is set so the yaw goes on from where it was
    _zeroDeg = _keepYaw ? wrap180(_fusionYawDeg + _keepYawDeg) : _fusionYawDeg;
    _keepYaw = false; _zeroSet = true;
  }

  // sensor frame -> vehicle frame (ISO 8855), see header: sensor turned by 90 deg
  _pitchDeg = -sensorRoll;   // front down = sensor roll negative  -> ISO pitch positive
  _rollDeg = -sensorPitch;   // right down = sensor pitch negative -> ISO roll positive
  for (uint8_t i = 0; i < 4; ++i) _cal[i] = (health[0] >> (6 - 2 * i)) & 3;
  _lastUpdateMs = now;
  _failStreak = 0;                                   // 11.12.: a good sample - restarts back to every 5 s

  // v3: linear acceleration (0x28..0x2D) for the double tap + IMU recording; 01.12.: + gravity (0x2E..0x33) in the
  // same read (12 bytes) for LiftGuard / MotionUi, and the raw accelerometer (0x08..0x0D) for the jerk tap
  uint8_t acc[6];
  if (readBno(0x08, acc, sizeof(acc)))
    _jerkTap((int16_t)(acc[0] | (acc[1] << 8)), (int16_t)(acc[2] | (acc[3] << 8)), (int16_t)(acc[4] | (acc[5] << 8)), now);
  uint8_t lia[12];
  if (readBno(0x28, lia, sizeof(lia))) {
    for (uint8_t k = 0; k < 3; k++) {
      _lin[k] = (int16_t)(lia[2 * k] | (lia[2 * k + 1] << 8)) * 0.01f;
      _grv[k] = (int16_t)(lia[6 + 2 * k] | (lia[7 + 2 * k] << 8)) * 0.01f;
    }
    _lgOk = true;
    const int16_t ax = (int16_t)(lia[0] | (lia[1] << 8)), ay = (int16_t)(lia[2] | (lia[3] << 8)),
                  az = (int16_t)(lia[4] | (lia[5] << 8));
    _rAx[_rI] = ax; _rAy[_rI] = ay; _rAz[_rI] = az;
    _rYaw[_rI] = (int16_t)(yawDeg() * 16.0f);
    _rI = (_rI + 1) % kRing;
    if (_rN < kRing) _rN++;
    _tap(ax, ay, az, now);
  }
}

// one sample (0.01 m/s^2): spike / double-tap state machine, see ImuManager.h
void ImuManager::_tap(int16_t ax, int16_t ay, int16_t az, uint32_t now) {
  const float a = 0.01f * sqrtf((float)ax * ax + (float)ay * ay + (float)az * az);
  _aMag = a;
  const float thr = fmaxf(tapMinMs2, tapK * sqrtf(_rms2));
  if (!_inSpike) {
    if (a > thr) {
      _inSpike = true;
      _spikeStart = now;
      _noisyBefore = _quietSince;                 // last noisy moment before this spike
      _peak = a;
    } else {
      _rms2 = 0.99f * _rms2 + 0.01f * a * a;     // noise level only from non-spike samples (~1 s)
      if (a > 0.5f * thr) _quietSince = now;      // "quiet" = below half the threshold
    }
    return;
  }
  if (a > _peak) _peak = a;
  if (a > 0.5f * thr) {                           // still in the spike
    if (now - _spikeStart > tapMaxMs) { _tap1 = 0; }   // too long: a bump, not a tap
    return;
  }
  _inSpike = false;                               // spike over
  const bool shortSpike = now - _spikeStart <= tapMaxMs;
  _spikeEnd = now;
  _quietSince = now;
  if (!shortSpike) { _tap1 = 0; return; }
  if (_tap1 != 0) {
    const uint32_t gap = _spikeStart - _tap1;
    if (gap >= tapGapMinMs && gap <= tapGapMaxMs) {
      _tap1 = 0;
      _countDouble(now, "lin. acc", _peak, thr);
      return;
    }
  }
  // first tap: only after a quiet time (driving vibration / a series of bumps does not start one)
  _tap1 = (_spikeStart - _noisyBefore >= tapQuietMs) ? _spikeStart : 0;
}

// 01.12.: a double tap from either detector; not while tapGate is off, not twice within 1 s
void ImuManager::_countDouble(uint32_t now, const char* src, float peak, float thr) {
  if (!tapGate) return;
  if (_tapMs != 0 && now - _tapMs < 1000) return;
  _dTaps++;
  _tapMs = now;
  Serial.printf("[imu] DOUBLE TAP (%s, peak %.1f m/s^2, thr %.1f)\n", src, peak, thr);
}

// 01.12.: raw accelerometer (0.01 m/s^2, gravity included) -> change between two samples = jerk; spike / double
// state machine like _tap() on that value
void ImuManager::_jerkTap(int16_t ax, int16_t ay, int16_t az, uint32_t now) {
  if (!_accPrevOk) { _accPrev[0] = ax; _accPrev[1] = ay; _accPrev[2] = az; _accPrevOk = true; return; }
  const float dx = ax - _accPrev[0], dy = ay - _accPrev[1], dz = az - _accPrev[2];
  _accPrev[0] = ax; _accPrev[1] = ay; _accPrev[2] = az;
  const float j = 0.01f * sqrtf(dx * dx + dy * dy + dz * dz);
  _jNow = j;
  if (!tapGate) { _jInSpike = false; _jTap1 = 0; _jQuietSince = now; return; }   // driving: no taps, not "quiet"
  const float thr = fmaxf(jerkMinMs2, jerkK * sqrtf(_jRms2));
  if (!_jInSpike) {
    if (j > thr) {
      _jInSpike = true; _jStart = now; _jNoisyBefore = _jQuietSince; _jPeak = j;
    } else {
      _jRms2 = 0.99f * _jRms2 + 0.01f * j * j;
      if (j > 0.5f * thr) _jQuietSince = now;
    }
    return;
  }
  if (j > _jPeak) _jPeak = j;
  if (j > 0.5f * thr) {
    if (now - _jStart > tapMaxMs) _jTap1 = 0;   // too long: a bump
    return;
  }
  _jInSpike = false;
  const bool shortSpike = now - _jStart <= tapMaxMs;
  _jQuietSince = now;
  if (!shortSpike) { _jTap1 = 0; return; }
  if (_jTap1 != 0) {
    const uint32_t gap = _jStart - _jTap1;
    if (gap >= tapGapMinMs && gap <= tapGapMaxMs) { _jTap1 = 0; _countDouble(now, "accelerometer jerk", _jPeak, thr); return; }
  }
  _jTap1 = (_jStart - _jNoisyBefore >= jerkQuietMs) ? _jStart : 0;
}

uint16_t ImuManager::tapRecord(int16_t* ax, int16_t* ay, int16_t* az, int16_t* yaw16) const {
  const uint16_t n = _rN, start = (uint16_t)((_rI + kRing - n) % kRing);
  for (uint16_t k = 0; k < n; k++) {
    const uint16_t j = (start + k) % kRing;
    ax[k] = _rAx[j]; ay[k] = _rAy[j]; az[k] = _rAz[j]; yaw16[k] = _rYaw[j];
  }
  return n;
}

float ImuManager::yawDeg() const {
  // sensor heading is clockwise, ISO yaw counter-clockwise -> sign flip; 0 = first good sample
  return _zeroSet ? wrap180(-wrap180(_fusionYawDeg - _zeroDeg)) : 0;
}

void ImuManager::calibration(uint8_t& sys, uint8_t& gyro, uint8_t& accel, uint8_t& mag) const {
  sys = _cal[0]; gyro = _cal[1]; accel = _cal[2]; mag = _cal[3];
}
