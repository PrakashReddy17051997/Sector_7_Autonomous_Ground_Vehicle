#pragma once
// Sensors - all box sensors behind one object.
//
// Load budget: the ultrasonic sensors run in their own task on core 0 (UsManager); LiDAR, GPS and
// IMU are read in update() on core 1. The web page never touches a sensor: it gets a compact
// snapshot (toJson) that is rebuilt 4 times per second; the LiDAR is reduced to 90 points of 4 deg.
// Missing sensors never block: the IMU is started only once it answers on I2C (retry every 5 s).
#include <Arduino.h>
#include "UsManager.h"
#include "LidarScan.h"
#include "GpsManager.h"
#include "ImuManager.h"
#include "RoverTrim.h"   // [v20 A3] PITCH_SIGN for pitchNowDeg()

#ifndef V24_US_SELFCHECK
#define V24_US_SELFCHECK 1
#endif
class Sensors {
public:
  static const uint8_t kLidarPoints = 90;  // LiDAR points of 4 deg, index 0 = front, clockwise
  static const int kUsMaxCm = 300;         // ultrasonic: "nothing in range" reads as this value

  // Starts I2C and all sensors. lidarOffsetDeg rotates the LiDAR view so that point 0 is the box
  // front (90 for the box as mounted).
  void begin(int lidarOffsetDeg);
  void update();               // call every loop pass (core 1)
  String toJson() const;       // snapshot for the web page (~650 bytes)

  // Ultrasonic distance in cm, updated 4 times per second (kUsMaxCm = nothing in range).
  // i: 0 front, 1 left, 2 right, 3 back, 4 front angled
  uint8_t usBadMask() const { return _usBad; }   // [v24] bit i = US i switched off (faulty)
  int usCm(uint8_t i) const { return i < 5 ? _usCm[i] : kUsMaxCm; }

  // ---- added for DriveLog / SafetyGuard / navigation: read-only access to the snapshot
  //      (all values are updated 4 times per second in update())
  // LiDAR point i (0 = front, clockwise, 4 deg each) in cm, 0 = no reliable return
  uint16_t lidarCm(uint8_t i) const { return i < kLidarPoints ? _lidarCm[i] : 0; }
  bool lidarOk() const { return _lidarOk; }
  // 2026-11-04: imuOk() = IMU started AND a checked sample in the last 0.5 s (ImuManager::headingReady)
  bool imuOk() const { return _imuReady && _imu.headingReady(); }
  uint32_t imuBadSamples() const { return _imu.badSamples(); }
  // [v19_T] tap start: good-sample counter and |linear acceleration| (m/s^2, gravity removed) of the last sample
  uint32_t imuSeq() const { return _imuReady ? _imu.sampleSeq() : 0; }
  void imuVibration(float& peak, float& rms) { if (_imuReady) _imu.takeVibration(peak, rms); else peak = rms = 0; _vibLast = peak; _vibSeq++; }   // [v20_A11]; [v25] last 250 ms peak kept for the lift lock
  float vibLast() const { return _vibLast; }
  uint32_t vibSeq() const { return _vibSeq; }
  float _vibLast = 0; uint32_t _vibSeq = 0;
  float imuAccMag() const { float q = 0; for (uint8_t i = 0; i < 3; ++i) { const float a = _imu.liaX100(i) / 100.0f; q += a * a; } return sqrtf(q); }
  float yawDeg() const { return _yaw; }      // ISO 8855: + = turning left, 0 = first valid IMU reading
  // live yaw (IMU read at 50 Hz), not the 4 Hz snapshot: for the heading controller only - the
  // snapshot yaw belongs to the same moment as the LiDAR snapshot, use that one with the scan
  float yawNowDeg() const { return _imuReady ? _imu.yawDeg() : _yaw; }
  float pitchDeg() const { return _pitch; }  // after PITCH_SIGN: + = NOSE UP (box 7 and box 10: Block I ramp up reads +, see v20 A3 REPORT)
  // [v20 A3] live pitch / roll (IMU at 100 Hz, sign-corrected like pitchDeg) for the rate guard; snapshot value without IMU
#ifdef HOST_BUILD
  float pitchNowDeg() const { return _pitch; }   // host replay/sim: only the snapshot is fed
  float rollNowDeg() const { return _roll; }
#else
  float pitchNowDeg() const { return _imuReady ? PITCH_SIGN * _imu.pitchDeg() : _pitch; }
  float rollNowDeg() const { return _imuReady ? _imu.rollDeg() : _roll; }
#endif
  float rollDeg() const { return _roll; }    // + = right side down
  uint8_t magCal() const { return _cal[3]; } // magnetometer calibration 0..3
  bool gpsFix() const { return _gpsFix; }
  double lat() const { return _lat; }        // last valid fix, degrees
  double lon() const { return _lon; }
  int sats() const { return _sats; }
  float hdop() const { return _hdop; }
  // v8: lowest near (< 0.5 m) LiDAR point intensity in the last snapshot (255 = none) + its filter threshold
  uint8_t lidarNearInten() const { return _nearInten; }
  void setLidarNearMinInten(uint8_t v) { _lidar.setNearMinIntensity(v); }
  bool gpsUtc(uint32_t& epoch, uint32_t& ageMs) { return _gps.utc(epoch, ageMs); }   // [Ghanshyam] v12.5: GPS time for the start timer
  int gpsSats() { return _gps.satellites(); }   // [v25] for the page clock line

private:
  void _snapshotLidar();
  void _snapshotGps();
  void _startImuIfPresent();

  UsManager _us;
  LidarScan _lidar;
  GpsManager _gps;
  ImuManager _imu;

  int _lidarOffsetDeg = 0;
  uint32_t _lastSnapMs = 0, _lastImuTryMs = 0, _lastPpsMs = 0, _lastPackets = 0;

  // snapshot values (loop() only)
  uint64_t _usHist[4] = {0, 0, 0, 0}; uint8_t _usBad = 0;   // [v24] US self-check
  int _usCm[5] = {kUsMaxCm, kUsMaxCm, kUsMaxCm, kUsMaxCm, kUsMaxCm};
  bool _lidarOk = false;
  float _lidarPps = 0, _lidarCrcPct = 0;
  uint16_t _lidarCm[kLidarPoints] = {0};  // closest reliable return per 4 deg in cm, 0 = none
  bool _imuReady = false;
  float _yaw = 0, _pitch = 0, _roll = 0;
  uint8_t _cal[4] = {0, 0, 0, 0};
  bool _gpsFix = false;
  int _sats = 0;
  float _hdop = 0;
  uint8_t _nearInten = 255;
  double _lat = 0, _lon = 0;
  uint32_t _gpsChars = 0;
};

bool i2cPresent(uint8_t addr);  // true if a device acknowledges on the I2C bus
