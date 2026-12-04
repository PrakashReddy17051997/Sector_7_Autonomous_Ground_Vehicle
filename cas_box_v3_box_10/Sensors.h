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

class Sensors {
public:
  static const uint8_t kLidarPoints = 90;  // LiDAR points of 4 deg, index 0 = front, clockwise
  static const int kUsMaxCm = 300;         // ultrasonic: "nothing in range" reads as this value

  // Starts I2C and all sensors. lidarOffsetDeg rotates the LiDAR view so that point 0 is the box
  // front (90 for the box as mounted).
  void begin(int lidarOffsetDeg);
  // 27.11. (log_063: 25 of 29 LiDAR hard stops from 1-3 points at x ~22 cm, |y| < 9 cm while the front US saw nothing -
  // a part of the rover in the beam when it pitches): drop returns with 0 < x < frontCm and |y| < halfCm (cm from the LiDAR).
  void setLidarSelfMask(int frontCm, int halfCm) { _selfFrontCm = frontCm; _selfHalfCm = halfCm; }
  void update();               // call every loop pass (core 1)
  String toJson() const;       // snapshot for the web page (~650 bytes)

  // Ultrasonic distance in cm, updated 4 times per second (kUsMaxCm = nothing in range).
  // i: 0 front, 1 left, 2 right, 3 back, 4 front angled
  // 24.11. (box 10, log_050: left ultrasonic stuck at ~4 cm): bit i set = sensor i switched off, reads "nothing in range"
  uint8_t usOffMask = 0;
  int usCm(uint8_t i) const { return (i < 5 && !((usOffMask >> i) & 1u)) ? _usCm[i] : kUsMaxCm; }
  int usRawCm(uint8_t i) const { return i < 5 ? _usCm[i] : kUsMaxCm; }   // 24.11.: also when switched off (SelfCheck)

  // ---- added for DriveLog / SafetyGuard / navigation: read-only access to the snapshot
  //      (all values are updated 4 times per second in update())
  // LiDAR point i (0 = front, clockwise, 4 deg each) in cm, 0 = no reliable return
  uint16_t lidarCm(uint8_t i) const { return i < kLidarPoints ? _lidarCm[i] : 0; }
  bool lidarOk() const { return _lidarOk; }
  // 2026-11-04: imuOk() = IMU started AND a checked sample in the last 0.5 s (ImuManager::headingReady)
  bool imuOk() const { return _imuReady && _imu.headingReady(); }
  const ImuManager& imu() const { return _imu; }            // v3: double tap + IMU recording
  ImuManager& imuRw() { return _imu; }                      // 01.12.: the sketch sets tapGate
  bool gpsUtc(char* buf, size_t n) { return _gps.utc(buf, n); }   // v3: GPS clock (UTC), false if unknown
  bool gpsSod(long& sod, uint32_t& ageMs) { return _gps.utcSod(sod, ageMs); }   // 18.11.: countdown clock
  uint32_t imuBadSamples() const { return _imu.badSamples(); }
  float yawDeg() const { return _yaw; }      // ISO 8855: + = turning left, 0 = first valid IMU reading
  // live yaw (IMU read at 50 Hz), not the 4 Hz snapshot: for the heading controller only - the
  // snapshot yaw belongs to the same moment as the LiDAR snapshot, use that one with the scan
  float yawNowDeg() const { return _imuReady ? _imu.yawDeg() : _yaw; }
  float pitchDeg() const { return _pitch; }  // + = front down
  float rollDeg() const { return _roll; }    // + = right side down
  uint8_t magCal() const { return _cal[3]; } // magnetometer calibration 0..3
  bool gpsFix() const { return _gpsFix; }
  double lat() const { return _lat; }        // last valid fix, degrees
  double lon() const { return _lon; }
  int sats() const { return _sats; }
  float hdop() const { return _hdop; }
  uint32_t gpsChars() const { return _gpsChars; }   // 04.12.: NMEA characters received (0 = module silent)

private:
  void _snapshotLidar();
  void _snapshotGps();
  void _startImuIfPresent();

  UsManager _us;
  LidarScan _lidar;
  GpsManager _gps;
  ImuManager _imu;

  int _lidarOffsetDeg = 0;

  int _selfFrontCm = 0, _selfHalfCm = 0;   // 27.11.: LiDAR self-mask (0 = off)
  uint32_t _lastSnapMs = 0, _lastImuTryMs = 0, _lastPpsMs = 0, _lastPackets = 0;

  // snapshot values (loop() only)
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
  double _lat = 0, _lon = 0;
  uint32_t _gpsChars = 0;
};

bool i2cPresent(uint8_t addr);  // true if a device acknowledges on the I2C bus
