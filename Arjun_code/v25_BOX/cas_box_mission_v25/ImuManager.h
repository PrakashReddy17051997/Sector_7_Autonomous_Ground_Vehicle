#pragma once
// ImuManager - BNO055 orientation sensor (I2C address 0x28) in IMUPLUS mode (gyro + accelerometer).
//
// All angles are given in the vehicle frame of ISO 8855 (as used by Euro NCAP), in degrees:
//   x forward, y left, z up
//   roll  (about x)  positive = right side down
//   pitch (about y)  raw value; its sign differs per box. [v20 A8] After PITCH_SIGN (RoverTrim.h, applied in Sensors)
//                    pitch + = NOSE UP on box 7 and box 10 (Block I ramp up reads +; v20 A3 REPORT). The old note "+ = front down" was wrong.
//   yaw   (about z)  positive = turning left (counter-clockwise seen from above), range -180..180
//                    0 = the direction of the FIRST VALID reading (box standing on the ground),
//                    NOT magnetic north (the magnetometer was never calibrated in the field, log_004)
// The BNO055 is mounted turned by 90 deg in the box; the conversion from the sensor frame is done
// in update() (measured on kit 10, 2026-10-14: front down -> sensor roll negative, right side
// down -> sensor pitch negative).
//
// [Kethan] CHANGED 2026-11-04 (adapted from Kethan's field-tested version):
//   - every read is CHECKED: I2C transfer complete, system status 5 (fusion running), error 0,
//     mode IMUPLUS. The Adafruit getVector() returns 0/0/0 on a failed transfer -> the yaw jumped
//     to 0 and the heading controller turned towards a heading that did not exist.
//   - bad samples are dropped (the last good values stay); headingReady() = a good sample in the
//     last 0.5 s. Nothing may steer on the gyro without it.
//   - no blocking 3 s north alignment any more; read up to 100 Hz.
// Wire.begin() must have been called before begin().
#include <Arduino.h>

class ImuManager {
public:
  // Starts relative fusion (IMUPLUS). Returns false if the BNO055 does not answer.
  bool begin();

  // Reads the sensor; call often, it limits itself to one read per 10 ms.
  void update();

  float yawDeg() const;                         // ISO yaw, see above (0 until the first good sample)
  bool headingReady() const { return _ready && _sampleValid && _lastUpdateMs != 0 && millis() - _lastUpdateMs <= 500; }
  float pitchDeg() const { return _pitchDeg; }  // raw pitch (sign per box); use Sensors::pitchDeg() = PITCH_SIGN * this, + = nose up
  float rollDeg() const { return _rollDeg; }    // ISO roll, + = right side down
  uint32_t badSamples() const { return _bad; }  // rejected reads since start (Dev view / log check)

  // Calibration state 0 (none) .. 3 (fully calibrated): system, gyro, accel, magnetometer
  void calibration(uint8_t& sys, uint8_t& gyro, uint8_t& accel, uint8_t& mag) const;

  // [v16.1 imu] raw data for tap detection / vibration, SENSOR frame (not converted to ISO):
  //   linear acceleration (0x28..0x2D, gravity removed by the fusion) in m/s^2 x100,
  //   gyro (0x14..0x19) in raw LSB (default unit dps x16). Updated with every good sample (100 Hz).
  uint32_t sampleSeq() const { return _seq; }            // +1 per good sample
  int16_t liaX100(uint8_t i) const { return i < 3 ? _lia[i] : 0; }
  int16_t gyrX16(uint8_t i) const { return i < 3 ? _gyr[i] : 0; }
  // peak and RMS of |linear acceleration| (m/s^2) since the last call, then resets (MissionLog 4 Hz record)
  void takeVibration(float& peak, float& rms);

private:
  int16_t _lia[3] = {0, 0, 0}, _gyr[3] = {0, 0, 0};
  uint32_t _seq = 0;
  float _vibSumSq = 0, _vibPeak = 0; uint16_t _vibN = 0;

private:
  bool _ready = false;
  bool _sampleValid = false;
  uint32_t _lastAttemptMs = 0, _lastUpdateMs = 0, _bad = 0;
  float _fusionYawDeg = 0;                      // sensor frame: heading clockwise
  float _pitchDeg = 0, _rollDeg = 0;            // vehicle frame (ISO 8855)
  bool _zeroSet = false;
  float _zeroDeg = 0;                           // fusion heading of the first good sample
  uint8_t _cal[4] = {0, 0, 0, 0};
};
