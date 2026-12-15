#pragma once
// LocalLocalizer - where the rover is INSIDE the current leg, in that leg's own frame (no GPS, no
// global map). Twin of tools/localpath.py (same numbers, host-testable: no Arduino calls).
//
// LEG FRAME  origin = where the leg starts in the teaching run, x = the rover's heading there,
//            y = left, metres. Data per leg in LocalPath.h (tools/localpath.py build).
// STEP (call once per sensor snapshot, 4 Hz, in every route state):
//   predict  heading += gyro change; position += dist along the heading (dist = 1.0 m/s per
//            forward command * time = K_SPEED * effort change); nothing while tilted or while the
//            scan has not changed for 1 s (stuck, wheels slipping)
//   correct  live scan (0.3-6 m, rear sector = operator left out, >= 12 points) scored against the
//            leg grid: first scan of a route +-1.5 m / +-20 deg, else +-0.4 m in 5 cm and -4..+4 deg,
//            then 2 cm / 1 deg; a weak prior holds the prediction where the walls say nothing.
//            Score > 0.35 -> accepted.
//   lost     8 unaccepted scans or > 1 m off the path: search along the taught path (3 m back to
//            3 m ahead, every 0.5 m, path direction +-20 deg) - the distance along a straight
//            corridor is the uncertain direction. Score > 0.45 -> accepted.
//            25.11.: coarse on every 2nd point, fine only for the best 3, at most once per second
//            (the old full search froze loop() 0.6-1.1 s per scan -> "IMU invalid", log_054).
//   end      position along the path >= sEnd - 0.25 m -> atEnd(); the caller hands over with
//            nextLeg() (pose moved into the next leg's frame).
// Replay check: tools/localpath.py replay  (log_012 on the log_013 legs: 17 of 17 legs, 73 %).
#include <stdint.h>
#include <stddef.h>

class LocalLocalizer {
public:
  static const uint8_t kN = 90;
  float kSpeed = 1.0f;          // m/s per forward command (LiDAR-measured, log_012)
  float accept = 0.35f, acceptReloc = 0.45f;
  float relocOffM = 1.0f;       // further off the taught path -> relocate onto it (v4: RouteFollow widens it during a detour)
  // 15.12. (log_114): the relocation may not overrule the gyro. At the leg 3 start the K-turn backed the rover 1.1 m off
  // the path while the scan still matched at 0.92; the off-path relocation (candidates only along the path direction)
  // took a 0.58 pose turned 86 deg, the rover believed it had turned right and drove straight into the wall. Leg 2 had the
  // same 15-26 deg jumps with a steady gyro. Now: off the path alone does not relocate while this scan matches >= relocKeepScore,
  // and while the pose matched >= relocTrustScore in the last relocTrustScans scans, a relocated pose is taken only within
  // relocMaxDthDeg of the gyro-carried heading (a pose that was lost for longer may still be turned back: logs 109 / 113).
  float relocKeepScore = 0.7f, relocTrustScore = 0.8f, relocMaxDthDeg = 20.0f;
  uint8_t relocTrustScans = 8;
  // 05.12. (logs 087 / 089 / 092): the IMU pitch often reads 4-7 deg off on flat ground ("tilted" vs the start pitch),
  // which switched the scan match off for 40-60 s (092: end of leg 1 on dead reckoning -> turned at the wrong place).
  // Tilted now still matches, but takes the result only with score >= tiltAccept (a real ramp gives the LiDAR ground
  // hits and a poor score). Replay 073-093 legs 1/2/5/6: good-match share e.g. 092 leg 1 52 -> 98 %, 087 leg 6 35 -> 99 %.
  float tiltAccept = 0.7f;
  float thPrior = 40.0f;        // score per rad^2 of heading change against the gyro (2 deg = 0.05, 4 deg = 0.2)

  bool hasMap() const;
  uint8_t legs() const;
  void begin(uint8_t leg);      // start of a route at this leg: pose (0,0,0), first match wide
  // one sensor snapshot: scan (cm, 0 = none), gyro yaw change (rad, + = left), forward distance
  // estimate (m) since the last step, rover tilted (pitch off by >= 5 deg)
  void step(const uint16_t* scanCm, float dyawRad, float distM, bool tilted);

  // START ALIGN (v3, 2026-11-10): the rover was put down in ANY direction near the start of leg
  // `leg`. Searches the full circle (90 headings x 4 deg, +-maxOffM in 0.2 m) for the pose that
  // matches the scan to the leg map best, then refines it (5 cm / 2 deg, then 2 cm / 1 deg).
  //   th      rover heading in the leg frame (rad, + = left of the leg direction)
  //   best    score of that pose (0..1), second = best score >= 30 deg away (another direction that
  //           also fits - e.g. a straight corridor seen from the other end)
  // Returns true when best >= minScore and best - second >= minMargin. Does not change the pose;
  // call setPose() to take it. ~0.1-0.2 s on the ESP32 (once, at the start).
  bool alignSearch(const uint16_t* scanCm, uint8_t leg, float maxOffM, float& x, float& y, float& th,
                   float& best, float& second) const;
  // 04.12. (GPS zone check): the same search round any point (cx, cy) of the leg frame (alignSearch = round 0, 0)
  bool alignSearchAt(const uint16_t* scanCm, uint8_t leg, float cx, float cy, float maxOffM, float& x, float& y,
                     float& th, float& best, float& second) const;
  float alignMinScore = 0.45f, alignMinMargin = 0.06f;
  void setPose(float x, float y, float th);   // take a pose (after alignSearch); next match is narrow
  bool atEnd() const { return _atEnd; }
  void nextLeg();               // hand the pose over to the next leg's frame

  // state (leg frame)
  uint8_t leg() const { return _leg; }
  float x() const { return _x; }
  float y() const { return _y; }
  float th() const { return _th; }        // rad
  float s() const { return _pi * 0.25f; } // m along the taught path of this leg
  float sEnd() const;
  float tangentAt(float s) const;           // 27.11.: direction of the taught path of this leg at s m (rad, leg frame)
  float nextThOf(uint8_t leg) const;        // 27.11.: next leg's frame vs this leg's frame (rad)
  // 04.12. (GPS zones): taught geometry in the MAP frame (LiDAR map of log_027, metres): start pose of a leg and the
  // points of its taught path. false / 0 for a leg without a map.
  bool legOrigin(uint8_t leg, float& x, float& y, float& th) const;
  uint16_t legPathN(uint8_t leg) const;
  void legPathMap(uint8_t leg, uint16_t i, float& x, float& y) const;
  void legPathLocal(uint8_t leg, uint16_t i, float& x, float& y) const;   // 04.12.: path point i in the leg's own frame
  float off() const { return _off; }      // m from the taught path
  float score() const { return _score; }
  bool ok() const { return _ok; }         // this scan matched
  uint8_t lostN() const { return _lost; }
  // pure pursuit: path point lookM ahead of the projection, as heading error (rad, + = left)
  float headingErrorTo(float lookM) const;
  // STRAIGHT-LINE look-ahead: the taught path cut into straight pieces (Douglas-Peucker, 12 cm),
  // the corners = waypoints. Target = the first waypoint at least minAheadM further along the path;
  // heading error to it (rad, + = left). On a straight piece the target stays the same corner for
  // metres -> a steady heading, no chasing of a point that wanders with every scan match.
  float headingErrorToWaypoint(float minAheadM) const;
  // signed distance (m) from the straight-line piece the rover is on, + = left of the path (06.11.)
  float crossTrack() const;
  // 10.12. (logs 103 / 104): LATERAL SHIFT of the taught path - the rover follows a line offRightM to the right of the
  // taught path: eased in over s0..s1, held to s2, eased out over s2..s3 (m along the taught path; s2 = s3 = 999: held
  // to the leg end). Two windows per leg (slot 0 / 1), they add. headingErrorToWaypoint and crossTrack use the shifted
  // line; leg end / progress / the map stay the taught ones. Not on a snow drive path leg (that is its own line).
  void setShift(uint8_t leg, uint8_t slot, float s0, float s1, float s2, float s3, float offRightM) {
    if (leg < kShiftLegs && slot < 2) { float* w = _sh[leg][slot]; w[0] = s0; w[1] = s1; w[2] = s2; w[3] = s3; w[4] = offRightM; }
  }
  float shiftAt(float sM) const;   // shift (m, + = right) of the current leg at sM along its taught path
  void waypoint(float minAheadM, float& lx, float& ly) const;          // that waypoint (leg frame, m)
  void waypointGlobal(float minAheadM, float& gx, float& gy) const;    // ... in the web map frame
  uint8_t waypoints() const { return _nWp; }
  // points in the corridor ahead (|lateral| < half, 0.05 m < along < look, > 25 cm) that are NOT
  // walls of the taught map at the current pose = new obstacles (people, bikes, bins)
  uint8_t newPointsAhead(const uint16_t* scanCm, float half, float look) const;
  // v4: distance (m) along the nose to the 2nd closest NEW point in that corridor (99 = none) and its
  // lateral offset (m, + = left): where the new obstacle is, for the early detection and the detour
  float newAhead(const uint16_t* scanCm, float half, float look, float* latM = nullptr) const;
  // pose in the web map frame (Route map card)
  void global(float& gx, float& gy, float& gth) const;

  // matching core (public for the host test)
  float scoreAt(const float* px, const float* py, int n, float x, float y, float th) const;

private:
  struct Best { float x, y, th, sc; };
  Best _search(const float* px, const float* py, int n, float cx, float cy, float ct, float step, int nh,
               const int8_t* dthDeg, int nth, float prx, float pry, float prth, float lam, float thW) const;
  void _match(const float* px, const float* py, int n, bool wide);
  void _relocate(const float* px, const float* py, int n);
  void _project();
  bool _still(const uint16_t* scanCm);
  void _buildWp();
  uint16_t _wpAt(float minAheadM) const;

  uint8_t _leg = 0;
  float _x = 0, _y = 0, _th = 0, _off = 0, _score = 0;
  uint16_t _pi = 0;
  static const uint8_t kShiftLegs = 8;
  float _sh[kShiftLegs][2][5] = {};   // per leg, per window: s0, s1, s2, s3, off
  bool _ok = false, _first = true, _atEnd = false;
  uint8_t _lost = 0;
  uint8_t _relocWait = 0;
  uint8_t _goodAge = 255;        // 15.12.: scans since the last match >= relocTrustScore       // 25.11.: scans until the next lost-search may run (see _relocate)
  static const uint8_t kRelocEvery = 4, kRelocTop = 3;
  uint16_t _hist[4][kN];        // last 4 scans (still detection over 1 s)
  uint8_t _histN = 0, _histI = 0;
  static const uint8_t kMaxWp = 40;
  uint16_t _wp[kMaxWp];         // path indices of the corners of this leg (first = 0, last = end)
  uint8_t _nWp = 0;
};
