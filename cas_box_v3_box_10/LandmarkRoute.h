#pragma once
// LandmarkRoute - the phase tables of the landmark legs (v3, 2026-11-10). Which route leg uses which
// table is set in the .ino (OPEN_SEA_LEG). 10.12.: only the Open Sea table is left (the Block I and the log_027
// legs 6-15 tables were switched off since 26.11.; see git history before 10.12. if they are ever needed again).
//
// Field order of every row (LandmarkLeg.h explains each type):
//  {type, footExp, sFrom, sTo, dRef, dMin, dMax, kp, ki, kd, sat, para, minLen, anchor, a, a2, b, c, lineOff}
//   lineOff  taught course of the line minus the leg ref (deg) - landmark_scan.py measures it
//   footExp  +90 line on the LEFT, -90 RIGHT, 0 AHEAD, 180 BEHIND
//   s        metres driven on this leg (RouteFollow::legMetres, 1.03 m per unit of effort, log_027)
//   kp/ki/kd deg per m / deg per (m*s) / deg per (m/s), sat = turn limit (deg), para = parallel check (deg)
#include "LandmarkLeg.h"

#define LMK_COUNT(t) ((uint8_t)(sizeof(t) / sizeof((t)[0])))

// ---- OPEN SEA = our leg 2 (M15-M34, 34 m) -----------------------------------------------------------
// Measured with tools/landmark_scan.py on both teaching runs (lineOff on log_027, the kRoute frame:
// behind -9.5, store front -9.6, ahead -9.9 deg, quartiles within 1-3 deg -> the walls are square to
// each other; the 9.6 deg is the rover's crab, so no extra crab term on landmark legs):
//   wall behind     log_026 3.2-5.9 m, log_027 3.1-8.3 m, s 0-9 m           -> heading anchor
//   store front L   log_026 6.5-7.2 m (s 12-25), log_027 6.2-6.9 m (s 10-21) -> side PID at 6.75 m
//                   (the batchmate's 6.65 m)
//   wall ahead      log_027 8.6 m at s 24 -> 3.1 m at the leg end (M34)      -> stop at 3.0 m
//   ramp            s 0-6 m (pitch +5 deg) and a step at ~28 m: lines are ignored while tilted
// log_029 (mission, path pursuit on a weak match): the store front distance grew 2.3 -> 6.9 m over
// s 10-18 m = the rover turned 50 deg off. Here the course is held on the gyro + the anchors, and a line
// that is not parallel to the course (+-8 deg) is never used.
static const LmkPhase kOpenSea[] = {
  {LandmarkLeg::ANCHOR, 180, 0.0f, 9.0f, 0, 1.0f, 9.0f, 0, 0, 0, 0, 8, 2.0f, 0.10f, 0, 0, 0, 0, -9.5f},
  {LandmarkLeg::SIDE, 90, 9.0f, 25.0f, 6.75f, 4.5f, 9.0f, 10, 1.5f, 20, 8, 8, 2.5f, 0.05f, 0, 0, 0, 0, -9.6f},
  {LandmarkLeg::STOP, 0, 25.0f, 43.0f, 3.0f, 1.0f, 9.5f, 0, 0, 0, 0, 10, 2.0f, 0.10f, 0, 0, 0, 0, -9.9f},
};
