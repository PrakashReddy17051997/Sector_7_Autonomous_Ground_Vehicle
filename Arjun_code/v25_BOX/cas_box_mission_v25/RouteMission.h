#include "BuildConfig.h"   // [v23.1] build switches from ONE place (see BuildConfig.h)
#pragma once
#ifndef AUTO_RECOVER
#define AUTO_RECOVER 1     // [v21_C9] 1 = never stop and ask the operator: bounded recovery ladder at every give-up site (0 = v20)
#endif
#define AR_OLD(s) (AUTO_RECOVER ? "stopped" : s)   // [v23.4] auto recovery everywhere   // [v21_C9] old operator texts: only built with AUTO_RECOVER 0
#ifndef AR_FLASH_CONST
#define AR_FLASH_CONST 1   // [v21_C9] ihAuto / route18 compile-time constants when no URL key can change them (saves flash for C9)
#endif
#ifndef AR_ROLL_ARC
#define AR_ROLL_ARC 1   // [v21_C9] leg 3/4 heading failsafe < 20 deg: rolling heading arc instead of a car-like realign turn (box 10 cannot make 9-10 deg arcs)
#endif
#ifndef AR_TILT_RESUME
#define AR_TILT_RESUME 0   // [v21_C9] 1 = a tilt / tipping stop resumes by itself after >= 5 s level + still (max 2x); 0 = stays PAUSED (v20)
#endif
#ifndef A1_POLE
#define A1_POLE 1   // [v20_A1] scene-gated Block I pole detector + approach (0 = v19 detector)
#endif
// [v23.1] CAS_FULL_DASH is set in BuildConfig.h
// RouteMission - AUTONOMOUS mission B facade -> right turn -> across the open area ("open sea") to its end wall
// (version 3, 2026-11-07 evening, after campus_2). NO CAMERA any more.
// [Kethan] - straight driving = gyro heading hold + measured trim + failsafe (DriveStraight, Kethan's PD)
//   - leg 1 follows the LEFT wall at the start distance (LiDAR, offset 83 - verified on campus_2: wall held
//     1.57-1.59 m for 20 m); pillars are counted and logged
//   - the right turn starts BY ITSELF after turnAtM metres (campus runs 1 + 2: the operator chose 20 m both times);
//     "Turn now" on the page starts it earlier, "Turn later +1 m" delays it
//   - TURN (campus_2: the full pivot locks after 4-7 deg at the turn spot, the same pivot turned 42 deg/s on the open
//     sea): tactics in a cycle - full pivot, forward swing, shift 0.3 m, pivot, rolling arc, shift ... - each kept
//     as long as the gyro shows progress, changed when it stalls. Per-wheel ramps (GentleDrive turn mode).
//   - forward speed 0.22; if the LiDAR shows the rover is NOT moving while driving -> speed raised step by step
//     (max +0.10), lowered again once it moves
//   - end wall only while the rover is level (campus_2: a +9 deg bump at a kerb made the LiDAR see the ground at
//     1.3 m -> fake end wall 10 m before the real one)
//   - LEG 3 (add-on): at the open-sea end wall -> turn right (same turn tactics) -> follow the wall on the LEFT
//     (same wall follower as leg 1) -> stop when that wall ENDS (no wall seen for wallEndM of travel), or at a wall
//     ahead, or after leg3MaxM
//   - people in front: stop, wait until clear for 2 s, continue on the same heading (no swerving)
// Everything is logged (MissionLog). Camera fields of the log now carry: turn tactic, turn cycles, speed boost,
// measured motion.
#ifndef ALIGN_MIN_D
#define ALIGN_MIN_D 0.60f
#endif
#ifndef AP_FALLBACK
#define AP_FALLBACK false
#endif
#ifndef V22_REJECT_UNCONFIRMED_K_FACE
#define V22_REJECT_UNCONFIRMED_K_FACE 1 // broad face/steps alone are not proof of the K glass after the I pole
#endif
#ifndef V22_POLE_SEARCH_LIMIT
#define V22_POLE_SEARCH_LIMIT 0   // [v23.6] off: distance end (user rule); turn pieces burned the 14 m budget (sim). K face / face guard end it
#endif
#ifndef V24_US_LOW_OBST
#define V24_US_LOW_OBST 1   // [v24] front US agrees 3x < 45 cm -> obstacle at once (below the LiDAR beam)
#ifndef V24_LM_CP
#define V24_LM_CP 0        // [v24] Open Sea phases by landmark checkpoints (sign board/wall behind -> store front -> past it -> building/end wall), no distance windows, no max-distance end
#endif
#ifndef V25_US_FWD_GATE
#define V25_US_FWD_GATE 1  // [v25] no forward wheel command in any auto state after 3 agreeing front US readings < 40 cm, until backed off (park_low sim 6/8 -> 0/8 contacts)
#endif
#ifndef V24_SEA_BOARD_SIDE
#define V24_SEA_BOARD_SIDE 1   // [v24] Open Sea start: board close on the right with the own lane free = landmark, not obstacle; ease left (false run 05.12.)
#endif
#ifndef V25_LM_RANGE
#define V25_LM_RANGE 1     // [v25] Open Sea landmarks: proven range first; only if nothing is found, a 2nd look further (row 14 m, walls 16 m), same gates; safety ranges unchanged
#endif
#ifndef V25_POLE_CORNER
#define V25_POLE_CORNER 1  // [v25] leg 4: corner stop with own lane free and the object on one side -> car-like turn away (Campus 24 pole loop)
#endif
#ifndef V25_LIFT_LOCK
#define V25_LIFT_LOCK 1    // [v25] lifted while standing (vibration with wheels 0) -> PAUSED until Resume on the page
#endif
#ifndef V25_PARK_REAR_US
#define V25_PARK_REAR_US 1 // [v25] H park reverse pieces also stop on the back US (< 40 cm, 2 of 3) or a pitch rise > 3 deg (steps below the LiDAR)
#endif
#ifndef V24_SIGNED_ODO
#define V24_SIGNED_ODO 0   // [v24] Open Sea distance = signed travel along the path (turn pieces no longer inflate it)
#endif
#endif
#ifndef V236_K_ANY_ANGLE
#define V236_K_ANY_ANGLE 1      // [v23.6] K glass met at any angle (face ahead) -> arc right onto it
#endif
#ifndef V23_STRAIGHT_TO_K_WALL
#define V23_STRAIGHT_TO_K_WALL 1
#endif
#ifndef V22_POLE_SEARCH_LIMIT_M
#define V22_POLE_SEARCH_LIMIT_M 14.0f // fail-safe cap; ramp-sector keep-out acts before the ramp
#endif
#ifndef V22_POLE_CLEARANCE_M
#define V22_POLE_CLEARANCE_M 0.50f // measured pole approach leaves 0.79 m ahead; lower clearance enables a safe starting arc
#endif
#ifndef V22_POLE_ARC_DIVISIONS
#define V22_POLE_ARC_DIVISIONS 4 // 9 car-like curvature candidates instead of 7
#endif
#ifndef V22_RAMP_KEEP_OUT
#define V22_RAMP_KEEP_OUT 1
#endif
#ifndef V22_RAMP_RANGE_MIN_M
#define V22_RAMP_RANGE_MIN_M 5.0f
#endif
#ifndef V22_RAMP_RANGE_MAX_M
#define V22_RAMP_RANGE_MAX_M 10.0f
#endif
#ifndef V22_RAMP_BEARING_OFFSET_DEG
#define V22_RAMP_BEARING_OFFSET_DEG -7.0f // measured from Campus21 scan relative to the corridor heading
#endif
#ifndef V22_RAMP_BEARING_HALF_DEG
#define V22_RAMP_BEARING_HALF_DEG 22.0f
#endif
#ifndef AP_BACK
#define AP_BACK true
#endif
#ifndef ALIGN_HI
#define ALIGN_HI 2.00f   // [v16c] was 1.75
#endif
#include <Arduino.h>
#include <ESPAsyncWebServer.h>
#include "Sensors.h"
#include "RoverLink.h"
#include "DriveStraight.h"
#include "WallFit.h"
#include "MissionLog.h"
#include "LineRef.h"

class RouteMission {
public:
  enum St : uint8_t { IDLE = 0, L1_FOLLOW, T1_ASK, T1_TURN, T1_SETTLE, L2_LOOK, L2_ASK, L2_ALIGN, L2_GO, HOLD, END_ASK,
                      MANUAL, PAUSED, DONE, L3_FOLLOW, L4_FOLLOW, AVOID, IH, RECOVER = 18, FINISHED = 19 };   // [v21_C9] RECOVER = auto-recovery ladder; FINISHED only after EV_PARKED at H
  enum Tac : uint8_t { TK_PIVOT = 0, TK_REST, TK_SWING, TK_ARC, TK_SHIFT, TK_BLEND, TK_ROLL, TK_CURVE };   // [v14] TK_ROLL from v12.6, TK_CURVE = v14 car-like / multi-point turn

  // ---- settings (page: Settings)
  float speed = 0.22f;        // campus_2: 0.25 a bit fast; boosted automatically when the rover does not move
  float turnAtM = 20.0f;      // leg 1: turn right after this distance (campus 1 + 2: the operator turned at 20 m)
  bool autoTurn = true;       // false: stop and ask at turnAtM (old behaviour)
  float leg2ExpM = 36.0f;     // open sea length (log_027: 36 m). End wall accepted after 85 % (v10; real ones: 37.8-49 m of 36 expected) of it
  float leg2MaxM = 50.0f;     // never drive more on leg 2
  float endWallM = 1.8f;      // stop this far from the end wall (v12: 1.5 -> 1.8, more room for the right turn; campus_11 request)
  float holdM = 0.60f;        // something closer -> stop and wait (people)
  float crabPriorDeg = 0.0f;  // LiDAR offset fixed -> no crab
  float crabGain = 0.7f;
  float lidarH = 0.25f;       // LiDAR height above the ground (from the ramp logs)
  float boostMax = 0.10f;     // max extra speed when the rover does not move
  bool leg3 = true;           // after the open sea: turn right + follow the left wall until it ends
  float wallEndM = 1.5f;      // leg 3: no left wall for this distance = the wall has ended (doors / gaps are shorter)
  float leg3MaxM = 60.0f;     // never drive more on leg 3
  // [Kethan] TURN LANDMARK (Kethan's turnLandmark, widened): the wide pillar/wall stub on the right at the end of B
  // [Kethan] (campus_2: near face 0.97 m right, ~0.6 m wide; Kethan's window 1.64-1.83 m behind = exactly where you turned).
  // Turn when its near face is pillarPastM BEHIND -> after the 90 deg right turn it stands ahead, ~pillarPastM to the
  // right. POSITIONING (state L2_ALIGN): roll slowly, steer to keep it pillarSideM on the right, STOP beside it,
  // then the open sea straight.
  bool usePillar = true;
  // OPEN-SEA ENTRANCE BOARD (campus_3: signboard on the right ~1 m, along the open sea): after the T1 turn the rover
  // rolls slowly until it sees it (right-side line fit), STOPS, moves sideways to boardSideM (pivot - roll - pivot)
  // and turns PARALLEL to it; that heading (+ boardOffsetDeg) is locked for the crossing. Measured live every run.
  float boardSideM = 0.60f;
  float boardOffsetDeg = 0.0f;
  bool leg4 = true;
  // v5 (campus4): the board lock was 9 deg off (campus_3: 5 deg the other way) -> NOT the heading reference any more.
  // Open-sea heading priority: wall behind / wall ahead (perpendicular) > board (parallel, +-5 deg gate) > gyro +
  // measured drift. Board line-up stop and end-board following are off by default.
  bool boardLineUp = false;
  bool startShift = true;     // v10.3: late turn -> stop, pivot 30 deg right, roll, pivot back BEFORE the open sea
  // v10.3 START ALIGNMENT (tools/sim_start_align.py): after EVERY right turn stop and measure the sign / pillar on the right.
  // 0.85-1.75 m (every good run: 0.9-1.6 m) -> nothing; else pivot 30 deg, roll, pivot back, measure again (max 3 rounds / 60 s)
  static constexpr float TURN_OK_DEG = 8.0f;
  float alignLo = 0.85f, alignHi = ALIGN_HI, alignTarget = 1.3f, alignMaxRoll = 1.6f;
  // v6 (campus5 + run.mp4): LANDMARK CORRIDOR. The tactile strip of the open sea runs parallel to a straight row of
  // permanent landmarks on its LEFT (trees in grates + stakes + sign / lamp posts, ~9-24 m) at ~6.5 m (campus_2 6.2-6.6,
  // campus5 on the strip 6.8), and to the far building front at ~3.0 m (~28-37 m). Both are followed like distant
  // walls: heading parallel + side distance. No gyro drift correction in the open sea (campus5: it caused the drift).
  bool useRows = true;
  float rowOffsetM = 7.3f;    // strip -> left landmark row (v7: 6.65 from campus_6; v12: +0.65 m away from the poles - rover 7 ended 1-1.5 m left of the tactile strip on the cobbles, campus_10.3 / campus_11 video)
  float bldOffsetM = 3.65f;   // v12: +0.65 m like the row (else the building section pulls the rover back left after 26 m)
  // v7 cross-track PID on the row distance (simulated V6 vs V7, tools/sim_open_sea.py): deg per m of side error,
  // deg per (m*s) integral (a constant sideways pull: slanted cobbles), deg per (m/s) damping. Integral max 4 deg.
  float seaKp = 10.0f, seaKi = 1.5f, seaKd = 20.0f;
  // v7 last leg (after T3): only the wall ahead-left within 15 deg of the expected direction counts (campus_6: the
  // old fit caught the corner and chased -45 deg instead of -80); close in to leg4WallM while driving ahead
  float leg4WallM = 1.0f;
  float leg3WallM = 0.6f;     // v8: leg 3 (wall after the open sea, before T3) closes in to this distance
  float nearMinInten = 0.0f;  // v8: LiDAR near-point intensity filter (0 = off; set from the logged near_inten)
  float seaTrimDeg = 0.0f;    // optional fixed heading trim (logs: no constant pull, mean -0.9 +- 2.5 deg) - leave 0
  bool useEndBoard = true;   // v10.3: end-board correction on (campus_10.3 request: if it goes wide it corrects with the board)
  float l4KeepM = 2.1f;       // v12: leg-4 walkway: left objects (benches, planter, building base) kept at this distance (c102_3 reached I at 1.8-2.3 m; campus_11 ran at 1.5-1.8 m on the cobbles)
  float ebTarget = 0.9f;      // m right of the rover at the end (board distance in the 6 good runs 0.7-1.3, median 1.2; rover 7 1.57, campus_9 1.74 = wide)
  float pillarPastM = 0.40f;   // v5c: turn this far past the pillar (was 0.60): crossing ~0.2-0.3 m closer to the pillar line
  float pillarSideM = 0.60f;
  float turnWinM = 5.0f;      // look for the turn pillar from (turnAtM - turnWinM); without one: turn at turnAtM + 2.5
  // v9 (log8): TURN STRUCTURE = the face beside the turn pillar running from the pillar line to >= 2.3 m right.
  // Turn this far past it (calibrated on the v8 turns of campus6 / test1 / test2 / campus5). The live pillar edge
  // refines it to the exact v8 timing (pillarPastM) when it agrees with the structure within 0.8 m.
  float structPastM = 0.60f;
  // v9 leg 4 (log8: at 0.22 the rover stood at the cobble -> interlock edge for 60 s; only CLIMB moved it)
  float l4Speed = 0.30f;      // forward power on leg 4 (interlock + ramp)
  float climbPow = 0.40f;     // edge assist push
  float speedAdj = 0.0f;      // page "slower / faster" (+-), added to the forward speed of every leg (not turns)

  // v12.2 OBSTACLE BYPASS: something stands STILL in front for avoidS seconds -> the rover goes around it: pivot to the
  // free side, roll diagonally, pivot back, drive past; then the leg's own distance control brings it back to its line.
  // Leg 1 (before the turn-search zone): to the right, away from the wall. Open sea (before the end zone): to the left,
  // then the existing start shift moves it back right. No room / it moves / anywhere else: it waits as before.
  bool avoidOn = true;        // page: /mis/set?avoid=0 switches it off
  float avoidS = 7.0f;        // seconds the obstacle must stand still (/mis/set?avoidt=..)
  // v12.3 (log mis_003: with holdM 0.6 the rover came to rest 0.30-0.35 m from a person): on the open sea (before its end
  // zone) it stops for something closer than this -> rest at about 0.7 m, and room for the bypass
  float seaHoldM = 1.0f;      // /mis/set?seahold=..
  // [Arjun] v13 LEARNED BLEND TURN (study 3, C6: T2 59 % -> 96-100 %, I 45 % -> 88-99 % in the sim) for the route turns T1/T2/T3:
  // swing (outer 0.5, inner 0) for 2.6 s, then rolling pivot (inner -0.5) - no stop between. Off = the v12 PIVOT-first cycle.
  bool blendTurn = true;      // /mis/set?blend=0 -> old cycle
  // [v14] CAR-LIKE TURNS (TK_CURVE). Defaults = CEM result (v14sim/cem_curve.py, worst-site objective, rules as constraints). A rate-controlled arc (inner wheel never backwards = no spot turn, gearbox) forward while
  // the corridor ahead is free; then, only where allowed, a reverse arc that keeps turning the same way, then forward
  // again (multi-point turn, like a 3-point / H test). Bit n of curveSet = use it for _turnNo n (1 T1, 2 T2, 3 T3, 5/6
  // [Ghanshyam] v12.7 steps / K wall, 10 start orient, 12 I->H turns). 0 = off (v13 behaviour, proven bit-identical).
  uint16_t curveSet = 0xFFFF;      // /mis/set?curve=<mask>  (v14 field profile: 0x140E = T1 T2 T3 orient I->H)
  bool curveBack = true;      // /mis/set?cback=0 -> forward arcs only. Reversing is never used for turns 5, 6, 11, 12.
  float curveRate = 11.0f;    // wanted turn rate deg/s (crate); rover 7 arcs: 6-9 deg/s median (B5)
  float curveOut = 0.50f;     // outer side command (cout) - full power is allowed for turns
  float curveV = 0.20f;       // forward speed while turning (cv)
  float curveFrontM = 0.60f;  // a forward piece ends with this little corridor ahead (cfront)
  float curveRearM = 0.50f;   // a reverse piece ends with this little corridor behind (crear)
  float curveBackM = 0.80f;   // longest reverse piece (cbackm) [v16.1] was 0.50
  float curveFwdM = 0.70f;  // [v16.1] was 1.00    // longest forward piece when a reverse piece is allowed (cfwdm); else forward until the corridor ends
  float curveLookM = 0.30f;   // [v14.1]: swept-arc look-ahead per check (clook)
  float curveD0 = 0.35f;     // [v14.1]: wheel difference every piece starts with (cd0) = steering lock
  uint8_t curveMaxN = 20;     // most pieces before the old tactics take over (cmaxn)
  bool cornerGuard = true;  // [v14.2]: legs 1-2 emergency stop also when the straight footprint (0.53 m ahead, rover width) hits a point (cg)
  float _kVadd = 0;          // [v15] learned extra turn power (auto speed), kept between turns
#ifndef V17A_FIX
#define V17A_FIX 1         // [v20 A4] merged v17_A turn fix (reverse piece window starts at full reverse speed, learned steering lock); 0 = v19
#endif
  float _kDl = 0;            // [v17A] learned steering lock: understeer seen (split at its limit) -> later turns start at the full split
  float _kWinD = 0;          // [v17A] reverse piece: distance at the start of the no-motion window
  bool _kRevUp = false;      // [v17A] reverse piece: output has reached the commanded reverse speed
#ifndef WHEEL_FLOOR
#define WHEEL_FLOOR 1      // [v21 C1] all wheels drive: every moving command keeps the inner wheel >= WHEEL_MIN with the outer's sign and |l-r| <= WHEEL_DIFF*max(|l|,|r|) (final clamp in update + GentleDrive); 0 = v20
#endif
#ifndef WHEEL_MIN
#define WHEEL_MIN 0.05f
#endif
#ifndef WHEEL_DIFF
#define WHEEL_DIFF 0.80f   // [v21 C1] Prakash wheel-difference clamp
#endif
#if CAS_FULL_DASH || defined(HOST_BUILD) || !AR_FLASH_CONST
  bool wheelFloor = WHEEL_FLOOR;
#else
  static constexpr bool wheelFloor = WHEEL_FLOOR; // [v21_INT] default minimal page cannot change this at runtime
#endif
  void _wheelRule(float& l, float& r) const;   // [v21 C1] final output clamp
  // [v23.3] the v21-v23 changes (wheel floor, inner-wheel minimum, gearbox gate, speed boost, T3 free sweep, rolling
  // heading arc, auto recovery, US_BLIND, wall median filter) act ONLY once the Block I pole is detected (I -> K -> H).
  // Everything before it - leg 1, T1, OPEN SEA, T2, leg 3, T3, leg 4 up to the pole - drives exactly like v20.
  bool v23Drive() const { return _leg == 4 && (_poleFound || _poleUsed || _a1Conf || _l4Ph >= 20); }
  bool wheelFloorNow() const { return wheelFloor && v23Drive(); }
#ifndef T3_SWEEP
#define T3_SWEEP 0         // [v20 A4] OFF by default (box-10 sim: fails drift/keep-out acceptance, see A4/REPORT.md); 1 = T3: start as soon as the left is really open (no 1.5 m run-on), ONE long forward arc, reverse only at an obstacle; 0 = v19
#endif
#ifndef T3_RMAX
#define T3_RMAX 2.5f       // [v20 A4] largest T3 sweep radius tried (m); the largest radius whose swept 90 deg arc is free in the scan is used
#endif
#ifndef T3_RMIN
#define T3_RMIN 1.25f      // [v20 A4] smallest sweep radius tried; nothing free down to it -> the v19 multi-point turn (+ v17A fix)
#endif
#ifndef T3_OPEN_DEB
#define T3_OPEN_DEB 0.30f  // [v20 A4] left open for this much travel (m) = the wall ended (doors / gaps never cleared the whole box in campus 5-19)
#endif
#ifndef T3_LONG
#define T3_LONG 1          // [v20 A8: ON, T3_FWD 1.5 per A4 r2 recommendation] [v20 A4 r2] T3: early trigger (left open, no run-on) + long forward pieces (T3_FWD) + forward-drift guard (T3_DMAX); 0 = v19
#endif
#ifndef T3_FWD
#define T3_FWD 1.5f        // [v20 A4 r2] longest T3 forward piece when a reverse piece is allowed (v19: curveFwdM 0.70)
#endif
#ifndef T3_DMAX
#define T3_DMAX 1.5f       // [v20 A4 r2] keep-out guard: a T3 forward piece ends once the rover is this far ahead of the turn start along the leg-3 line (the cobbles right of the leg-4 path)
#endif
#ifndef T3_FREE
#define T3_FREE 1          // [v21 C6, user decision] ON: ONE long forward T3 sweep; T3 forward pieces without a length cap (only obstacle / arc / drift guard end them); 0 = v20 (T3_FWD cap)
#endif
#ifndef T3_STUCK_S
#define T3_STUCK_S 180     // [v21 C6] no sweep progress this long -> STUCK message (lift + place ahead), keeps trying
#endif
#if CAS_FULL_DASH || defined(HOST_BUILD) || !AR_FLASH_CONST
  bool t3Free = T3_FREE;
#else
  static constexpr bool t3Free = T3_FREE; // [v21_INT] T3 behavior is fixed by its compile switch in the field build
#endif
  uint32_t _t3PrgMs = 0, _t3HoldMs = 0; bool _t3Stuck = false;   // [v21 C6]
  bool t3Long = T3_LONG;
  float _t3Fx = 0, _t3Yaw0 = 0, _t3YawNow = 0;  // [v20 A4 r2] T3: distance ahead of the turn start along the leg-3 heading, that heading
  bool t3Sweep = T3_SWEEP;
  float t3Rmax = T3_RMAX;
  float _t3R = 0, _t3Rate = 0; // [v20 A4] chosen sweep radius / its turn rate (deg/s); 0 = no sweep this turn
  float _t3WinD = 0;           // [v20 A4] sweep: piece distance at the start of the progress window
  uint8_t _t3Regrip = 0;      // [v20 A4] sweep re-grips (stop + same arc) so far
  float _t3OpenFrom = -1;      // [v20 A4] leg distance where the left became open
  float _cRate() const { return _t3R > 0 ? _t3Rate : curveRate; }   // [v20 A4] wanted car-like turn rate of this turn
  bool _t3LeftOpen(const Sensors& s) const;
  float _t3Radius(const Sensors& s, float toGoDeg) const;
#ifndef SO_PASS
#define SO_PASS true
#endif
#ifndef SO_AWAY
#define SO_AWAY true
#endif
#ifndef SO_FWD
#define SO_FWD 0.70f   // [v16c] was 1.00: shorter forward pieces in the start orient = less drift off the wall (ORIENT seed 8 drifted 3 m away)
#endif
#ifndef SO_BACK
#define SO_BACK 1.00f
#endif
  float soFwdM = SO_FWD;      // [v16b] start orient: longest forward piece
  float soBackM = SO_BACK;    // [v16b] start orient: longest reverse piece (forward ~ reverse = the orient turns in place)
  float curveInMin = 0.05f;  // [v16] inner wheel never below this (all wheels drive)
  uint16_t curveRestMs = 600;  // [v14.3] gearbox: stand still this long (ms) before every change of direction in the car-like turn; >0 also = never pivot after too many pieces (crest)
  float curveVb = 0.20f;      // [v14.3] reverse speed of the car-like turn (cvb)
  uint8_t curveUsCm = 35;     // [v14.2]: front ultrasound below this (cm) blocks the forward arc; 0 = off (cus). Only inside TK_CURVE.
  // [v14.1] T1 (user request + 5 logs, t1_landmarks.json: B/C gap 6.9 m, bin + sign 5.25 m after the C wall, turn start
  // 6.1-7.5 m (median 6.4) after the gap end): no structure -> turn by distance after the gap instead of asking; car-like
  // T1 may start t1EarlyM before the target; a wrong turn (wide wall < 1.3 m ahead in the first 4 m of leg 2) -> turn back,
  // resume leg 1 and look again 3 m further. Asking is the last resort (no gap anchor, or the 2nd wrong turn).
  bool t1v14 = true;         // /mis/set?t1v=1
  float t1GapM = 6.4f;        // t1gap
  float t1EarlyM = 0.5f;      // t1early
  bool soV14 = true;          // [v14] start orient: up to 5 rounds of <= 90 deg, wall search to 6 m, rolling turn (so14=0 -> v13)
  // [Prakash idea, own code] [Arjun] v13 HEADING ANCHOR (idea from Prakash v3, own code): complementary filter gyro + wall line. The gyro drift measured
  // against the straight B wall on leg 1 (DriftEst, until now logged only) is fed forward into the open-sea path direction
  // while driving; the rear-wall / end-wall references (types 1/2) still pull it back (max 0.5 deg per scan).
  bool headAnchor = true;     // /mis/set?anchor=0 -> off (v12)
  // [Arjun] v13 bypass KEEP-OUT (v13sim map.json, D3: a v12.3 bypass from the T1 light band ended on the T1_south_east setts).
  // Open sea: setts beside the 1.5 m band until ~8.5 m, the funnel to the end wall narrows from ~26.5 m. A bypass (left,
  // up to 1.4 m sideways + 0.4 m half-width/margin, up to ~3.5 m forward) may only START with dist2 in [avLoM, avHiM].
  float avLoM = 11.0f;        // /mis/set?avlo=..  (8.5 m + 1 m margin + odometry over-count)
  float avHiM = 26.0f;        // /mis/set?avhi=..  (funnel edge at the max lateral ~30.3 m - 3.5 m reach - 1 m)
  // [Ghanshyam] v12.6 ROLLING TURN (gearbox: no spot turn). Only the right turn at the open-sea end wall so far. The rover does not
  // stop: the outer side speeds up and the inner side slows down just as much as the gyro needs to show rollRate.
  // Logs v12.2 / v12.3: spot turn 45-85 deg/s loose but 1-2 deg/s locked; one side standing 7-9 deg/s to the right.
  bool rollOn = false;        // [v14] default OFF (not driven); /mis/set?rt=1 -> on
  float rollRate = 15.0f;     // wanted turn rate, deg/s (rtrate)
  float rollOut = 0.45f;      // outer side: highest command (rtout)
#if WHEEL_FLOOR
  float rollIn = WHEEL_MIN;   // [v21 C1] inner never 0 (all wheels drive); v20: 0.0
#else
  float rollIn = 0.0f;        // inner side: lowest command; 0 = never backwards, below 0 = slow reverse allowed (rtin)
#endif
  float rollStartM = 2.6f;    // the turn starts this far from the end wall instead of endWallM (rtstart)
  float rollStallS = 3.0f;    // given up when a window of this length shows too little progress (rtstall)
  bool rollSpot = true;       // given up -> the old turn tactics (spot turn = last resort); false -> pause (rtspot)
  // [Ghanshyam] v12.7 ROUTE AFTER BUILDING I (logs v12.5 mis_001 + mis_002 with marks, photos, video). Three more stretches, driven as
  // phases 4-6 of leg 4 (the distance restarts at each):
  //   4  from the top of the ramp: drift right to x5WallM from the Building I wall (the second ramp with its handrail
  //      posts reaches 1.65-1.8 m out from that wall), on beside the ramp's side wall; the three steps show as a flat face
  //      ahead -> right turn x5TurnM before it. The LiDAR sees a face about 1.3 m BEHIND the bottom step (the ultrasound
  //      read 0.43 m where the LiDAR read 1.75 m), and a grooved strip the rover cannot cross lies in front of the steps.
  //   5  along the steps, then Building K (glass, then concrete) on the left, never closer than x6MinM; the wall ahead at
  //      its end -> right turn x6TurnM before it
  //   6  that wall on the left at x7WallM; stop when the narrow post ahead-right is x7StopM ahead (3.05 m from the wall
  //      in both logs; an earlier post passes 4.5-4.9 m from it), or after x7MaxM
  bool extOn = true;         // [v14] default OFF; use /mis/set?post=2 (or ext=1)   [v16.1] default ON = the I->H route from the Block I pole (candidate A, sim winner); post=1 = the v13 ihAuto route (candidate B)
  float x5WallM = 2.3f;       // x5wall
  float x5TurnM = 3.8f;       // x5turn (the turn starts about 0.3 m later: 3 scans to confirm the face)
  float x6MinM = 2.0f;        // x6min
  float x6TurnM = 2.6f;       // x6turn (same 0.3 m: the last wall is then about x7WallM to the left)
  float x7WallM = 2.3f;       // x7wall
  float x7StopM = 1.3f;       // x7stop  [v16.1] 1.0 -> 1.3: the leg-4 guard holds at 1.0 m, the post stop must come first
  float x7MaxM = 10.0f;       // x7max  [v16.1] 8 -> 10: in the sim map the post is 7-8.5 m after turn 6

  bool begin(AsyncWebServer* server, MissionLog* log);
  // every loop pass, BEFORE GentleDrive. pad = drive pad command (manual / takeover). emergency = fast ramp.
  // wheels = true: turn mode (GentleDrive ramps each wheel on its own)
  void update(const Sensors& s, RoverLink& rover, float padL, float padR, bool padActive,
              float& l, float& r, bool& emergency, bool& wheels);
  void noteOutput(float l, float r, float dt);
  void fillLog(MissionLog::Sample& d, const Sensors& s, const RoverLink& rover) const;
  bool active() const { return _st != IDLE && _st != DONE && _st != FINISHED; }
  bool orienting() const { return _soOn; }
  // [v20 A8] GentleDrive v17A fast rises only here: T1-T3 / realign turns, start orient / align, I->H turns, K reverse arc,
  // A1 approach, v19 pole manoeuvre, H park (A2 and v17C). Ordinary following / HOLD pull-away = v19 ramp.
  bool gdTurn() const {
    if (_st == T1_TURN || _st == T1_SETTLE || _soOn || _apOn) return true;
    if (_st == IH) return _ihPh == 0 || _ihPh == 3 || _ihPh == 5 || _ihPh == 9;
    if (_st == L4_FOLLOW) return _hpPh || _parkPh >= 3 || _kRevPh || (a1Pole && _a1Ph) || (_l4Ph == 20 && _aStep == 3 && !_pmDone);
    return false;
  }   // [v14] the start timer must not be set / fire while the start orient runs
  bool manual() const { return _st == MANUAL; }

private:
  void _go(uint8_t st);
  void _pause(const char* why);
  void _ask(uint8_t st, const char* q);
  float _front(const Sensors& s);
  bool _near(float lim, uint32_t now);
  void _leg1(const Sensors& s, float& l, float& r);
  void _pillars(const Sensors& s);
  void _startTurn(const Sensors& s, float tgt);
  bool _turn(const Sensors& s, float tgt, float& l, float& r);   // true = done (tactics, see .cpp)
  void _tac(uint8_t t, const Sensors& s);
  void _motion(const Sensors& s, uint32_t now);
  float _cruise() const {                     // v9: no automatic speed-up; base (leg 4: l4Speed) + your override
    const float b = (_leg == 4) ? ((_l4Ph >= 2 && _l4Ph < 4 && _rampSeen) ? fmaxf(l4Speed, 0.35f) : (_l4Look && _l4Ph < 4 ? fminf(l4Speed, l4LookSpeed) : l4Speed)) : speed;   // [v17B] look mode: slow
    const bool straight = _st == L1_FOLLOW || _st == L2_GO || _st == L3_FOLLOW || _st == L4_FOLLOW;
    const bool protectedPhase = _rhOn || _pmOn || _a1Ph || _hpPh || _parkPh || _kRevPh || _gSlow ||
                                (_st == L4_FOLLOW && (_l4Ph == 20 || (_l4Look && _l4Ph < 4)));
    const float autoBoost = straight && !protectedPhase ? _boost : 0.0f;
    const float v = (_gSlow ? fminf(b, l4LookSpeed) : b) + speedAdj + autoBoost; return v < 0.12f ? 0.12f : (v > 0.45f ? 0.45f : v);
  }
  void _startLeg2(const Sensors& s);
  void _startLeg3(const Sensors& s);
  void _endWall(const Sensors& s);              // open-sea end wall reached: leg 3 turn, or stop
  void _xStart(uint8_t ph, float dir);          // [Ghanshyam] v12.7: begin phase 4 / 5 / 6 of leg 4 on the direction dir
  void _xWalk(const Sensors& s, uint32_t now);  // [Ghanshyam] v12.7: one 250 ms step of those phases
  bool _xFace(const Sensors& s, float maxM) const;   // [Ghanshyam] v12.7: flat face ahead (steps / end wall) within maxM
  void _finishRoute(const char* why);
  void _afterTurn(const Sensors& s);            // what comes after a finished turn (by _turnNo)
  void _startLeg4(const Sensors& s);
  void _realign(const Sensors& s, float tgt, const char* why);   // stop + pivot to tgt, then back to the same leg
  bool _frontIsWallLine(const Sensors& s) const;                 // front blocker = the followed left wall (not a person)
  bool _boardFit(const Sensors& s, float dMin, float dMax, float& dir, float& dist) const;
  void _leg4Wall(const Sensors& s, uint32_t now);   // v7: wall detection for the last leg
 public:
  // [v25] self-calibration (RoverCal.h): stored trim / crab in, leg-1 measurements out
  void applyCal(float trim, float crab) { _ds.trim = trim; _ds.clearLearned(); crabPriorDeg = crab; }
  uint8_t leg() const { return _leg; }
  float calTrimTotal() const { return _ds.totalTrim(); }
  float calLearned() const { return _ds.learned(); }
  float calCrab() const { return _crabN >= 6 ? _crabEst : crabPriorDeg; }
  int calCrabN() const { return _crabN; }
  float calDriveS() const { return _ds.driveSeconds(); }
  float calPitch0() const { return _pitch0; }
  void climbRequest() { _climbReqMs = millis(); }    // v8: page "climb" button held (called from the web task)
  // [v19_T] three-tap start (TapStart.h, run by the sketch): the SAME request as the phone START (no EV_TIMER)
  void tapStartRequest() { if (_log) { if (!_log->active()) _log->start(); _log->event(MissionLog::EV_TAP_START); } _cmd = 1; }
  float tapG = 6.0f, tapThr = 2.0f;                     // [v19_T] /mis/set?tapg= tap threshold m/s^2
  volatile bool tapCancel = false;       // [v19_T] STOP or /mis/tapoff (page Cancel); the sketch clears it
  float tapPk = 0;                       // [v20_A11] peak of the last spike (status JSON tap[4])
  uint8_t tapPh = 0, tapN = 0, tapLeft = 0;   // [v19_T] for the status JSON: phase 0 off/1 listen/2 countdown, taps, s left
  void startRequest() { _cmd = 1; _timedMs = millis(); if (!_timedMs) _timedMs = 1; }   // [v14] never "| 1" (hard rule: a time 1 ms in the future wraps "now - t")   // [Ghanshyam] v12.5: the start timer presses "Start mission" (1 = C_START in the .cpp)
 private:
  bool _guard(const Sensors& s, uint32_t now, bool& emergency);  // front: wall -> realign, else people rule (HOLD)
  bool _landmark(const Sensors& s, float& nearBehind, float& nearRight, int maxDeg = 162) const;
  bool _rightAhead(const Sensors& s) const;   // v10.2: a pillar on the right is still ahead of (rover - pillarPastM): do not turn yet (v6 timing)
  bool _frontWall(const Sensors& s, float maxM) const;   // [Kethan] flat wall ahead (Kethan's frontWallWithin)
  bool _frontWallWide(const Sensors& s, float maxM) const;   // v9: open-sea end wall must be >= 1.1 m to each side
  // v9 turn structure (see .cpp)
  int _usMed() const;                                    // v10: median of the last 3 front ultrasonic readings (cm)
  void _structReset();
  void _structAdd(const Sensors& s);
  int _structDetect(float ahead, float* pos, int maxN) const;
  void _structWin(float& lo, float& hi) const;
  void _structUpdate();
  float _structChoice(uint8_t nMin, float spread) const;
  // v9 leg 4
  void _l4Walk(const Sensors& s, uint32_t now);          // after the leg-4 wall: walkway, railing corridor, ramp
  bool _edgeAssist(const Sensors& s, uint32_t now, float& l, float& r, bool& wheels);   // true = it drives now
 public:
  void speedStep(int d) { if (d == 0) speedAdj = 0; else speedAdj = fmaxf(-0.10f, fminf(0.15f, speedAdj + 0.02f * d)); _spdEv = true; }
 private:
  String _statusJson(const Sensors& s, const RoverLink& rover);
  // v12.2 obstacle bypass (see the settings above)
  bool _avoidLane(const Sensors& s, float side, float& lat) const;   // free lane beside the obstacle? lat = sideways move (m)
  bool _avoidStart(const Sensors& s, uint32_t now);                  // called from HOLD; true = the bypass has started
  void _avoid(const Sensors& s, uint32_t now, float& l, float& r);   // state AVOID
  bool _avoidSee(const Sensors& s, float& clear, float& ahead) const;   // [Ghanshyam] v12.4: the obstacle as the LiDAR sees it now (gap to the side, how far ahead)
  uint8_t _avPh = 0, _avBack = 0, _avTry = 0; bool _avAbort = false;             // phase: 0 pivot out, 1 diagonal, 2 pivot back, 3 pass
  float _avSide = 1, _avLat = 0, _avAng = 0, _avRoll = 0, _avPass = 0, _avFrom = 0, _avHead = 0, _avRef = -1, _avD = 0, _avTgt = 0;
  uint32_t _avMs = 0, _avBlkMs = 0, _avEndMs = 0, _avScanMs = 0;
 public:
  // [Arjun] v13 I -> H (wk47 D7, taught on Campus12 612-1059 s): after the Block-I stop the rover drives to the H bin on its own.
  // Every segment ends on a LiDAR landmark AND an odometry window; window exceeded = gentle stop + manual.
#if CAS_FULL_DASH || defined(HOST_BUILD) || !AR_FLASH_CONST
  bool ihAuto = false;        // [Arjun] v13: opt-in /mis/set?ih=1 (off = stop at I, drive manually)
#else
  static constexpr bool ihAuto = false;   // [v21_C9] flash: only the CAS_FULL_DASH URL keys can choose the v13 route
#endif
  // [v20 A3] SAFETY GUARDS (all switches; /mis/set?sg=0|1, stip=0|1, us45=0|1)
  //  IMU (every driving state incl. HOLD and I->H): level baselines = 4 s and 20 s low-pass (frozen while the rate > 8 deg/s) + the
  //  level at the start of driving; nose-DOWN deviation against the LOWEST of the three (coming back off a bump is no tip), roll
  //  against the closest one. rate > 25 deg/s for 150 ms with the angle really moved (pitch <= -6 nose down / |roll| >= 13) -> STOP
  //  (pause "tilt"); nose-down / roll deviation > 18 -> STOP; > 12 -> SLOW (wheel commands x safeSlowK). Nose-up (edge climbs,
  //  the Block I ramp) is NOT guarded by the rate/angle stop (the old |pitch - pitch0| > 18 tilt stop stays).
  //  LiDAR tipping cue: >= 5 front beams (+-16 deg) < 1.5 m within 40 cm of each other that APPEARED in this scan while the nose is
  //  >= 6 deg down -> STOP, and these returns are not removed as 'ghosts' in _front() any more.
  //  45-deg ultrasonic usCm(4): A10 found it NOT reliable for drop detection -> no stop; optional advisory CRAWL only in the
  //  I->H H-wall phase (_ihPh 10), default OFF.
  bool safeOn = true;          // sg
  bool safeTip = true;         // stip
  bool us45Crawl = false;      // us45 (A10: advisory only)
  float safeRate = 25.0f, safeSlowDeg = 12.0f, safeStopDeg = 18.0f, safeSlowK = 0.6f;
  bool _sfInit = false, _sfLevelSet = false, _sfSlow = false, _sfTip = false; uint32_t _sfMs = 0, _sfRateMs = 0, _sfArmMs = 0;
  float _sfPf = 0, _sfRf = 0, _sfPs = 0, _sfRs = 0, _sfPl = 0, _sfRl = 0, _sfPp = 0, _sfRp = 0, _sfDp = 0, _sfDr = 0; uint8_t _sfPrevNear = 99; uint32_t _sfScanMs = 0;
  int _u45[4] = {0, 0, 0, 0}; uint8_t _u45I = 0, _u45N = 0; float _u45Floor = 0; uint8_t _u45FloorN = 0; int _u45Last = -1; bool _u45Crawl = false;
  const char* _safety(const Sensors& s, uint32_t now, bool drivingState);   // nullptr = fine, else the stop reason
  void _us45(const Sensors& s, float l, float r);
  float ihPitchAbort = 2.5f;  // /mis/set?ihpitch= (D9 may revise)  // after the H turn: |pitch - pitch at H| (1 s low-pass) above this for 1 s = 2nd ramp -> stop
 private:
  void _ihStart(const Sensors& s, uint32_t now);
  void _ih(const Sensors& s, uint32_t now, float yaw, float& l, float& r, bool& wheels);
  void _ihGo(uint8_t ph, float yaw);
  uint8_t _ihPh = 0, _ihCnt = 0, _ihNewN = 0; bool _ihTurnPiv = false, _ihHold = false, _ihHasDir = false;
  float _ihO0 = 0, _ihTgt = 0, _ihWant = 0, _ihTurnTgt = 0, _ihTurnD = 1, _ihRail = 0, _ihWall = 0, _ihDir0 = 0, _ihDRef = 0, _ihDSet = 0;
  float _ihNewA = 0, _ihNewD = 0, _ihPLp = 0, _ihPBase = 0, _ihTYaw = 0;
  float _ihLineO = 0; bool _ihCreep = false, _ihNoCurve = false;   // [v14] curb keep-out; I->H curve turn given up
  // [v16.1] THE BLOCK I POLE IS THE START MARKER OF I->H (user decision). Leg 4 from the ramp on: the guard holds 1 m short of
  // anything; a NARROW object (LiDAR width < poleW, one blob, nothing beside it) that stays still poleS seconds = the pole ->
  // EV_I_POLE and the I->H route starts there. Wider or moving things = the ordinary hold (people: stop and wait).
  bool poleOn = true;
  // [v17B] leg 4 (campus_16: _l4Dir crept 103 -> 114 deg along the benches, opening steered 114 -> 129, never phase 2):
  float l4DirTolDeg = 4.0f;   // the walkway direction may follow left lines only +-this from the phase-1 start direction
  float l4CorrMinM = 20.0f;   // corridor (right railing + I wall) seen AHEAD from this leg distance (corridor entrance at 26-29 m in 3 logs)
  float l4GapMinM = 24.0f;    // ramp opening accepted only from this leg distance (and with the step line seen)
  float l4AskM = 34.0f;       // no phase 2 after this distance (corridor ~29 m + 5 m) -> ask; ramp not seen after l4AskM + 8 -> ask
  float l4PoleM = 38.0f;      // auto pole detection / "Continue I -> K -> H" only after the ramp or from this distance
  float l4LookSpeed = 0.22f;  // "look for the I wall" mode: slower forward power
  float l4LookWallM = 1.5f;   // look mode: keep the I wall at this distance on the left
  float poleS = 6.0f, poleW = 0.40f;   // still for poleS (people sway and walk; a person standing perfectly still side-on looks the same - see ih_REPORT.md)
  bool ihCurve = true;        // [v16.1] I->H turns = the car-like TK_CURVE turn (_turnNo 14); false = the v13/v14 rolling turn (opposite wheels)
  bool ihPost = true;         // [v16.1] I->H phase 10 ends at the narrow H post (x7StopM); false = the v13 bin rule (2 beams < 0.6 m)
  uint32_t _aRestMs = 0;
  float aLeftM = 1.8f, _aOpenAt = 0, _aLineAt = 0;
  // [v17C] landmark I->K->H + PARK at H
  float parkFaceM = 3.0f, parkRearM = 1.0f, _parkAway = 0, _parkD0 = 0; uint8_t _parkPh = 0, _parkTry = 0, _aLostN = 0, _kFacN = 0, _hFaceN = 0; bool _khere = false;
  uint32_t _parkMs = 0, _parkWaitMs = 0;
  void _parkStart(const Sensors& s); void _parkNext(const Sensors& s, uint32_t now); void _parkBack(const Sensors& s, uint32_t now, float yaw, float& l, float& r);   // [v16.1] A: drive this far past the left opening before the left turn
  bool _ihRealign = false; uint8_t _ihFsN = 0;
  bool _ihAsk = false, _poleUsed = false, _ihTurnOn = false; uint32_t _poleMs = 0, _aChkMs = 0; float _poleX = 0, _poleY = 0, _aDir = 0; uint8_t _aStep = 0, _aOpenN = 0, _aBoxN = 0;
  bool _narrowAhead(const Sensors& s, float& x, float& y, float& w) const;
  bool _xFaceLine(const Sensors& s, float maxM, float minA = 45.0f) const;
  float _faceDir(const Sensors& s, float maxM, float expect, float fallback) const;
  void _poleRoute(const Sensors& s, uint32_t now);
  void _aStart(const Sensors& s);
  void _aJog(const Sensors& s, uint32_t now);
  uint32_t _ihMs = 0, _ihChkMs = 0, _ihWinMs = 0, _ihClearMs = 0, _ihHoldMs = 0, _ihPHiMs = 0;
  float _avClear = 0, _avAheadM = 0; bool _avSeen = false; uint8_t _avLost = 0;   // [Ghanshyam] v12.4: last LiDAR measurement of the obstacle, scans without it

  MissionLog* _log = nullptr;
  DriveStraight _ds;
  volatile uint8_t _st = IDLE;
  uint8_t _prev = IDLE, _leg = 0;   // state before PAUSE / MANUAL / HOLD
  char _msg[96] = "", _q[96] = "";
  // requests from the web task
  volatile uint8_t _cmd = 0;        // see kCmd in .cpp
  volatile uint32_t _aliveMs = 0;
  // motion / sensing
  uint32_t _ubMs = 0;          // [v21 C5] since when the front ultrasonic reads < 20 cm (0 = not)
  float _wdBuf[5] = {0}; uint8_t _wdN = 0, _wdI = 0;   // [v21 C5] WALL_JUMPF distance buffer
  float _outV = 0, _outL = 0, _outR = 0, _dist = 0, _dist2 = 0, _tgt = 0, _rate = 0, _prevYaw = 0, _pitch0 = 0;
  float _frontM = 9.9f, _lidarFront = 9.9f;
  bool _slope = false, _usNearOn = false; uint32_t _usNearMs = 0;
  float _pitchLp = 0;
  uint32_t _levelMs = 0;            // last time the rover was NOT level (pitch transient) - end wall waits 1 s after it
  uint32_t _stMs = 0, _lastMs = 0, _wallMs = 0, _clearMs = 0, _endMs = 0;
  bool _clearOn = false, _endOn = false, _nearOn = false; uint32_t _nearMs = 0;
  // stuck detection (LiDAR ranges 1 s apart) + speed boost
  uint16_t _mvRef[Sensors::kLidarPoints]; uint32_t _mvMs = 0; bool _mvHave = false;
  float _mvMinV = 1, _motionM = -1, _boost = 0; uint8_t _stuckN = 0;
  // leg 1: wall + pillars + crab
  WallFit _wall = {false, 0, 0, 0, 0};
  bool _wallOk = false;
  float _dSet = 1.2f, _wallDir = 0, _askAt = 20.0f;
  float _wyBuf[5]; uint8_t _wyN = 0, _wyI = 0;
  uint8_t _pillarsN = 0; bool _pillarNear = false; float _lastPillarM = -9;
  float _rightOpenFrom = -1; bool _rightOpenLogged = false;
  float _crabEst = 0; uint8_t _crabN = 0;
  float _cs[10], _cd[10], _cb[10]; uint8_t _cN = 0, _cI = 0; float _nextCrabM = 0;
  // turn
  float _turnTgt = 0; uint8_t _turnTries = 0;
  uint8_t _tk = TK_PIVOT, _tkNext = 0, _tCycles = 0, _shifts = 0; uint32_t _tMs = 0, _tWinMs = 0; float _tYaw = 0, _tShiftD = 0;
  float _rollD = 0; uint32_t _rollMs = 0;            // [Ghanshyam] v12.6 rolling turn: wheel difference now, time of the last step
  bool _kBack = false; uint8_t _kN = 0, _kStall = 0;  // [v14] curve turn: reversing piece now, pieces done, stalls
  void _clear(const Sensors& s, float& fwd, float& rear) const;
  bool _arcFree(const Sensors& s, float d, bool back) const;
  bool _corner(const Sensors& s);                        // [v14.3]
  bool _kUsWas = false;   // [v14.1] swept-arc check
  uint32_t _kRestMs = 0;                              // [v14.3]: standing still before a reversal since
  uint32_t _kNearMs = 0;                              // [v14.2]: last time an object was < 0.5 m ahead (blind-zone memory)
  uint32_t _kWaitMs = 0;                             // [v14.1]: waiting for room (0 = not)   // [v14] free corridor ahead / behind (footprint + margin)
  float _xDir = 0; uint8_t _xN = 0, _xPostN = 0;     // [Ghanshyam] v12.7: direction of the stretch, face-ahead count, post count
  float _turnD = -1;
  uint8_t _bPh = 0, _bN = 0; bool _bBack = false;   // [Arjun] v13 blend turn: phase (0 swing, 1 rolling pivot, 2 roll-in, 3 retry), retries
  uint8_t _turnNo = 1;              // 1 = turn after leg 1, 2 = turn at the open-sea end wall
  bool _l3Seen = false; float _noWallFrom = -1;
  // turn pillar + aim after the turn
  uint32_t _tpMs = 0, _aimMs = 0, _aimSeenMs = 0; uint8_t _tpClear = 0;
  bool _tpTurn = false, _aimOn = false; float _tpY = 0, _tpX = 0, _aimDeg = 0;
  float _lateM = 0; bool _posMove = false;
  bool _apFwdDone = false; float _apFwdM = 0, _apFwdStart = 0, _apFwdRolled = 0;   // [v23.5] T1: roll forward until the sign board is abeam
  bool _apOn = false, _apTrack = false, _apFallback = false; uint8_t _apPh = 0, _apRound = 0, _apN = 0;
  float _apPX[8][24], _apPY[8][24], _apBase = 0, _apRoll = 0, _apRollStart = 0, _apTX = 0, _apTY = 0, _apE = 0, _apLate = 0, _apLastE = 99;
  uint8_t _apNs[8], _apHead = 0;
  uint32_t _apMs = 0, _apT0 = 0, _apMeasT0 = 0;
  // v10.3 START POSE (tools/sim_start_pose.py): placed anywhere / facing anywhere -> find the B wall, face away from it, then the pillar
  bool _apPlaced = false, _apPlaced0 = false; uint8_t _apOrient = 0, _apWn = 0; float _apBear[8], _apWd[8], _apYMin = -1.0f; bool _apWok[8];
  bool _wallLine(const Sensors& s, float& bearing, float& dist, uint16_t maxCm = 400) const;   // [v14] maxCm (start orient 2nd search: 600)
  // v10.3 mission-start orient (campus_10.3 start photos): placed anywhere / facing any way at the B facade -> find the wall, turn so it is on the LEFT, then start
  float _apSide = 0;   // [v16.1] sum of the post-T1 sign moves (m, + = right)
  float _t1At = -1, _t1Skip = -1; uint8_t _t1Back = 0, _t1WrongN = 0; uint32_t _t1WrongMs = 0;   // [v14.1] T1 recovery
  bool _soPass = false;  // [v16b] the start orient just confirmed the B wall (longest line) on the left
  bool _soFar = false;   // [v14] start orient searches to 6 m (after nothing within 4 m)
#ifndef US_BLIND_ON
#define US_BLIND_ON 1      // [v21 C5] Prakash v4 US_BLIND: FRONT ultrasonic < 20 cm for 800 ms while driving forward -> pause. Sides/back/45 deg excluded (false 3-19 cm runs in the field logs)
#endif
#ifndef WALL_JUMPF
#define WALL_JUMPF 1       // [v21 C5] Prakash v4 _wallFilter: leg-1 wall DISTANCE = median of the last 5 accepted fits (direction already had median-of-5 + jump rejection)
#endif
#ifndef SO_WALL6
#define SO_WALL6 1         // [v20 A4] the start / orient wall search reaches 6 m in EVERY round (longest-wall rule kept); 0 = v19 (4 m, 6 m fallback)
#endif
  bool _soOn = false; uint8_t _soN = 0, _soRound = 0; float _soBear[8], _soDist[8]; bool _soOk[8]; uint32_t _soMs = 0, _soT0 = 0;
  void _startOrient(const Sensors& s, uint32_t now);
  void _beginStartPose(const Sensors& s, bool placed);
  void _apAddScan(const Sensors& s);
  bool _apVote(float& x, float& y) const;
  void _apFinish(const Sensors& s, const char* msg);
  void _alignStart(const Sensors& s, uint32_t now, float& l, float& r); bool _tBack = false;   // v10.3: SHIFT goes backwards when the front is blocked   // v10.3: turn lateness vs the structure -> sideways move before the open sea
  uint32_t _posStopMs = 0; float _posLat = 0;
  float _tpEdges[7]; uint8_t _tpEN = 0;          // pillar front-edge position along leg 1 (odometry), per sighting
  float _shiftEndM = 0, _shiftOff = 0;                          // open-sea start: steer 10 deg right until this distance (sideways shift)
  // wall follower v4: separate scan / last-good timers, new-wall acquisition, consistent-jump (bend) acceptance
  uint32_t _wallScanMs = 0, _wallGoodMs = 0; uint8_t _acqN = 0, _jumpN = 0; float _acqDir = 0, _jumpDir = 0;
  // realign (stop + pivot) and where to go back to
  uint8_t _rlBack = 0; uint32_t _rlMs = 0; bool _dSetPending = false;
  // entrance board: 0 search, 1 sideways pivot, 2 sideways roll, 3 parallel pivot
  uint8_t _bp = 0, _bdN = 0; float _bdDir[7], _bdDist[7], _bdLockDir = 0, _bdRollM = 0, _bdRollStart = 0; uint32_t _bdMs = 0;
  // end board
  uint8_t _ebN = 0; float _ebKeep = 0, _ebDir = 0, _ebOff = 0; bool _ebOn = false;
  // v5 open-sea references + gyro drift
  DriftEst _drift1;                             // gyro drift measured on the leg-1 wall stretches
  float _mvT = 0, _lastMvT = 0;                 // driving time (s) - the BNO055 drifts only while driving
  uint32_t _refMs = 0; uint8_t _refType = 0, _refN = 0, _refI = 0; float _refBuf[5]; bool _rearSeen = false, _frontSeen = false;
  float _v25Gap = 9.9f;   // [v25] V25_US_FWD_GATE: remembered front gap (m) to a US-only object, odometry-updated
  float _frontBase0 = 0; uint8_t _refKind = 0; uint8_t _cp = 0, _cpHit = 0, _cpMiss = 0; bool _sbRight = false; uint32_t _sbMsgMs = 0; uint32_t _pcEscMs = 0, _pcWinMs = 0; uint8_t _pcEscN = 0; uint32_t _liftStillMs = 0, _liftSeq = 0; uint8_t _liftN = 0; uint32_t _prMs = 0, _prMsgMs = 0; int _prUs[3] = {999, 999, 999}; uint8_t _prI = 0; float _prPitch0 = 0;   // [v25] V25_PARK_REAR_US
  bool _parkRearStop(const Sensors& s, uint32_t now, uint32_t dt);   // [v25] V25_LIFT_LOCK   // [v25] V25_POLE_CORNER   // [v24] Open Sea landmark checkpoint
  float _latOff = 0, _refOff = 0, _seaEi = 0, _expDir = 0;
  // v8: rover-link wait (no pause), blocked retries, climb button
  uint32_t _ghostLogMs = 0, _usHistMs = 0; int _usHist[3] = {300, 300, 300}; uint8_t _usHistI = 0;
  bool _linkWait = false; uint8_t _blockN = 0, _escN = 0; uint32_t _climbReqMs = 0, _climbStartMs = 0; bool _climbOn = false; bool _rowSeen = false, _bldSeen = false;   // v6 corridor: side term + last offset   // last NON-zero reference (gap scans do not reset the drift segment)                        // heading when the end wall was first used (it may move it max +-5 deg)                // +1 left / -1 right, fixed at the start (no hunting across the target)
  // v9 turn structure: evidence grid (along 0.1 m x lateral 0.25 m from 0.8 m), candidates, gap anchor
  static const int kSA = 80, kSL = 12;
  uint8_t _sg[kSA][kSL]; int32_t _sgK[kSA];
  struct Cand { float a, S[9], d0, d1, last; uint8_t nS, n; };
  Cand _cand[6]; uint8_t _candN = 0;
  float _sLock = -1, _gapAnchor = -1, _lostAt = -1, _edges2[7]; uint8_t _e2N = 0; uint32_t _sgMs = 0;
  // v9 leg 4 phases: 0 wall, 1 walkway (wall ended), 2 railing corridor, 3 top of the ramp
  uint8_t _l4Ph = 0, _railN = 0; bool _rampSeen = false, _l4KeepSet = false, _railOk = false;
  float _l4Dir = 0, _l4Keep = 0, _railDir = 0, _railD = 0.6f, _l4Flat = 0, _l4PhStart = 0;
  uint32_t _rampMs = 0, _levelOkMs = 0, _railGoodMs = 0, _l4ScanMs = 0;
  float _l4DirBuf[48]; uint8_t _l4DirN = 0, _l4DirI = 0;   // v10.3 (campus_10.3): last 48 smoothed wall directions -> the median is the walkway heading
  float _l4ObjKeep = 0; bool _l4ObjSet = false;
  float _l4RailOff = 99.0f; uint8_t _railBits = 0;   // v12: right railing / parapet offset of this scan (99 = none); corridor = 3 of the last 5 scans
  // v10.3 leg-4 RAMP OPENING (campus_10.2 run 4 drove onto the stairs 1.9 m right of it): tools/replay_l4_gap.py
  struct Gap { float y0, c, a, b; };
  Gap _gBuf[5], _gConf; uint8_t _gN = 0, _gAge = 0, _gLineN = 0; bool _gHave = false, _gCommit = false, _gWaitOn = false;
  uint32_t _gWaitMs = 0;
  bool _l4FindGap(const Sensors& s, float rot, float ymin, Gap& g) const;
  float _l4LineAhead(const Sensors& s, float rot) const;
  int8_t _l4Gap(const Sensors& s, float yaw, float& want);
  // [v17B] corridor ahead: right railing + left I wall as two long lines parallel to the walkway, seen from up to 8 m
  bool _l4CorrAhead(const Sensors& s, float rot, float& cy, float& f0, float& w) const;
  float _l4Dir0 = 0, _corrY = 0, _corrF = 0, _corrEnd = 0, _corrW = 2.8f; uint8_t _corrBits = 0, _corrAge = 0; bool _corrAheadOn = false, _l4Look = false, _l4Lq = false, _l4Asked = false;
  bool _poleOk() const { return _rampSeen || _l4Look || _dist >= l4PoleM; }   // [v17B] the Block I pole can be near
  // [v18.2] Block I pole detector while driving (every scan, no stop) + the I -> K -> H route from the pole (phases 20-23)
 public:
  bool poleDrive = true;      // [v18.2] detector in L4_FOLLOW; false = only the v17 HOLD check (|y| <= 0.5, x <= 1.6)
#if CAS_FULL_DASH || defined(HOST_BUILD) || !AR_FLASH_CONST
  bool route18 = true;        // [v18.2] route from the pole = phases 20-23 below; false = the v16.1/v17 route (_aStart: -71 turn, phase 7, +90)
#else
  static constexpr bool route18 = true;   // [v21_C9] flash: nothing in the firmware sets it (the v16.1 route is host/sim only)
#endif
  bool ihAskAnyHold = false;  // [v18.2] false: the pop-up only after a real pole detection (v17: any 8 s hold at Block I asked)
  float poleYMin = 0.3f, bWallMaxM = 7.0f, bKLoM = 2.0f, bKHiM = 4.0f, bAskM = 15.0f;
 private:
  bool _poleFound = false; uint8_t _pcN = 0, _pcMiss = 0, _bnN = 0, _bFaceN = 0, _bEndN = 0; uint32_t _pdMs = 0, _pdWallMs = 0;
  bool _v22PolePassed = false;
  float _odX = 0, _odY = 0, _odD = 0, _pcX = 0, _pcY = 0, _pcD0 = 0, _poleWX = 0, _poleWY = 0, _bCorr = 0, _bHd = 0, _bD0 = 0, _bKD0 = 0, _v22PoleRouteD0 = 0;
  void _odoStep(float yaw);
  bool _poleBlob(const Sensors& s, float& x, float& y, float& w) const;
  void _poleDetect(const Sensors& s, uint32_t now);
  void _bStart(const Sensors& s);
  void _bWalk(const Sensors& s, uint32_t now);
  // [v19_R] I -> K -> H: no ask at the pole (change 1), K glass detector + band (changes 3-4). The pole manoeuvre (change 2) is
  // ONE call, _poleManeuver(), owned by a separate change; the body here is only a placeholder.
 public:
#if CAS_FULL_DASH || defined(HOST_BUILD) || !AR_FLASH_CONST
  bool v19Pole = true;        // [v19_R] pole: no HOLD/ask, straight into the route; false = v18.2 (stand and ask)
#else
  static constexpr bool v19Pole = true;   // [v21_C9] flash: never set in the firmware
#endif
#if CAS_FULL_DASH || defined(HOST_BUILD) || !AR_FLASH_CONST
  bool v19Glass = true;       // [v19_R] phase 22 K glass detector (_bCorr-90, fused) + band 1.2-2.5 m, stairs steering off; false = v18.2
#else
  static constexpr bool v19Glass = true;   // [v21_C9] flash: never set in the firmware
#endif
  float v19BandLo = 1.4f, v19BandHi = 2.2f, v19TurnAtM = 2.5f;   // band held 1.4-2.2 (inside the 1.2-2.5 m spec: the law sits at the band edge); turn when the glass is <= v19TurnAtM left
 private:
  uint8_t _gBits = 0, _gFaceN = 0, _kRevPh = 0, _kRevN = 0; bool _gSlow = false, _gHeld = false; float _gHeldD = 0; uint32_t _kRevMs = 0; float _kRevD = 0;
  bool _kRev(const Sensors& s, uint32_t now, float yaw, float& l, float& r);   // reverse arc piece if the K turn understeers
  // [v20_A2] H WALL PARK (no H pole): while following K (phase 23) H = a long line ahead (>= 2.5 m, rms < 0.07) at 90 +- 20 deg
  // to kDir. Stop ~2.75 m before it, forward arc right (swept-body check), 0.6 s rest, reverse arc until the rear faces H
  // (H normal +-5, corrected with the rear-sector H line, extra pair if > 5 off), 0.6 s rest, straight back with heading hold.
  // Stop ONLY when the rear LiDAR H line AND the rear ultrasound (2 of 3) agree at hpRearM; one only -> creep 0.1, cap 0.6 m.
 public:
#if CAS_FULL_DASH || defined(HOST_BUILD) || !AR_FLASH_CONST
  bool v20HPark = true;       // [v20_A2] false = v19 park (K end -> right turn -> last stretch -> _parkStart)
#else
  static constexpr bool v20HPark = true;   // [v21_C9] flash: never set in the firmware
#endif
  float hpStopM = 2.75f, hpRearM = 1.0f, hpFwdDeg = 165.0f, hpLidOff = 0.20f;   // stop before H, rear gap, forward arc, LiDAR -> rear
  // 0 = drive on, 1 = only one sensor agrees (creep), 2 = both agree (park), 3 = ultrasound only and its median < rearM - 0.2
  // with no LiDAR H line (not H: wait). us: last 3 rear ultrasound readings (cm)
  static uint8_t hpDecide(bool lidOk, float lidGap, const int16_t* us, float rearM) {
    const bool L = lidOk && lidGap <= rearM;
    int n = 0; for (int i = 0; i < 3; i++) if (us[i] > 2 && us[i] < 300 && us[i] <= (int)(rearM * 100.0f + 10.0f)) n++;
    const bool U = n >= 2;
    if (L && U) return 2;
    if (U && !lidOk) {
      const int a = us[0], b = us[1], c = us[2], md = a > b ? (b > c ? b : (a > c ? c : a)) : (a > c ? a : (b > c ? c : b));
      if (md < (int)(rearM * 100.0f) - 20) return 3;
    }
    return (L || U) ? 1 : 0;
  }
 private:
  uint8_t _hpPh = 0, _hpN = 0, _hpPairs = 0, _hpUsI = 0; int16_t _hpUs[3] = {300, 300, 300}; float _hpTD = -1.0f, _hpFwdTgt = 0;
  float _hpAway = 0, _hpAway0 = 0, _hpD0 = 0, _hpCreep0 = -1.0f, _hpGap = 9.9f, _hpProgGap = 9.9f; int16_t _hpProgUs = 300;
  bool _hpLid = false, _hpMotionOk = false, _hpOdoGate = false; uint32_t _hpMs = 0, _hpScanMs = 0, _hpWaitMs = 0, _hpProgMs = 0;
  bool _hpDetect(const Sensors& s, float kDir, float& lineDir, float& d) const;
  bool _hpRearLine(const Sensors& s, float& err, float& gap) const;
  void _hpStart(const Sensors& s, uint32_t now, float lineDir);
  void _hpStep(const Sensors& s, uint32_t now, float yaw, float& l, float& r);
  bool _poleManeuver(const Sensors& s, uint32_t now, float& want);  // true = pole safely behind, rover holds _bCorr-45
  // [v19_P] pole manoeuvre (Block I pole + bin): see RouteMission.cpp "[v19_P]"
  bool _pmStep(const Sensors& s, uint32_t now);
  float _pmPlan(const Sensors& s, float x0, float y0, float h0, float k, float sg, float len, bool tail, bool& trOk, bool& otOk, float thr, float& endH, bool& behind) const;
  bool _v22RampZoneLocal(float x, float y, float yaw, float poleX, float poleY) const;
  float _pmClr(float x, float y, float h, float& oth, const Sensors& s, bool useLidar) const;
  // [v23.5] POLE ZONE OBJECT ESCAPE: after the Block I pole is detected and until the K wall is found, anything ahead
  // (< peNearM for 0.5 s, or a static HOLD) is treated as an OBJECT (the pole / bin), never as a person to wait for:
  // stand 0.65 s -> reverse straight peRevM (rear LiDAR + rear ultrasonic checked) -> stand -> car-like turn peTurnDeg RIGHT
  // -> straight on that heading looking for the K wall (phase 22). Max 3 times, then the old rules.
public:
  bool peOn = true; float peNearM = 0.90f, peRevM = 0.60f, peTurnDeg = 40.0f;
private:
  uint8_t _pePh = 0, _peN = 0; uint32_t _peMs = 0, _peTickMs = 0, _peRefMs = 0, _peNearMs = 0; float _peRev = 0, _peD0 = 0, _peRef = 0;
  bool _peZone() const { return peOn && _leg == 4 && (_a1Conf || _poleFound || _poleUsed) && _l4Ph < 23 && _peN < 3 && !_hpPh && _parkPh < 3 && (_peN == 0 || _dist - _peD0 < 3.0f); }
  void _peStart(uint32_t now, const char* why);
  bool _peStep(const Sensors& s, uint32_t now, float yaw, float& l, float& r);   // true = wheels set by the escape
  bool _pmOn = false, _pmDone = false; uint8_t _pmPh = 0, _pmRev = 0, _pmBinOk = 0; float _pmL = 0, _pmR = 0, _pmK = 0, _pmX = 0, _pmY = 0, _pmBX = 0, _pmBY = 0, _pmPX = 0, _pmPY = 0;
  float _pmRK = 0, _pmRD = 0, _pmRMax = 0.8f, _pmMinC = 9.9f, _pmGoal = 0, _v22PoleGoalOffset = 0; uint32_t _pmMs = 0, _pmScanMs = 0, _pmTickMs = 0, _pmWaitMs = 0, _pmT0 = 0;
  // [v20_A1] BLOCK I POLE: scene-gated detector (no distance windows) + autonomous approach to 1.2 m, then the v19 _pmStep.
  // a1Pole = false -> the v18.2/v19 detector (_poleDetect, 32-40 m window, poleYMin, I-wall gate, 0.5 m driven) unchanged.
 public:
  bool a1Pole = A1_POLE;      // [v20_A1] run switch (compile default A1_POLE)
  bool a1LineEnd = true;      // [v20_A1] reject a post on the continuation of a long line (railing/wall end), <= 2.5 m past its end
  bool a1TwoPos = true;       // [v20_A1 round 3] confirmation needs hits from 2 rover places >= 0.3 m apart (campus17 541.5 s single-scan hit)
  bool a1Row = true;          // [v20_A1] reject rows of >= 3 collinear posts (campus17 replay: railing posts 0.85 m apart, I facade pillars)
  float a1StopM = 1.2f, a1AcceptM = 4.0f, a1PmClrM = 0.7f;   // stop range; accept range; pole/bin clearance planned in _pmStep (0.9 tried in round 2: blocked at the I wall, worse)
  float _a1HostV = -99.0f;    // host replay only: logged mean wheel command (> -9 = used by the A1 odometry instead of _outV)
  bool _a1Force = false;      // host replay only: scene gate forced open (legs 1-3 false-hit test)
 private:
  struct A1Trk { float x, y, x0, y0, w, rx, ry; bool mv; uint32_t t0, tl; uint8_t n; uint32_t hit[6]; };
  A1Trk _a1T[4]; uint8_t _a1Tn = 0;
  bool _a1Scene = false, _a1Conf = false, _a1Used = false, _a1Person = false, _a1UsOk = false; uint8_t _a1Ph = 0, _a1Rev = 0, _a1RailN = 0; bool _a1CreepDone = false, _a1RevStr = false; float _a1CX = 0, _a1CY = 0, _a1CH = 0;
  float _a1X = 0, _a1Y = 0, _a1PX = 0, _a1PY = 0, _a1Corr = 0, _a1RevD = 0, _a1StopR = 0;
  float _a1ProgR = 9.9f, _a1ProgYaw = 0, _a1RawR = 9.9f, _a1RawB = 0; uint32_t _a1ScanMs = 0, _a1Ms = 0, _a1RampMs = 0, _a1WaitMs = 0, _a1ProgMs = 0, _a1RawMs = 0;
  bool _a1MotionOk = false, _a1OdoGate = false;
  void _a1Perceive(const Sensors& s, uint32_t now);
  int _a1Cands(const Sensors& s, float* cx, float* cy, float* cw) const;
  bool _a1Approach(const Sensors& s, uint32_t now, float& l, float& r);   // true = wheels set by the approach
  void _a1Reset();            // mission start only (not leg-4 restarts, HOLD, manual)
  bool _glassFit(const Sensors& s, float yaw, float ex, float& dir, float& off) const;
  bool _glassPosts(const Sensors& s, float yaw, float ex, float& dir, float& off) const;
  // v9 edge assist (leg 4): pitch stays >= 3 deg above its recent minimum while driving = front wheels on an edge
  uint8_t _eaPh = 0, _eaN = 0, _pBufI = 0; uint32_t _eaMs = 0, _eaHighMs = 0, _eaLastMs = 0, _pBufMs = 0, _p1Ms = 0;   // [Arjun] v13 edge assist
  float _pBuf[5] = {0, 0, 0, 0, 0}, _p1 = 0, _pStep = 0;
  volatile bool _spdEv = false;
  uint32_t _timedMs = 0;                             // [Ghanshyam] v12.5: when the start timer asked for the start (0 = it did not)
  // v10: HOLD release (vanished-while-close), recent obstacle memory, entrance detection, push abort
  uint8_t _endCnt = 0;
  float _hLastNear = 9.9f; bool _hReceded = false; uint8_t _frontFar = 0; uint32_t _obsNearMs = 0;
  uint8_t _entN = 0; float _entFrom = -1, _corrFrom = -1;
  // leg 2
  float _base = 0;
  // status for the page
  SemaphoreHandle_t _mtx = nullptr;
  String _status = "{}"; uint32_t _statusMs = 0;
  // [v21_C9] ===== AUTO RECOVERY (no operator) =====
public:
  bool autoRecover = AUTO_RECOVER;   // run switch
  bool arTiltResume = AR_TILT_RESUME;
  bool arRollArc = AR_ROLL_ARC;
  uint8_t arMax = 6;                 // attempts per give-up site
  float arCapS = 240.0f;             // total recovery time per site (s) from its first attempt
  enum ArSite : uint8_t { AR_NONE = 0, AR_TURN, AR_TURN_ROOM, AR_POLE_T, AR_POLE_REV, AR_KGLASS, AR_KWALL, AR_KLOST, AR_KFACE, AR_HP_NOLINE,
                          AR_HP_BLOCK, AR_HP_US, AR_PARK_BLOCK, AR_RAMP_GAP, AR_AJOG, AR_XLOST, AR_XSTEPS, AR_XPOST,
                          AR_IH_WIN, AR_IH_TURN, AR_IH_BLOCK, AR_IH_STEPS, AR_IH_LOST, AR_IH_FS, AR_IH_RAMP, AR_HOLD, AR_L2_END, AR_ROUTE_END, AR_N };
  uint8_t arSite() const { return _arSite; }
  uint8_t arTries(uint8_t s) const { return s < AR_N ? _arN[s] : 0; }
private:
  uint8_t _arSite = 0, _arPh = 0, _arRet = 0, _arN[AR_N] = {0}, _arTiltN = 0;
  uint32_t _arT0[AR_N] = {0}, _arMs = 0, _arWaitMs = 0, _arTiltMs = 0, _arTickMs = 0;
  float _arD = 0, _arSide = 1.0f, _arHd = 0, _arRev = 0, _arFwd = 0, _arStand = 1500, _arBase = 0, _arExt = 0;
  bool _arTiltP = false, _arBaseSet = false, _rhOn = false, _rhSkip = false;
  float _rhTgt = 0; uint32_t _rhMs = 0;
  float _arGX = 0, _arGY = 0, _arGDir = 0; bool _arGOk = false, _arRevHold = false;   // [v21_C9 r2] last good K wall fit (odometry)
  char _arWhy[72] = {0};
  const Sensors* _lastSensors = nullptr;  // valid during update(); generic legacy ends enter the bounded ladder
  bool _parkedAtH = false;
  uint16_t _arScan[90] = {0};
  bool _arTry(uint8_t site, const char* why, const Sensors& s, uint32_t now);   // true = handled (recovering or final safe stop)
  void _arStep(const Sensors& s, uint32_t now, float yaw, float& l, float& r);
  void _arResume(const Sensors& s, uint32_t now, float yaw);
  void _arReset();
  bool _arAutoI(const Sensors& s, uint32_t now, const char* why);   // Block I reached without the pole route: start it (no stop)
};
