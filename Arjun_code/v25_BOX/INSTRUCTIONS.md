# v25 box firmware (2026-12-05) = v24 + Campus 24 fixes + self-calibration

**Flash** (Arduino IDE or `tools/box.sh flash deliverables/v25_BOX/cas_box_mission_v25`):
- 115200 baud
- Erase All Flash: OFF

The page title shows "Mission v25". Flash use is 94 % (1,241,616 B).

## Changes from the Campus 24 run (each behind a switch in RouteMission.h)
- **Open Sea = the proven v21 / v23.5 logic again.**
  - The v24 landmark checkpoints are off (`V24_LM_CP 0`, `V24_SIGNED_ODO 0`). In Campus 24 the checkpoints let a "front wall" 6.9 m ahead steer the heading at only 5 m into Open Sea, so the rover drifted onto the cobbles.
  - The false-run fix (board close on the right → not an obstacle, ease left) stays, but only in the first 6 m.
- **Landmark range (`V25_LM_RANGE`):** the proven fit range is tried first. Only when it finds nothing, a second look goes further (store front 14 m, walls 16 m), with the same gates. Safety ranges are unchanged.
- **I pole → K (`V25_POLE_CORNER`):**
  - From the pole until the K approach, nothing makes the rover wait. Something ahead or beside → it backs off / turns away with car-like turn pieces (rests included), lines up again and goes on. This happens at most 6 times per minute; after that the recovery ladder takes over.
  - On the straight to K, the K glass ahead is left to the K logic. Only an object on one side with a free lane turns it away.
  - Before, it looped corner_stop / hold until you lifted it (544–554 s).
- **Lift lock (`V25_LIFT_LOCK`):**
  - Lifting a standing rover (vibration while the wheels are off) → PAUSED with "LIFTED - put it down, then press Resume".
  - Lifting while driving was already caught by the tilt pause.
  - Either way it only continues after you press Resume.
- **H park (`V25_PARK_REAR_US`):** every reverse piece also stops on the back ultrasonic (< 40 cm, 2 of 3 readings) or when the pitch changes > 3.5° (a wheel on a step). In Campus 24 it backed onto the steps at 693 s; with this it stops at 692.3 s.
- **Self-calibration (`RoverCal.h`):**
  - Leg 1 learns the wheel trim and the LiDAR angle and stores them at the leg 1 → 2 change.
  - Later runs load them at boot.
  - `/cal` shows the stored values; `/cal?reset=1` clears them.
- **Front ultrasonic gate (`V25_US_FWD_GATE`):** on legs 1–3, no forward drive while 3 front ultrasonic readings agree < 40 cm (a low object such as a bare rover).

## Clock and timer start (default phone page)
- **Clock line:** Central European time (CET/CEST, EU summer-time rule computed on the box), from GPS UTC.
  - GPS time is used only with a position fix (NEO-6M: before a fix its clock can be wrong).
  - Without a fix the phone's clock is used. The source and number of satellites are shown.
- **"Start in"** minutes / seconds, or **"Start at"** HH:MM Europe time (the next day if that time has passed). Abort button.
  - The box counts down by itself, also without the phone.
  - The rover must be connected and IMU + LiDAR ready at the start time.

## Checked
- **Campus 24 log:**
  - lift detected at 554.5 s;
  - park stops at 692.3 s;
  - pole object seen only on the left → turns right.
- **False-run log:** the lift is also detected at 166 s; the v23.5 log gives no false lift.
- **Sim, pole → K glass → H:** 10/10 full glass, 8/10 sparse glass, glass clearance ≥ 0.3 m.
- **CET/CEST conversion:** checked against tzdata for every half hour of 2025–2027 (0 mismatches).
- **Page script:** parses in Chrome.
- Not done: field test, and the full-route sim on this exact build.
