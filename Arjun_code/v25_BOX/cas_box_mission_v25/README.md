# BOX firmware v16 (final for the field test, 22 Nov 2026, not flashed)
- Arc turns only: both wheels drive, inner >= 0.05, never backwards; arc pieces 0.70 m forward / 0.80 m back; 0.6 s standstill before every direction change.
- Start: longest wall line = B wall; start turn turns away from the wall (>135 deg); start pieces 0.7 / 1.0 m; `_soPass` stops a restart once the wall is on the left.
- GentleDrive: a target just below 0 counts as 0. Sign aligner: ignores signs < 0.6 m, no blind late turn, may use reverse arc pieces.
- 20 runs per site: T1 55 -> 70 %, T2 90 -> 95 %, T3 95 %, ORIENT 100 %; opposite wheels ~0 s. Raw result files not kept; rerun turn_study.py / start_gap_study.py.
- Compile: 1,276,136 bytes (97 % flash), RAM 21 %. After editing MissionPage.h: `python3 cas_box_mission/tools/gz_page.py cas_box_mission_v16`.
- Sim lib: `cas_box_mission/tools/verify/build_verify.sh <this folder> v16 -DFW_V14 -DFW_V16`.

(Older notes below.)

# BOX firmware v14 / v14.1

# v14.3 work in progress (19 Nov 2026) - gentle turns + memory
- Memory: phone page sent gzip-compressed (`MissionPageGz.h`, regenerate with `cas_box_mission/tools/gz_page.py cas_box_mission_v14` after editing MissionPage.h), unused default page left out. 1,275,664 bytes used, **35,056 free (2.7 %)** (was 0.8 %). Page content unchanged (round-trip checked).
- Gentle-turn switch `crest=<ms>` (off by default): full standstill (counted from wheels at 0) before every direction change, also when the turn ends reversing; `cvb` reverse speed; gives up -> pause and ask (no pivot fallback). Simulation: fewer direction changes (3 vs 4.6), little spot-turn load, but lower success (T2 90 %, T3 60 %) and more time stalled at power. NOT recommended yet. Slow turns (0.18) stall more = worse for the gearbox.
- Defaults still = v13 (240 log replays). The v14.2 profile stays the recommended one.

# v14.2 update (18 Nov 2026)
- Size 1,300,296 bytes, **10,424 free**. Defaults = v13 bit for bit (240 log replays). `soV14` now OFF by default (it changed the v13 start).
- `cus` (35 cm): front ultrasound + 3 s blind-zone memory block the forward arc of the car-like turn; no LiDAR frame = blocked; forward piece needs +0.10 m more room to restart (no flip-flop).
- `cg=1` corner guard: legs 1-2 emergency stop when the straight footprint (0.53 m ahead, rover width) hits a point, not only the front cone.
- Car-like turn waiting 20 s with no room -> pause and ask (no pivot fallback next to an obstacle).
- **Recommended field profile: `/mis/set?curve=1806&cback=1&t1=1&post=1&so14=1&cus=35&cg=1`**. Details: `deliverables/report/V14/V14_1_REPORT.md` section 10.

# v14.1 update (18 Nov 2026) - read `deliverables/report/V14/V14_1_REPORT.md` first
- Size now 1,299,800 bytes, **10,920 free**. Defaults still = v13 bit for bit (180 log replays).
- Car-like turn = **parking manoeuvre**: swept-arc LiDAR check of the next 0.3 m, obstacle -> reverse arc keeping the turn direction, steering kept between pieces (`cd0` 0.35), up to 20 pieces, no room -> wait / look again 20 s. Bits now also 8 (Open-Sea start pose turns), 9 (realign, legs 1-3), 13 (back from a wrong T1).
- T1 (`t1=1`, `t1gap` 6.4, `t1early` 0.5): turn by distance after the B/C gap instead of asking, early car-like start, wrong-turn recovery.
- I->H (`post=1`): turn angles measured on Campus12 (-71/+69/-82/-106), phase-6 landmark fixed; the whole manual drive replays phase by phase and arrives at H at the driver's stop.
- Credits: every adopted block is tagged `[Ghanshyam] v12.x`, `[Kethan]`, `[Prakash idea, own code]`, `[Arjun] v13`, `[v14]`, `[v14.1]`.
- **Recommended field profile: `/mis/set?curve=1806&cback=1&t1=1&post=1`** (add 4096 to `curve` for I->H car-like turns).


| | |
|---|---|
| **Date** | 18 Nov 2026 |
| **Based on** | v13 + Ghanshyam v12.3 / v12.5 / v12.7 (that source also holds v12.4 and v12.6) |
| **Status** | Compiles (1,297,816 bytes, 12,904 free). **Not flashed, not driven.** Simulation and log replay only. |
| **Default behaviour** | **Identical to v13** (proven bit for bit, see below). Every new feature is a setting, off by default. |

## What is new
| Feature | From | Setting (`/mis/set`) | Default |
|---|---|---|---|
| Scheduled start (GPS / phone clock, countdown on the display) | v12.5 | page section "Scheduled start" | not armed |
| Route Building I to the post (`_xWalk`, "Start along Building K HERE") | v12.7 | `post=2` (or `ext=1`) | off |
| v13 autonomous I to H | v13 | `post=1` (or `ih=1`) | off |
| Rolling curve turn at the Open Sea end | v12.6 | `rt=1` | off (v14: falls back to the blend turn, not the pivot cycle) |
| Bypass clearance from the LiDAR (`_avoidSee`) | v12.4 | (part of the bypass) | as v12.4 |
| **Car-like / multi-point turn `TK_CURVE`** | v14 | `curve=<bitmask>`, `cback`, `crate`, `cout`, `cv`, `cfront`, `crear`, `cbackm`, `cfwdm`, `cmaxn` | `curve=0` (off) |
| **Start orient upgrade** | v14 | `so14` | on (only acts when the rover is NOT already parallel) |
| I to H hard-rule guards | v14 | always, inside I to H | on |

`post` has one owner after Block I: v13's I to H and v12.7's route to the post drove the same ground, and with both on the v12.7 gates made every v13 hook unreachable. Now `post` = 0 stop at I, 1 v13 I to H, 2 v12.7 route to the post.

### Car-like turn (`TK_CURVE`)
- Rate-controlled arc (the v12.6 controller): the wheel difference grows until the gyro shows `crate` deg/s; the inner side **never goes backwards** (no spot turn).
- Free corridor ahead / behind from the LiDAR (footprint + 0.12 m each side). A forward piece ends when the corridor ahead is below `cfront` or after `cfwdm`; then, **only at T1, T2, T3 and the start orient** and only with the corridor behind free, a **reverse arc that keeps turning the same way** for up to `cbackm`; then forward again. Like a 3-point / H-test turn.
- Every change goes through GentleDrive ramps and passes through 0 on a reversal. One tick at 0 between pieces.
- Gives up to the v13 blend turn after `cmaxn` pieces or 3 stalls. Never reverses for turns 5/6 (steps / K wall), 11 (bypass), 12 (I to H).
- Bits: 1 T1, 2 T2, 3 T3, 5/6 v12.7 turns, 10 start orient, 12 I to H turns (forward only). (v14.0 text; see the v14.1 profile at the top.) T1 was not simulated (see limits).
- Defaults = result of a CEM search (`cas_box_mission/tools/v14sim/cem_curve.py`): rate 11 deg/s, speed 0.25, forward piece 0.7 m, back piece 0.5 m, front 0.6 m, rear 0.5 m. The score landscape was flat (0.62-0.72 worst-site), so these are not sensitive.

### Start orient (`so14=1`)
Wherever the rover is placed near the B wall, at any heading: 8 scans fit the wall line, it turns at most 90 deg per round with the blend (rolling) turn instead of the pivot-first cycle, looks again, up to 5 rounds; nothing within 4 m -> searches to 6 m. The distance to the wall is closed while rolling by the leg-1 follower (0.8-1.6 m), as before. With `curve` bit 10 the orient turns use the car-like turn.

### Hard-rule fixes
- I to H, phase 4: turns at `x5turn` (3.8 m, v12.7 measurement) instead of 3.3 m, and stops if the steps' face is < 1.5 m ahead.
- I to H curb keep-out: the left line is the only distance reference; lost > 2 m -> creep 0.14, no steering to the right; lost > 4 m -> gentle stop, manual.
- `millis() | 1` removed (StartTimer and the timer start flag): a time 1 ms in the future wraps `now - t` (hardcoded/README.md rule).
- The start timer cannot be set / fire while the start orient runs.
- Log events renumbered: 73 timer start, 74 x_leg, 75 x_post, **76/77 I to H** (v13 used 73/74), 78 curve piece, 79 orient round. `decode_mission_log.py` updated.

## Evidence (all offline; nothing measured on the rover)
1. **Do no harm** (`cas_box_mission/tools/verify/diff_fw.py`): all 18 mission logs in Log_run, started at the logged mission start and at legs 2, 3, 4, plus 2 fuzzed copies each (dropouts, noise, a crossing person, yaw bias): 180 runs, 2.9 M control ticks, **v14 defaults = v13 bit for bit** (wheel commands, state, events). The test fails as it should when any one setting is changed (15 runs differ with `blend=0`, 7 with `rt=1`).
2. **Closed loop** (`v14sim/closedloop.py`): the real firmware compiled on the PC drives a skid-steer model fitted to 487 real turn attempts (stalls from rest, rates, motor lag, trim drift) on the hand-measured campus map; LiDAR ray-cast; independent rule monitor (collision, keep-out cobbles, wheel jump across 0, inner wheel backwards with both targets forward, step rate). v13 and v14 defaults give identical episodes.
3. **Held-out turn study** (40 seeds per row not used in tuning; `deliverables/report/V14/heldout_turn_study.json`):

| Site | v13 | v14 `curve` + back pieces | Spot-turn load s (v13 -> v14) | Time median |
|---|---|---|---|---|
| T2 end wall | 97.5 %, 1 collision | **100 %**, 0 | 3.3 -> 1.1 | 55 -> 69 s |
| T3 corner | 97.5 %, 1 keep-out | **100 %**, 0 | 4.1 -> 1.4 | 48 -> 66 s |
| Start orient (any heading) | 60 %, 9 keep-out | **87.5 %**, 2 keep-out, 2 collisions | 11.0 -> 0.8 | 36 -> 40 s |

Forward-only arcs are WORSE (T3: 15/40 into the leg-4 right keep-out): a rover-7 forward arc needs about 2 m radius. Keep `cback=1`.

## Limits (read before any field test)
- The plant and the map are models; nothing here replaces the field test. Backward turning rate rests on 16 samples.
- **T1 not simulated**: the map's sign pillar does not trigger the firmware's structure detector (the sim stops safely at T1_ASK). 
- **I to H not validated**: in the sim both v13 and v14 hand back to manual early (start pose / single taught log). The I to H geometry must come from the Campus12 manual run (`Log_run/Campus12/run_12.mp4`, LEFT side); `navigation.path.mp4` is wrong after Block I.
- The start orient still gives 2/40 sim collisions (placements close to the B pillars) - stand by with STOP.
- The new page section was not opened in a browser (no Node/browser check run).
- `BOX_ID` is 7, trim file says kit 04: confirm before flashing.

## First field tests (only when you decide to flash; 115200, 0x0, never Erase All Flash, hand on STOP)
1. Flash, defaults: must behave as v13 (it is v13 at defaults).
2. Wheels lifted: `curve=1036&cback=1`, press Start rotated 90 deg from the wall: watch the pieces, the 0-crossing ramps.
3. Start orient on the ground at 3 placements (90, 180, 270 deg).
4. T2: 10 car-like turns vs 10 blend turns, same spot, same battery; log both.
5. T3 the same. Then T1 with bit 1.
6. I to H only after its landmarks are re-checked against run_12.mp4.

## Tools
`cas_box_mission/tools/verify/` (diff_fw.py, vfw.py, host_api_v.cpp, build_verify.sh) and `cas_box_mission/tools/v14sim/` (closedloop.py, turn_study.py, cem_curve.py, ih_study.py). Build the host libraries with `verify/build_verify.sh <fw dir> <name> [-DFW_V14]`.
