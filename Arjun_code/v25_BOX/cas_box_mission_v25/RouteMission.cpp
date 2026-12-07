#include "RouteMission.h"

static float wrap180(float a) { a = fmodf(a + 180.0f, 360.0f); if (a < 0) a += 360.0f; return a - 180.0f; }
static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static const char* kSt[] = {"ready", "LEG 1: following the left wall", "TURN? waiting for you", "turning right 90 deg",
                            "checking the turn", "-", "-", "OPEN SEA START: lining up on the board", "OPEN SEA: driving straight", "WAITING: something in front",
                            "STOPPED AT THE GOAL", "MANUAL driving (logging)", "PAUSED", "done",
                            "LEG 3: following the left wall", "LEG 4: following the left wall (after T3)", "GOING AROUND an obstacle", "I -> H (autonomous)", "AUTO RECOVERY (trying again by itself)", "finished"};
static const char* kTac[] = {"full pivot", "rest", "forward swing", "rolling arc", "shift 0.3 m", "blend (swing -> rolling pivot)", "rolling turn", "car-like turn"};
enum Cmd : uint8_t { C_NONE = 0, C_START, C_TURN, C_ON1M, C_MANUAL, C_RESUME, C_L2HERE, C_FINISH, C_STOP, C_RECORD, C_KHERE, C_IHGO, C_L4LOOK };   // [v17B] C_L4LOOK: "ramp not found - look for the I wall" = Yes
static const uint32_t kAliveMs = 3000;      // page heartbeat (was 1.5 s: 3 needless pauses on campus_2)
static const uint32_t kTurnMaxMs = 120000;  // give up the turn after 2 min -> pause (turn by hand, Resume)

static void jsonEsc(String& o, const char* s) {
  for (; *s; s++) { if (*s == '"' || *s == '\\') { o += '\\'; o += *s; } else if ((uint8_t)*s >= 0x20) o += *s; }
}

// [v20_A12] flash: one shared {"ok":true} reply instead of the same String temporaries in every route lambda
static void __attribute__((noinline)) sendOk(AsyncWebServerRequest* q) { q->send(200, "application/json", "{\"ok\":true}"); }

bool RouteMission::begin(AsyncWebServer* server, MissionLog* log) {
  _log = log;
  _mtx = xSemaphoreCreateMutex();
  if (!server) return false;
  server->on("/mis/status", HTTP_GET, [this](AsyncWebServerRequest* q) {
    String j; if (xSemaphoreTake(_mtx, pdMS_TO_TICKS(50)) == pdTRUE) { j = _status; xSemaphoreGive(_mtx); } else j = "{}";
    q->send(200, "application/json", j);
  });
#if CAS_FULL_DASH   // [v20_A12] climb + speed override buttons only on the full page
  server->on("/mis/climb", HTTP_GET, [this](AsyncWebServerRequest* q) { climbRequest(); _aliveMs = millis(); sendOk(q); });
  server->on("/mis/spd", HTTP_GET, [this](AsyncWebServerRequest* q) {      // v9: speed override - slower / faster / reset
    speedStep(q->hasParam("d") ? q->getParam("d")->value().toInt() : 0); sendOk(q);
  });
#endif
  server->on("/mis/tapoff", HTTP_GET, [this](AsyncWebServerRequest* q) { tapCancel = true; sendOk(q); });   // [v19_T]
  server->on("/mis/alive", HTTP_GET, [this](AsyncWebServerRequest* q) { _aliveMs = millis(); sendOk(q); });
  server->on("/mis/cmd", HTTP_GET, [this](AsyncWebServerRequest* q) {
    const String c = q->hasParam("c") ? q->getParam("c")->value() : String("");
    const char* names[] = {"", "start", "turn", "on1m", "manual", "resume", "l2here", "finish", "stop", "record", "khere", "ihgo", "l4look"};
    for (uint8_t i = 1; i <= C_L4LOOK; i++) if (c == names[i]) _cmd = i;
    if (c == "stop") tapCancel = true;   // [v19_T] STOP cancels the tap start countdown
    _aliveMs = millis();
    sendOk(q);
  });
  server->on("/mis/set", HTTP_GET, [this](AsyncWebServerRequest* q) {
    auto f = [&](const char* k, float& v, float lo, float hi) { if (q->hasParam(k)) v = clampf(q->getParam(k)->value().toFloat(), lo, hi); };
    f("speed", speed, 0.12f, 0.40f); f("spast", structPastM, 0.2f, 1.5f); f("l4speed", l4Speed, 0.15f, 0.40f); f("climbp", climbPow, 0.25f, 0.50f); f("t1", turnAtM, 2.0f, 60.0f); f("l2", leg2ExpM, 5.0f, 80.0f);
    f("end", endWallM, 0.6f, 2.0f); f("crab", crabPriorDeg, -12.0f, 12.0f);
    if (q->hasParam("auto")) autoTurn = q->getParam("auto")->value() == "1";
    if (q->hasParam("l3")) leg3 = q->getParam("l3")->value() == "1";
    f("wend", wallEndM, 0.5f, 5.0f);
    f("ppast", pillarPastM, 0.3f, 1.5f); f("rowoff", rowOffsetM, 3.0f, 9.0f); f("bldoff", bldOffsetM, 1.5f, 4.5f);
    f("trim", seaTrimDeg, -8.0f, 8.0f); f("l4wall", leg4WallM, 0.5f, 2.5f); f("l3wall", leg3WallM, 0.4f, 1.5f);
    f("ninten", nearMinInten, 0.0f, 255.0f);
    f("kp", seaKp, 0.0f, 30.0f); f("ki", seaKi, 0.0f, 5.0f); f("kd", seaKd, 0.0f, 60.0f);
    if (q->hasParam("rows")) useRows = q->getParam("rows")->value() == "1"; f("bside", boardSideM, 0.3f, 1.5f);
#if CAS_FULL_DASH   // [v20_A12] flash: keys the page never sends (URL-only tuning); defaults already = field profile
    f("ebt", ebTarget, 0.5f, 2.0f);
#endif
    f("boff", boardOffsetDeg, -15.0f, 15.0f);
    if (q->hasParam("l4")) leg4 = q->getParam("l4")->value() == "1";
#if CAS_FULL_DASH   // [v20_A12] flash: URL-only tuning keys (never sent by the page), see A12/REPORT.md
    f("avoidt", avoidS, 3.0f, 60.0f); f("seahold", seaHoldM, 0.6f, 1.5f); f("avlo", avLoM, 0.0f, 40.0f); if (q->hasParam("ih")) ihAuto = q->getParam("ih")->value() == "1"; f("ihpitch", ihPitchAbort, 1.0f, 6.0f); if (q->hasParam("anchor")) headAnchor = q->getParam("anchor")->value() == "1"; if (q->hasParam("rtol")) LineRef::rangeTol = q->getParam("rtol")->value() == "1"; if (q->hasParam("blend")) blendTurn = q->getParam("blend")->value() == "1"; f("avhi", avHiM, 0.0f, 60.0f); if (q->hasParam("avoid")) avoidOn = q->getParam("avoid")->value() == "1";   // v12.2
    f("x5wall", x5WallM, 1.9f, 3.5f); f("x5turn", x5TurnM, 2.5f, 4.5f); f("x6min", x6MinM, 1.0f, 3.5f); f("x6turn", x6TurnM, 1.5f, 3.5f);   // [Ghanshyam] v12.7
    f("x7wall", x7WallM, 1.5f, 3.0f); f("x7stop", x7StopM, 0.5f, 2.0f); f("x7max", x7MaxM, 3.0f, 15.0f); if (q->hasParam("ext")) extOn = q->getParam("ext")->value() == "1";
    f("rtrate", rollRate, 5.0f, 40.0f); f("rtout", rollOut, 0.25f, 0.50f); f("rtin", rollIn, -0.30f, 0.20f); f("rtstart", rollStartM, 1.8f, 3.5f); f("rtstall", rollStallS, 1.0f, 6.0f);   // [Ghanshyam] v12.6
    // [v14] ONE owner after Block I. post=0 stop at I (default, = v12/v13), 1 = v13 I->H, 2 = v12.7 route to the post.
    // [Arjun] v13 ih and v12.7 ext drive the same ground; with both on, the ext gates made every _ihStart hook unreachable.
    if (q->hasParam("post")) { const long p = q->getParam("post")->value().toInt(); ihAuto = p == 1; extOn = p == 2; }
    if (q->hasParam("ih") && ihAuto) extOn = false; else if (q->hasParam("ext") && extOn) ihAuto = false;
    if (q->hasParam("t1v")) t1v14 = q->getParam("t1v")->value() == "1";   // [v14.3] was "t1" = clash with turnAtM f("t1gap", t1GapM, 4.5f, 9.0f); f("t1early", t1EarlyM, 0.0f, 1.5f);   // [v14.1]
    if (q->hasParam("curve")) curveSet = (uint16_t)q->getParam("curve")->value().toInt();   // v14
    if (q->hasParam("cback")) curveBack = q->getParam("cback")->value() == "1"; if (q->hasParam("so14")) soV14 = q->getParam("so14")->value() == "1";
    f("crate", curveRate, 3.0f, 25.0f); f("cout", curveOut, 0.30f, 0.50f); f("cv", curveV, 0.15f, 0.35f); f("cfront", curveFrontM, 0.35f, 1.2f);
    f("crear", curveRearM, 0.35f, 1.2f); f("cbackm", curveBackM, 0.2f, 1.5f); f("cfwdm", curveFwdM, 0.2f, 5.0f); f("clook", curveLookM, 0.1f, 0.8f); f("cd0", curveD0, 0.0f, 0.5f); { float n = curveMaxN; f("cmaxn", n, 1.0f, 20.0f); curveMaxN = (uint8_t)n; } { float n = curveUsCm; f("cus", n, 0.0f, 80.0f); curveUsCm = (uint8_t)n; } { float n = curveRestMs; f("crest", n, 0.0f, 3000.0f); curveRestMs = (uint16_t)n; } f("cvb", curveVb, 0.15f, 0.30f); if (q->hasParam("cg")) cornerGuard = q->getParam("cg")->value() == "1";
    if (q->hasParam("rt")) rollOn = q->getParam("rt")->value() == "1"; if (q->hasParam("rtspot")) rollSpot = q->getParam("rtspot")->value() == "1";
#endif
    f("tapg", tapG, 2.0f, 30.0f);   // [v19_T] tap start threshold
    if (q->hasParam("sg")) safeOn = q->getParam("sg")->value() == "1"; if (q->hasParam("stip")) safeTip = q->getParam("stip")->value() == "1"; if (q->hasParam("us45")) us45Crawl = q->getParam("us45")->value() == "1";
#if CAS_FULL_DASH || defined(HOST_BUILD) || !AR_FLASH_CONST
    if (q->hasParam("wf")) wheelFloor = q->getParam("wf")->value() == "1"; if (q->hasParam("t3f")) t3Free = q->getParam("t3f")->value() == "1";
#endif
    leg2MaxM = fmaxf(50.0f, leg2ExpM * 1.4f);
    sendOk(q);
  });
  return true;
}

void RouteMission::_go(uint8_t st) {
  if (st != L3_FOLLOW && st != L4_FOLLOW) _rhOn = false;   // [v21_C9]
  _st = st; _stMs = millis(); _clearOn = _endOn = false; if (st != HOLD) _endCnt = 0;
  if (st == HOLD) { _hLastNear = 9.9f; _hReceded = false; _avRef = -1.0f; _avMs = _stMs; }   // v10: track how the obstacle leaves
}

int RouteMission::_usMed() const {
  int a = _usHist[0], b = _usHist[1], c = _usHist[2], t;
  if (a > b) { t = a; a = b; b = t; } if (b > c) { t = b; b = c; c = t; } if (a > b) { t = a; a = b; b = t; }
  return b;
}

void RouteMission::_pause(const char* why) {
  if (_st != PAUSED && _st != MANUAL) _prev = _st;
  strlcpy(_msg, why, sizeof(_msg));
  _go(PAUSED);
  if (_log) {
    _log->event(MissionLog::EV_PAUSE);
    // v7: WHY it paused (campus_6 had 6 pauses and the log could not tell STOP from phone from failsafe)
    uint8_t cause = MissionLog::EV_P_DRIVE;                       // default: DriveStraight failsafe / IMU
    if (!strncmp(why, "STOP", 4)) cause = MissionLog::EV_P_STOP;
    else if (!strncmp(why, "phone", 5)) cause = MissionLog::EV_P_PHONE;
    else if (!strncmp(why, "rover", 5)) cause = MissionLog::EV_P_ROVER;
    else if (!strncmp(why, "tilt", 4)) cause = MissionLog::EV_P_TILT;
    else if (!strncmp(why, "turn failed", 11)) cause = MissionLog::EV_P_TURN;
    else if (!strncmp(why, "blocked", 7)) cause = MissionLog::EV_P_BLOCKED;
    _log->event(cause);
  }
  Serial.printf("[mission] PAUSED: %s\n", why);
}

void RouteMission::_ask(uint8_t st, const char* q) {
  if (autoRecover && _lastSensors && (st == T1_ASK || st == END_ASK)) {
    const uint8_t site = st == T1_ASK ? AR_TURN : AR_ROUTE_END;
    if (_arTry(site, "legacy question routed to recovery", *_lastSensors, millis())) return;
  }
  strlcpy(_q, q, sizeof(_q)); _go(st);
}

// Free space ahead (m): LiDAR +-16 deg with a GROUND FILTER on slopes, plus the front ultrasonic only when it
// reads < 25 cm for 0.6 s (it hears the floor at 60-70 cm otherwise).
// something closer than lim for >= 0.5 s (single LiDAR blips of 1-2 samples do not stop the rover: log_027)
bool RouteMission::_near(float lim, uint32_t now) {
  if (_frontM >= lim) { _nearOn = false; return false; }
  if (!_nearOn) { _nearOn = true; _nearMs = now; }
  return now - _nearMs >= 500;
}

float RouteMission::_front(const Sensors& s) {
  const float dp = s.pitchDeg() - _pitch0;
  _slope = fabsf(dp) > 3.0f;
  const float rg = _slope ? lidarH / tanf(fabsf(dp) * DEG_TO_RAD) : 99.0f;   // where the tilted beam meets the ground
  float best = 9.9f;
  const int us = s.usCm(0);
  if (millis() - _usHistMs >= 250) { _usHistMs = millis(); _usHist[_usHistI] = us; _usHistI = (_usHistI + 1) % 3; }
  if (s.lidarOk()) {
    auto bin = [&](int k) { return s.lidarCm((uint8_t)((k + 2 * Sensors::kLidarPoints) % Sensors::kLidarPoints)); };
    int kBest = 0;
    for (int k = -4; k < 4; k++) {
      const uint16_t cm = bin(k);
      const float m = cm / 100.0f;
      if (cm && m < best && m < rg - 0.30f) { best = m; kBest = k; }
    }
    // v8.1: a NEAR LiDAR obstacle (< 0.6 m) is VERIFIED before the rover stops for it:
    //  - the FRONT ultrasonic (horizontal one; the 45-deg-down one only sees the ground) agrees: median of its last
    //    3 readings below 50 cm (its floor echo is 50-90 cm: 40 % of all readings with nothing in front) and not
    //    further than the LiDAR distance + 15 cm, OR
    //  - it is WIDE: >= 4 neighbouring 4-deg beams within 15 cm (a person, a wall at an angle). Ghosts: 1-2 beams.
    // Replayed on all logs: daytime false holds 7 -> 0 and 21 -> 0; the person, the tree stake and the converging
    // wall of campus_3 still stop the rover.
    if (best < 0.6f) {
      const uint16_t c0 = (uint16_t)(best * 100);
      int run = 1;
      for (int d = -1; d <= 1; d += 2)
        for (int k = kBest + d; k >= -7 && k <= 6; k += d) { const uint16_t c = bin(k); if (c && c <= c0 + 15) run++; else break; }
      int a = _usHist[0], b = _usHist[1], c = _usHist[2], t;
      if (a > b) { t = a; a = b; b = t; } if (b > c) { t = b; b = c; c = t; } if (a > b) { t = a; a = b; b = t; }
      const int usMed = b;
      const bool usOk = usMed > 2 && usMed < 50 && usMed <= c0 + 15;
      if (run < 4 && !usOk && !_sfTip) {   // [v20 A3] tipping cue: near returns are the ground coming up, not ghosts
        if (_log && millis() - _ghostLogMs > 2000) { _ghostLogMs = millis(); _log->event(MissionLog::EV_GHOST); }
        float b2 = 9.9f;                                         // ignore the near ghost: next real distance
        for (int k = -4; k < 4; k++) { const uint16_t c = bin(k); const float m = c / 100.0f; if (c && m >= 0.6f && m < b2 && m < rg - 0.30f) b2 = m; }
        best = b2;
      }
    }
  }
  _lidarFront = best;
  const bool near = us > 2 && us < 35;   // v10: was 25 (campus_9: bollard at 28-35 cm was not stopped for)
  const uint32_t now = millis();
  if (!near) _usNearOn = false; else if (!_usNearOn) { _usNearOn = true; _usNearMs = now; }
  if (near && now - _usNearMs >= 600) best = fminf(best, us / 100.0f);
#if V24_US_LOW_OBST
  { // [v24] low obstacle BELOW the LiDAR beam (a bare rover, a kerb stone; sim rover_intruder park_low: 4/4 contacts):
    // 3 consecutive front readings < 45 cm that agree within 12 cm = a real object (floor echo is 50-90 cm and scattered)
    int a = _usHist[0], b = _usHist[1], c = _usHist[2];
    const int lo = a < b ? (a < c ? a : c) : (b < c ? b : c), hi = a > b ? (a > c ? a : c) : (b > c ? b : c);
    if (lo > 2 && hi < 45 && hi - lo <= 12) best = fminf(best, lo / 100.0f);
  }
#endif
  return best;
}

// ---------------------------------------------------------------------------------------------------------------
// TURN (v3, after campus_2). What the logs show:
//   - campus 1 + 2, turn spot at ~20 m along B: full pivot 0.50 -> 4-7 deg, then LOCKED (yaw frozen for 10 s while
//     the command stayed at full power; the operator's own pivot presses did the same). Forward driving there was fine.
//   - campus 1, open sea: the same pivot turned 33 deg at 42 deg/s. Teaching logs: 400 pivots, 36 % worked when full
//     power came at once, 13 % with a slow ramp; working pivots often start only 0.5-1.2 s after full power.
//   => the place locks the wheels (paving / kerb edge), not the motors. So: never insist on one way of turning.
// Tactics in a cycle; each is KEPT while the gyro shows progress (>= 3 deg per window) and CHANGED when it stalls:
// [Kethan] PIVOT  Kethan's turn: both sides 0 -> 0.50 opposite in 0.7 s, held while >= 1 deg per 2 s
//   SWING  outer side full forward, inner side stands (only if > 0.8 m free ahead)
//   SHIFT  roll 0.3 m straight ahead (wheels onto other stones), only if > 1.0 m free ahead
//   ARC    outer side full forward, inner side 0.15 forward, max 6 s (only if > 1.0 m free ahead)
// cycle: PIVOT, SWING, SHIFT, PIVOT, ARC, SHIFT, PIVOT ... with a 0.5 s REST between two tactics.
// Wheels ramped per wheel (GentleDrive turn mode: 0 -> 0.5 in 0.25 s up, 1.0 /s down) - full power quickly, as the
// rover needs, gentle when stopping. Done at the target minus the coast (|rate| * 0.3 s, min 3 deg).
static const uint8_t kSeq[] = {RouteMission::TK_PIVOT, RouteMission::TK_SWING, RouteMission::TK_SHIFT,
                               RouteMission::TK_PIVOT, RouteMission::TK_ARC, RouteMission::TK_SHIFT};

void RouteMission::_tac(uint8_t t, const Sensors& s) {
  _tk = t; _tMs = _tWinMs = millis(); _tYaw = s.yawNowDeg(); _tShiftD = 0;
  if (t == TK_ROLL) { _rollD = 0; _rollMs = _tMs; }             // [Ghanshyam] v12.6
#if V17A_FIX
  if (t == TK_CURVE) { _rollD = fmaxf(curveD0, _t3R > 0 ? 0.0f : _kDl); _kRevUp = false; _rollMs = _tMs; _kBack = false; _kN = 0; _kStall = 0; _kWaitMs = 0; }   // v14; [v17A] learned lock (not for the wide T3 sweep)
#else
  if (t == TK_CURVE) { _rollD = curveD0; _rollMs = _tMs; _kBack = false; _kN = 0; _kStall = 0; _kWaitMs = 0; }   // v14
#endif
  if (t == TK_SHIFT) _tBack = _frontM <= 1.0f || _turnNo == 11;  // v10.3: front blocked -> this shift goes backwards; v13: bypass pivots never roll forward
  if (t != TK_REST) Serial.printf("[mission] turn: %s\n", kTac[t]);
}

// [v14] free corridor ahead / behind the rover footprint (0.30 x 0.26 m) + 0.12 m each side, from the LiDAR (m, 9.9 = free)
void RouteMission::_clear(const Sensors& s, float& fwd, float& rear) const {
  fwd = rear = 9.9f;
  for (int i = 0; i < Sensors::kLidarPoints; i++) {
    const uint16_t cm = s.lidarCm(i); if (!cm) continue;
    const float a = (i * 4 + 2) * DEG_TO_RAD, x = cm / 100.0f * cosf(a), y = cm / 100.0f * sinf(a);
    if (fabsf(y) > 0.25f) continue;
    if (x > 0) fwd = fminf(fwd, x - 0.15f); else rear = fminf(rear, -x - 0.15f);
  }
}

// [v14.1]: is the next curveLookM of the current turn arc free? Arc of the WANTED curvature (curveRate at curveV), forward
// or backwards, same turn direction d (+1 left). LiDAR points vs the footprint 0.30 x 0.26 m + 0.08 m margin at 3 poses.
bool RouteMission::_corner(const Sensors& s) {   // [v14.3] corner guard + log why
  if (!cornerGuard || _frontM < 0.45f || _arcFree(s, 0.0f, false)) return false;
  if (_log) _log->event(MissionLog::EV_CORNER_STOP);
  return true;
}

bool RouteMission::_arcFree(const Sensors& s, float d, bool back) const {
  const float k0 = (_cRate() * DEG_TO_RAD) / fmaxf(0.12f, curveV) * d, sg = back ? -1.0f : 1.0f;   // [v20 A4] _cRate() = curveRate unless a T3 sweep
  float px[6], py[6], pc[6], ps[6];
  for (int j = 0; j < 6; j++) {                                          // 3 poses on the wanted arc + 3 on a 4x wider one (the rover may turn less)
    const float k = j < 3 ? k0 : 0.25f * k0, u = curveLookM * (j % 3 + 1) / 3.0f, th = k * u;             // yaw keeps turning the same way, also backwards
    px[j] = sg * (fabsf(k) > 1e-3f ? sinf(th) / k : u); py[j] = sg * (fabsf(k) > 1e-3f ? (1 - cosf(th)) / k : 0);   // x fwd, y LEFT
    pc[j] = cosf(th); ps[j] = sinf(th);
  }
  for (int i = 0; i < Sensors::kLidarPoints; i++) {
    const uint16_t cm = s.lidarCm(i); if (!cm || cm > 250) continue;
    const float a = (i * 4 + 2) * DEG_TO_RAD, x = cm / 100.0f * cosf(a), y = -cm / 100.0f * sinf(a);   // bins clockwise -> y left
    for (int j = 0; j < 6; j++) {
      const float dx = x - px[j], dy = y - py[j], u = dx * pc[j] + dy * ps[j], v = -dx * ps[j] + dy * pc[j];
      if (fabsf(u) < 0.23f && fabsf(v) < 0.21f) return false;
    }
  }
  return true;
}

// [v20 A4] T3 trigger: nothing beside or ahead on the LEFT (x -0.2..1.5 m, y 0.25..2.5 m left; at most 1 stray point). A door or a
// gap in the arcade wall always leaves its far jamb / the wall ahead in this box (campus 5-19 leg 3: never open before the corner).
bool RouteMission::_t3LeftOpen(const Sensors& s) const {
  if (!s.lidarOk()) return false;
  int n = 0;
  for (int i = 0; i < Sensors::kLidarPoints; i++) {
    const uint16_t cm = s.lidarCm(i); if (!cm || cm < 15) continue;
    const float a = (i * 4 + 2) * DEG_TO_RAD, x = cm / 100.0f * cosf(a), y = -cm / 100.0f * sinf(a);   // y LEFT
    if (x >= -0.2f && x <= 1.5f && y >= 0.25f && y <= 2.5f && ++n > 1) return false;
  }
  return true;
}

// [v20 A4] T3 sweep radius: the largest R (t3Rmax down to T3_RMIN, 0.25 m steps) whose whole left arc (toGo deg + 10) is free:
// LiDAR points up to 6 m vs the footprint + 0.12 m margin (0.35 x 0.33 half sizes) at a pose every ~6 deg. 0 = none free.
float RouteMission::_t3Radius(const Sensors& s, float toGoDeg) const {
  const int NP = 16; float c[NP], sn[NP], fx[NP], fy[NP];
  const float th1 = fminf(120.0f, toGoDeg + 10.0f) * DEG_TO_RAD;
  for (float R = t3Rmax; R >= T3_RMIN - 0.01f; R -= 0.25f) {
    for (int j = 0; j < NP; j++) { const float th = th1 * (j + 1) / NP; c[j] = cosf(th); sn[j] = sinf(th); fx[j] = R * sn[j]; fy[j] = R * (1 - c[j]); }
    bool ok = true;
    for (int i = 0; i < Sensors::kLidarPoints && ok; i++) {
      const uint16_t cm = s.lidarCm(i); if (!cm || cm < 15 || cm > 600) continue;
      const float a = (i * 4 + 2) * DEG_TO_RAD, x = cm / 100.0f * cosf(a), y = -cm / 100.0f * sinf(a);
      for (int j = 0; j < NP; j++) {
        const float dx = x - fx[j], dy = y - fy[j], u = dx * c[j] + dy * sn[j], v = -dx * sn[j] + dy * c[j];
        if (fabsf(u) < 0.35f && fabsf(v) < 0.33f) { ok = false; break; }
      }
    }
    if (ok) return R;
  }
  return 0;
}

void RouteMission::_startTurn(const Sensors& s, float tgt) {
  _turnTgt = tgt;
  _turnD = wrap180(tgt - s.yawNowDeg()) >= 0 ? 1.0f : -1.0f;
  _tkNext = 0; _tCycles = 0; _shifts = 0; _bPh = 0; _bN = 0; _kNearMs = 0; _kRestMs = 0;
  _t3PrgMs = 0; _t3Stuck = false; _t3HoldMs = 0;   // [v21 C6]
  _t3R = 0; _t3Fx = 0; _t3Yaw0 = _t3YawNow = s.yawNowDeg();   // [v20 A4 r2]
  if (t3Sweep && _turnNo == 3 && ((curveSet >> 3) & 1) && s.lidarOk()) {   // [v20 A4] T3: the widest free 90 deg arc in this scan
    const float R = _t3Radius(s, fabsf(wrap180(tgt - s.yawNowDeg())));
    if (R > 0) { _t3R = R; _t3Rate = curveV / R * RAD_TO_DEG; } _t3Regrip = 0; _t3WinD = 0;
    Serial.printf("[mission] T3 sweep radius %.2f m (0 = none free -> multi-point turn)\n", R);
  }
  if (_turnNo < 16 && (curveSet >> _turnNo) & 1) { _tac(TK_CURVE, s); _go(T1_TURN); return; }   // [v14] car-like turn first
  if (rollOn && _turnNo == 2) { _tac(TK_ROLL, s); _go(T1_TURN); return; }   // [Ghanshyam] v12.6: open-sea end turn = rolling turn first; the old cycle only if it is given up
  if (blendTurn && ((_turnNo >= 1 && _turnNo <= 3) || (soV14 && _turnNo == 10) || _turnNo == 13)) _tac(TK_BLEND, s);   // [Arjun] v13: route turns start with the learned blend turn; v14: the start orient too (no pivot from rest)
  else _tac(kSeq[_tkNext++], s);
  _go(T1_TURN);
}

bool RouteMission::_turn(const Sensors& s, float tgt, float& l, float& r) {
  const uint32_t now = millis();
  const float yaw = s.yawNowDeg(), d = _turnD;
  _t3YawNow = yaw;   // [v20 A4 r2] for the T3 drift odometry in noteOutput
  const float left = wrap180(tgt - yaw) * d;                   // degrees still to go (negative = past it)
  l = r = 0;
  // [Kethan] release before the target: the rover coasts ~7 deg (Kethan: stop at 83 of 90 deg outdoors)
  if (left <= fminf(7.0f, fmaxf(3.0f, fabsf(_rate) * 0.15f))) {
    if (_tk == TK_CURVE && curveRestMs && _kBack) {            // [v14.3] gearbox: the turn ended reversing -> stand still before the leg drives forward
      if (!_kRestMs || _outL != 0 || _outR != 0) _kRestMs = now ? now : 1;
      if (now - _kRestMs < curveRestMs) return false;
    }
    return true;
  }
  const float moved = fabsf(wrap180(yaw - _tYaw));
  auto window = [&](uint32_t first, uint32_t next) -> bool {   // true = stalled
    const uint32_t w = (_tWinMs == _tMs) ? first : next;
    if (now - _tWinMs < w) return false;
    if (moved >= 3.0f) { _tWinMs = now; _tYaw = yaw; return false; }
    return true;
  };
  bool stalled = false;
  switch (_tk) {
    case TK_PIVOT: {
      // [Kethan] = Kethan's "Right 90" (it turned at the B corner in the team's drives): 0 -> 0.50 linear in 0.7 s, then
      // constant 0.50; given up only when the gyro shows less than 1 deg in 2 s
      // [Kethan] Kethan's current code (worked twice on campus): full power AT ONCE (no ramp), progress >= 1 deg per 2 s
      l = -0.5f * d; r = 0.5f * d;
      const uint32_t w = 2000;
      if (now - _tWinMs >= w) { if (moved >= 1.0f) { _tWinMs = now; _tYaw = yaw; } else stalled = true; }
      break;
    }
    case TK_SWING:
      if (_frontM <= 0.8f || _turnNo == 11) { stalled = true; break; }   // [Arjun] v13: not in a bypass (Campus12 142-151 s: swing drove 2.4 m with the obstacle 0.74 m ahead, front cone already past it)
      if (d < 0) { l = 0.5f; r = 0; } else { l = 0; r = 0.5f; }
      stalled = window(2500, 1500);
      break;
    case TK_ARC:
      if (_frontM <= 1.0f || _turnNo == 11) { stalled = true; break; }
      if (d < 0) { l = 0.5f; r = 0.15f; } else { l = 0.15f; r = 0.5f; }
      stalled = window(3000, 2000) || now - _tMs > 6000;
      break;
    case TK_SHIFT: {
      // v10.3 (campus_10.2 runs 3+4: 35-42 s stalled at the open-sea end wall, front 0.7-0.9 m): with the front
      // blocked SWING / ARC / SHIFT were all skipped and only the PIVOT was left, which the stones there lock.
      // Front blocked -> shift BACKWARDS 0.3 m at 0.20 (nothing within 0.8 m behind, LiDAR 148-210 deg) = room again.
      bool rearOk = true;
      for (int i = 37; i <= 52; i++) { const uint16_t cm = s.lidarCm(i); if (cm && cm < 80) { rearOk = false; break; } }
      if ((_tBack ? !rearOk : _frontM <= 1.0f) || _tShiftD >= 0.30f || now - _tMs > 3500) { if (_tShiftD > 0.05f) _shifts++; stalled = true; break; }
      l = r = _tBack ? -0.20f : 0.25f;
      break;
    }
    case TK_BLEND: {
      // [Arjun] v13 learned recipe (V13_AVOID_SIM.md): swing 2.6 s (outer 0.5, inner 0) -> rolling pivot (inner -0.5). Stall =
      // < 2 deg in 0.75 s -> roll 0.11 m straight (backwards if the front is < 0.85 m), then retry outer 0.5 / inner
      // -0.22 (every 4th retry an ARC, inner +0.15). 8 retries without progress -> the old v12 cycle (PIVOT first).
      // Every wheel change is ramped by GentleDrive (turn mode); full power, no rest in between.
      auto wheelsLR = [&](float inner) { if (d > 0) { l = inner; r = 0.5f; } else { l = 0.5f; r = inner; } };
      auto stall = [&]() -> bool {
        if (now - _tWinMs < 750) return false;
        if (moved >= 2.0f) { _tWinMs = now; _tYaw = yaw; return false; }
        return true;
      };
      if (_bPh == 2) {                                          // roll-in 0.11 m
        bool rearOk = true;
        for (int i = 37; i <= 52 && _bBack; i++) { const uint16_t cm = s.lidarCm(i); if (cm && cm < 60) { rearOk = false; break; } }
        if (_tShiftD >= 0.11f || now - _tMs > 2000 || !rearOk || (!_bBack && _frontM < 0.6f)) { _bPh = 3; _tMs = _tWinMs = now; _tYaw = yaw; break; }
        l = r = _bBack ? -0.22f : 0.22f;
        break;
      }
      const bool swing = _bPh == 0 && now - _tMs < 2600 && _frontM > 0.8f && (!curveSet || _arcFree(s, d, false));   // [v14.1]: with car-like turns on, the swing also checks its arc
      if (_bPh == 0 && !swing) _bPh = 1;
#if WHEEL_FLOOR
      if (wheelFloorNow()) wheelsLR(swing ? WHEEL_MIN : ((_bN % 4 == 0 && _frontM > 1.0f) ? 0.15f : WHEEL_MIN + 0.05f));   // [v21 C1] all wheels drive: no 0 / backwards inner wheel (tightest arc instead of a pivot)
      else
#endif
      wheelsLR(swing ? 0.0f : (_bPh == 1 ? -0.5f : ((_bN % 4 == 0 && _frontM > 1.0f) ? 0.15f : -0.22f)));
      if (stall()) {
        if (_log) _log->event(MissionLog::EV_TURN_STALL);
        if (++_bN > 8) { _tkNext = 0; _tac(TK_REST, s); l = r = 0; strlcpy(_msg, "blend turn stalled 8x - v12 turn cycle", sizeof(_msg)); return false; }
        _bPh = 2; _bBack = _frontM < 0.85f; _tShiftD = 0; _tMs = _tWinMs = now; _tYaw = yaw;
        snprintf(_msg, sizeof(_msg), "turning: stalled, %.0f deg to go - roll %s 0.11 m, retry %u", left, _bBack ? "back" : "in", _bN);
      }
      return false;
    }
    case TK_ROLL: {
      // [Ghanshyam] v12.6 ROLLING TURN: the wheel difference _rollD grows while the gyro shows less than rollRate and shrinks when it
      // shows more. Speed stays about the cruise speed: the outer side rises to rollOut, the inner side falls to rollIn.
      // Given up when something is close ahead, or a window of rollStallS shows less than a quarter of the wanted rate.
      const float dtr = fminf(0.1f, (now - _rollMs) / 1000.0f); _rollMs = now;
      if (_frontM <= 0.7f) { stalled = true; break; }
      const float rIn = v23Drive() ? rollIn : 0.0f;   // [v23.3] before the I pole: v20 inner 0.0
      _rollD = clampf(_rollD + 0.02f * (rollRate - _rate * d) * dtr, 0.0f, rollOut - rIn);
      const float vc = fminf(_cruise(), rollOut), outer = fminf(rollOut, vc + 0.5f * _rollD), inner = fmaxf(rIn, outer - _rollD);
      if (d < 0) { l = outer; r = inner; } else { l = inner; r = outer; }
      const uint32_t w = (uint32_t)(rollStallS * 1000.0f) + (_tWinMs == _tMs ? 1500 : 0);   // first window: + the time to build up
      if (now - _tWinMs >= w) { if (moved >= fmaxf(3.0f, 0.25f * rollRate * rollStallS)) { _tWinMs = now; _tYaw = yaw; } else stalled = true; }
      break;
    }
    case TK_CURVE: {
      // [v14] CAR-LIKE / MULTI-POINT TURN. Rate controller of the v12.6 rolling turn: the wheel difference grows while the
      // gyro shows less than curveRate and shrinks when it shows more; the inner side never goes below 0 (no spot turn).
      // Forward while the corridor ahead (footprint + margin, LiDAR) is > curveFrontM. Then, where allowed (T1/T2/T3/start
      // orient, rear corridor free), a REVERSE arc that keeps turning the same way (wheels mirrored and negative) for up
      // to curveBackM, then forward again. GentleDrive ramps every change and passes through 0 on a reversal (gearbox).
      // Gives up (-> the v13 blend / v12 tactics) after curveMaxN pieces, 2 stalls, or a blocked piece with no way back.
      // [v14.1] PARKING MANOEUVRE: the next curveLookM of the ARC (not only a straight corridor) is checked against the LiDAR
      // points with the swept footprint; an obstacle ends the piece like the end of the room does; a car in a tight spot.
      // [Prakash idea, own code] Both ways blocked -> stand and look again (idea from Prakash's K-turn "wait and re-look", own code) up to 20 s.
      const float dtr = fminf(0.1f, (now - _rollMs) / 1000.0f); _rollMs = now;
      if (_kRestMs) { if (_outL != 0 || _outR != 0) _kRestMs = now ? now : 1;   // the standstill counts only once the wheels are really at 0 (gearbox review)
        if (now - _kRestMs < curveRestMs) { l = r = 0; return false; } _kRestMs = 0; _tWinMs = now; _tYaw = yaw; }
#if T3_FREE
      if (_t3HoldMs && (int32_t)(_t3HoldMs - now) > 0) { l = r = 0; _tWinMs = now; _tYaw = yaw; return false; }   // [v21 C6] STUCK: stand between tries
      _t3HoldMs = 0;
#endif   // [v14.3] gearbox: stand still before driving the other way
      float fwd, rear; _clear(s, fwd, rear);
      // [v14.2] LiDAR blind zone (< 0.35 m): the front ultrasound (median of 3, a 0 = no echo is ignored) blocks the forward
      // arc below curveUsCm, and an object seen < 0.5 m ahead that then vanishes (went into the blind zone) blocks it for 1 s.
      bool usBlk = false;
      if (curveUsCm) {
        const int u = _usMed(); float nf = 9.9f;
        for (int i = -6; i <= 5; i++) { const uint16_t cm = s.lidarCm((uint8_t)((i + Sensors::kLidarPoints) % Sensors::kLidarPoints)); if (cm) nf = fminf(nf, cm / 100.0f); }
        if (nf < 0.5f) _kNearMs = now ? now : 1;
        if (_kBack) _kNearMs = 0;                                   // reversing away clears the memory
        usBlk = (u > 2 && u < curveUsCm) || (_kNearMs && nf >= 0.5f && now - _kNearMs < 3000);
        if (usBlk && !_kUsWas && _log) _log->event(MissionLog::EV_US_BLOCK); _kUsWas = usBlk;
      }
      const bool lok = !curveUsCm || s.lidarOk();   // [v14.2]: no LiDAR frame = nothing is free
      const bool fArc = lok && !usBlk && _arcFree(s, d, false), bArc = lok && _arcFree(s, d, true);
      const bool mayBack = curveBack && (_turnNo <= 3 || _turnNo == 10 || _turnNo == 14 || ((_turnNo == 5 || _turnNo == 6 || (_turnNo == 9 && _leg == 4)) && _aStep) || _turnNo == 15 ||   /* [v16.1] I->H turns may reverse like a car */  (_turnNo == 9 && _leg <= 3) || (AP_BACK && _turnNo == 8 && _apOn && (_apPh == 3 || _apPh == 11)));   // [v14.1]: realign pivots (9) on legs 1-3 too
      const bool backOk = mayBack && rear > curveRearM + 0.15f && bArc;
      if (_kWaitMs) {                                           // waiting for room
        l = r = 0;
        if (fArc && fwd >= curveFrontM + 0.10f) { _kWaitMs = 0; if (_kBack && curveRestMs) { _kRestMs = now ? now : 1; } _kBack = false; _tWinMs = now; _tYaw = yaw; }
        else if (backOk) { _kWaitMs = 0; if (!_kBack && curveRestMs) { _kRestMs = now ? now : 1; } _kBack = true; _kRevUp = false; _tShiftD = 0; _tWinMs = now; _tYaw = yaw; }
        else if (now - _kWaitMs > 20000) { _kWaitMs = 0; if (curveUsCm) { l = r = 0; if (_arTry(AR_TURN_ROOM, "turn: no room", s, now)) return false; if (_log) _log->event(MissionLog::EV_TURN_ASK); _pause(AR_OLD("turn: no room either way for 20 s (obstacle?) - clear it, Resume")); return false; } stalled = true; break; }   // [v14.2]: never fall back to a pivot next to an obstacle
        else return false;
      }
      bool flip = _kBack ? (rear < curveRearM || !bArc || _tShiftD >= (_turnNo == 10 ? soBackM : curveBackM)) : (fwd < curveFrontM || !fArc || (_t3R <= 0 && backOk && (_tShiftD >= (_turnNo == 10 ? soFwdM : (t3Long && _turnNo == 3) ? T3_FWD : curveFwdM) || (t3Long && _turnNo == 3 && _t3Fx >= T3_DMAX))));
#if T3_FREE
      // [v21 C6] T3: a forward piece has NO length cap; it ends only at a
      // real block (front < curveFrontM / arc not free). No drift guard: no cobbles at T3. Campus 19: every forward piece ended at the 0.7 m cap.
      if (t3Free && v23Drive() && t3Long && _turnNo == 3 && !_kBack) flip = fwd < curveFrontM || !fArc;   // [v21 C6 user] ONE long sweep: no cobbles at T3 (only tactile strips at T1/T2) -> no drift guard; reverse only at a real block
#endif   /* [v20 A4 r2] T3_LONG: long forward pieces, drift guard */   /* [v20 A4] T3 sweep: forward until the room / arc ends (reverse only at an obstacle) */   // [v16b] start orient: forward piece about as long as the reverse piece = turns in place, no drift off the wall   // short pieces = turn on the spot area, not a wide sweep
      if (flip && (_kBack ? !(fArc && fwd >= curveFrontM) : !backOk) && (_kBack || mayBack)) {   // the other way is blocked too
        if (!_kWaitMs) { _kWaitMs = now ? now : 1; if (_log) _log->event(MissionLog::EV_CURVE_PIECE); strlcpy(_msg, "turning: no room either way - waiting, looking again", sizeof(_msg)); }
        l = r = 0; return false;
      }
#if V17A_FIX
      // [v17A] campus 16 (box 10): the reverse output ramps -0.13 -> -0.40 in ~2.7 s, so the 3 s window ended before the rover
      // really reversed. The window of a reverse piece starts only once the output has reached the commanded reverse speed.
      if (_kBack && !_kRevUp) {
        const float vcb = fminf(curveVb + _kVadd, curveOut), ib = fmaxf(curveInMin, vcb - 0.5f * _rollD), ob = fminf(0.40f, ib + _rollD);
        if (_outV <= -0.9f * 0.5f * (ib + ob)) _kRevUp = true;
        _tWinMs = now; _tYaw = yaw; _kWinD = _tShiftD;
      }
#endif
      const uint32_t w = (uint32_t)(rollStallS * 1000.0f) + (_tWinMs == _tMs ? 1500 : 0);   // [v14.3] gentle: stop pushing after 1.5 s without progress
      if (now - _tWinMs >= w) {
        const float t3Exp = _t3R > 0 && !_kBack ? 0.5f * fmaxf(0.0f, _tShiftD - _t3WinD) / _t3R * RAD_TO_DEG : 0.0f;   // [v20 A4] sweep: half the yaw its arc length should give
        if (t3Exp > 0 && moved < t3Exp && moved >= 3.0f) { /* rolling on but turning too little: same as no motion (below) */ }
        else
#if V17A_FIX
        if (moved >= fmaxf(3.0f, 0.2f * _cRate() * rollStallS) || (_kBack && moved >= 1.5f && _tShiftD - _kWinD >= 0.25f)) { _tWinMs = now; _tYaw = yaw; _kWinD = _tShiftD; _t3WinD = _tShiftD; }
#else
        if (moved >= fmaxf(3.0f, 0.2f * curveRate * rollStallS)) { _tWinMs = now; _tYaw = yaw; _t3WinD = _tShiftD; }
#endif
        const bool t3F = T3_FREE && t3Free && v23Drive() && t3Long && _turnNo == 3 && !_kBack;
        if (T3_FREE && t3F && now - _tWinMs < w) _t3PrgMs = now;   // [v21 C6] last time the sweep made progress
        if (T3_FREE && t3F && _t3Stuck && now - _tWinMs < w && moved >= 3.0f) { _t3Stuck = false; strlcpy(_msg, "T3 sweep: moving again", sizeof(_msg)); }
        if (now - _tWinMs < w) {} else if (T3_FREE && t3F) {
          // [v21 C6 user] T3 never gives up: rest, then the SAME arc again, with variation (a little more power, then the
          // split eased / restored in turn). After T3_STUCK_S without progress: STUCK message, stand 20 s between tries;
          // it continues by itself once the rover has been moved (the next try makes progress).
          _t3Regrip++; _kRestMs = now ? now : 1; _tWinMs = now; _tYaw = yaw; _t3WinD = _tShiftD;
          if (curveV + _kVadd < 0.299f) _kVadd += 0.03f; else _rollD = (_t3Regrip & 1) ? 0.8f * _rollD : fminf(curveOut - curveInMin, _rollD + 0.10f);
          if (!_t3PrgMs) _t3PrgMs = now ? now : 1;
          if (now - _t3PrgMs > (uint32_t)T3_STUCK_S * 1000u) {
            if (_log && !_t3Stuck) _log->event(MissionLog::EV_TURN_ASK);
            _t3Stuck = true; _t3HoldMs = now + 20000u;   // long standstill between tries
            strlcpy(_msg, "STUCK: lift the rover and place it a little further ahead, then it continues", sizeof(_msg));
          } else snprintf(_msg, sizeof(_msg), "T3 sweep: not turning - short stop, same arc again (%u)", _t3Regrip);
          l = r = 0; return false;
        } else if (_t3R > 0 && !_kBack && _t3Regrip < 6 && _tShiftD < 1.8f * _t3R) {   // [v20 A4] sweep not turning (wheels slip / stuck in the arc): stand 0.6 s and drive the SAME arc again, no reverse piece
          _t3Regrip++; _kRestMs = now ? now : 1; _tWinMs = now; _tYaw = yaw; _t3WinD = _tShiftD;
          snprintf(_msg, sizeof(_msg), "T3 sweep: not turning - short stop, same arc again (%u)", _t3Regrip);
          l = r = 0; return false;
        }
        else if (_kBack) { flip = true; }   // [v16] a reverse piece that does not move: forward again, not a stall
        else { if (curveV + _kVadd < 0.299f) { _kVadd += 0.03f; if (_log) _log->event(MissionLog::EV_TURN_SPEEDUP); snprintf(_msg, sizeof(_msg), "turning: not moving - a little more power (%.2f)", curveV + _kVadd); _tWinMs = now; _tYaw = yaw; } else { if (++_kStall > 6) { stalled = true; break; } flip = true; }   // [v15] auto speed: +0.03 up to 0.30, kept for the next turns
        }
      }
      if (flip) {
        if (!_kBack && !backOk) { stalled = true; break; }
        _t3R = 0;   // [v20 A4] an obstacle (or no motion) ended the T3 sweep: from here the normal multi-point turn
        if (++_kN > curveMaxN) { { l = r = 0; if (_arTry(AR_TURN, "turn gave up", s, now)) return false; if (_log) _log->event(MissionLog::EV_TURN_ASK); _pause(AR_OLD("turn: too many direction changes - turn it by hand, Resume")); return false; } stalled = true; break; }   // [v14.3] gentle mode: never a pivot fallback
#if V17A_FIX
        if (_rollD >= curveOut - curveInMin - 0.01f && _rate * d < 0.8f * _cRate()) _kDl = curveOut - curveInMin;
        _kBack = !_kBack; _kRevUp = false; _rollD = fmaxf(_rollD, fmaxf(curveD0, _kDl)); _tShiftD = 0; _tWinMs = now; _tYaw = yaw;
#else
        _kBack = !_kBack; _rollD = fmaxf(_rollD, curveD0); _tShiftD = 0; _tWinMs = now; _tYaw = yaw;   // [v14.1]: keep the 'steering lock' like a car
#endif
        if (_log) _log->event(MissionLog::EV_CURVE_PIECE);
        snprintf(_msg, sizeof(_msg), "turning (car-like): piece %u %s, %.0f deg to go", _kN + 1, _kBack ? "back" : "forward", left);
        if (curveRestMs) { _kRestMs = now ? now : 1; if (_log) _log->event(MissionLog::EV_REST_REV); }
        l = r = 0; return false;                                // one tick at 0: GentleDrive ramps down before the reversal
      }
      _rollD = clampf(_rollD + 0.02f * (_cRate() - _rate * d) * dtr, 0.0f, curveOut - curveInMin);   // [v20 A4] T3 sweep: its own (lower) rate = wider arc
      const float vc = fminf((_kBack ? curveVb : curveV) + _kVadd, curveOut), inner = fmaxf(curveInMin, vc - 0.5f * _rollD), outer = fminf(_kBack ? 0.40f : curveOut, inner + _rollD);   // [v16] user rule: all wheels always drive, only the speeds differ
      if (!_kBack) { if (d < 0) { l = outer; r = inner; } else { l = inner; r = outer; } }
      else         { if (d < 0) { l = -inner; r = -outer; } else { l = -outer; r = -inner; } }   // backwards, same turn direction
      return false;
    }
    default:                                                  // REST
      if (now - _tMs >= 500 && _outL == 0 && _outR == 0) {
        if (_tkNext >= sizeof(kSeq)) { _tkNext = 0; _tCycles++; }
        _tac(kSeq[_tkNext++], s);
      }
      return false;
  }
  if (stalled) {
    if (_tk == TK_ROLL && !rollSpot) { l = r = 0; if (_arTry(AR_TURN, "turn gave up", s, millis())) return false; _pause(AR_OLD("turn failed: curve turn given up - turn it by hand, Resume")); return false; }   // [Ghanshyam] v12.6: no spot turn allowed
    if (_tk == TK_CURVE && _turnNo == 8) { l = r = 0; return true; }   // [v15] small open-sea line-up turn stuck: good enough, the leg steers the rest
    if (_tk == TK_CURVE) { l = r = 0;   /* [v15] never a pivot/blend fallback */ if (_arTry(AR_TURN, "turn gave up", s, millis())) return false; if (_log) _log->event(MissionLog::EV_TURN_ASK); _pause(AR_OLD("turn: car-like turn gave up - turn it by hand, Resume")); return false; }   // [v14.3] gentle mode: no blend/pivot fallback (it reverses without a standstill)
    if (_tk == TK_CURVE && blendTurn) { if (_log) _log->event(MissionLog::EV_TURN_STALL); _bPh = 0; _bN = 0; _tac(TK_BLEND, s); l = r = 0; return false; }   // [v14] car-like turn given up -> blend
    if (_tk == TK_ROLL && blendTurn) { if (_log) _log->event(MissionLog::EV_TURN_STALL); _bPh = 0; _bN = 0; _tac(TK_BLEND, s); l = r = 0; return false; }   // [v14] rolling turn given up -> blend (rolling), not the pivot-from-rest cycle
    if (_tk != TK_SHIFT && _log) _log->event(MissionLog::EV_TURN_STALL);
    snprintf(_msg, sizeof(_msg), "turning: %s stalled, %.0f deg to go - trying the next way", kTac[_tk], left);
    _tac(TK_REST, s);
    l = r = 0;
  }
  return false;
}

// STUCK detection: the LiDAR ranges ahead and behind change when the rover moves (0.2 m/s -> ~0.2 m per second).
// Every 1 s: median |change| of the ranges (0.3-10 m, front +-60 deg and back +-60 deg). Driving forward but the
// median < 3 cm for 2 s -> speed +0.03 (max +boostMax). Moving again (> 10 cm/s) -> the boost drops 0.01 per second.
// No usable ranges (open sea, nothing within 10 m) -> no decision, the boost stays.
void RouteMission::_motion(const Sensors& s, uint32_t now) {
  const bool straight = _st == L1_FOLLOW || _st == L2_GO || _st == L3_FOLLOW || _st == L4_FOLLOW;
  const bool turnActive = _rhOn || _pmOn || _hpPh || _parkPh >= 1 || _kRevPh || _a1Ph || _gSlow ||
                          (_st == L4_FOLLOW && (_l4Ph == 20 || (_l4Look && _l4Ph < 4)));
  const bool eligible = v23Drive() && straight && !turnActive && _outL >= 0.12f && _outR >= 0.12f;   // [v23.3] before the I pole: no boost (v20)
  // Never carry an old straight-line boost through turns, slow-look, bad scans, or a stop.
  if (!eligible) { _boost = 0; _stuckN = 0; }
  _mvMinV = fminf(_mvMinV, _outV);
  if (now - _mvMs < 1000) return;
  const float dtS = _mvHave ? (now - _mvMs) / 1000.0f : 1.0f;
  _mvMs = now;
  if (!s.lidarOk()) { _mvHave = false; _motionM = -1; _boost = 0; _stuckN = 0; return; }
  float dv[Sensors::kLidarPoints]; int n = 0;
  for (int i = 0; i < Sensors::kLidarPoints; i++) {
    const uint16_t c = s.lidarCm(i);
    const int a = i * 4;
    const bool sector = a <= 60 || a >= 300 || (a >= 120 && a <= 240);
    if (_mvHave && sector && c >= 30 && c <= 1000 && _mvRef[i] >= 30 && _mvRef[i] <= 1000)
      dv[n++] = fabsf((float)c - (float)_mvRef[i]);
    _mvRef[i] = c;
  }
  const bool had = _mvHave; _mvHave = true;
  // v23: require every wheel to have been commanded forward above the floor during the full sample window.
  const bool driving = eligible && _mvMinV >= 0.12f;
  _mvMinV = 1;
  if (!had || n < 6) { _motionM = -1; _boost = 0; _stuckN = 0; return; }
  for (int i = 1; i < n; i++) { float v = dv[i]; int j = i - 1; while (j >= 0 && dv[j] > v) { dv[j + 1] = dv[j]; j--; } dv[j + 1] = v; }
  _motionM = dv[n / 2] / 100.0f / dtS;                         // m per s
  if (!driving || _motionM < 0) { _boost = 0; _stuckN = 0; return; }
  if (_motionM < 0.03f) {
    if (_stuckN < 20) _stuckN++;
    if (_stuckN >= 2) _boost = fminf(boostMax, _boost + 0.03f);
  } else {
    _stuckN = 0;
    if (_motionM > 0.10f) _boost = fmaxf(0.0f, _boost - 0.01f * dtS);
  }
}

void RouteMission::_startLeg2(const Sensors& s) {
  const float crabUse = _crabN >= 6 ? _crabEst : crabPriorDeg;
  _base = wrap180(_base - crabGain * crabUse);             // _base set by the caller (turn target or current heading)
  _tgt = _base;
  _leg = 2; _dist2 = 0; _cp = _cpHit = _cpMiss = 0; _ebOn = false; _ebN = 0; _aimMs = 0;
  _refType = 0; _refKind = 0; _refN = _refI = 0; _refMs = 0; _rearSeen = _frontSeen = false; _lastMvT = _mvT; _ebOff = 0;
  _latOff = 0; _refOff = 0; _seaEi = 0; _rowSeen = _bldSeen = false;
  // the turn came later than pillarPastM past the pillar (it was only seen late): move right WHILE DRIVING -
  // 10 deg right for (extra / sin 10 deg), then straight. No stop, no extra pivots. Max 1.0 m sideways.
  {
    const float extra = _tpTurn ? clampf(_tpY - pillarPastM, 0.0f, 1.0f) : 0.0f;
    _shiftEndM = extra > 0.15f ? extra / sinf(10.0f * DEG_TO_RAD) : 0.0f;
    _shiftOff = 0;
  }
  _ds.start(s.yawNowDeg(), millis()); _ds.setTarget(_tgt);
  if (_log) _log->event(MissionLog::EV_GO_L2);
  snprintf(_msg, sizeof(_msg), "open sea: heading %.1f, shift right %.2f m, landmark corridor %s", _tgt,
           _shiftEndM * sinf(10.0f * DEG_TO_RAD), useRows ? "on" : "off");
  Serial.printf("[mission] leg 2: %s\n", _msg);
  _go(L2_GO);
}

// [Kethan] Kethan's turnLandmark on our frame (offset 83), widened to see the object from abeam to 2.1 m behind:
// right-rear bins 88-162 deg, points 0.3-2.1 m behind and 0.9-2.9 m right, one missing bin allowed, >= 4 points,
// >= 0.45 m wide to the right (a thin pillar is not it). Out: near face (smallest behind / smallest right).
// Replayed on campus_2: seen from 18.96 m on, nothing else between 15 m and the turn.
bool RouteMission::_landmark(const Sensors& s, float& nearBehind, float& nearRight, int maxDeg) const {
  if (!s.lidarOk()) return false;
  int n = 0, best = 0; bool miss = false;
  float bMin = 0, rMin = 0, rMax = 0, lb = 0, lr = 0;
  auto close = [&]() {
    if (n >= 4 && rMax - rMin >= 0.45f && n > best) { best = n; nearBehind = bMin; nearRight = rMin; }
    n = 0;
  };
  const int iMax = (maxDeg - 2) / 4;            // v9: 138 deg without a lock (log8: a person following behind-right)
  for (int i = 22; i <= iMax; i++) {
    const uint16_t cm = s.lidarCm(i);
    const float a = (i * 4 + 2) * DEG_TO_RAD, d = cm / 100.0f;
    const float bh = -d * cosf(a), rt = d * sinf(a);
    const bool use = cm && bh >= 0.3f && bh <= 2.1f && rt >= 0.9f && rt <= 2.9f;
    if (!use && n && !miss) { miss = true; continue; }
    if (n && (!use || hypotf(bh - lb, rt - lr) > 0.45f)) close();
    if (!use) continue;
    miss = false;
    if (!n) { bMin = bh; rMin = rMax = rt; }
    bMin = fminf(bMin, bh); rMin = fminf(rMin, rt); rMax = fmaxf(rMax, rt); lb = bh; lr = rt; n++;
  }
  close();
  return best > 0;
}

// ---------------------------------------------------------------------------------------------------------------
// v9 TURN STRUCTURE (log8 + all successful runs). log8 turned one pillar too early: a person walking 1.2-2.2 m
// behind-right merged with an ordinary pillar into a "wide" landmark. Beside the real turn pillar there is a face
// running from the pillar line to >= 2.3 m right (the structure you line the rover up on). Ordinary pillars have
// nothing behind them. Evidence grid in the leg-1 frame (odometry along x lateral right), fed only from beams 2-134 deg
// (ahead to abeam - a follower is never in it). Structure = in a 0.4 m band a contiguous run (one empty cell allowed)
// of >= 5 lateral 0.25 m cells with >= 3 hits each, starting <= 2.3 m and reaching >= 2.3 m right.
// Window: the left wall comes back after the B gap 5.2-5.5 m before the structure in every run (log8 15.7 -> 21.2,
// test2 14.7 -> 20.0, campus6 12.9 -> 18.1, campus5 13.7 -> 19.2, test1 15.2 -> 20.5) -> window gap end + 5.35 +-1.2;
// without that anchor turnAt -5 .. +5. A candidate LOCKS after 3 sightings within +-0.3 m seen from rover positions
// >= 0.8 m apart (people walking along never collect them); the nearest lock without another candidate 0.8-7 m
// further ahead is the turn (people standing in a row near an earlier pillar). Replayed: tools/replay_turn.py.
void RouteMission::_structReset() {
  for (int i = 0; i < kSA; i++) _sgK[i] = INT32_MIN;
  _candN = 0; _sLock = -1; _e2N = 0; _gapAnchor = -1; _lostAt = -1; _sgMs = 0;
}

void RouteMission::_structAdd(const Sensors& s) {
  if (!s.lidarOk()) return;
  const float rel = wrap180(s.yawDeg() - _wallDir);           // rover heading, deg LEFT of the B wall direction
  const int32_t kMin = (int32_t)floorf(_dist / 0.1f) - 30;
  for (int i = 0; i < 34; i++) {
    const uint16_t cm = s.lidarCm(i);
    if (!cm || cm > 600) continue;
    const float a = (i * 4 + 2 - rel) * DEG_TO_RAD, d = cm / 100.0f, f = d * cosf(a), sd = d * sinf(a);
    if (f < -0.3f || f > 5.0f || sd < 0.8f) continue;
    const int j = (int)((sd - 0.8f) / 0.25f);
    if (j >= kSL) continue;
    const int32_t k = (int32_t)floorf((_dist + f) / 0.1f);
    if (k < kMin) continue;
    const int idx = (int)(((k % kSA) + kSA) % kSA);
    if (_sgK[idx] != k) { _sgK[idx] = k; memset(_sg[idx], 0, kSL); }
    if (_sg[idx][j] < 255) _sg[idx][j]++;
  }
}

int RouteMission::_structDetect(float ahead, float* pos, int maxN) const {
  const int32_t k0 = (int32_t)floorf((_dist - 1.0f) / 0.1f), k1 = (int32_t)floorf((_dist + ahead) / 0.1f);
  int n = 0, lastCells = 0;
  for (int32_t k = k0; k <= k1 - 4; k++) {
    uint16_t col[kSL]; memset(col, 0, sizeof(col));
    for (int32_t kk = k; kk < k + 4; kk++) {
      const int idx = (int)(((kk % kSA) + kSA) % kSA);
      if (_sgK[idx] == kk) for (int j = 0; j < kSL; j++) col[j] += _sg[idx][j];
    }
    int best = 0;
    for (int j = 0; j < kSL;) {
      if (col[j] < 3) { j++; continue; }
      int a = j, e = j, gap = 0;
      while (e + 1 < kSL && (col[e + 1] >= 3 || (gap == 0 && e + 2 < kSL && col[e + 2] >= 3))) { if (col[e + 1] < 3) gap++; e++; }
      const float nearL = 0.8f + a * 0.25f, farL = 0.8f + (e + 1) * 0.25f;
      const int cells = e - a + 1;
      if (cells >= 4 && nearL <= 2.3f && farL >= 2.3f && cells > best) best = cells;   // v10.3: 4 (c102_4: sign face 1.3-2.3 m = 4 cells)
      j = e + 1;
    }
    if (!best) continue;
    const float p = (k + 2) * 0.1f;
    if (n && p - pos[n - 1] <= 0.3001f) { if (best > lastCells) { pos[n - 1] = p; lastCells = best; } }
    else if (n < maxN) { pos[n++] = p; lastCells = best; }
  }
  return n;
}

void RouteMission::_structWin(float& lo, float& hi) const {
  // v10 (campus_9 started 7.7 m earlier: the sign was at 27.9 m, outside turnAt +-5): no start-dependent window any more
  if (_gapAnchor >= 0) { lo = _gapAnchor + 5.35f - 2.0f; hi = _gapAnchor + 5.35f + 2.0f; }   // v10.3: +-2.0 (c102_4: sign 6.4-6.9 m after the gap)
  else { lo = _askAt - turnWinM; hi = _askAt + 15.0f; }   // no B gap seen: 15 m on (a gap makes the anchor window)
}

void RouteMission::_structUpdate() {
  float lo, hi; _structWin(lo, hi);
  float pos[8]; const int n = _structDetect(6.0f, pos, 8);
  for (int q = 0; q < n; q++) {
    const float p = pos[q];
    if (p < lo || p > hi) continue;
    int ci = -1; float bd = 99;
    for (int c = 0; c < _candN; c++) { const float d = fabsf(_cand[c].a - p); if (d < bd) { bd = d; ci = c; } }
    if (ci < 0 || bd > 0.4f) {
      if (_candN >= 6) continue;
      ci = _candN++; Cand& c = _cand[ci]; c.a = p; c.nS = 0; c.n = 0; c.d0 = c.d1 = _dist; c.last = -9;
    }
    Cand& c = _cand[ci];
    if (_dist - c.last >= 0.2f) {
      if (c.nS < 9) c.S[c.nS++] = p; else { for (int i = 0; i < 8; i++) c.S[i] = c.S[i + 1]; c.S[8] = p; }
      c.last = _dist; c.d1 = _dist;
      float t[9]; for (int i = 0; i < c.nS; i++) t[i] = c.S[i];
      for (int i = 1; i < c.nS; i++) { float v = t[i]; int j = i - 1; while (j >= 0 && t[j] > v) { t[j + 1] = t[j]; j--; } t[j + 1] = v; }
      c.a = t[c.nS / 2];
      c.n = 0; for (int i = 0; i < c.nS; i++) if (fabsf(c.S[i] - c.a) <= 0.3f) c.n++;
      if (c.n == 1) c.d0 = _dist;
    }
  }
}

float RouteMission::_structChoice(uint8_t nMin, float spread) const {
  float best = -1;
  for (int i = 0; i < _candN; i++) {
    const Cand& c = _cand[i];
    if (c.n < nMin || c.d1 - c.d0 < spread) continue;
    bool further = false;
    for (int o = 0; o < _candN; o++) if (o != i && _cand[o].n >= 2 && _cand[o].a - c.a >= 0.8f && _cand[o].a - c.a <= 7.0f) further = true;
    if (!further && (best < 0 || c.a < best)) best = c.a;
  }
  return best;
}

// v9: the open-sea END WALL must also be WIDE (tools/sim_open_sea.py --crowd: one person or a group of 3 standing in
// front passed the flat-wall check -> fake end wall -> right turn in the middle of the open sea). Real end walls in
// every log: the same forward distance (+-0.3 m) over +-48 deg = more than +-1.3 m. Here: on EACH side >= 2 beams
// (22-62 deg) within 0.5 m of the front's forward distance and >= 1.1 m to the side.
// v10.2 (campus_10: turned with the pillar still 0.3-0.6 m AHEAD at 1.0 m right -> faced it at 0.84 m after the turn).
// v6 timing = the pillar's near face pillarPastM (0.40 m) BEHIND. Every good turn (campus2/3/5/6, test1/2) had nothing on
// the right 0.3-2.0 m out between -0.40 m and +1.5 m; every bad one (campus_9, campus_10, log8) had a pillar there.
bool RouteMission::_rightAhead(const Sensors& s) const {
  for (int i = 0; i < Sensors::kLidarPoints; i++) {
    const uint16_t cm = s.lidarCm(i);
    if (cm < 35) continue;
    const float a = (i * 4 + 2) * DEG_TO_RAD, d = cm / 100.0f, x = d * sinf(a), y = d * cosf(a);
    if (x >= 0.3f && x <= 2.0f && y > -pillarPastM && y < 1.5f) return true;
  }
  return false;
}

bool RouteMission::_frontWallWide(const Sensors& s, float maxM) const {
  if (!_frontWall(s, maxM)) return false;
  float fc[8]; int nf = 0;
  for (int k = -4; k < 4; k++) {
    const uint16_t cm = s.lidarCm((uint8_t)((k + Sensors::kLidarPoints) % Sensors::kLidarPoints));
    if (cm) fc[nf++] = cm / 100.0f * cosf((k * 4 + 2) * DEG_TO_RAD);
  }
  if (!nf) return false;
  for (int i = 1; i < nf; i++) { float v = fc[i]; int j = i - 1; while (j >= 0 && fc[j] > v) { fc[j + 1] = fc[j]; j--; } fc[j + 1] = v; }
  const float f0 = fc[0];                       // v10: the NEAREST surface (a median can land on the far wall behind a person)
  auto side = [&](int k0, int k1) {
    int n = 0;
    for (int k = k0; k < k1; k++) {
      const uint16_t cm = s.lidarCm((uint8_t)((k + Sensors::kLidarPoints) % Sensors::kLidarPoints));
      if (!cm) continue;
      const float a = (k * 4 + 2) * DEG_TO_RAD, d = cm / 100.0f;
      if (fabsf(d * cosf(a) - f0) <= 0.5f && fabsf(d * sinf(a)) >= 1.1f) n++;
    }
    return n;
  };
  return side(5, 16) >= 2 && side(-16, -5) >= 2;
}

// [Kethan] flat wall ahead within maxM (after Kethan's frontWallWithin, tuned on campus 1 + 2): beams in +-36 deg within
// 0.6 m to each side, >= 4 hits, >= 0.25 m wide, depth spread <= 0.30 m. Real end wall: found from 1.54 m;
// a person / post (campus 1, t=360) is not a wall.
bool RouteMission::_frontWall(const Sensors& s, float maxM) const {
  if (!s.lidarOk()) return false;
  int hits = 0; float nearF = 99, farF = 0, le = 0, re = 0;
  for (int k = -9; k < 9; k++) {
    const int i = (k + Sensors::kLidarPoints) % Sensors::kLidarPoints;
    const uint16_t cm = s.lidarCm(i);
    if (!cm) continue;
    const float a = (k * 4 + 2) * DEG_TO_RAD, d = cm / 100.0f, f = d * cosf(a), side = d * sinf(a);
    if (f < 0.2f || f > maxM || fabsf(side) > 0.6f) continue;
    nearF = fminf(nearF, f); farF = fmaxf(farF, f); le = fminf(le, side); re = fmaxf(re, side); hits++;
  }
  return hits >= 4 && re - le >= 0.25f && farF - nearF <= 0.30f;
}

// open-sea end wall: with leg 3 -> turn right 90 deg from the open-sea heading; without -> stop and ask
void RouteMission::_endWall(const Sensors& s) {
  if (_log) _log->event(MissionLog::EV_END_WALL);
  if (!leg3) { _ask(END_ASK, "End wall reached: open sea crossed."); return; }
  strlcpy(_msg, "open sea crossed - turning right for leg 3", sizeof(_msg));
  _turnNo = 2; _turnTries = 0;
  _startTurn(s, wrap180(_tgt + _ebOff - 90.0f));          // v10.3: the end-board steering offset is not part of the turn target
}

// LEG 3: the end wall of the open sea is now on the LEFT -> same wall follower as leg 1, distance = what it sees now
void RouteMission::_startLeg3(const Sensors& s) {
  const WallFit w = WallFit::measure(s, true, nullptr);
  _leg = 3; _dist = 0; _wyN = _wyI = 0; _cN = _cI = 0; _nextCrabM = 0; _pillarNear = false; _lastPillarM = -9;
  if (w.ok && fabsf(w.angleDeg) < 20) {
    _wallDir = wrap180(s.yawDeg() + w.angleDeg); _wall = w; _wallOk = true;
  } else { _wallDir = _turnTgt; _wallOk = false; }
  _dSet = leg3WallM;                                   // v8: close in to leg3WallM (0.6 m), whatever it sees first
  _dSetPending = false; _acqN = _jumpN = 0; _wallGoodMs = millis();
  _tgt = _wallDir; _l3Seen = _wallOk; _noWallFrom = -1;
  _ds.start(s.yawNowDeg(), millis()); _ds.setTarget(_tgt);
  if (_log) _log->event(MissionLog::EV_L3_START);
  snprintf(_msg, sizeof(_msg), "leg 3: left wall %s, keeping %.2f m", _wallOk ? "seen" : "NOT seen yet", _dSet);
  Serial.printf("[mission] %s\n", _msg);
  _go(L3_FOLLOW);
}

// [Kethan] stop + pivot to tgt (Kethan pivot), then back to the leg it came from (campus_3: hand-placed / converging rover)
void RouteMission::_realign(const Sensors& s, float tgt, const char* why) {
  if (autoRecover && arRollArc && v23Drive() && !_rhSkip && !strncmp(why, "heading failsafe", 16) && (_st == L3_FOLLOW || _st == L4_FOLLOW) && !_hpPh && _parkPh < 3 && _l4Ph != 20 && !(a1Pole && _a1Ph) && fabsf(wrap180(tgt - s.yawNowDeg())) < 20.0f && _frontM > 2.0f) {
    _rhOn = true; _rhTgt = tgt; _rhMs = millis();                // [v21_C9] small error: rolling heading arc, no separate car-like turn
    if (_log) _log->event(MissionLog::EV_REALIGN);
    strlcpy(_msg, why, sizeof(_msg)); return;
  }
  _rhSkip = false;
  _rlBack = _st; _rlMs = millis(); _drift1.newSegment();   // a pivot may shift the gyro a little: new stretch
  if (_log) _log->event(MissionLog::EV_REALIGN);
  snprintf(_msg, sizeof(_msg), "%s (%.0f deg)", why, wrap180(tgt - s.yawNowDeg()));
  Serial.printf("[mission] realign: %s\n", _msg);
  _turnNo = 9; _turnTries = 0;
  _startTurn(s, tgt);
}

// The thing in front is the followed LEFT wall (its line continued ahead), not a person: >= 2 front points
// (+-16 deg, closer than holdM + 0.3 m) and all of them within 0.15 m of the fitted wall line.
bool RouteMission::_frontIsWallLine(const Sensors& s) const {
  if (!_wallOk || !s.lidarOk()) return false;
  const float th = _wall.angleDeg * DEG_TO_RAD, nx = -sinf(th), ny = cosf(th);
  int on = 0, off = 0;
  for (int k = -4; k < 4; k++) {
    const uint16_t cm = s.lidarCm((uint8_t)((k + Sensors::kLidarPoints) % Sensors::kLidarPoints));
    if (!cm || cm > (holdM + 0.3f) * 100) continue;
    const float a = (k * 4 + 2) * DEG_TO_RAD, d = cm / 100.0f;
    const float x = d * cosf(a), yl = -d * sinf(a);              // side frame: y towards the LEFT wall
    if (fabsf(nx * x + ny * yl - _wall.distM) < 0.15f) on++; else off++;
  }
  return on >= 2 && off == 0;
}

// front guard for the wall-following legs: wall ahead -> realign parallel; anything else -> people rule (HOLD)
bool RouteMission::_guard(const Sensors& s, uint32_t now, bool& emergency) {
  const bool veryClose = _frontM < 0.45f || _corner(s);   // [v14.2] corner guard: whole footprint, not only the front cone
  if (!veryClose && !_near(_leg == 4 ? fmaxf(holdM, 1.0f) : holdM, now)) return false;   // [v15] leg 4 (Block I pole): stop 1 m short
  if (_frontIsWallLine(s) && now - _rlMs > 2000) {
    if (_log) _log->event(MissionLog::EV_FRONT_IS_WALL);
    const float yaw = s.yawNowDeg();
    const float tgt = fabsf(wrap180(_tgt - yaw)) >= 10.0f ? _tgt : wrap180(_tgt - 15.0f);   // turn away from the wall
    _realign(s, tgt, "wall ahead, not a person - turning parallel");
    return true;
  }
#if V25_POLE_CORNER
  // [v25] Campus 24 (544-554 s): after the pole arc the corner guard saw the K / pole side 0.52-0.55 m FRONT-LEFT while the own
  // lane was free (front 9.9) -> corner_stop / hold / hold_end every 2 s until the operator lifted the rover. On leg 4: a corner
  // stop with the lane free and the near points on ONE side = turn away from that side (car-like turn pieces, rests included),
  // max 3 times per 60 s; anything in the lane, or both sides close, still waits (HOLD) as before.
  // [v25] user 05.12.: from the I pole until the rover is along K nothing is an obstacle to wait for (pole, glass, kerbs):
  // the rover steers away / backs off a little and lines up again (car-like turn pieces, rests, arc checks inside), then goes on to K.
  // phase 22 (straight to K) keeps the one-sided rule only: there the K glass logic must see the face first (sim sparse seed 1)
  const bool poleZone = _leg == 4 && _l4Ph != 23 && _l4Ph != 22 && (_l4Ph == 20 || _l4Ph == 21 || (a1Pole && _a1Ph) || _poleFound);
  if (_leg == 4 && (_frontM >= 0.45f || poleZone) && s.lidarOk() && now - _pcEscMs > 3000) {
    float fwd, rear; _clear(s, fwd, rear);
    int nl = 0, nr = 0;
    for (int i = 0; i < Sensors::kLidarPoints; i++) {
      const uint16_t cm = s.lidarCm(i); if (!cm || cm > 100) continue;
      const float a = (i * 4 + 2) * DEG_TO_RAD, x = cm / 100.0f * cosf(a), y = -cm / 100.0f * sinf(a);   // y LEFT
      if (x < -0.1f || fabsf(y) < 0.17f) continue;
      if (y > 0) nl++; else nr++;
    }
    if (now - _pcWinMs > 60000) { _pcWinMs = now; _pcEscN = 0; }
    const bool oneSide = fwd >= 0.6f && (nl == 0) != (nr == 0);
    const bool kFace = _l4Ph == 22 && _xFaceLine(s, 2.8f, 20.0f);   // the K glass ahead: the K logic turns onto it (sim sparse seed 1)
    if ((oneSide || poleZone) && !kFace && _pcEscN < (poleZone ? 6 : 3)) {
      _pcEscN++; _pcEscMs = now;
      // away from the side with more near points; nothing beside (only ahead) -> RIGHT, the I->K direction
      const float away = (nl > nr || (nl == nr)) ? -20.0f : 20.0f;   // + = left
      if (_log) _log->event(MissionLog::EV_CORNER_STOP);
      char m[64]; snprintf(m, sizeof(m), "%s: %s - backing off / turning %s (%d)", poleZone ? "pole zone" : "leg 4", fwd >= 0.6f ? "object beside" : "object ahead", away < 0 ? "right" : "left", _pcEscN);
      _realign(s, wrap180(s.yawNowDeg() + away), m);
      return true;
    }
  }
#endif
  if (veryClose) emergency = true;
  _prev = _st; if (_log) _log->event(MissionLog::EV_HOLD); _go(HOLD);
  return true;
}

// right-side board / wall line: fresh fit, rms < 0.05, |angle| < 30, distance dMin..dMax. dir = its direction (gyro)
bool RouteMission::_boardFit(const Sensors& s, float dMin, float dMax, float& dir, float& dist) const {
  const WallFit w = WallFit::measure(s, false, nullptr);
  if (!w.ok || w.rmsM > 0.05f || fabsf(w.angleDeg) > 30.0f || w.distM < dMin || w.distM > dMax) return false;
  dir = wrap180(s.yawDeg() - w.angleDeg); dist = w.distM;
  return true;
}

// v10.3 START ALIGNMENT. The sign pillar / board stands 0.9-1.6 m right of the strip in every good run (campus_3/5/6,
// test2, log8, campus_9, c102_4); the late turns read 2.0 m (campus_10) and 2.9 m (c102_3). Nearest object 0.3-4.5 m right,
// abeam (y -1.0..+1.0 m), >= 2 points within 0.8 m of it; after a roll it is followed by odometry (0.6 m around where it must be).
// v10.3 START POSE: the B wall (cement structure) behind the start = the dominant straight line within 0.6-4 m (>= 8 points on it,
// >= 2 m long, rms <= 6 cm; RANSAC over pairs >= 0.5 m apart, 10 cm band). Out: bearing of its foot point (deg clockwise from the
// front: 180 = exactly behind) and its distance. The sign pillar / board (1.1 m) and the structure ahead-left are too short.
bool RouteMission::_wallLine(const Sensors& s, float& bearing, float& dist, uint16_t maxCm) const {
  float px[Sensors::kLidarPoints], py[Sensors::kLidarPoints]; int m = 0;
  for (int i = 0; i < Sensors::kLidarPoints; i++) {
    const uint16_t cm = s.lidarCm(i);
    if (!cm || cm < 30 || cm > maxCm) continue;   // [v16] a wall right in front counts too
    const float a = (i * 4 + 2) * DEG_TO_RAD, d = cm / 100.0f;
    px[m] = d * cosf(a); py[m] = d * sinf(a); m++;                    // x forward, y right
  }
  if (m < 8) return false;
  int bestK = 0; float bnx = 0, bny = 0, bc = 0;
  for (int i = 0; i < m; i++) for (int j = i + 1; j < m; j++) {
    const float dx = px[j] - px[i], dy = py[j] - py[i], n = sqrtf(dx * dx + dy * dy);
    if (n < 0.5f) continue;
    const float nx = -dy / n, ny = dx / n, c = nx * px[i] + ny * py[i];
    int k = 0; for (int q = 0; q < m; q++) if (fabsf(nx * px[q] + ny * py[q] - c) < 0.10f) k++;
    if (k > bestK) { bestK = k; bnx = nx; bny = ny; bc = c; }
  }
  if (bestK < 8) return false;
  float mx = 0, my = 0; int k = 0;
  for (int q = 0; q < m; q++) if (fabsf(bnx * px[q] + bny * py[q] - bc) < 0.10f) { mx += px[q]; my += py[q]; k++; }
  mx /= k; my /= k;
  float sxx = 0, syy = 0, sxy = 0;
  for (int q = 0; q < m; q++) if (fabsf(bnx * px[q] + bny * py[q] - bc) < 0.10f) { const float a = px[q] - mx, b = py[q] - my; sxx += a * a; syy += b * b; sxy += a * b; }
  const float th = 0.5f * atan2f(2 * sxy, sxx - syy), ux = cosf(th), uy = sinf(th);
  float lo = 1e9f, hi = -1e9f, sq = 0;
  for (int q = 0; q < m; q++) if (fabsf(bnx * px[q] + bny * py[q] - bc) < 0.10f) {
    const float al = (px[q] - mx) * ux + (py[q] - my) * uy, r = -uy * (px[q] - mx) + ux * (py[q] - my);
    lo = fminf(lo, al); hi = fmaxf(hi, al); sq += r * r;
  }
  if (hi - lo < 2.0f || sqrtf(sq / k) > 0.06f) return false;
  const float d = -uy * mx + ux * my, fx = -uy * d, fy = ux * d;     // foot point of the perpendicular
  bearing = atan2f(fy, fx) * RAD_TO_DEG; dist = fabsf(d);
  return true;
}

// Start of the pose routine: stand still, find the wall, face away from it, then the sign pillar (phase 0...). placed = the "Start
// open sea HERE" button (any position / heading in the start area); otherwise right after the autonomous turn (only small corrections).
void RouteMission::_beginStartPose(const Sensors& s, bool placed) {
  const uint32_t now = millis();
  _leg = 2; _dist2 = 0; _cp = _cpHit = _cpMiss = 0; _tgt = _base; _apOn = true; _apPh = 10; _apRound = 0; _apN = 0; _apHead = 0; _apLastE = 99; _apWn = 0; _apOrient = 0;
  _apTrack = _apFallback = false; _apPlaced = false; _apPlaced0 = placed; _apSide = 0; _apYMin = -1.0f;
  _apFwdDone = false; _apFwdM = _apFwdRolled = 0;   // [v23.5]
  _apT0 = _apMs = _apMeasT0 = now;
  _ds.start(s.yawNowDeg(), now); _ds.setTarget(_tgt);
  strlcpy(_msg, placed ? "start here: looking for the B wall behind" : "turn done: checking the wall behind, then the sign pillar", sizeof(_msg));
  _go(L2_ALIGN);
}

// The rover STANDS STILL while it measures, so a real object is at the same place in every scan; snow flakes, ghosts and a person
// walking by are not (simulated: random near returns made the plain "nearest point" fail, the vote did not). Per scan the points
// that may be the sign (<= 24); the last 8 scans; the nearest point that has a point within 0.15 m in >= 4 of them is the sign.
void RouteMission::_apAddScan(const Sensors& s) {
  uint8_t n = 0; float* px = _apPX[_apHead]; float* py = _apPY[_apHead];
  for (int i = 0; i < Sensors::kLidarPoints && n < 24; i++) {
    const uint16_t cm = s.lidarCm(i);
    if (!cm || cm < 35) continue;
    const float a = (i * 4 + 2) * DEG_TO_RAD, d = cm / 100.0f, x = d * sinf(a), y = d * cosf(a);
    const float yl = _apPlaced ? 2.6f : 1.0f;                       // placed anywhere: the pillar may be 2.6 m ahead / behind; the wall itself is excluded (_apYMin)
    const float ya = (!_apPlaced && !_apFwdDone) ? 2.6f : yl;       // [v23.5] after T1: also look up to 2.6 m AHEAD (the board starts ~1.1 m ahead)
    const bool in = _apTrack ? (x > 0.3f && hypotf(x - _apTX, y - _apTY) <= 0.6f) : (x >= 0.3f && x <= 4.5f && y > fmaxf(-yl, _apYMin) && y < ya);
    if (in) { px[n] = x; py[n] = y; n++; }
  }
  _apNs[_apHead] = n; _apHead = (_apHead + 1) & 7; if (_apN < 8) _apN++;
}

bool RouteMission::_apVote(float& bx, float& by) const {
  if (_apN < 8) return false;
  bool have = false; float bestX = 99, bestY = 0;
  for (int a = 0; a < 8; a++) for (int i = 0; i < _apNs[a]; i++) {
    const float x = _apPX[a][i], y = _apPY[a][i]; float sx = 0, sy = 0; int cnt = 0;
    for (int b = 0; b < 8; b++) {
      float bd = 0.15f + 0.05f * x, qx = 0, qy = 0; bool f = false;           // beam spacing grows with range
      for (int j = 0; j < _apNs[b]; j++) { const float d = hypotf(_apPX[b][j] - x, _apPY[b][j] - y); if (d <= bd) { bd = d; qx = _apPX[b][j]; qy = _apPY[b][j]; f = true; } }
      if (f) { sx += qx; sy += qy; cnt++; }
    }
    if (cnt >= 4) { const float mx = sx / cnt; if (!have || mx < bestX - 0.05f) { have = true; bestX = mx; bestY = sy / cnt; } }
  }
  if (have) { bx = bestX; by = bestY; }
  return have;
}

void RouteMission::_apFinish(const Sensors& s, const char* msg) {
  _apOn = false; _tpTurn = false; _base = _apBase;
  if (_log) _log->event(MissionLog::EV_ALIGN_START);
  strlcpy(_msg, msg, sizeof(_msg)); Serial.printf("[mission] align: %s\n", _msg);
  _startLeg2(s);
  _dist2 = _apFwdRolled;   // [v23.5] the forward roll beside the board is already open-sea distance
  strlcpy(_msg, msg, sizeof(_msg));
}

void RouteMission::_alignStart(const Sensors& s, uint32_t now, float& l, float& r) {
  const float yaw = s.yawNowDeg();
  l = r = 0;
  if (now - _apT0 > (_apPlaced ? 100000u : 60000u)) { _apFinish(s, "alignment: time used - going on"); return; }
  if (_apPh == 11) { _apPh = 10; _apWn = 0; _apMs = now; return; }   // orient pivot done: look at the wall again
  if (_apPh == 10) {                                                // stand still, find the B wall (8 scans), face away from it
    if (now - _apMs < 250) return;
    _apMs = now;
    float b, d; const bool f = _wallLine(s, b, d, SO_WALL6 ? 600 : 400);   // [v20 A4] 6 m every round
    _apBear[_apWn] = b; _apWd[_apWn] = d; _apWok[_apWn] = f; _apWn++;
    if (_apWn < 8) return;
    _apWn = 0;
    float v[8]; int n = 0; for (int i = 0; i < 8; i++) if (_apWok[i]) v[n++] = _apBear[i];
    float med = 0; int agree = 0;
    if (n >= 5) {
      for (int i = 1; i < n; i++) { float t = v[i]; int j = i - 1; while (j >= 0 && v[j] > t) { v[j + 1] = v[j]; j--; } v[j + 1] = t; }
      med = v[n / 2]; for (int i = 0; i < 8; i++) if (_apWok[i] && fabsf(wrap180(_apBear[i] - med)) <= 8.0f) agree++;
    }
    if (agree < 5) { _apYMin = -1.0f; _apPlaced = false; _apPh = 0; _apN = 0; _apHead = 0; _apMeasT0 = now;
      strlcpy(_msg, "no B wall line seen - using the heading as it is", sizeof(_msg)); return; }
    float ds[8]; int k = 0; for (int i = 0; i < 8; i++) if (_apWok[i] && fabsf(wrap180(_apBear[i] - med)) <= 8.0f) ds[k++] = _apWd[i];
    for (int i = 1; i < k; i++) { float t = ds[i]; int j = i - 1; while (j >= 0 && ds[j] > t) { ds[j + 1] = ds[j]; j--; } ds[j + 1] = t; }
    const float wd = ds[k / 2], turn = wrap180(med + 180.0f);          // deg to the RIGHT that makes the wall exactly behind
    const bool autoMode = !_apPlaced0;
    if (fabsf(turn) > TURN_OK_DEG && _apOrient < 2 && (!autoMode || fabsf(turn) <= 25.0f)) {
      _apOrient++; _apBase = wrap180(yaw - turn);
      snprintf(_msg, sizeof(_msg), "B wall %.1f m behind-ish: turning %.0f deg to face away from it", wd, turn);
      Serial.printf("[mission] start pose: %s\n", _msg); if (_log) _log->event(MissionLog::EV_ALIGN_START);
      _apPh = 11; _turnNo = 8; _turnTries = 0; _startTurn(s, _apBase); return;
    }
    if (_apPlaced0) _apBase = wrap180(yaw - turn);                      // placed: the wall-normal heading is the open-sea heading
    _apYMin = _apPlaced0 ? -wd + 0.4f : -1.0f; _apPlaced = _apPlaced0;
    snprintf(_msg, sizeof(_msg), "B wall %.1f m behind, heading %s - looking for the sign pillar", wd, fabsf(turn) <= TURN_OK_DEG ? "ok" : "left as it is");
    _apPh = 0; _apN = 0; _apHead = 0; _apMeasT0 = now; return;
  }
  if (_apPh == 1) {                                                 // pivot done -> roll sideways (slowly, straight)
    _apPh = 2; _apRollStart = _dist2; _tgt = yaw; _ds.start(yaw, now); _ds.setTarget(_tgt); _apMs = now; return;
  }
  if (_apPh == 2) {
    if (_dist2 - _apRollStart >= _apRoll || now - _apMs > 14000 || _frontM < 1.0f) {
      _apPh = 3; _turnNo = 8; _turnTries = 0; _startTurn(s, _apBase); return;   // pivot back to the B-perpendicular heading
    }
    _ds.setTarget(_tgt);
    if (_ds.update(s.imuOk(), yaw, 0.18f, now, l, r) == DriveStraight::FAIL) { if (_log) _log->event(MissionLog::EV_FAILSAFE); l = r = 0; _realign(s, _tgt, "heading failsafe - turning back"); }
    return;
  }
  if (_apPh == 3) {                                                 // pivot back done: the sign moved in our frame
    const float rolled = _dist2 - _apRollStart, lat = (_apE > 0 ? 0.5f : -0.5f) * rolled, fwd = 0.866f * rolled;
    if (_apFallback) { _apFinish(s, "late turn: moved by the measured lateness - going on"); return; }
    _apTX -= lat; _apTY -= fwd; _apTrack = true; _apPh = 0; _apN = 0; _apHead = 0; _apMs = now; _apMeasT0 = now; return;
  }
  if (_apPh == 5) {                                                 // [v23.5] roll STRAIGHT ahead (B-perpendicular) until the board is abeam
    const float rolled = _dist2 - _apFwdStart;
    if (rolled >= _apFwdM || now - _apMs > 12000 || _frontM < 1.0f) {
      _apFwdDone = true; _apFwdRolled += rolled; _apPh = 0; _apN = 0; _apHead = 0; _apTrack = false; _apMs = now; _apMeasT0 = now;
      snprintf(_msg, sizeof(_msg), "rolled %.2f m forward: measuring the sign board beside", rolled); return;
    }
    _ds.setTarget(_tgt);
    if (_ds.update(s.imuOk(), yaw, 0.18f, now, l, r) == DriveStraight::FAIL) { if (_log) _log->event(MissionLog::EV_FAILSAFE); l = r = 0; _realign(s, _tgt, "heading failsafe - turning back"); }
    return;
  }
  // phase 0: stand still and measure (one LiDAR snapshot per 250 ms; 8 scans = 2 s, up to 8 s)
  if (now - _apMs < 250) return;
  _apMs = now;
  _apAddScan(s);
  float e = 0; bool go = false, giveUp = false;
  float sx, sy;
  if (_apVote(sx, sy) && sx >= ALIGN_MIN_D) {   // [v16c] a 'sign' closer than ALIGN_MIN_D on the right is not the sign (the rover stands ~1 m from it after T1): moving on it drove leg 2 into the east keep-out
    const float d = sx;
    if (!_apPlaced0 && !_apFwdDone && sy > 0.6f) {                // [v23.5] the board is still AHEAD (T1 stopped too far back): stay
      float minY = sy;                                              // perpendicular to the B wall and roll forward until its near end is abeam
      const uint8_t h = (_apHead + 7) & 7;                          // newest scan
      for (int j = 0; j < _apNs[h]; j++) if (fabsf(_apPX[h][j] - sx) < 0.35f && _apPY[h][j] > -0.5f && _apPY[h][j] < minY) minY = _apPY[h][j];
      const float roll = clampf(minY - 0.15f, 0.3f, 1.5f);
      if (minY >= 0.45f && _frontM > roll + 1.0f) {                 // near end already (almost) abeam: no roll
        _apFwdM = roll; _apFwdStart = _dist2; _apPh = 5; _apMs = now; _tgt = _apBase; _ds.start(yaw, now); _ds.setTarget(_tgt);
        snprintf(_msg, sizeof(_msg), "sign board %.2f m right but %.1f m ahead: rolling %.2f m forward", d, sy, roll);
        Serial.printf("[mission] align: %s\n", _msg); if (_log) _log->event(MissionLog::EV_BOARD_SEEN);
        return;
      }
    }
    if (d >= alignLo && d <= alignHi) {
      char m[64]; snprintf(m, sizeof(m), "sign %.2f m right: aligned - going on", d); _apFinish(s, m); return;
    }
    if (_apRound >= (_apPlaced ? 4 : 3)) { char m[64]; snprintf(m, sizeof(m), "sign %.2f m right after %u rounds - going on", d, _apRound); _apFinish(s, m); return; }
    e = d - alignTarget;
    if (_apRound >= 1 && fabsf(e) > _apLastE + 0.15f) giveUp = true;      // the last move did not improve: stop moving
    _apTX = d; _apTY = sy; go = true;
  } else if (now - _apMeasT0 > 8000) {                              // no sign seen
    if (AP_FALLBACK && _apRound == 0 && _apLate > 0.15f) { e = _apLate; _apFallback = true; go = true; }   // [v16c] AP_FALLBACK false: no blind move without a sign (the swing toward the T1 pillar could not turn back with car-like turns)
    else { _apFinish(s, "no sign seen - going on"); return; }
  }
  if (giveUp) { _apFinish(s, "alignment: the last move did not improve - going on"); return; }
  if (!go) return;
#ifndef T1_SIDE_MAX
#define T1_SIDE_MAX 0.20f
#endif
  if (T1_SIDE_MAX > 0 && !_apPlaced0) {                             // [v16.1] after T1 the free paved lane is narrow (sign/bin west,
    const float lo = -T1_SIDE_MAX - _apSide, hi = T1_SIDE_MAX - _apSide; // cobbles east): the sign moves together stay within T1_SIDE_MAX
    if (e < 0 || hi < 0.10f) { _apFinish(s, "alignment: at the lane edge - going on"); return; }   // never LEFT after T1: the 30 deg swing adds ~0.4 m and the east cobbles are ~0.5 m away (T1 seed 13, e_preGap 13: a 0.2-0.5 m left move ended on them)
    e = clampf(e, lo, hi);
  }
  _apSide += e;
  if (_frontM < 1.5f) { _apFinish(s, "alignment: front not free - going on"); return; }
  _apE = e; _apLastE = fabsf(e); _apRoll = fminf(fabsf(e) / 0.5f, alignMaxRoll); _apRound++; _apN = 0; _apHead = 0;
  snprintf(_msg, sizeof(_msg), "sign %.2f m off the target: moving %.2f m %s (round %u)", fabsf(e), fabsf(e), e > 0 ? "right" : "left", _apRound);
  Serial.printf("[mission] align: %s\n", _msg);
  if (_log) _log->event(MissionLog::EV_ALIGN_START);
  _apPh = 1; _turnNo = 8; _turnTries = 0; _startTurn(s, wrap180(_apBase + (e > 0 ? -30.0f : 30.0f)));   // right = yaw minus
}

// v10.3 MISSION-START ORIENT. The rover may stand anywhere in the start area facing any way (facade / backwards / the sea / the pool). Stand still, 8 scans: the
// B facade is the dominant straight line within 0.6-4 m. Wall on the LEFT = foot-point bearing 270 deg: turn = bearing + 90 (deg clockwise). <= 8 deg -> the normal start
// (wall follower, left wall parallel); else pivot in place (full power, max 2 pivots) and look again. No wall -> "Not started", never a guess.
void RouteMission::_startOrient(const Sensors& s, uint32_t now) {
  // [v18.1] timeout ABOVE the state guard: campus17 the orient stayed _soOn forever (state DONE -> early return, timeout never ran)
  if (now - _soT0 > (((curveSet >> 10) & 1) ? 120000u : 60000u)) { _soOn = false; strlcpy(_msg, "Not started: could not turn parallel to the wall in time", sizeof(_msg)); return; }   // [v14.1]: car-like orient may take longer
  if (_st != IDLE) return;                                              // pivoting: T1_TURN / T1_SETTLE
  if (now - _soMs < 250) return;
  _soMs = now;
  float b = 0, d = 0; const bool f = _wallLine(s, b, d, (_soFar || SO_WALL6) ? 600 : 400);   // [v20 A4] SO_WALL6: 6 m in every round
  _soBear[_soN] = b; _soDist[_soN] = d; _soOk[_soN] = f; _soN++;
  if (_soN < 8) return;
  _soN = 0;
  float v[8]; int n = 0; for (int i = 0; i < 8; i++) if (_soOk[i]) v[n++] = _soBear[i];
  float med = 0; int agree = 0;
  if (n >= 5) {
    for (int i = 1; i < n; i++) { float t = v[i]; int j = i - 1; while (j >= 0 && v[j] > t) { v[j + 1] = v[j]; j--; } v[j + 1] = t; }
    med = v[n / 2]; for (int i = 0; i < 8; i++) if (_soOk[i] && fabsf(wrap180(_soBear[i] - med)) <= 8.0f) agree++;
  }
  if (agree < 5 && soV14 && !_soFar) { _soFar = true; strlcpy(_msg, "start: no wall within 4 m - looking to 6 m", sizeof(_msg)); return; }   // v14
  if (agree < 5) { _soOn = false; strlcpy(_msg, SO_WALL6 ? "Not started: no wall line within 6 m - place the rover near the B wall" : "Not started: no wall line within 4 m - place the rover near the B wall", sizeof(_msg)); return; }
  float turn = wrap180(med + 90.0f);                                    // deg to the RIGHT that puts the wall on the left
  if (fabsf(turn) <= TURN_OK_DEG) { _soOn = false; _cmd = C_START; _soPass = SO_PASS; strlcpy(_msg, "wall on the left - starting", sizeof(_msg)); return; }
  if (_soRound >= (soV14 ? 5 : 2)) { _soOn = false; strlcpy(_msg, "Not started: could not turn parallel to the wall", sizeof(_msg)); return; }
  if (SO_AWAY && turn > 135.0f) turn -= 360.0f;   // [v16c] the wall is on the right and we face along it: turn LEFT (away from the wall, open room), not right into the facade
  if (soV14) { turn = clampf(turn, -90.0f, 90.0f); if (_log) _log->event(MissionLog::EV_SO_ROUND); }   // [Prakash idea, own code] [v14] <= 90 deg per round, then look again (Prakash _startTurnStep idea)
  _soRound++; _turnNo = 10; _turnTries = 0;
  snprintf(_msg, sizeof(_msg), "start: wall found, turning %.0f deg to have it on the left", turn);
  Serial.printf("[mission] %s\n", _msg); if (_log) _log->event(MissionLog::EV_ALIGN_START);
  _startTurn(s, wrap180(s.yawNowDeg() - turn));
}

void RouteMission::_afterTurn(const Sensors& s) {
  const uint32_t now = millis();
  _t3R = 0;   // [v20 A4] the sweep rate belongs to T3 only
  switch (_turnNo) {
    case 2: _startLeg3(s); break;
    case 3: _startLeg4(s); break;
    case 8: _go(L2_ALIGN); _bdMs = 0; break;                       // board positioning continues
    case 9: _ds.start(s.yawNowDeg(), now); _ds.setTarget(_tgt); _rlMs = now; _wallScanMs = 0; _go(_rlBack); break;
    case 10: _go(IDLE); _soMs = now; _soN = 0; break;
    case 13:                                                       // [v14.1]: back from a wrong T1 -> leg 1 again, next try >= 3 m on
      _leg = 1; _dist = _t1At; _t1Skip = _t1At + 3.0f; _sLock = -1; _tgt = _wallDir; _ds.start(s.yawNowDeg(), now); _ds.setTarget(_tgt);
      _wallGoodMs = now; _go(L1_FOLLOW); break;                  // v10.3 start orient: pivot done -> look at the wall again
    case 11: _go(AVOID); break;                                    // v12.2 obstacle bypass: pivot done -> next phase
    case 14:                                                       // [v16.1] I->H turn (car-like) done
      if (_parkPh) { _parkNext(s, now); break; }                   // [v17C] parking turns
      if (_ihTurnOn) { _ihTurnOn = false; _go(IH); if (_ihRealign) { _ihRealign = false; _ds.start(s.yawNowDeg(), now); _ds.setTarget(_ihTgt); } else _ihGo(_ihPh + 1, s.yawNowDeg()); break; }
      _xStart(_aStep == 1 ? 7 : 4, _turnTgt); _aDir = _turnTgt; _aOpenN = 0; _aBoxN = 0;
      _tgt = _turnTgt; _ds.start(s.yawNowDeg(), now); _ds.setTarget(_tgt); _rlMs = now;
      strlcpy(_msg, _aStep == 1 ? "along the face after the pole" : "along the I->H wall", sizeof(_msg));
      _go(L4_FOLLOW); break;
    case 15:                                                       // [v19_R] car-like turn onto the K glass done -> phase 23 along it
      _l4Ph = 23; _xDir = _turnTgt; _bKD0 = _dist; _bEndN = 0; _aLineAt = _dist; _tgt = _turnTgt; _l4ScanMs = 0; _kRevN = 0;
      _ds.start(s.yawNowDeg(), now); _ds.setTarget(_tgt); _rlMs = now; strlcpy(_msg, "along the K glass (glass on the left)", sizeof(_msg));
      _go(L4_FOLLOW); break;
    case 5: case 6:                                                // [Ghanshyam] v12.7: turned at the steps / at the end of Building K -> next stretch
      _xStart(_turnNo == 5 ? 5 : 6, _turnTgt); _tgt = _turnTgt; _ds.start(s.yawNowDeg(), now); _ds.setTarget(_tgt); _rlMs = now;
      strlcpy(_msg, _turnNo == 5 ? "along the steps and Building K" : "last stretch: to the post", sizeof(_msg));
      _go(L4_FOLLOW); break;
    default:                                                       // T1 done
      if (!boardLineUp) {                                          // v5: straight on, walls steer
        _leg = 2; _base = _turnTgt;
        if (startShift) {                                          // v10.3: POSITION FIRST - wall check, then the sign pillar
          _apBase = _turnTgt; _apLate = _tpTurn ? clampf(_lateM, 0.0f, 1.2f) : 0.0f; _tpTurn = false;
          _beginStartPose(s, false); _apBase = _turnTgt;
          break;
        }
        _tpTurn = false; _startLeg2(s); break;
      }
      _leg = 2; _dist2 = 0; _cp = _cpHit = _cpMiss = 0; _base = _turnTgt; _tgt = _base;
      _bp = 0; _bdN = 0; _bdMs = 0;
      _ds.start(s.yawNowDeg(), now); _ds.setTarget(_tgt);
      strlcpy(_msg, "open sea start: looking for the board on the right", sizeof(_msg));
      _go(L2_ALIGN);
  }
}

// v7 last-leg wall: robust line in the forward-left sector (300 deg +-45, 0.5-5 m, 0.12 m band), accepted only within
// 15 deg of the expected direction. Target = wall direction + approach (towards leg4WallM, 20 deg/m, max 15 deg).
// No wall -> keep the expected direction (gyro). Lost after 1 s without a fit.
void RouteMission::_leg4Wall(const Sensors& s, uint32_t now) {
  if (now - _wallScanMs < 250) return;
  _wallScanMs = now;
  const float yaw = s.yawDeg();
  float ang, off; int n;
  bool good = false;
  float want = _tgt;
  if (LineRef::rowFit(s, 300, 45, 0.5f, 5.0f, 0.12f, 5, 1.0f, 0.5f, ang, off, n) && off < 0) {
    float d = wrap180(yaw - ang);
    if (fabsf(wrap180(d - _expDir)) > 90.0f) d = wrap180(d + 180.0f);
    if (fabsf(wrap180(d - _expDir)) <= 15.0f) {
      good = true;
      if (!_wallOk && _log) _log->event(MissionLog::EV_L4_WALL);
      _wallOk = true; _wallGoodMs = now;
      _wallDir = wrap180(_wallDir + clampf(wrap180(d - _wallDir), -1.0f, 1.0f));   // smooth, max 1 deg per scan
      _l4DirBuf[_l4DirI] = _wallDir; _l4DirI = (_l4DirI + 1) % 48; if (_l4DirN < 48) _l4DirN++;   // v10.3: history for the walkway heading
      _wall.ok = true; _wall.distM = -off; _wall.angleDeg = wrap180(_wallDir - yaw); _wall.rmsM = 0; _wall.points = (uint8_t)n;
      const float approach = clampf(20.0f * (-off - _dSet), -15.0f, 15.0f);   // too far -> turn left (+), 20 deg/m
      want = wrap180(_wallDir + approach);
    }
  }
  if (!good && _wallOk && now - _wallGoodMs > 1000) {
    _wallOk = false;
    if (_log) _log->event(MissionLog::EV_WALL_LOST);
  }
  if (!good && !_wallOk) want = _expDir;
  // never more than 10 deg ahead of the current heading, and max 2 deg per scan: the heading hold sees <= 10 deg,
  // so neither the 12 deg failsafe nor a stop-and-pivot can fire (simulated: 2.2 m -> 1.3 m in 5 m, 1.0 m at 12 m,
  // no overshoot, start angle -10..+10 deg)
  want = wrap180(yaw + clampf(wrap180(want - yaw), -10.0f, 10.0f));
  _tgt = wrap180(_tgt + clampf(wrap180(want - _tgt), -2.0f, 2.0f));
}

void RouteMission::_startLeg4(const Sensors& s) {
  const WallFit w = WallFit::measure(s, true, nullptr);
  _leg = 4; _dist = 0; _wyN = _wyI = 0; _cN = _cI = 0; _nextCrabM = 0; _acqN = _jumpN = 0;
  (void)w;
  // v7 (campus_6): the wall after T3 runs at the arcade direction + 90 deg (measured -79.5 vs -78..-85 seen); the old
  // whole-left-side fit caught the corner behind. Expected direction = the T3 turn target; close in to leg4WallM.
  _expDir = _turnTgt; _wallDir = _turnTgt; _wallOk = false; _dSetPending = false; _dSet = leg4WallM;
  _wallGoodMs = millis(); _wallScanMs = 0;
  _tgt = _wallDir; _l3Seen = _wallOk; _noWallFrom = -1;
  _ds.start(s.yawNowDeg(), millis()); _ds.setTarget(_tgt);
  _l4Ph = 0; _rampSeen = false; _railN = 0; _railBits = 0; _l4RailOff = 99.0f; _railOk = false; _rampMs = _levelOkMs = 0; _l4ScanMs = 0; _entN = 0; _entFrom = _corrFrom = -1;
  _gN = _gAge = _gLineN = 0; _gHave = _gCommit = _gWaitOn = false; _gWaitMs = 0;
  _corrBits = 0; _corrAheadOn = _l4Look = _l4Lq = _l4Asked = false;   // [v17B]
  _l4DirN = _l4DirI = 0; _l4ObjSet = false;
  _eaPh = 0; _eaN = 0; _eaHighMs = 0; _eaLastMs = 0; for (int i = 0; i < 5; i++) _pBuf[i] = s.pitchDeg(); _p1 = s.pitchDeg(); _pStep = 0;
  if (_log) _log->event(MissionLog::EV_L4_START);
  snprintf(_msg, sizeof(_msg), "leg 4 (after T3): left wall %s", _wallOk ? "seen" : "not seen yet");
  _go(L4_FOLLOW);
}

// [Ghanshyam] v12.7 ROUTE AFTER BUILDING I: phases 4-6 of leg 4 (see RouteMission.h). No stop and no pivot inside a stretch.
void RouteMission::_xStart(uint8_t ph, float dir) {
  _l4Ph = ph; _xDir = dir; _dist = 0; _l4PhStart = 0; _xN = _xPostN = 0; _aLineAt = 0; _kFacN = 0; _hFaceN = 0; _parkPh = 0; _hpPh = 0; _hpN = 0; if (ph != 4 && ph != 7) _aLostN = 0;   // [v17C]
  _wallOk = false; _wallGoodMs = millis(); _l4ScanMs = 0; _gWaitOn = false;
  if (_log) _log->event(MissionLog::EV_X_LEG);
  Serial.printf("[mission] route after I: phase %u on %.0f deg\n", ph, dir);
}

// A flat face ahead within maxM: beams +-36 deg, from the rover's line to 1.5 m right of it (the side wall of the second
// ramp runs 0.45 m to the left and reached into a wider box: seen late in the replay), >= 5 points, >= 1 m wide, depth
// spread <= 0.35 m.
// Replayed on log v12.5 mis_002 (tools/replay_ext.py): the steps from 4.5 m, the wall at the end of Building K from 5 m.
bool RouteMission::_xFace(const Sensors& s, float maxM) const {
  float nearF = 99, farF = 0, le = 99, re = -99; int hits = 0;
  for (int k = -9; k < 9; k++) {
    const uint16_t cm = s.lidarCm((uint8_t)((k + Sensors::kLidarPoints) % Sensors::kLidarPoints));
    if (!cm) continue;
    const float a = (k * 4 + 2) * DEG_TO_RAD, d = cm / 100.0f, f = d * cosf(a), side = d * sinf(a);
    if (f < 0.3f || f > maxM || side < 0.0f || side > 1.5f) continue;
    nearF = fminf(nearF, f); farF = fmaxf(farF, f); le = fminf(le, side); re = fmaxf(re, side); hits++;
  }
  return hits >= 5 && re - le >= 1.0f && farF - nearF <= 0.35f;
}

float ihSec(const Sensors& s, int a0, int a1);   // [v16.1] defined with the I->H code below
// [v16.1] NARROW OBJECT AHEAD (the Block I pole, the H post): nearest return 0.3-2.0 m ahead within +-0.8 m sideways (beams
// +-32 deg), grown over neighbouring beams whose range changes < 0.15 m (one blob). Narrow = blob width < poleW AND nothing
// else 0.05-0.6 m beside the blob at a similar depth (+-0.3 m): two shins of a person, a wall or a box front are not narrow.
bool RouteMission::_narrowAhead(const Sensors& s, float& x, float& y, float& w) const {
  if (!s.lidarOk()) return false;
  float fx[16], fy[16], fr[16]; bool ok[16];
  int kn = -1; float best = 99.0f;
  for (int k = -8; k < 8; k++) {
    const uint16_t cm = s.lidarCm((uint8_t)((k + Sensors::kLidarPoints) % Sensors::kLidarPoints));
    const int j = k + 8; ok[j] = false;
    if (!cm) continue;
    const float a = (k * 4 + 2) * DEG_TO_RAD, d = cm / 100.0f;
    fx[j] = d * cosf(a); fy[j] = d * sinf(a); fr[j] = d; ok[j] = true;
    if (fx[j] >= 0.3f && fx[j] <= 2.0f && fabsf(fy[j]) <= 0.8f && d < best) { best = d; kn = j; }
  }
  if (kn < 0) return false;
  int lo = kn, hi = kn;
  while (lo > 0 && ok[lo - 1] && fabsf(fr[lo - 1] - fr[lo]) < 0.15f) lo--;
  while (hi < 15 && ok[hi + 1] && fabsf(fr[hi + 1] - fr[hi]) < 0.15f) hi++;
  float ymin = 9, ymax = -9, xs = 0;
  for (int j = lo; j <= hi; j++) { ymin = fminf(ymin, fy[j]); ymax = fmaxf(ymax, fy[j]); xs += fx[j]; }
  x = xs / (hi - lo + 1); y = 0.5f * (ymin + ymax); w = ymax - ymin;
  if (w >= poleW || lo == 0 || hi == 15) return false;          // too wide, or runs out of the field of view
  for (int j = 0; j < 16; j++) {
    if (!ok[j] || (j >= lo && j <= hi)) continue;
    const float gap = fy[j] < ymin ? ymin - fy[j] : fy[j] - ymax;
    if (fabsf(fx[j] - x) < 0.3f && gap > 0.0f && gap < 0.6f) return false;   // something beside it at the same depth
  }
  return true;
}

// [v16.1] A: a face ahead as a LINE (RANSAC, >= 1 m) crossing the path at >= 45 deg, its perpendicular distance <= maxM. The
// Campus12 end of Building K is oblique to the approach (wall 30-60 deg across): _xFace's 0.35 m depth spread never fits it.
bool RouteMission::_xFaceLine(const Sensors& s, float maxM, float minA) const {   // [v19_R] minA (was fixed 45)
  float a, d;
  return LineRef::sectorFit(s, 0, 40, 0.3f, maxM + 1.0f, 1.0f, a, d) && d <= maxM && fabsf(a) >= minA;
}

// [v16.1] direction of a flat face ahead (gyro frame) that is closest to expect (within 25 deg), else fallback.
float RouteMission::_faceDir(const Sensors& s, float maxM, float expect, float fallback) const {
  float a, d;
  if (!LineRef::sectorFit(s, 0, 40, 0.3f, maxM, 1.0f, a, d)) return fallback;
  float h = wrap180(s.yawDeg() - a);
  if (fabsf(wrap180(h - expect)) > 90.0f) h = wrap180(h + 180.0f);
  return fabsf(wrap180(h - expect)) <= 25.0f ? h : fallback;
}

// [v16.1] the pole is the start of I->H: ihAuto -> the v13 landmark route (_ihStart), else Ghanshyam's route with the jog first
void RouteMission::_poleRoute(const Sensors& s, uint32_t now) {
  if (_log && !_poleFound) _log->event(MissionLog::EV_I_POLE);      // [v18.2] logged at the detection already
  Serial.printf("[mission] Block I pole %.2f m ahead (%.2f m wide) - I->H starts\n", _poleX, 0.0f);
  _blockN = 0; _clearOn = false;
  if (route18 && !ihAuto) { _bStart(s); return; }                  // [v18.2] new route; route18 = false -> the v16.1/v17 route below
  if (ihAuto) { _ihStart(s, now); strlcpy(_msg, "Block I pole: I -> H starts (STOP = manual)", sizeof(_msg)); return; }
  _aStart(s);
}

// [v16.1] candidate A: from the pole a car-like RIGHT turn along the face ahead (measured, Campus12 -71 deg if not seen), on
// along it (phase 7) until the left opens, a LEFT turn (+90 on that face) and then Ghanshyam's phases 4-6.
void RouteMission::_aStart(const Sensors& s) {
  const float yaw = s.yawNowDeg();
  _aStep = 1; _ihTurnOn = false; _leg = 4;
  const float t = _faceDir(s, 3.0f, wrap180(yaw - 90.0f), wrap180(yaw - 71.0f));
  strlcpy(_msg, "Block I pole: I -> H starts - right turn along the face ahead", sizeof(_msg));
  _turnNo = 14; _turnTries = 0; _startTurn(s, t);
}

void RouteMission::_aJog(const Sensors& s, uint32_t now) {
  if (now - _aChkMs < 250) return;
  _aChkMs = now;
  const float L = ihSec(s, 254, 290), LF = ihSec(s, 300, 332);
  if (L >= 0.6f && L <= 2.2f) _aBoxN = _aBoxN < 9 ? _aBoxN + 1 : 9;
  const bool open = _dist >= 1.0f && _aBoxN >= 3 && L > 2.2f && LF > 1.8f;
  // [v18.2] v17C's phase-7 persistence rule NOT ported (task: keep the v17 2-scan confirm; phase 7 is only the old route now)
  if (!_aOpenN) _aOpenN = open ? 1 : 0; else if (_aOpenN == 1) _aOpenN = open ? 2 : 0;
  if (_aOpenN == 2) { _aOpenAt = _dist; _aOpenN = 3; }
  if (_aOpenN == 3 && _dist - _aOpenAt >= aLeftM) {               // on past the corner: room for the arc, the wall then ~2 m left (Campus12)
    _aStep = 2; _aOpenN = 0;
    snprintf(_msg, sizeof(_msg), "left opens after %.1f m: left turn onto the I->H wall", _dist);
    Serial.printf("[mission] %s\n", _msg);
    _turnNo = 14; _turnTries = 0; _startTurn(s, wrap180(_aDir + 90.0f));
    return;
  }
  if (_dist > 8.0f + _arExt && _arTry(AR_AJOG, "I->H: no left opening", s, now)) return;
  if (_dist > 8.0f + _arExt) _finishRoute(AR_OLD("I->H: left opening after the pole not found in 8 m - stopped, drive MANUALLY"));
}

// [v17C] PARK AT H (like video1: car-like). H facade ahead (or the H post) after the last stretch:
//   1 car-like RIGHT turn until parallel to the facade (forward-right arc, reversing pieces allowed: _turnNo 14 rules)
//   2 car-like RIGHT turn on to the facade normal pointing away from H (rear to H), checked +-10 deg (max 2 extra tries)
//   3 0.6 s standstill, then straight back (both wheels backwards, small difference for the heading) until the rear gap
//     (rear ultrasound, or LiDAR bins 172-188 deg minus 0.20 m) <= parkRearM -> stop, EV_PARKED. Something < 0.35 m behind
//     that is not the facade line (person, bin): stand and wait (people = stop and wait), 45 s -> ask.
void RouteMission::_parkStart(const Sensors& s) {
  const float yaw = s.yawNowDeg();
  float a, d; float into = yaw;
  if (LineRef::sectorFit(s, 0, 40, 0.3f, parkFaceM + 1.5f, 1.0f, a, d) && fabsf(a) >= 45.0f) {   // a = line angle rel. to the heading (across the path, not the side wall)
    float h = wrap180(s.yawDeg() - a);                                          // line direction (gyro frame)
    float n1 = wrap180(h + 90.0f), n2 = wrap180(h - 90.0f);
    into = fabsf(wrap180(n1 - yaw)) < fabsf(wrap180(n2 - yaw)) ? n1 : n2;
    if (fabsf(wrap180(into - yaw)) > 35.0f) into = yaw;
  }
  _parkAway = wrap180(into + 180.0f); _parkPh = 1; _parkTry = 0;
  if (_log) _log->event(MissionLog::EV_X_POST);
  strlcpy(_msg, "H ahead: parking (car-like turn right, then back in)", sizeof(_msg));
  _turnNo = 14; _turnTries = 0; _startTurn(s, wrap180(into - 90.0f));
}

void RouteMission::_parkNext(const Sensors& s, uint32_t now) {
  const float yaw = s.yawNowDeg();
  if (_parkPh == 1 || (_parkPh == 2 && fabsf(wrap180(yaw - _parkAway)) > 10.0f && _parkTry++ < 2)) {
    _parkPh = 2; _turnNo = 14; _turnTries = 0; _startTurn(s, _parkAway); return;
  }
  _parkPh = 3; _parkMs = now; _parkD0 = _dist; _parkWaitMs = 0;
  strlcpy(_msg, "parking: rear to H - backing in", sizeof(_msg));
  _go(L4_FOLLOW);
}

void RouteMission::_parkBack(const Sensors& s, uint32_t now, float yaw, float& l, float& r) {
  l = r = 0;
  float lr = 9.9f;
  for (int i = 43; i <= 47; i++) { const uint16_t cm = s.lidarCm(i); if (cm) lr = fminf(lr, cm / 100.0f * fabsf(cosf((i * 4 + 2) * DEG_TO_RAD))); }
  const int us = s.usCm(3);
  const float gap = fminf(lr - 0.20f, (us > 2 && us < Sensors::kUsMaxCm) ? us / 100.0f : 9.9f);
  if (_parkPh == 3) { if (now - _parkMs < 600) return; _parkPh = 4; }    // 0.6 s standstill before reversing
  if (gap <= parkRearM || fabsf(_dist - _parkD0) > 4.0f) {
    if (_parkPh == 4) { _parkPh = 5; _parkMs = now; }
    if (now - _parkMs < 300) return;                                     // GentleDrive ramps to 0
    _parkPh = 0;
    _parkedAtH = true;
    if (_log) _log->event(MissionLog::EV_PARKED);
    char m[96]; snprintf(m, sizeof(m), "PARKED at H: rear %.2f m from the facade, heading %+.0f deg off its normal", gap, wrap180(yaw - _parkAway));
    _finishRoute(m); return;
  }
  if (gap < parkRearM + 0.25f && lr - 0.20f > gap + 0.4f) {              // close thing behind that the LiDAR does not see as the facade
    if (!_parkWaitMs) { _parkWaitMs = now; strlcpy(_msg, "parking: something behind - waiting", sizeof(_msg)); }
    if (now - _parkWaitMs > 45000 && _arTry(AR_PARK_BLOCK, "park: blocked", s, now)) return;
    if (now - _parkWaitMs > 45000) _finishRoute(AR_OLD("parking: blocked behind 45 s - stopped, drive MANUALLY"));
    return;
  }
  _parkWaitMs = 0;
  const float k = clampf(0.004f * wrap180(_parkAway - yaw), -0.04f, 0.04f);   // both wheels backwards, only the speeds differ
  l = -0.16f - k; r = -0.16f + k;
}

// [v20_A2] ===== H WALL PARK (no H pole) =====
// Evidence: campus19 (mis_001 (13).bin 1062-1064.5 s) the v19 park backed in and fired on ONE rear ultrasound reading of 67 cm
// after 0.3 s, with no LiDAR line behind (bins 172-188 deg empty). Here the stop needs the rear LiDAR H line AND 2 of 3 rear
// ultrasound readings at hpRearM; bins / posts / door recesses are not lines >= 2.5 m and are only obstacles to keep clear of.
bool RouteMission::_hpDetect(const Sensors& s, float kDir, float& lineDir, float& d) const {
  float a;
  if (!LineRef::sectorFit(s, 0, 40, 0.3f, 4.5f, 2.5f, a, d)) return false;
  lineDir = wrap180(s.yawDeg() - a);
  float x = fabsf(wrap180(lineDir - kDir)); if (x > 90.0f) x = 180.0f - x;   // angle between the line and kDir, 0..90
  return x >= ((_arSite == AR_KFACE && _arN[AR_KFACE] >= 2) ? 45.0f : 70.0f);   // 90 +- 20 deg ([v21_C9] +-45 after 2 recoveries at a face)
}

bool RouteMission::_hpRearLine(const Sensors& s, float& err, float& gap) const {   // H line behind: heading error to its normal, rear gap
  float a, d;
  if (!LineRef::sectorFit(s, 180, 45, 0.3f, 4.5f, 1.0f, a, d)) return false;
  float e = wrap180(a - 90.0f); if (e > 90.0f) e -= 180.0f; else if (e < -90.0f) e += 180.0f;
  if (fabsf(e) > 35.0f) return false;                                          // not across the rear (a side wall)
  err = e; gap = d - hpLidOff; return true;
}

void RouteMission::_hpStart(const Sensors& s, uint32_t now, float lineDir) {
  const float yaw = s.yawNowDeg();
  const float n1 = wrap180(lineDir + 90.0f), n2 = wrap180(lineDir - 90.0f);
  const float into = fabsf(wrap180(n1 - yaw)) < fabsf(wrap180(n2 - yaw)) ? n1 : n2;   // normal towards H
  _hpAway = _hpAway0 = wrap180(into + 180.0f); _hpPh = 1; _hpMs = now; _hpPairs = 0; _hpTD = -1.0f;
  _hpFwdTgt = wrap180(yaw - hpFwdDeg); _hpCreep0 = -1.0f; _hpWaitMs = 0; _hpN = 0; _hpProgMs = 0; _hpProgGap = 9.9f; _hpMotionOk = _hpOdoGate = false;
  for (int i = 0; i < 3; i++) _hpUs[i] = Sensors::kUsMaxCm;
  if (_log) _log->event(MissionLog::EV_X_POST);
  snprintf(_msg, sizeof(_msg), "H wall ahead: parking (fwd arc right, back in, rear to %.0f deg)", _hpAway);
  Serial.printf("[mission] %s\n", _msg);
}

#if V25_PARK_REAR_US
// [v25] Campus 24 H park (679-693 s): the reverse arc backed onto the STEPS (below the LiDAR beam): rear LiDAR still 0.70 m, back US 30 cm,
// pitch +6.2 deg. Every reverse piece of the H park now also stops on 2 of the last 3 back-US readings < 40 cm, or when the pitch rises
// > 3 deg above the piece's start (a wheel on a step).
bool RouteMission::_parkRearStop(const Sensors& s, uint32_t now, uint32_t dt) {
  if (dt < 300) { _prPitch0 = s.pitchDeg(); _prI = 0; for (int i = 0; i < 3; i++) _prUs[i] = 999; }
  if (now - _prMs >= 250) { _prMs = now; const int u = s.usCm(3); _prUs[_prI] = (u > 2 && u < Sensors::kUsMaxCm) ? u : 999; _prI = (_prI + 1) % 3; }
  int n = 0; for (int i = 0; i < 3; i++) if (_prUs[i] < 40) n++;
  const bool step = dt >= 300 && fabsf(s.pitchDeg() - _prPitch0) > 3.5f;   // Campus 24: +6.2 deg on the step
  if ((n >= 2 || step) && now - _prMsgMs > 1000) { _prMsgMs = now; strlcpy(_msg, step ? "parking: rear wheel on a step - stop" : "parking: back ultrasound < 40 cm (steps?) - stop", sizeof(_msg)); }
  return n >= 2 || step;
}
#endif

// phases: 1 stop + rest, 2 forward arc, 3 rest, 4 reverse arc, 5 rest + check/correct, 6 straight back, 7 stop -> PARKED
void RouteMission::_hpStep(const Sensors& s, uint32_t now, float yaw, float& l, float& r) {
  l = r = 0;
  const uint32_t dt = now - _hpMs;
  const float td = _hpTD;                                         // -1 = clockwise (right), +1 = left
  switch (_hpPh) {
    case 1: if (dt >= 1500) { _hpPh = 2; _hpMs = now; } return;  // ramp down (<= 0.5 s + motor lag) + >= 0.6 s standstill
    case 2: {                                                     // forward arc (outer 0.40, inner 0.08: all wheels drive)
      const float rem = wrap180(_hpFwdTgt - yaw) * td;            // > 0 = still to turn
      const bool blocked = !_arcFree(s, td, false) || ihSec(s, 330, 30) < 0.75f;   // swept body; LiDAR at the centre: bumper ~0.5 m
      if (rem <= 4.0f || blocked || dt > 15000) { _hpPh = 3; _hpMs = now; return; }
      if (td < 0) { l = 0.40f; r = 0.08f; } else { l = 0.08f; r = 0.40f; }
      return; }
    case 3: if (dt >= 1500) { _hpPh = 4; _hpMs = now; } return;   // ramp down + >= 0.6 s standstill before reversing
    case 4: {                                                     // reverse arc, same turn sense: nose keeps turning td
      const float rem = wrap180(_hpAway - yaw) * td;
      if (now - _hpScanMs >= 250) { _hpScanMs = now; float e, g; _hpLid = _hpRearLine(s, e, g) && fabsf(wrap180(yaw - e - _hpAway0)) <= 20.0f; if (_hpLid) _hpGap = g; }
      const bool blocked = !_arcFree(s, td, true) || ihSec(s, 150, 210) < 0.70f || (_hpLid && _hpGap <= hpRearM + 0.10f);
      if (rem <= 3.0f || blocked || dt > 15000 || (V25_PARK_REAR_US && _parkRearStop(s, now, dt))) { _hpPh = 5; _hpMs = now; return; }
      if (td < 0) { l = -0.08f; r = -0.40f; } else { l = -0.40f; r = -0.08f; }
      return; }
    case 5: {                                                     // standstill, then correct _hpAway with the rear H line
      if (dt < 1500) return;
      float e, g;
      if (_hpRearLine(s, e, g) && fabsf(wrap180(yaw - e - _hpAway0)) <= 20.0f) _hpAway = wrap180(yaw - e);   // only the H line (+-20 of the front fit)
      const float off = wrap180(_hpAway - yaw);
      if (fabsf(off) > 5.0f && _hpPairs < 3) {                    // extra pair: forward arc (away from H) the error, reverse arc the rest
        _hpPairs++; _hpTD = off >= 0 ? 1.0f : -1.0f; _hpFwdTgt = wrap180(yaw + off); _hpPh = 2; _hpMs = now;
        snprintf(_msg, sizeof(_msg), "parking: %+.0f deg off the H normal - extra arc pair %u", off, _hpPairs); return;
      }
      _hpPh = 6; _hpMs = now; _hpD0 = _dist; _hpScanMs = 0; _hpCreep0 = -1.0f;
      strlcpy(_msg, "parking: rear to H - backing in", sizeof(_msg)); return; }
    case 6: {
      if (now - _hpScanMs >= 250) {                               // per scan: H line behind + ultrasound ring
        _hpScanMs = now;
        float e, g; _hpLid = _hpRearLine(s, e, g);
        if (_hpLid && fabsf(wrap180(yaw - e - _hpAway0)) > 20.0f) _hpLid = false;   // a side wall / another line, not H
        if (_hpLid) { _hpGap = g; _hpAway = wrap180(_hpAway + clampf(wrap180(yaw - e - _hpAway), -0.5f, 0.5f)); }
        _hpUs[_hpUsI] = (int16_t)s.usCm(3); _hpUsI = (_hpUsI + 1) % 3;
      }
      const uint8_t dec = hpDecide(_hpLid, _hpGap, _hpUs, hpRearM);
      _hpOdoGate = dec == 1; _hpMotionOk = false;
      if (dec == 1) {
        const int rearUs = s.usCm(3);
        if (!_hpProgMs) { _hpProgMs = now ? now : 1; _hpProgGap = _hpGap; _hpProgUs = rearUs; }
        if ((_hpLid && _hpProgGap < 9.0f && fabsf(_hpGap - _hpProgGap) >= 0.04f) ||
            (rearUs > 2 && rearUs < Sensors::kUsMaxCm && abs(rearUs - _hpProgUs) >= 4)) {
          _hpMotionOk = true; _hpProgMs = now ? now : 1; _hpProgGap = _hpGap; _hpProgUs = rearUs;
        }
      } else _hpProgMs = 0;
      const float back = fabsf(_dist - _hpD0), rearMin = ihSec(s, 160, 200);
      if (dec == 3) {                                             // ultrasound close behind, no LiDAR H line (campus19 67 cm): wait
        if (!_hpWaitMs || _hpWaitMs == 1) { _hpWaitMs = now; strlcpy(_msg, "parking: ultrasound close behind but no H line - waiting", sizeof(_msg)); }
        if (now - _hpWaitMs > 45000 && _arTry(AR_HP_US, "park: blocked", s, now)) return;
        if (now - _hpWaitMs > 45000) { _hpPh = 0; _finishRoute(AR_OLD("parking: something behind (no H line) 45 s - stopped, drive MANUALLY")); }
        return;
      }
      bool stop = dec == 2, why1 = false;
      if (dec == 1) { if (_hpCreep0 < 0) _hpCreep0 = back; if (back - _hpCreep0 >= 0.6f) { stop = true; why1 = true; } }
      if (_hpLid && _hpGap <= hpRearM - 0.20f) { stop = true; why1 = true; }   // LiDAR line already 0.2 m inside: never further
#if V25_PARK_REAR_US
      if (!stop && _parkRearStop(s, now, now - _hpMs)) { stop = true; why1 = true; }   // [v25] steps behind: this is the parked position
#endif
      if (stop) { _hpPh = 7; _hpMs = now; _hpWaitMs = why1 ? 1 : 0; return; }
      if (dec == 1 && !_hpMotionOk && _hpProgMs && now - _hpProgMs >= 2000 && _arTry(AR_HP_BLOCK, "H park creep stalled", s, now)) return;
      if (back > 4.0f && _arTry(AR_HP_NOLINE, "park: no H line", s, now)) return;
      if (back > 4.0f) { _hpPh = 0; _finishRoute(AR_OLD("parking: no H line + ultrasound agreement in 4 m back - stopped, drive MANUALLY")); return; }
      if (rearMin < 0.50f && _hpLid && rearMin > _hpGap + hpLidOff - 0.15f) { _hpPh = 7; _hpMs = now; _hpWaitMs = 1; return; }   // the H line itself is close
      if (rearMin < 0.50f) {                                      // something close behind that is not the H line: wait
        if (!_hpWaitMs || _hpWaitMs == 1) { _hpWaitMs = now; strlcpy(_msg, "parking: something behind - waiting", sizeof(_msg)); }
        if (now - _hpWaitMs > 45000 && _arTry(AR_HP_BLOCK, "park: blocked", s, now)) return;
        if (now - _hpWaitMs > 45000) { _hpPh = 0; _finishRoute(AR_OLD("parking: blocked behind 45 s - stopped, drive MANUALLY")); }
        return;
      }
      _hpWaitMs = 0;
      const float v = 0.22f;                                     // >= 0.20 breakaway; measured LiDAR / US progress gates odometry
      const float k = clampf(0.008f * wrap180(_hpAway - yaw), -0.05f, 0.05f);   // both wheels backwards, only the speeds differ
      l = -v - k; r = -v + k; if (l > -0.05f) l = -0.05f; if (r > -0.05f) r = -0.05f;
      return; }
    case 7: {
      if (dt < 400) return;                                       // GentleDrive ramps to 0
      const bool one = _hpWaitMs == 1; _hpPh = 0;
      if (_log) _log->event(MissionLog::EV_PARKED);
      _parkedAtH = true;
      char m[112]; snprintf(m, sizeof(m), "PARKED at H%s: rear %.2f m (LiDAR line %s), heading %+.0f deg off its normal",
                            one ? " (one sensor, creep cap)" : "", _hpGap, _hpLid ? "yes" : "no", wrap180(yaw - _hpAway));
      _finishRoute(m); return; }
    default: _hpPh = 0; return;
  }
}

// [v18.2] ===== BLOCK I POLE WHILE DRIVING + I -> K -> H FROM THE POLE (sim + campus17 evidence, see v18_2_REPORT.md) =====
// campus17 (box 10): the pole (a bin beside it) passed on the RIGHT at y +0.66..0.73 m, x 1.9 -> 0.8, 0.09-0.24 m wide, leg
// 35.7-37.3 m. The v17 check ran only in HOLD with |y| <= 0.5 / x <= 1.6 and so never saw it. The second-ramp railing end
// post (0.53 m, w 0.04) and the K stair edge / handrail also look narrow: the isolation + I-wall gate rejects them.
void RouteMission::_odoStep(float yaw) {                           // dead reckoning from the leg distance (world x/y, y = left)
  const float d = _dist - _odD; _odD = _dist;
  if (fabsf(d) > 2.0f) return;                                     // a reset of _dist, not travel
  _odX += d * cosf(yaw * DEG_TO_RAD); _odY += d * sinf(yaw * DEG_TO_RAD);
}

// one isolated narrow blob in +-70 deg, 0.4-3.5 m, |y| <= 1.2 m, width <= 0.30 m. Isolated: no other segment wider than
// 0.30 m (a wall, railing, stair face) within 0.4 m, and at most ONE small segment (<= 0.6 m: the bin) within 0.6 m.
// x forward, y RIGHT (+) as _narrowAhead. Nearest to the tracked candidate (else nearest) wins.
bool RouteMission::_poleBlob(const Sensors& s, float& bx, float& by, float& bw) const {
  if (!s.lidarOk()) return false;
  const int K0 = -18, NB = 36;
  float px[NB], py[NB]; bool ok[NB]; int sg[NB]; int s0[NB], s1[NB]; int ns = 0;
  for (int j = 0; j < NB; j++) {
    const int k = j + K0; const uint16_t cm = s.lidarCm((uint8_t)((k + Sensors::kLidarPoints) % Sensors::kLidarPoints));
    ok[j] = cm >= 20 && cm <= 800; sg[j] = -1; if (!ok[j]) continue;
    const float a = (k * 4 + 2) * DEG_TO_RAD, d = cm / 100.0f; px[j] = d * cosf(a); py[j] = d * sinf(a);
    if (j > 0 && ok[j - 1] && hypotf(px[j] - px[j - 1], py[j] - py[j - 1]) < 0.30f) { sg[j] = ns - 1; s1[ns - 1] = j; }
    else { sg[j] = ns; s0[ns] = s1[ns] = j; ns++; }
  }
  float best = 99.0f; bool got = false;
  for (int q = 0; q < ns; q++) {
    if (s0[q] == 0 || s1[q] == NB - 1) continue;                   // runs out of the +-70 deg window
    const float w = hypotf(px[s1[q]] - px[s0[q]], py[s1[q]] - py[s0[q]]);
    if (w > 0.30f) continue;
    float cx = 0, cy = 0; for (int j = s0[q]; j <= s1[q]; j++) { cx += px[j]; cy += py[j]; }
    cx /= (s1[q] - s0[q] + 1); cy /= (s1[q] - s0[q] + 1);
    const float r = hypotf(cx, cy);
    if (r < 0.4f || r > 3.5f || fabsf(cy) > 1.2f || cx < 0.2f) continue;
    if (cy < poleYMin) continue;                                   // campus17: the pole stood RIGHT of the path (y +0.5..0.8); the ramp
                                                                   // railing end post (y +0.10) and the K stair edge (y -0.04..+0.05) were
                                                                   // single isolated returns straight ahead -> not the pole
    int nearN = 0; bool bad = false;
    for (int o = 0; o < ns && !bad; o++) {
      if (o == q) continue;
      float m = 99.0f; for (int j = s0[o]; j <= s1[o]; j++) m = fminf(m, hypotf(px[j] - cx, py[j] - cy));
      if (m >= 0.6f) continue;
      const float wo = hypotf(px[s1[o]] - px[s0[o]], py[s1[o]] - py[s0[o]]);
      if ((m < 0.4f && wo > 0.30f) || wo > 0.6f || ++nearN > 1) bad = true;
    }
    if (bad) continue;
    const float score = _pcN ? hypotf(cx - bx, cy - by) : r;       // bx/by in = the tracked candidate (robot frame) when _pcN
    if (score < best) { best = score; got = true; bw = w; by = cy; bx = cx; }
  }
  return got;
}

void RouteMission::_poleDetect(const Sensors& s, uint32_t now) {
  if (!poleDrive || _poleUsed || _poleFound || _leg != 4 || _l4Ph < 1 || _l4Ph >= 4) { _pcN = 0; return; }
  const float yaw = s.yawDeg();
  float a, o; int n;                                               // gate 1: the I wall on the left at 1.4-2.2 m (seen in the last 1.5 s)
  if (LineRef::rowFit(s, 270, 40, 0.3f, 3.0f, 0.10f, 5, 1.0f, 0.5f, a, o, n) && -o >= 1.4f && -o <= 2.2f) _pdWallMs = now ? now : 1;
  const bool wallL = _pdWallMs && now - _pdWallMs <= 1500;
  const bool where = _rampSeen || (_dist >= 32.0f && _dist <= 40.0f) || _l4Look;   // gate 2
  if (!wallL || !where) { _pcN = 0; return; }
  const float c = cosf(yaw * DEG_TO_RAD), sn = sinf(yaw * DEG_TO_RAD);
  float x = 0, y = 0, w = 0;
  if (_pcN) { const float dx = _pcX - _odX, dy = _pcY - _odY; x = dx * c + dy * sn; y = -(-dx * sn + dy * c); }
  if (!_poleBlob(s, x, y, w)) { if (_pcN && ++_pcMiss > 2) _pcN = 0; return; }
  const float wx = _odX + x * c + y * sn, wy = _odY + x * sn - y * c;   // y right -> world left = -y
  if (_pcN && hypotf(wx - _pcX, wy - _pcY) <= 0.25f) {             // still in world x/y
    _pcX += (wx - _pcX) / (_pcN + 1); _pcY += (wy - _pcY) / (_pcN + 1); if (_pcN < 50) _pcN++; _pcMiss = 0;
  } else { _pcX = wx; _pcY = wy; _pcN = 1; _pcMiss = 0; _pcD0 = _dist; }
  if (_pcN >= 4 && fabsf(_dist - _pcD0) >= 0.5f) {
    _poleFound = true; _poleWX = _pcX; _poleWY = _pcY; _poleX = x; _poleY = y; _bCorr = yaw;
    if (_log) _log->event(MissionLog::EV_I_POLE);
    if (v19Pole) {                                                 // [v19_R] change 1: no HOLD, no question - straight into the route
      Serial.printf("[mission] Block I pole found: x %.2f y %+.2f m (w %.2f, leg %.1f m) - going to K\n", x, y, w, _dist);
      _poleUsed = true; _poleRoute(s, now); strlcpy(_msg, "Block I pole found - going to K", sizeof(_msg)); return;
    }                                                              // v18.2 (v19Pole = false): stand and ask the operator
    if (autoRecover) { _poleUsed = true; _poleRoute(s, now); if (_log) _log->event(MissionLog::EV_AR_AUTO); return; }   // [v21_C9] never wait for the operator
    snprintf(_msg, sizeof(_msg), "Block I pole found: x %.2f y %+.2f m (w %.2f, leg %.1f m) - waiting for the operator", x, y, w, _dist);
    Serial.printf("[mission] %s\n", _msg);
    _ihAsk = true; _prev = L4_FOLLOW; _stMs = _avMs = now; _go(HOLD);
  }
}

// operator 'Continue': the route from the pole. Turns are arcs of the heading target (max 2 deg per scan, all wheels
// forward, only the speeds differ). Reasons per phase: v18_2_REPORT.md.
void RouteMission::_bStart(const Sensors& s) {
  _pmOn = false; _pmDone = false;                                  // [v19_P] fresh pole manoeuvre
  _v22PoleGoalOffset = 0;
  _v22PolePassed = false;
  const float yaw = s.yawNowDeg();
  if (!_poleFound) {                                               // manual start: the pole is here, or assume campus17's place
    float x = 0, y = 0, w = 0; _pcN = 0;                         // the v16.1 check (ahead, |y| <= 0.8), then the side blob, else assume
    if (!(_narrowAhead(s, x, y, w) && x <= 2.0f) && !(_poleBlob(s, x, y, w) && x <= 2.0f)) { x = 0.9f; y = 0.7f; }
    const float c = cosf(yaw * DEG_TO_RAD), sn = sinf(yaw * DEG_TO_RAD);
    _poleWX = _odX + x * c + y * sn; _poleWY = _odY + x * sn - y * c; _bCorr = yaw;
  }
  if (_railOk && fabsf(wrap180(_railDir - _bCorr)) < 20.0f) _bCorr = _railDir;   // corridor direction if measured
  _gBits = 0; _gFaceN = 0; _gSlow = false; _kRevPh = 0; _kRevN = 0; _gHeld = false;   // [v19_R]
  _aStep = 3; _leg = 4; _l4Ph = 20; _bnN = _bFaceN = _bEndN = 0; _bD0 = _dist; _v22PoleRouteD0 = _dist; _bHd = wrap180(_bCorr - 45.0f);
  _tgt = yaw; _ds.start(yaw, millis()); _ds.setTarget(_tgt); _l4ScanMs = 0; _wallOk = false;
  if (_log) _log->event(MissionLog::EV_X_LEG);
  strlcpy(_msg, "I -> K -> H: arc right around the pole", sizeof(_msg));
  _go(L4_FOLLOW);
}

// [v19_R] PLACEHOLDER for change 2 (owned by the pole-manoeuvre change; replace the body only). Contract: sets want, returns
// true once the pole is safely behind and the rover holds _bCorr-45 (_bHd). Placeholder: _bHd at once, done when the pole is
// 0.3 m behind and the heading is within 8 deg (or 6 m driven). No guard exemption here: the guards stay as in v18.2.
// [v19_P] the route's one call (phase 20, every scan). The manoeuvre itself (_pmStep) drives the wheels every tick from the
// L4_FOLLOW hook before the guards; here: true once it reported done (pole+bin >= 0.5 m behind the rear, heading _bCorr-45 +-10).
bool RouteMission::_poleManeuver(const Sensors& s, uint32_t now, float& want) {
  (void)s; (void)now; want = _bHd;
  if (!_pmDone) return false;
  _pmDone = false; return true;
}

static float v19Dir(float yaw, float a, float ref) { float d = wrap180(yaw - a); if (fabsf(wrap180(d - ref)) > 90.0f) d = wrap180(d + 180.0f); return d; }

// [v19_R] K glass, primary: left-front row fit (v17C K facade check, to 6 m), dir within +-20 of ex, 1-5 m left, rms <= 0.05 (tol 0.10)
bool RouteMission::_glassFit(const Sensors& s, float yaw, float ex, float& dir, float& off) const {
  float a, o; int n;
  if (!LineRef::rowFit(s, 300, 50, 0.3f, 6.0f, 0.10f, 5, 1.0f, 0.5f, a, o, n) || o >= 0) return false;
  const float d = v19Dir(yaw, a, ex);
  if (fabsf(wrap180(d - ex)) > 20.0f || -o < 1.0f || -o > 5.0f) return false;
  dir = d; off = o; return true;
}

// [v19_R] K glass, fallback ("edge" method): isolated returns (black frame posts) in 250-350 deg, 1-6 m, >= 3 collinear (0.10 m),
// neighbours 0.6-1.6 m apart along the line, same direction / offset gate
bool RouteMission::_glassPosts(const Sensors& s, float yaw, float ex, float& dir, float& off) const {
  float px[26], py[26]; int m = 0;
  for (int i = 62; i <= 87 && m < 26; i++) {
    const uint16_t cm = s.lidarCm(i); if (!cm || cm < 100 || cm > 600) continue;
    const uint16_t c0 = s.lidarCm(i - 1), c1 = s.lidarCm(i + 1);
    if ((c0 && abs((int)c0 - (int)cm) <= 30) || (c1 && abs((int)c1 - (int)cm) <= 30)) continue;   // not isolated
    const float a = (i * 4 + 2) * DEG_TO_RAD; px[m] = cm / 100.0f * cosf(a); py[m] = cm / 100.0f * sinf(a); m++;
  }
  for (int i = 0; i < m; i++) for (int j = i + 1; j < m; j++) {
    const float dx = px[j] - px[i], dy = py[j] - py[i], L = hypotf(dx, dy); if (L < 0.6f) continue;
    const float ux = dx / L, uy = dy / L, o = -uy * px[i] + ux * py[i];
    float al[26]; int k = 0;
    for (int q = 0; q < m; q++) if (fabsf(-uy * px[q] + ux * py[q] - o) < 0.10f) al[k++] = px[q] * ux + py[q] * uy;
    if (k < 3) continue;
    for (int q = 1; q < k; q++) { float v = al[q]; int w = q - 1; while (w >= 0 && al[w] > v) { al[w + 1] = al[w]; w--; } al[w + 1] = v; }
    bool ok = true; for (int q = 1; q < k && ok; q++) { const float g = al[q] - al[q - 1]; ok = g >= 0.6f && g <= 1.6f; }
    if (!ok) continue;
    const float oo = ux >= 0 ? o : -o, d = v19Dir(yaw, atan2f(uy, ux) * RAD_TO_DEG, ex);   // offset sign as rowFit (left < 0)
    if (fabsf(wrap180(d - ex)) > 20.0f || -oo < 1.0f || -oo > 5.0f) continue;
    dir = d; off = oo; return true;
  }
  return false;
}

// [v19_R] the arc onto the K glass needs ~2.3 m radius (box 10 understeer). Still > 12 deg off the glass direction and the glass
// (or anything) < 1.3 m ahead: 1.1 s standstill (GentleDrive ramp + 0.6 s rest), reverse arc piece (both wheels back, nose swings
// right = onto the glass direction), 3 s (~0.4 m) or something behind, 0.9 s rest, forward again. Max 4, then the normal guards.
bool RouteMission::_kRev(const Sensors& s, uint32_t now, float yaw, float& l, float& r) {
  l = r = 0;
  if (!_kRevPh) {
    if (_kRevN >= 4 || _frontM >= 1.3f || fabsf(wrap180(yaw - _xDir)) <= 12.0f) return false;
    _kRevPh = 1; _kRevMs = now; strlcpy(_msg, "K turn too wide - stopping, short reverse arc", sizeof(_msg)); return true;
  }
  if (_kRevPh == 1) { if (now - _kRevMs >= 1100) { _kRevPh = 2; _kRevMs = now; _kRevD = 0; } return true; }
  if (_kRevPh == 2) {
    float lr = 9.9f;
    for (int i = 42; i <= 48; i++) { const uint16_t cm = s.lidarCm(i); if (cm) lr = fminf(lr, cm / 100.0f); }
    const int us = s.usCm(3);
    if (now - _kRevMs > 3000 || lr < 0.45f || (us > 2 && us < 35)) { _kRevPh = 3; _kRevMs = now; return true; }
    const float d = wrap180(_xDir - yaw) < 0 ? 1.0f : -1.0f;        // glass direction to the right -> r backwards faster (yaw decreases)
    l = -0.16f + 0.04f * d; r = -0.16f - 0.04f * d;
    return true;
  }
  if (now - _kRevMs < 900) return true;
  _kRevPh = 0; _kRevN++; _tgt = yaw; _ds.start(yaw, now); _ds.setTarget(_tgt); _l4ScanMs = 0;
  strlcpy(_msg, "K turn: forward again along the glass", sizeof(_msg));
  return true;
}

void RouteMission::_bWalk(const Sensors& s, uint32_t now) {
  const float yaw = s.yawDeg();
  const float c = cosf(yaw * DEG_TO_RAD), sn = sinf(yaw * DEG_TO_RAD);
  const float dx = _poleWX - _odX, dy = _poleWY - _odY;
  const float pX = dx * c + dy * sn, pL = -dx * sn + dy * c;     // pole in the rover frame (x ahead, left +)
  auto dirOf = [&](float a, float ref) { float d = wrap180(yaw - a); if (fabsf(wrap180(d - ref)) > 90.0f) d = wrap180(d + 180.0f); return d; };
  float want = _tgt;
  switch (_l4Ph) {
    case 20:                                                       // (a) sweep: right of the pole until it is >= 0.8 m off the left
      if (v19Pole) {                                               // [v19_R] change 2 = one call (separate owner); v18.2 sweep below if off
        if (_poleManeuver(s, now, want)) { _l4Ph = 22; _bD0 = _dist; _bnN = 0; _gBits = 0; _gFaceN = 0;
          strlcpy(_msg, "I -> K -> H: pole passed - straight on, looking for the K glass", sizeof(_msg)); }
        break;
      }
      want = pL >= 0.8f ? _bCorr : wrap180(_bCorr - 25.0f);
      if (pX < -0.3f) { _l4Ph = 21; strlcpy(_msg, "I -> K -> H: pole behind, 1 m on then 45 deg right", sizeof(_msg)); }
      if (_dist - _bD0 > 6.0f) _l4Ph = 21;                         // pole position drifted: go on
      if (_xFaceLine(s, 2.0f)) { _bCorr = wrap180(_bCorr - 2.0f); _bHd = wrap180(_bCorr - 45.0f); }   // a face behind the pole (Campus12: the
      break;                                                       // I face 0.4 m behind it): bend the corridor heading right, arc
    case 21:                                                       // (b) ~1 m past the pole: arc right ~45 deg
      if (_xFaceLine(s, 2.0f)) { _bCorr = wrap180(_bCorr - 2.0f); _bHd = wrap180(_bCorr - 45.0f); }
      want = pX <= -1.0f ? _bHd : _bCorr;
      if (pX <= -1.0f && fabsf(wrap180(yaw - _bHd)) < 8.0f) { _l4Ph = 22; _bD0 = _dist; _bnN = 0;
        strlcpy(_msg, "I -> K -> H: straight until the K wall shows on the left", sizeof(_msg)); }
      break;
    case 22: {                                                     // (c) straight on _bHd until a left line is held
#if V22_RAMP_KEEP_OUT && !V23_STRAIGHT_TO_K_WALL
      // The LD19 is omnidirectional: project the planned 45-degree K-glass course one metre ahead
      // and reject it if it enters the calibrated pole-relative ramp sector.
      const float yh = yaw * DEG_TO_RAD, dxp = _poleWX - _odX, dyp = _poleWY - _odY;
      const float poleLX = dxp * cosf(yh) + dyp * sinf(yh), poleLY = -dxp * sinf(yh) + dyp * cosf(yh);
      const float scanA = wrap180(_bHd - yaw) * DEG_TO_RAD;
      const float scanX = cosf(scanA), scanY = sinf(scanA);
      const bool nowInRamp = _v22RampZoneLocal(0, 0, yaw, poleLX, poleLY);
      const bool nextInRamp = _v22RampZoneLocal(scanX, scanY, yaw, poleLX, poleLY);
      const float rampA = wrap180(_bCorr + V22_RAMP_BEARING_OFFSET_DEG - yaw) * DEG_TO_RAD;
      const float rampX = poleLX + 0.5f * (V22_RAMP_RANGE_MIN_M + V22_RAMP_RANGE_MAX_M) * cosf(rampA);
      const float rampY = poleLY + 0.5f * (V22_RAMP_RANGE_MIN_M + V22_RAMP_RANGE_MAX_M) * sinf(rampA);
      const float nowRampD = hypotf(rampX, rampY), nextRampD = hypotf(scanX - rampX, scanY - rampY);
      if ((!nowInRamp && nextInRamp) || (nowInRamp && nextInRamp && nextRampD + 0.02f < nowRampD)) {
        const float safeHd = wrap180(_bCorr - 60.0f), safeA = wrap180(safeHd - yaw) * DEG_TO_RAD;
        const float sx = cosf(safeA), sy = sinf(safeA);
        const bool safeInRamp = _v22RampZoneLocal(sx, sy, yaw, poleLX, poleLY);
        const float safeD = hypotf(sx - rampX, sy - rampY);
        if (!safeInRamp && (!nowInRamp || safeD > nowRampD + 0.02f)) { _bHd = safeHd; want = safeHd; strlcpy(_msg, "K search: steering right of ramp sector", sizeof(_msg)); }
        else { _arTry(AR_KGLASS, "K route blocked by ramp sector", s, now); return; }
      }
#endif
#if V22_POLE_SEARCH_LIMIT
      // Bound all pole-to-K searching from the original pole handoff. AR_KGLASS retries must not
      // restart this budget and let the rover wander down the adjacent Block I ramp/steps.
      if (_v22PolePassed && _dist - _v22PoleRouteD0 >= V22_POLE_SEARCH_LIMIT_M && _arTry(AR_KGLASS, "pole-to-K limit; ramp-side area forbidden", s, now)) return;
#endif
      if (v19Glass && !V23_STRAIGHT_TO_K_WALL) {                   // retained legacy glass-only route behind a switch
        want = _bHd; const float ex = wrap180(_bCorr - 90.0f);     // corridor), not along _bHd: v18.2's |dir-_bHd| <= 25 gate rejected it
        float gd = 0, go = 0; const bool g = _glassFit(s, yaw, ex, gd, go), fb = !g && _glassPosts(s, yaw, ex, gd, go);
        _gBits = (uint8_t)(((_gBits << 1) | (g || fb ? 1 : 0)) & 0x1F);
        if (g || fb) { _xDir = gd; _bKD0 = -go; }                  // last measured direction / offset (_bKD0 reset on entry to 23)
        int nb = 0; for (int b = 0; b < 5; b++) nb += (_gBits >> b) & 1;
        _gSlow = _xFaceLine(s, 3.5f, 30.0f);                       // a face ahead (any angle >= 30): slow (look speed) while deciding
        if (_xFaceLine(s, 3.0f, 30.0f)) { if (_gFaceN < 9) _gFaceN++; } else _gFaceN = 0;   // safety: slanted face ahead (plan 35, robust 30; was 45)
        bool found = nb >= 4; const char* why = fb ? "frame posts" : "glass line";
#if V22_REJECT_UNCONFIRMED_K_FACE
        // A broad face can be the Block I ramp/steps. It is a keep-out cue here, never a K landmark.
        // Return to the bounded autonomous recovery ladder so it rescans/reacquires instead of turning onto it.
        if (_gFaceN >= 3 && !(g || fb) && _arTry(AR_KGLASS, "unconfirmed face at pole handoff", s, now)) return;
#else
        if (_gFaceN >= 3) { found = true; why = "face ahead"; if (!(g || fb)) { _xDir = _faceDir(s, 3.5f, ex, ex); _bKD0 = 0; } }
#endif
        if (found && !_gHeld) {                                    // confirmation only: left US 100-250 cm agreeing with LiDAR bins 268-272
          _gHeld = true; _gHeldD = _dist;
          const int ul = s.usCm(1); const uint16_t lc = s.lidarCm(67);
          const bool usOk = ul >= 100 && ul <= 250 && lc && fabsf(ul - (float)lc) <= 30.0f;
          snprintf(_msg, sizeof(_msg), "K glass on the left (%s, %.1f m%s): on to ~%.1f m, then along it", why, _bKD0, usOk ? ", US agrees" : "", v19TurnAtM);
          Serial.printf("[mission] %s\n", _msg); if (_log) _log->event(MissionLog::EV_X_LEG);
        }
        if (_gHeld && (_bKD0 <= v19TurnAtM || _frontM < 2.2f || _gFaceN >= 3 || _dist - _gHeldD > 4.0f)) {   // close enough (or lost 4 m:
          _l4Ph = 23; _bKD0 = _dist; _bEndN = 0; _aLineAt = _dist; want = _xDir; _gSlow = false; _kRevN = 0;   // last measured direction)
          if (fabsf(wrap180(_xDir - yaw)) > 12.0f) { _turnNo = 15; _turnTries = 0; _startTurn(s, _xDir); return; }   // car-like turn (arc
          break;                                                   // pieces, reverse allowed: box-10 understeer); small -> the phase-23 arc
        }
        if (_dist - _bD0 > bAskM && _arTry(AR_KGLASS, "K glass not found", s, now)) return;
        if (_dist - _bD0 > bAskM) { _ask(END_ASK, AR_OLD("K glass not found in 15 m. Drive MANUALLY beside Building K, then 'Start along Building K HERE'.")); return; }
        break;                                                     // v18.2 phase 22 (stairs steering included) below = v19Glass false
      }
      want = _bHd; float a, o; int n;
#if V236_K_ANY_ANGLE
      // [v23.6] v23.5 field log (580 s): the rover met the K glass at ~45 deg; the left-parallel gate below rejected it
      // and the front guard took it as an obstacle. As in Prakash's leg 9 STOP phase (wall ahead ~2.4 m, then follow it
      // on the left): a straight face ahead (>= 20 deg slant, <= 2.8 m, 3 scans) = K -> car-like right arc onto it.
      // only a face that runs in the K direction (_bCorr - 90 +-25 deg): kerbs / ramp / H ahead are no K (sim: kerb taken)
      const float ex = wrap180(_bCorr - 90.0f), kfd = _xFaceLine(s, 2.8f, 20.0f) ? _faceDir(s, 3.8f, ex, 999.0f) : 999.0f;
      if (kfd < 900.0f) { if (_gFaceN < 9) _gFaceN++; } else _gFaceN = 0;
      if (_gFaceN >= 3) {
        _xDir = kfd;
        _l4Ph = 23; _bKD0 = _dist; _bEndN = 0; _aLineAt = _dist; _gFaceN = 0; _kRevN = 0;
        snprintf(_msg, sizeof(_msg), "K face ahead (%.1f m): arc right, K on the left", _frontM); Serial.printf("[mission] %s\n", _msg);
        if (_log) _log->event(MissionLog::EV_X_LEG);
        if (fabsf(wrap180(_xDir - yaw)) > 12.0f) { _turnNo = 15; _turnTries = 0; _startTurn(s, _xDir); return; }
        break;
      }
      if (LineRef::rowFit(s, 270, 60, 0.3f, bWallMaxM, 0.12f, 5, 1.5f, 0.5f, a, o, n) && o < 0 && fabsf(wrap180(dirOf(a, _bHd) - _bHd)) <= 35.0f && fabsf(wrap180(dirOf(a, _bHd) - _bCorr)) >= 20.0f) {   // [v23.6] 60 tried: caught the I wall (sim); [v24] a wall along the I corridor (_bCorr +-20) is the I wall, not K
#else
      if (LineRef::rowFit(s, 270, 60, 0.3f, bWallMaxM, 0.12f, 5, 1.5f, 0.5f, a, o, n) && o < 0 && fabsf(wrap180(dirOf(a, _bHd) - _bHd)) <= 35.0f) {
#endif
        if (++_bnN >= 4) { _l4Ph = 23; _xDir = dirOf(a, _bHd); _bKD0 = _dist; _bEndN = 0; _aLineAt = _dist;
          snprintf(_msg, sizeof(_msg), "K wall found on left (%.1f m): aligning parallel", -o); Serial.printf("[mission] %s\n", _msg); }
      } else _bnN = 0;
      if (!V23_STRAIGHT_TO_K_WALL && _xFaceLine(s, 2.5f)) { want = wrap180(yaw - 10.0f); if (_bFaceN < 9) _bFaceN++; } else _bFaceN = 0;   // legacy ramp/steps steering; v23 holds the measured 45-degree course
      if (_dist - _bD0 > bAskM && _arTry(AR_KWALL, "K glass not found", s, now)) return;
      if (_dist - _bD0 > bAskM) { _ask(END_ASK, AR_OLD("K wall not found in 15 m. Drive MANUALLY beside Building K, then 'Start along Building K HERE'.")); return; }
      break; }
    case 23: {                                                     // (d) along K, 2.0-4.0 m band, to the face ahead
      float a, o; int n; want = _xDir;
      if (LineRef::rowFit(s, 270, 60, 0.3f, bWallMaxM, 0.12f, 5, 1.5f, 0.5f, a, o, n) && o < 0) {
        const float d = dirOf(a, _xDir);
        if (fabsf(wrap180(d - _xDir)) <= 15.0f) {
          _aLineAt = _dist; _xDir = wrap180(_xDir + clampf(wrap180(d - _xDir), -0.5f, 0.5f));
          _arGX = _odX; _arGY = _odY; _arGDir = _xDir; _arGOk = true;   // [v21_C9 r2] last good wall fit
          const float lo = v19Glass ? v19BandLo : bKLoM, hi = v19Glass ? v19BandHi : bKHiM;   // [v19_R] band 1.2-2.5 m (v18.2: 2.0-4.0)
          const float e = -o < lo ? -o - lo : (-o > hi ? -o - hi : 0.0f);
          want = wrap180(_xDir + clampf(20.0f * e, -15.0f, 15.0f));
        }
      }
      if (autoRecover && _dist - _bKD0 > 45.0f && _arTry(AR_KLOST, "K wall lost", s, now)) return;   // [v21_C9 r2] never on past K
      if (_dist - _aLineAt > 8.0f + (_arSite == AR_KLOST ? _arExt : 0.0f) && _arTry(AR_KLOST, "K wall lost", s, now)) return;
      if (!autoRecover && _dist - _aLineAt > 8.0f) { _ask(END_ASK, AR_OLD("K wall lost for 8 m. Drive MANUALLY beside Building K, then 'Start along Building K HERE'.")); return; }
      if (v20HPark) {                                              // [v20_A2] H = long line ahead across kDir -> H wall park
        float ld, hd;
        if (_dist - _bKD0 >= 1.0f && now - _levelMs >= 1000 && _hpDetect(s, _xDir, ld, hd) && hd <= hpStopM + 0.25f) {
          if (++_hpN >= 3) { _hpStart(s, now, ld); return; }
        } else _hpN = 0;
        if (_xFaceLine(s, 1.5f) && _arTry(AR_KFACE, "K: face, no H line", s, now)) return;
        if (_xFaceLine(s, 1.5f)) { _ask(END_ASK, AR_OLD("a face 1.5 m ahead along K but no H line (>= 2.5 m across K). Drive MANUALLY.")); return; }
      }
      if (!v20HPark && _dist - _bKD0 >= 1.0f && now - _levelMs >= 1000 && _xFaceLine(s, 3.0f)) { if (_bEndN < 8) _bEndN += 2; } else if (_bEndN) _bEndN--;
      if (_bEndN >= 6) {                                           // H wall / K end wall: right turn along it -> last stretch -> PARK
        const float expd = wrap180(_xDir - 90.0f);
        snprintf(_msg, sizeof(_msg), "face ahead after %.1f m along K: turning right, last stretch to H", _dist - _bKD0);
        _aStep = 2; _turnNo = 6; _turnTries = 0; _startTurn(s, _faceDir(s, 3.5f, expd, expd)); return;
      }
      break; }
  }
  if (!V23_STRAIGHT_TO_K_WALL) {                                   // v23 phase 22 is a locked IMU course until a persistent K wall fit
  {                                                                // keep 0.5 m from anything abeam (second-ramp railing, posts, bin)
    const float mL = ihSec(s, 250, 300), mR = ihSec(s, 60, 110);
    if (mL < 0.5f) want = wrap180(yaw - 10.0f); else if (mR < 0.5f && _l4Ph != 20) want = wrap180(yaw + 10.0f);
  }
  }
  want = wrap180(yaw + clampf(wrap180(want - yaw), -10.0f, 10.0f));
  _tgt = wrap180(_tgt + clampf(wrap180(want - _tgt), -2.0f, 2.0f));
}

void RouteMission::_xWalk(const Sensors& s, uint32_t now) {
  const float yaw = s.yawDeg();
  const uint8_t ph = _l4Ph;
  float ang, off; int n; float want = _xDir; bool good = false;
  // the line on the left (wall, steps, side wall of the ramp): direction + distance, as on the last-leg wall (v7 law)
  if (LineRef::rowFit(s, 270, 60, 0.3f, 5.0f, 0.10f, 5, 1.0f, 0.5f, ang, off, n) && off < 0) {
    float d = wrap180(yaw - ang);
    if (fabsf(wrap180(d - _xDir)) > 90.0f) d = wrap180(d + 180.0f);
    if (fabsf(wrap180(d - _xDir)) <= 15.0f) {
      good = true;
      const float dist = -off;
      _xDir = wrap180(_xDir + clampf(wrap180(d - _xDir), -0.5f, 0.5f));
      float lo, hi;                                                // wanted distance: a band (lo = hi: one value)
      if (ph == 4) lo = hi = dist < 1.2f ? 0.5f : x5WallM;        // a near line = the side wall of the second ramp
      else if (ph == 5) { lo = x6MinM; hi = x6MinM + 2.0f; }      // Building K steps in and out by 1 m: no weaving
      else if (ph == 7) { lo = 0.8f; hi = 2.0f; }                  // [v16.1] the face after the pole turn, on the left
      else if (_aStep) { lo = 2.2f; hi = 2.8f; }                   // [v17C] last stretch: end wall 2.2-2.8 m left
      else lo = hi = x7WallM;
      const float e = dist < lo ? dist - lo : (dist > hi ? dist - hi : 0.0f);
      want = wrap180(_xDir + clampf(20.0f * e, -15.0f, 15.0f));   // too far -> left (+), too close -> right
      _wallOk = true; _wallGoodMs = now; _wallDir = _xDir;
      _wall.ok = true; _wall.distM = dist; _wall.angleDeg = wrap180(_xDir - yaw); _wall.rmsM = 0; _wall.points = (uint8_t)n;
    }
  }
  if (!good && _wallOk && now - _wallGoodMs > 1000) _wallOk = false;
  if (good || !_aStep) _aLineAt = _dist;                          // [v16.1] A: curb keep-out as on I->H (the left line is the only reference)
  else if (_dist - _aLineAt > 4.0f) {
    if (_aLostN < 3 && ph != 7) {                                 // [v17C] campus16 852 s: before stopping, up to 3 car-like arc turns back
      _aLostN++; _aLineAt = _dist;                                 // toward the last measured wall direction (left of it by 15 deg if already on it)
      const float back = fabsf(wrap180(_xDir - yaw)) < 5.0f ? wrap180(_xDir + 15.0f) : _xDir;
      _tgt = back; _realign(s, back, "left wall lost - arc turn back toward it"); return;
    }
    if (_arTry(AR_XLOST, "I->H: wall lost", s, now)) return;
    _finishRoute(AR_OLD("I->H: left wall lost for 4 m (curb side) - stopped, drive MANUALLY")); return; }
  {                                                                // anything closer than 0.4 m on the left abeam (a handrail post) -> right
    float minL = 9.0f;
    for (int i = 55; i <= 80; i++) {
      const uint16_t cm = s.lidarCm(i);
      if (!cm || cm < 35) continue;
      const float a2 = (i * 4 + 2) * DEG_TO_RAD, d2 = cm / 100.0f, sd = -d2 * sinf(a2), f = d2 * cosf(a2);
      if (fabsf(f) <= 0.9f && sd >= 0.2f) minL = fminf(minL, sd);
    }
    if (minL < 0.4f) want = wrap180(want - clampf(15.0f * (0.4f - minL), 0.0f, 8.0f));
  }
  want = wrap180(yaw + clampf(wrap180(want - yaw), -10.0f, 10.0f));
  _tgt = wrap180(_tgt + clampf(wrap180(want - _tgt), -2.0f, 2.0f));

  if (ph == 7) { _aDir = _xDir; _aJog(s, now); return; }
  if (ph == 4 && _aStep && _dist >= 1.5f) {                        // [v17C] or the K glass facade appears on the left: a left line 1-4 m away
    float a2, o2; int n2;                                          // running ~90 deg right of this stretch -> right turn onto it
    if (LineRef::rowFit(s, 300, 50, 0.3f, 4.5f, 0.10f, 5, 1.0f, 0.5f, a2, o2, n2)) {
      float d2 = wrap180(yaw - a2); const float ex = wrap180(_xDir - 90.0f);
      if (fabsf(wrap180(d2 - ex)) > 90.0f) d2 = wrap180(d2 + 180.0f);
      if (fabsf(wrap180(d2 - ex)) <= 25.0f && -o2 >= 1.0f && -o2 <= 4.0f) { if (++_kFacN >= 4) {
        _kFacN = 0; strlcpy(_msg, "K facade on the left: turning right along it", sizeof(_msg));
        _turnNo = 5; _turnTries = 0; _startTurn(s, d2); return; } } else _kFacN = 0;
    } else _kFacN = 0;
  }          // [v16.1] candidate A: along the face after the pole
  if (ph <= 5) {                                                   // the face ahead (steps / end wall of K) -> right turn
    const float tm = ph == 4 ? x5TurnM : x6TurnM;
    // [v17C] arming by the distance since this phase started: phase 4 >= 1.5 m (pole route) / 6 m; phase 5 (K facade 30-32 m)
    // the K end from >= 24 m; phase 5 started by khere: from 1 m (campus16 673 s: the K stairs came at 7.6 m and the 12 m arming
    // let the corner guard stop it). A khere face before 20 m = the steps (turn 5, phase 5 again), later = the K end (turn 6).
    const float arm = ph == 4 ? (_aStep ? 1.5f : 6.0f) : (_khere ? 1.0f : (_aStep ? 24.0f : 12.0f));
    const bool kLine = _aStep || _khere;
    if (_dist >= arm && now - _levelMs >= 1000 && (kLine ? _xFaceLine(s, tm) : _xFace(s, tm))) {   // [v16.1] from the pole: the steps come 2-4.5 m after the left turn (map / Campus12 replay) -> >= 1.5 m
 if (_xN < 8) _xN += 2; } else if (_xN) _xN--;   // leaky counter, as for the open-sea end wall
    if (_xN >= 6) {
      snprintf(_msg, sizeof(_msg), ph == 4 ? "steps ahead after %.1f m: turning right" : "end of Building K after %.1f m: turning right", _dist);
      Serial.printf("[mission] %s\n", _msg);
      const float expd = wrap180(_xDir - 90.0f);                     // right = yaw minus
      const bool steps = ph == 4 || (_khere && _dist < 20.0f);
      if (_khere && steps) strlcpy(_msg, "khere: face ahead before 20 m = the K steps: turning right", sizeof(_msg));
      _khere = false;
      _turnNo = steps ? 5 : 6; _turnTries = 0; _startTurn(s, kLine ? _faceDir(s, tm + 0.5f, expd, expd) : expd);   // [v16.1] from the pole: target = the measured face direction
      return;
    }
    if (_dist > (ph == 4 ? 30.0f : 55.0f) + _arExt && _arTry(AR_XSTEPS, "I->H: landmark", s, now)) return;
    if (_dist > (ph == 4 ? 30.0f : 55.0f) + _arExt) _finishRoute(ph == 4 ? "steps not found after the ramp - stopped" : "end of Building K not found - stopped");
    return;
  }
  // phase 6: the post. Nearest point 0.2-2.5 m ahead and from 0.3 m left to 1.4 m right; narrow = nothing else in that box
  // more than 0.35 m to its side. Seen in 3 scans (after 3 m) and within x7StopM ahead -> arrived.
  float bx = 9.0f, by = 0;
  for (int pass = 0; pass < 2; pass++) {
    bool wide = false;
    for (int k = -3; k < 45; k++) {
      const uint16_t cm = s.lidarCm((uint8_t)((k + Sensors::kLidarPoints) % Sensors::kLidarPoints));
      if (!cm) continue;
      const float a = (k * 4 + 2) * DEG_TO_RAD, d = cm / 100.0f, x = d * cosf(a), y = d * sinf(a);
      if (x < 0.2f || x > 2.5f || y < -0.3f || y > 1.4f) continue;
      if (pass == 0) { if (x < bx) { bx = x; by = y; } }
      else if (fabsf(y - by) > 0.35f && fabsf(x - bx) < 0.5f) wide = true;
    }
    if (pass == 1 && wide) bx = 9.0f;
  }
  if (_dist >= 3.0f && bx < 9.0f) { if (_xPostN < 9) _xPostN++; } else if (_xPostN) _xPostN--;
  float npx = 9, npy = 0, npw = 0;                                 // [v16.1] from the pole: the narrow-post check (as I->H phase 10) also counts
  const bool narrowPost = _aStep && _dist >= 3.0f && _narrowAhead(s, npx, npy, npw) && npx <= x7StopM && fabsf(npy) <= 0.8f;
  if (_aStep && _dist >= 3.0f && _xFaceLine(s, parkFaceM)) { if (_hFaceN < 9) _hFaceN++; } else _hFaceN = 0;
  if (_aStep && (_hFaceN >= 3 || (_xPostN >= 3 && bx <= x7StopM) || narrowPost)) { _parkStart(s); return; }   // [v17C] H facade / H post -> PARK
  if ((_xPostN >= 3 && bx <= x7StopM) || narrowPost) {
    if (_log) _log->event(MissionLog::EV_X_POST);
    _finishRoute("ARRIVED at the post (destination). Finish saves the log.");
  } else if (_dist >= x7MaxM + _arExt && _arTry(AR_XPOST, "I->H: landmark", s, now)) return;
  else if (_dist >= x7MaxM + _arExt) _finishRoute("destination: distance driven, post not seen - stopped. Finish saves the log.");
}

// v9 LEG 4 after its wall (log8 manual drive + photos 1-3): the walkway along the interlock (grass / strip / bench
// on the left at ~1.6-2.1 m, nothing close on the right), then the RAILING CORRIDOR before Block I (log8: right railing
// 0.55-0.60 m, left 2.2-2.3 m), then the RAMP (pitch up), stop at the top in front of the door.
//   phase 1 walkway: heading of the last wall; a left edge line (1-3 m, parallel +-12 deg) keeps its first distance
//   phase 2 railing: right line 0.35-0.85 m + something left at 1.6-2.9 m for 1 s -> follow the right railing at that
//            distance (0.5-0.7 m); ramp = pitch > 3 deg above the walkway for 1 s (speed >= 0.35 from there)
//   phase 3 top: level again for 1.5 s -> stop at the door / wall (flat wall <= 1.5 m) or after 6 m
// Target law as leg 3/4: max 10 deg ahead of the heading, max 2 deg per scan.
void RouteMission::_l4Walk(const Sensors& s, uint32_t now) {
  if (now - _l4ScanMs < 250) return;
  _l4ScanMs = now;
  const float yaw = s.yawDeg(), pitch = s.pitchDeg();
  _odoStep(yaw);                                                    // [v18.2]
  if (_l4Ph >= 20) { _bWalk(s, now); return; }                     // [v18.2] I -> K -> H from the pole
  if (_l4Ph >= 4) { _xWalk(s, now); return; }                      // [Ghanshyam] v12.7: the stretches after Building I
  if (!a1Pole) { _poleDetect(s, now); if (_st != L4_FOLLOW) return; }   // [v18.2] the Block I pole while driving   [v20_A1] off: _a1Perceive
  else if (_a1Ph) return;                                         // [v20_A1] approach running: no corridor steering
  if (_l4Ph == 1) _l4Flat += 0.025f * (pitch - _l4Flat);          // ~10 s average pitch of the walkway
  float ang, off; int n; float want = _l4Dir;
  auto dirOf = [&](float a, float ref) { float d = wrap180(yaw - a); if (fabsf(wrap180(d - ref)) > 90.0f) d = wrap180(d + 180.0f); return d; };
  const float ref = _l4Ph >= 2 ? _railDir : _l4Dir;
  bool rail = false; float rd = 0, roff = 0;
  if (LineRef::rowFit(s, 90, 40, 0.3f, 1.8f, 0.08f, 4, 0.8f, 0.4f, ang, off, n) && off > 0) {   // log8: from 641 s, none before
    const float d = dirOf(ang, ref);
    if (fabsf(wrap180(d - ref)) <= (_l4Ph >= 2 ? 20.0f : 15.0f)) { rail = true; rd = d; roff = off; }
  }
  _l4RailOff = (rail && roff > 0.2f && roff < 2.0f) ? roff : 99.0f;   // v12: for the ramp-opening guard
  if (_l4Ph == 1) {
    // v10.3 (campus_10.3: benches, hydrant and the mud edge were 0.5-1.3 m left and below the old 1.0 m minimum): all left objects 0.4-4.5 m
    if (LineRef::rowFit(s, 270, 60, 0.4f, 4.5f, 0.12f, 4, 0.6f, 0.3f, ang, off, n) && off < 0) {
      const float d = dirOf(ang, _l4Dir);
      if (fabsf(wrap180(d - _l4Dir)) <= 12.0f) {
        if (!_l4KeepSet) { _l4KeepSet = true; _l4Keep = l4KeepM; }      // v12: taught distance (c102_3), not the first one seen
        _l4Dir = wrap180(_l4Dir + clampf(wrap180(d - _l4Dir), -0.5f, 0.5f));
        _l4Dir = wrap180(_l4Dir0 + clampf(wrap180(_l4Dir - _l4Dir0), -l4DirTolDeg, l4DirTolDeg));   // [v17B] campus_16: 103 -> 114 deg along the benches; corridor = walkway direction +-5 deg in all logs
        want = wrap180(_l4Dir + clampf(10.0f * (-off - _l4Keep), -6.0f, 6.0f));   // too far from the left edge -> left
      }
    }
    {                                                              // v10.3 hard clearance: nothing closer than 0.9 m on the left abeam -> steer right (never left)
      float minL = 9.0f;
      for (int i = 55; i <= 80; i++) {
        const uint16_t cm = s.lidarCm(i);
        if (!cm || cm < 35) continue;
        const float a2 = (i * 4 + 2) * DEG_TO_RAD, d2 = cm / 100.0f, sd = -d2 * sinf(a2), f = d2 * cosf(a2);
        if (fabsf(f) <= 0.9f && sd >= 0.3f) minL = fminf(minL, sd);
      }
      if (minL < 0.9f && !_gHave) want = wrap180(want - clampf(15.0f * (0.9f - minL), 0.0f, 8.0f));
    }
    bool leftWide = false;
    float leftD = 0;
    for (int i = 62; i <= 72; i++) {                                // 250-290 deg: abeam left
      const uint16_t cm = s.lidarCm(i);
      if (!cm) continue;
      const float a = (i * 4 + 2) * DEG_TO_RAD, d = cm / 100.0f, sd = -d * sinf(a), f = d * cosf(a);
      if (fabsf(f) <= 0.6f && sd >= 1.4f && sd <= 2.6f) { leftWide = true; leftD = sd; }
    }
    if (leftWide && rail && (leftD + roff < 2.4f || leftD + roff > 3.3f)) leftWide = false;   // corridor width 2.8 m (log8, campus_9)
    _railBits = (uint8_t)(((_railBits << 1) | ((rail && roff >= 0.35f && roff <= 1.5f && leftWide) ? 1 : 0)) & 0x1F);   // v12: 3 of the last 5 scans (campus_11: 205/323 scans, never 4 in a row before the opening finder turned it)
    _railN = (uint8_t)__builtin_popcount(_railBits);
    {                                                              // [v17B] the corridor AHEAD (railing right 0.3-3.5 m + I wall left, 2.3-3.4 m apart)
      float cy = 0, f0 = 0, w = 2.8f; const bool c = _dist >= l4CorrMinM && _l4CorrAhead(s, wrap180(_l4Dir - yaw), cy, f0, w);
      _corrBits = (uint8_t)(((_corrBits << 1) | (c ? 1 : 0)) & 0x1F);
      if (c) { _corrY = cy; _corrF = f0; _corrW = w; _corrEnd = _dist + f0 + 1.5f; _corrAge = 0; }
      if (_railN < 3 && __builtin_popcount(_corrBits) >= 3) {
        _l4Ph = 2; _l4PhStart = _dist; _railDir = _l4Dir; _railD = 0.6f; _railOk = false; _corrAheadOn = true;
        if (_log) _log->event(MissionLog::EV_RAILING);
        snprintf(_msg, sizeof(_msg), "railing corridor %.1f m ahead (centre %.2f m %s) - steering in", _corrF, fabsf(_corrY), _corrY >= 0 ? "left" : "right");
        Serial.printf("[mission] %s\n", _msg);
      }
    }
    if (_railN >= 3) {
      _corrAheadOn = false;
      _l4Ph = 2; _l4PhStart = _dist; _railDir = rd; _railD = clampf(roff, 0.5f, 0.7f); _railOk = true; _railGoodMs = now;
      if (_log) _log->event(MissionLog::EV_RAILING);
      snprintf(_msg, sizeof(_msg), "railing corridor: keeping %.2f m to the right railing", _railD);
      Serial.printf("[mission] %s\n", _msg);
    }
  } else {
    if (_l4Look && !_rampSeen && !_corrAheadOn) {                  // [v17B] look mode: the I wall on the left (doors = glass gaps: hold the direction)
      want = _railDir;
      if (LineRef::rowFit(s, 270, 50, 0.3f, 3.5f, 0.10f, 5, 1.0f, 0.5f, ang, off, n) && off < 0) {
        const float d = dirOf(ang, _railDir);
        if (fabsf(wrap180(d - _railDir)) <= 15.0f) {
          _railDir = wrap180(_railDir + clampf(wrap180(d - _railDir), -0.5f, 0.5f));
          want = wrap180(_railDir + clampf(10.0f * (-off - l4LookWallM), -8.0f, 8.0f));   // too far from the wall -> left
        }
      }
    } else if (_corrAheadOn && (_rampSeen || _dist > _corrEnd)) { _corrAheadOn = false; _gWaitOn = false; want = _railDir;   // [v17B] past the entrance: as the v12 corridor without a railing fit
    } else if (_corrAheadOn && !(rail && roff <= 1.2f)) {          // [v17B] corridor seen ahead, railing not beside yet: aim at its centre
      float cy = 0, f0 = 0, w = 2.8f;
      if (_l4CorrAhead(s, wrap180(_railDir - yaw), cy, f0, w)) { _corrY += 0.3f * (cy - _corrY); _corrF = f0; _corrW = w; _corrEnd = _dist + f0 + 1.5f; _corrAge = 0; }
      else if (_corrAge < 255) _corrAge++;
      want = wrap180(_railDir + clampf(atan2f(_corrY, fmaxf(_corrF + 1.0f, 1.5f)) * RAD_TO_DEG, -12.0f, 12.0f));   // left = yaw plus
      const float yl = _l4LineAhead(s, wrap180(_railDir - yaw));
      const float clrR = 0.5f * _corrW - _corrY, clrL = 0.5f * _corrW + _corrY;   // the railing end / the facade corner beside the rover's line
      _gWaitOn = yl > 0 && yl <= 1.6f && (clrR < 0.3f || clrL < 0.45f || _corrAge > 2);   // step line close and not lined up with the corridor -> wait (as v10.3)
      if (_gWaitOn) return;
    } else if (rail && roff <= 1.2f) {
      if (_corrAheadOn) { _corrAheadOn = false; _gWaitOn = false; _railD = clampf(roff, 0.5f, 0.7f); }   // [v17B] in the corridor now
      _railOk = true; _railGoodMs = now;
      if (_corrFrom < 0) _corrFrom = _dist;
      _railDir = wrap180(_railDir + clampf(wrap180(rd - _railDir), -1.0f, 1.0f));
      want = wrap180(_railDir - clampf(10.0f * (roff - _railD), -8.0f, 8.0f));     // too far from the right railing -> right
    } else {
      if (_railOk && now - _railGoodMs > 1500) _railOk = false;
      want = _railDir;
    }
    // v10: KARL ENTRANCE (campus_9 47-53 m): the left facade steps back 0.2-0.5 m and the glass drops beams out of it
    if (_l4Ph == 2 && _corrFrom >= 0 && _dist - _corrFrom > 3.0f) {
      int hit = 0, miss = 0; float dMin = 9;
      for (int i = 60; i <= 74; i++) {
        const uint16_t cm = s.lidarCm(i);
        if (!cm) { miss++; continue; }
        const float a = (i * 4 + 2) * DEG_TO_RAD, sd = -cm / 100.0f * sinf(a);
        if (sd > 0.5f) { hit++; dMin = fminf(dMin, sd); }
      }
      if (_entFrom < 0 && miss >= 3 && hit >= 4) { if (++_entN >= 3) { _entFrom = _dist; if (_log) _log->event(MissionLog::EV_L4_OPEN); strlcpy(_msg, "KARL entrance (glass) beside the rover", sizeof(_msg)); } }
      else if (_entFrom < 0) _entN = 0;
    }
    const float up = pitch - _l4Flat;
    if (_l4Ph == 2 && !_rampSeen) {
      if (up > 3.0f) {
        if (!_rampMs) _rampMs = now;
        if (now - _rampMs >= 1000) {
          _rampSeen = true; if (_log) _log->event(MissionLog::EV_RAMP);
          snprintf(_msg, sizeof(_msg), "RAMP (%.1f deg up): climbing", up);
        }
      } else _rampMs = 0;
    } else if (_l4Ph == 2 && _rampSeen) {
      if (fabsf(up) < 1.5f) {
        if (!_levelOkMs) _levelOkMs = now;
        if (now - _levelOkMs >= 1500) { if (extOn && !poleOn) { _xStart(4, _railDir); strlcpy(_msg, "top of the ramp - on past the second ramp", sizeof(_msg)); }   // [Ghanshyam] v12.7
          else { _l4Ph = 3; _l4PhStart = _dist; strlcpy(_msg, "top of the ramp - to the door", sizeof(_msg)); } }
      } else _levelOkMs = 0;
    }
  }
  if (_l4Ph == 1) {                                                // v10.3: the ramp opening overrides the walkway rules
    float gw; const int8_t gr = _l4Gap(s, yaw, gw);
    _gWaitOn = gr == 2;
    if (gr == 2) return;
    if (gr == 1) {                                                  // > 18 deg: jump (realign = ramped stop + full-power pivot)
      const float d = wrap180(gw - _tgt);
      _tgt = wrap180(_tgt + clampf(d, -2.0f, 2.0f));               // v12: always 2 deg per scan, no jump / pivot
      return;
    }
  } else _gWaitOn = false;
  want = wrap180(yaw + clampf(wrap180(want - yaw), -10.0f, 10.0f));
  _tgt = wrap180(_tgt + clampf(wrap180(want - _tgt), -2.0f, 2.0f));
}

// v10.3 RAMP OPENING (campus_10.2 run 4: the rover reached the step line 1.9 m right of the ramp and drove onto the
// stairs - they are below the LiDAR). The ramp is a 2.7-3.1 m opening in a CROSS LINE (step edge / lights / low wall)
// with the KARL facade running on from its left end and the railing from its right end. Walkway frame (the scan turned
// by the heading rel. to _l4Dir, + = right): the nearest y bin (0.25 m) with >= 4 points over >= 2 m of x is the line;
// an opening = x gap 2.2-4.0 m with nothing in front of it, and >= 3 facade points from its left end (or railing points
// from its right end) beyond the line; the LEFTMOST one within +-4 m (the stairs right of the railing look open too).
// Replayed on c102_2/3/4 + campus_9 (0 false openings) and simulated (tools/sim_l4_gap.py: 0 hits in 150 starts).
bool RouteMission::_l4FindGap(const Sensors& s, float rot, float ymin, Gap& g) const {
  float px[Sensors::kLidarPoints], py[Sensors::kLidarPoints]; int n = 0;
  for (int i = 0; i < Sensors::kLidarPoints; i++) {
    const uint16_t cm = s.lidarCm(i);
    if (!cm || cm < 35) continue;
    const float a = (i * 4 + 2 + rot) * DEG_TO_RAD, d = cm / 100.0f, x = d * sinf(a);
    if (fabsf(x) > 7.0f) continue;
    px[n] = x; py[n] = d * cosf(a); n++;
  }
  for (int k = (int)(ymin / 0.25f); k < 40; k++) {
    const float y0 = k * 0.25f;
    float xs[Sensors::kLidarPoints]; int m = 0;
    for (int i = 0; i < n; i++) if (py[i] >= y0 - 0.3f && py[i] <= y0 + 0.3f) {
      const float v = px[i]; int j = m - 1; while (j >= 0 && xs[j] > v) { xs[j + 1] = xs[j]; j--; } xs[j + 1] = v; m++;
    }
    if (m < 4 || xs[m - 1] - xs[0] < 2.0f) continue;
    bool found = false;
    for (int q = 0; q + 1 < m && !found; q++) {                    // left to right: the first valid one is the leftmost
      const float a = xs[q], b = xs[q + 1], w = b - a, cx = 0.5f * (a + b);
      if (w < 2.2f || w > 4.0f || cx > 1.5f || cx < -2.5f) continue;   // v12: the ramp is beside the facade (left); campus_11 took an opening 3 m RIGHT = beyond the parapet
      if (a >= _l4RailOff - 0.3f) continue;                              // v12: starts at / beyond the right railing (parapet) = the steps
      bool nearPt = false; int fac = 0, rail = 0;
      for (int i = 0; i < n; i++) {
        if (px[i] > a + 0.2f && px[i] < b - 0.2f && py[i] > 0.3f && py[i] < y0 - 0.6f) { nearPt = true; break; }
        if (fabsf(px[i] - a) <= 0.5f && py[i] >= y0 + 0.4f && py[i] <= y0 + 8.0f) fac++;
        if (fabsf(px[i] - b) <= 0.5f && py[i] >= y0 + 0.4f && py[i] <= y0 + 5.0f) rail++;
      }
      if (nearPt || (fac < 3 && rail < 3)) continue;
      g.y0 = y0; g.c = cx; g.a = a; g.b = b; found = true;
    }
    return found;                                                  // the nearest line only
  }
  return false;
}

float RouteMission::_l4LineAhead(const Sensors& s, float rot) const {   // nearest cross line 1-10 m (-1: none)
  float px[Sensors::kLidarPoints], py[Sensors::kLidarPoints]; int n = 0;
  for (int i = 0; i < Sensors::kLidarPoints; i++) {
    const uint16_t cm = s.lidarCm(i);
    if (!cm || cm < 35) continue;
    const float a = (i * 4 + 2 + rot) * DEG_TO_RAD, d = cm / 100.0f, x = d * sinf(a);
    if (fabsf(x) > 5.0f) continue;
    px[n] = x; py[n] = d * cosf(a); n++;
  }
  for (int k = 4; k < 40; k++) {
    const float y0 = k * 0.25f; float lo = 99, hi = -99; int m = 0;
    for (int i = 0; i < n; i++) if (py[i] >= y0 - 0.3f && py[i] <= y0 + 0.3f) { lo = fminf(lo, px[i]); hi = fmaxf(hi, px[i]); m++; }
    if (m >= 6 && hi - lo >= 2.0f) return y0;
  }
  return -1;
}

// [v17B] THE RAILING CORRIDOR SEEN FROM FURTHER (campus_16: phase 2 never came; the v12 rule needs the railing ABEAM at
// 0.35-1.5 m). Walkway frame (scan turned by rot = walkway - heading; f = ahead, y = left +), 0.5 m bins of f from -1 to 9 m,
// per bin the nearest point left (y 0.8-4.0 m) and right (y -3.6..-0.3 m). I WALL = a left run of >= 4 bins within +-0.3 m
// of its mean (2 empty bins allowed: 4 deg beams thin out far ahead) over >= 2.5 m (benches / planters: shorter).
// RAILING = the nearest right point beside that run and >= 1 m AHEAD (far ahead the railing is only its end post: 1-2 beams;
// campus14 20.3 m: a kerb 0.3 m right ABEAM + benches 2.2 m left looked like a corridor).
// Corridor = both, 2.3-3.4 m apart (log8 2.8, campus14 2.9 m). Replay of campus_16 / campus14 / campus_10.2 phase 1: first seen
// 21.0 / 23.5 / 23.4 m leg distance, 4-5 m ahead, centre 0.8-1.4 m left, no stray scan (walkway direction +-4 deg tried too).
// cy = corridor centre (left +), f0 = where the I wall run begins, w = width.
bool RouteMission::_l4CorrAhead(const Sensors& s, float rot, float& cy, float& f0, float& w) const {
  const int NB = 20;
  float L[NB], R[NB];
  for (int b = 0; b < NB; b++) { L[b] = 99.0f; R[b] = 99.0f; }
  for (int i = 0; i < Sensors::kLidarPoints; i++) {
    const uint16_t cm = s.lidarCm(i);
    if (!cm || cm < 35) continue;
    const float a = (i * 4 + 2 + rot) * DEG_TO_RAD, d = cm / 100.0f, f = d * cosf(a), y = -d * sinf(a);
    const int b = (int)floorf((f + 1.0f) / 0.5f);
    if (b < 0 || b >= NB) continue;
    if (y >= 0.8f && y <= 4.0f) L[b] = fminf(L[b], y);
    else if (y <= -0.3f && y >= -3.6f) R[b] = fminf(R[b], -y);
  }
  float ml = 0, span = 0; int l0 = 0, l1 = 0;
  for (int st = 0; st < NB; st++) {                              // the longest left run
    if (L[st] > 50.0f) continue;
    float ref = L[st], sum = L[st]; int n = 1, gap = 0, last = st;
    for (int b = st + 1; b < NB; b++) {
      if (L[b] > 50.0f || fabsf(L[b] - ref) > 0.3f) { if (++gap > 2) break; continue; }
      gap = 0; n++; last = b; sum += L[b]; ref = sum / n;
    }
    const float sp = (last - st + 1) * 0.5f;
    if (n >= 4 && sp > span) { span = sp; ml = ref; l0 = st; l1 = last; }
  }
  if (span < 2.5f || l1 < 8) return false;                       // the I wall reaches >= 3 m ahead
  float mr = 99.0f;
  for (int b = max(4, l0 - 1); b <= min(NB - 1, l1 + 1); b++) mr = fminf(mr, R[b]);
  if (mr > 50.0f) return false;
  w = ml + mr;
  if (w < 2.3f || w > 3.4f) return false;
  cy = 0.5f * (ml - mr); f0 = l0 * 0.5f - 1.0f;
  return true;
}

// one 250 ms scan in the walkway phase. 0 = nothing (normal walkway rules), 1 = want set (heading to drive),
// 2 = WAIT (cross line close and the rover not inside the opening, or a line without an opening: someone standing
// in front of it) - the caller stops with the ramps; after 20 s it asks. Opening confirmed = 3 of the last 5 scans
// agree within 0.5 m. Off by > 0.3 m: aim at a point 1 m before its centre (>= 18 deg away = the realign rule stops
// and pivots at full power); <= 0.3 m: the walkway direction; inside it at <= 1.6 m: committed, straight through.
int8_t RouteMission::_l4Gap(const Sensors& s, float yaw, float& want) {
  if (_gCommit) { want = _l4Dir; return 1; }
  const float rot = wrap180(_l4Dir - yaw);
  Gap g; bool got = _l4FindGap(s, rot, _gHave ? 0.8f : 2.5f, g);
  if (!_gHave && got && (_dist < l4GapMinM || _gLineN < 3)) got = false;   // [v17B] campus_16 took an opening at 22.9 m (others 24.4-25.0 m); the step line must be there
  if (got && _gHave && fabsf(g.c - _gConf.c) > 0.6f) got = false;   // v12 tracking gate: campus_11 jumped from +0.4 m to +3.5 m (beyond the parapet) -> 50 deg pivot
  const float yl = _l4LineAhead(s, rot);
  _gLineN = (yl > 0 && yl <= 6.0f) ? (uint8_t)min(_gLineN + 1, 50) : 0;
  if (got) { if (_gN == 5) { for (int i = 0; i < 4; i++) _gBuf[i] = _gBuf[i + 1]; _gN = 4; } _gBuf[_gN++] = g; _gAge = 0; }
  else if (_gAge < 255) _gAge++;
  if (_gAge > 8) { _gN = 0; _gHave = false; }
  if (_gN >= 3) {
    float cs[5]; for (int i = 0; i < _gN; i++) cs[i] = _gBuf[i].c;
    for (int i = 1; i < _gN; i++) { float v = cs[i]; int j = i - 1; while (j >= 0 && cs[j] > v) { cs[j + 1] = cs[j]; j--; } cs[j + 1] = v; }
    const float md = cs[_gN / 2]; int good = 0, last = -1;
    for (int i = 0; i < _gN; i++) if (fabsf(_gBuf[i].c - md) <= 0.5f) { good++; last = i; }
    if (good >= 3) {
      if (!_gHave) { if (_log) _log->event(MissionLog::EV_RAMP_GAP);
        snprintf(_msg, sizeof(_msg), "ramp opening %.1f m ahead, centre %.2f m %s", _gBuf[last].y0, fabsf(_gBuf[last].c), _gBuf[last].c < 0 ? "left" : "right"); }
      _gHave = true; _gConf = _gBuf[last];
    }
  }
  if (!_gHave) return (_gLineN >= 3 && yl <= 2.0f && _dist - _l4PhStart >= 9.0f) ? 2 : 0;   // v10.3: not for the cross line at 6 m (campus_10.3 20.8 m); openings were 11-17 m after the walkway start
  const float half = 0.13f;
  if (_gConf.y0 <= 1.6f) {
    if (!(_gConf.a + 0.35f <= -half && half <= _gConf.b - 0.35f)) return 2;
    _gCommit = true; strlcpy(_msg, "inside the ramp opening - straight on", sizeof(_msg));
    want = _l4Dir; return 1;
  }
  if (fabsf(_gConf.c) <= 0.3f) { want = _l4Dir; return 1; }
  const float left = clampf(atan2f(-_gConf.c, fmaxf(_gConf.y0 - 1.0f, 0.8f)) * RAD_TO_DEG, -12.0f, 15.0f);   // v12: max 25 deg toward the facade, 12 deg to the right; [v17B] 15 (campus_16 swung 114 -> 129)
  want = wrap180(_l4Dir + left);                                    // left = yaw plus
  return 1;
}

// [Arjun] v13 (D5) EDGE ASSIST on leg 4. log8 / campus_9 / campus_10.3: the rover really stood at the interlock edge - LiDAR
// motion 0.01-0.05 m/s while driving, nose up +3..+6.5 deg for many seconds; a push freed it. Campus12 469-536 s: the
// v9 trigger (pitch 3 deg above its 10-20 s MINIMUM; one -6.9 deg spike set the minimum) pushed 7x + 1 backup on the
// sloped plaza (pitch -0.6..-3.6) while the rover was rolling (motion 0.1-0.9 m/s); every push stopped first, settled at 0
// and restarted -> the inner wheel ran backwards (gearbox). Now:
//   STUCK  = driving (outV >= 0.15) AND LiDAR motion known and < 0.06 m/s AND nose up >= 3 deg ABSOLUTE (median of 5
//            samples, 100 ms) AND steady (< 2 deg change in 1 s) AND quiet (nothing near for 10 s, front >= 1.2, l4Ph < 2)
//            - all of it for 3 s
//   PUSH   = no stop before; both wheels climbPow in the normal (v/w) GentleDrive mode = ramp up and ramp back down;
//            1.5 s, ends early when moving again (motion >= 0.10 after 1 s) or front < 1.0
//   at most one push per 10 s; 3 pushes and still stuck -> stand (gentle ramp) 30 s "please help". No backing up.
// Replay tools/replay_edge.py (11 logs): Campus12 6 pushes -> 0, 0 wheel reversals; the 3 real stalls still pushed.
bool RouteMission::_edgeAssist(const Sensors& s, uint32_t now, float& l, float& r, bool& wheels) {
  wheels = false;
  if (now - _pBufMs >= 100) { _pBufMs = now; _pBuf[_pBufI] = s.pitchDeg(); _pBufI = (_pBufI + 1) % 5; }
  float v[5]; for (int i = 0; i < 5; i++) v[i] = _pBuf[i];
  for (int i = 1; i < 5; i++) { const float t = v[i]; int j = i - 1; while (j >= 0 && v[j] > t) { v[j + 1] = v[j]; j--; } v[j + 1] = t; }
  const float p = v[2];
  if (now - _p1Ms >= 1000) { _pStep = fabsf(p - _p1); _p1 = p; _p1Ms = now; }
  const uint32_t t = now - _eaMs;
  auto back = [&]() { _eaPh = 0; _eaHighMs = 0; _ds.start(s.yawNowDeg(), now); _ds.setTarget(_tgt); };
  if (_eaPh == 1) {                                                  // push (GentleDrive ramps in and out)
    if (t >= 1500 || _frontM < 1.0f || (t > 1000 && _motionM >= 0.10f)) { back(); return false; }
    l = r = climbPow; return true;
  }
  if (_eaPh == 9) { l = r = 0; if (t >= 30000) { _eaN = 0; back(); } return true; }   // wait for help (gentle stop)
  const bool quiet = now - _obsNearMs > 10000 && _frontM >= 1.2f && _l4Ph < 2;
  const bool stuck = _outV >= 0.15f && _motionM >= 0.0f && _motionM < 0.06f && p >= 3.0f && p < 15.0f && _pStep < 2.0f;
  if (p < 2.0f) _eaN = 0;                                            // off the edge: count again from 0
  if (stuck && quiet) { if (!_eaHighMs) _eaHighMs = now; } else _eaHighMs = 0;
  if (!_eaHighMs || now - _eaHighMs < 3000 || now - _eaLastMs < 10000) return false;
  _eaMs = _eaLastMs = now;
  if (_eaN >= 3) { _eaPh = 9; strlcpy(_msg, "stuck at an edge - waiting, then retrying in 30 s", sizeof(_msg)); l = r = 0; return true; }
  _eaN++; _eaPh = 1;
  if (_log) _log->event(MissionLog::EV_EDGE_PUSH);
  snprintf(_msg, sizeof(_msg), "edge (pitch %.1f, not moving): climb push %u", p, _eaN);
  l = r = climbPow; return true;
}

// ---------------------------------------------------------------------------------------------------------------
// v12.2 OBSTACLE BYPASS. Rover frame: x ahead, y to the chosen side (side +1 = right, -1 = left).
// Lane: the obstacle's edge on that side = the outermost point 0.2 m .. (front + 0.6 m) ahead, up to 1.0 m sideways;
// the rover's centre must pass 0.55 m outside it (lat). Room = no LiDAR point in a 0.9 m wide lane around lat, from
// 0.3 m behind to (front + 1.6 m) ahead. lat > 1.4 m (a wide thing, a wall) -> no bypass.
bool RouteMission::_avoidLane(const Sensors& s, float side, float& lat) const {
  if (!s.lidarOk()) return false;
  float px[Sensors::kLidarPoints], py[Sensors::kLidarPoints]; int n = 0; float edge = 0;
  for (int i = 0; i < Sensors::kLidarPoints; i++) {
    const uint16_t cm = s.lidarCm(i);
    if (!cm) continue;
    const float a = (i * 4 + 2) * DEG_TO_RAD, d = cm / 100.0f;
    px[n] = d * cosf(a); py[n] = d * sinf(a) * side;
    if (px[n] > 0.2f && px[n] < _frontM + 0.6f && py[n] > -0.4f && py[n] < 1.0f) edge = fmaxf(edge, py[n]);
    n++;
  }
  lat = edge + 0.55f;
  if (lat > 1.4f) return false;
  for (int i = 0; i < n; i++)
    if (px[i] > -0.3f && px[i] < _frontM + 1.6f && py[i] > lat - 0.45f && py[i] < lat + 0.45f) return false;
  return true;
}

// From HOLD (the obstacle stood still for avoidS seconds). Only on leg 1 before the turn-search zone (the sideways move
// would disturb the turn-structure grid) and on the open sea before its end zone; not within 15 s of the last bypass.
// Pivot angle: steep enough to gain lat before the obstacle (35-75 deg); roll = lat / sin(angle); then pivot back and
// drive past: what is left to the obstacle + 0.9 m.
bool RouteMission::_avoidStart(const Sensors& s, uint32_t now) {
  float lo, hi; _structWin(lo, hi);
  // [Arjun] v13: open sea only inside the keep-out window (no setts within reach); leg 1 unchanged (the B pillar row limits lat)
  const bool legOk = (_prev == L1_FOLLOW && _dist < lo - 6.0f) ||
                     (_prev == L2_GO && _dist2 >= avLoM && _dist2 <= fminf(avHiM, 0.85f * leg2ExpM));
  if (!legOk || _frontM < 0.25f || _frontM > 1.3f || (_avEndMs && now - _avEndMs < 15000)) return false;
  float side = _prev == L2_GO ? -1.0f : 1.0f, lat;
  bool ok = _avoidLane(s, side, lat);
  // [Ghanshyam] v12.4 (log mis_001: the person stood 0.13-0.40 m LEFT of the centre and the fixed left bypass needed 0.92 m; right: 0.55 m):
  // open sea with the row / building reference in view (its distance control brings the rover back from either side):
  // the right side is taken when it is free and at least 0.1 m shorter
  if (_prev == L2_GO && (_refType == 4 || _refType == 5)) {
    float latR;
    if (_avoidLane(s, 1.0f, latR) && (!ok || latR < lat - 0.1f)) { ok = true; side = 1.0f; lat = latR; }
  }
  if (!ok) return false;
  _avAng = clampf(atan2f(lat, fmaxf(_frontM - 0.35f, 0.1f)) * RAD_TO_DEG, 35.0f, 75.0f);
  _avD = _frontM; _avTry = 0;                                        // v12.3: roll and pass lengths come from the angle the pivot reaches
  _avSide = side; _avLat = lat; _avHead = _tgt; _avBack = _prev; _avPh = 0; _avAbort = false;
  if (_log) _log->event(MissionLog::EV_AVOID);
  snprintf(_msg, sizeof(_msg), "still blocked after %.0f s - going around on the %s (%.2f m sideways)", avoidS, side > 0 ? "right" : "left", lat);
  Serial.printf("[mission] bypass: %s\n", _msg);
  _turnNo = 11; _turnTries = 0; _startTurn(s, wrap180(_avHead - side * _avAng));   // right = yaw minus
  return true;
}

// [Ghanshyam] v12.4: the obstacle as the LiDAR sees it NOW, in the frame of the old heading (x ahead, y towards the bypass side):
// every point from 1.2 m behind to (its first distance + 0.6 m) ahead and from 1.5 m on the obstacle's side to the inner edge
// of the lane that was free at the start. clear = sideways gap between the rover's centre line and the nearest of them
// (negative: it still reaches across the centre line), ahead = its foremost point (negative: behind the rover).
// false = no point there. Replayed on log mis_001 (tools/replay_see.py): -0.40 m at rest, +0.10 m where v12.3 ended its roll.
bool RouteMission::_avoidSee(const Sensors& s, float& clear, float& ahead) const {
  if (!s.lidarOk()) return false;
  const float rel = wrap180(s.yawDeg() - _avHead), yMax = _avLat - 0.45f;
  float my = -9.0f, mx = -9.0f; bool seen = false;
  for (int i = 0; i < Sensors::kLidarPoints; i++) {
    const uint16_t cm = s.lidarCm(i);
    if (!cm) continue;
    const float a = (i * 4 + 2 - rel) * DEG_TO_RAD, d = cm / 100.0f, x = d * cosf(a), y = d * sinf(a) * _avSide;
    if (x < -1.2f || x > _avD + 0.6f || y < -1.5f || y > yMax) continue;
    seen = true; my = fmaxf(my, y); mx = fmaxf(mx, x);
  }
  clear = -my; ahead = mx;
  return seen;
}

// State AVOID, entered after each pivot (turn no. 11).
// v12.3 (log mis_003: the open-sea pivot turned 75 deg in 1 s, coasted 25 deg too far, and after the one correction
// stood 15 deg short; v12.2 then rolled towards the PLANNED heading and the 12 deg failsafe stopped it after 2 s, twice):
//   pivot out done -> the angle really reached decides: 25-100 deg = roll on THAT heading, length = lat / sin(angle);
//                     outside that: one more pivot, then give up
//   phase 1          roll the diagonal (0.18, heading hold on the reached heading)
//   pivot back done -> more than 10 deg off the old heading: pivot again (max 3 times)
//   phase 3          drive past; the target starts at the reached heading and moves to the old one by 2 deg per scan
// Something within holdM: stand; after 8 s give up (pivot back, then HOLD).
// End: back to the leg it came from. Leg 1: the wall is now lat further away (the wall follower closes in again).
// Open sea without a row / building reference: the start shift (10 deg right) takes the same lat back.
void RouteMission::_avoid(const Sensors& s, uint32_t now, float& l, float& r) {
  const float yaw = s.yawNowDeg();
  float& dist = _leg == 2 ? _dist2 : _dist;
  l = r = 0;
  auto finish = [&](bool ok) {
    _avEndMs = now;
    if (_log) _log->event(MissionLog::EV_AVOID_END);
    _ds.start(yaw, now); _ds.setTarget(_tgt); _rlMs = now;
    if (!ok) { strlcpy(_msg, "could not get around it - waiting", sizeof(_msg)); _prev = _avBack; _go(HOLD); return; }
    if (_avBack == L1_FOLLOW && _wallOk) { _wall.distM += _avLat; _wallGoodMs = now; }
    if (_avBack == L2_GO && _avSide < 0 && _refType != 4 && _refType != 5) _shiftEndM = _dist2 + _avLat / sinf(10.0f * DEG_TO_RAD);
    strlcpy(_msg, "past the obstacle - back to the route", sizeof(_msg));
    Serial.printf("[mission] bypass: %s\n", _msg);
    _go(_avBack);
  };
  auto pivot = [&](float tgt) { _turnNo = 11; _turnTries = 0; _startTurn(s, tgt); };
  auto turnBack = [&]() { _avPh = 2; _avTry = 0; pivot(_avHead); };
  if (_avPh == 0) {                                                 // pivot out finished: which angle did it reach?
    const float a = -_avSide * wrap180(yaw - _avHead);              // deg towards the chosen side
    // [Arjun] v13 (D5 review 5): floor max(25, planned - 15): at 25-35 deg the diagonal passes only 0.12-0.28 m from the obstacle edge
    if (a < fmaxf(25.0f, _avAng - 15.0f) || a > 100.0f) {
      if (_avTry++ < 1) pivot(wrap180(_avHead - _avSide * _avAng)); else { _avAbort = true; turnBack(); }
      return;
    }
    _avAng = a; _avRoll = _avLat / sinf(a * DEG_TO_RAD);
    _avPass = fmaxf(_avD - _avRoll * cosf(a * DEG_TO_RAD), 0.0f) + 0.9f;
    _avPh = 1; _avFrom = dist; _avBlkMs = 0; _avTgt = yaw; _avScanMs = 0; _avLost = 0; _ds.start(yaw, now);
    return;
  }
  if (_avPh == 2) {                                                 // pivot back finished
    if (fabsf(wrap180(_avHead - yaw)) > 10.0f && _avTry++ < 3) { pivot(_avHead); return; }
    if (_avAbort) { finish(false); return; }
    _avPh = 3; _avFrom = dist; _avBlkMs = 0; _avTgt = yaw; _avScanMs = 0; _avLost = 0; _ds.start(yaw, now);
    return;
  }
  const float gone = dist - _avFrom;
  auto endRoll = [&]() { dist -= gone * (1.0f - cosf(_avAng * DEG_TO_RAD)); turnBack(); };   // only the forward part counts as leg distance
  // [Ghanshyam] v12.4 (log mis_001 of 16 Nov: 1.11 m counted from the wheel commands were 0.63 m on the ground, so the rover passed 0.15 m
  // from the person's leg): the LiDAR measures the obstacle itself, 4 times per second (_avoidSee).
  //   phase 1 rolls until the gap to it is 0.5 m; phase 3 drives until it is 0.45 m behind the rover.
  //   The counted distance is only the fallback (obstacle not seen for 3 scans) and the limit (2 x the planned length;
  //   reached in phase 1 with a gap below 0.3 m: give up).
  //   phase 3 target: the old heading, but 8 deg away from the obstacle while the gap is below 0.4 m.
  if (now - _avScanMs >= 250) {
    _avScanMs = now;
    _avSeen = _avoidSee(s, _avClear, _avAheadM);
    if (_avSeen) _avLost = 0; else if (_avLost < 255) _avLost++;
    if (_avPh == 3) {
      const float goal = (_avSeen && _avClear < 0.4f) ? wrap180(_avHead - _avSide * 8.0f) : _avHead;
      _avTgt = wrap180(_avTgt + clampf(wrap180(goal - _avTgt), -2.0f, 2.0f));
    }
  }
  const float lim = _avPh == 1 ? _avRoll : _avPass;
  if (_avPh == 1) {
    if ((_avSeen && _avClear >= 0.5f) || (_avLost >= 3 && gone >= 1.5f * lim)) { endRoll(); return; }
    if (gone >= 2.0f * lim) { if (_avSeen && _avClear < 0.3f) _avAbort = true; endRoll(); return; }
  } else if ((_avSeen && _avAheadM < -0.45f) || (_avLost >= 3 && gone >= lim) || gone >= 2.0f * lim) { finish(true); return; }
  if (_frontM < holdM) {
    if (!_avBlkMs) _avBlkMs = now;
    if (now - _avBlkMs > 8000) { if (_avPh == 1) { _avAbort = true; endRoll(); } else finish(false); }
    return;
  }
  _avBlkMs = 0;
  _ds.setTarget(_avTgt);
  if (_ds.update(s.imuOk(), yaw, 0.18f, now, l, r) == DriveStraight::FAIL) {
    if (_log) _log->event(MissionLog::EV_FAILSAFE);
    l = r = 0; finish(false);
  }
}

// [v21 C1] all wheels drive: a moving command keeps both wheels in the same direction, the inner one >= WHEEL_MIN and
// |l - r| <= WHEEL_DIFF * max(|l|, |r|). A standstill (both 0) stays. Opposite wheels (pivot) -> the tightest arc in the
// direction of the stronger wheel (forward on a tie; stop if that is forward into something < 0.35 m).
void RouteMission::_wheelRule(float& l, float& r) const {
  const float al = fabsf(l), ar = fabsf(r), m = fmaxf(al, ar);
  if (m < 0.005f) { l = r = 0; return; }
  float sg = (l + r) > 0.005f ? 1.0f : (l + r) < -0.005f ? -1.0f : (al >= ar ? (l >= 0 ? 1.0f : -1.0f) : (r >= 0 ? 1.0f : -1.0f));
  if (l * r < 0 && fabsf(l + r) <= 0.005f) sg = 1.0f;
  if (sg > 0 && l * r < 0 && _frontM < 0.35f) { l = r = 0; return; }
  if (m < WHEEL_MIN) { l = r = sg * m; return; }        // creeping: both the same (no split below the floor)
  const float o = m, in = fmaxf(WHEEL_MIN, (1.0f - WHEEL_DIFF) * o);
  float lo = sg * l, ro = sg * r;                       // magnitudes in the drive direction (a wheel against it -> 0 -> floor)
  lo = fminf(o, fmaxf(in, lo)); ro = fminf(o, fmaxf(in, ro));
  l = sg * lo; r = sg * ro;
}

void RouteMission::_finishRoute(const char* why) {
  if (autoRecover && _parkedAtH) {
    _parkedAtH = false;
    if (_log) { _log->event(MissionLog::EV_DONE); _log->stop(); }
    strlcpy(_msg, "MISSION COMPLETE - parked at H", sizeof(_msg));
    _go(FINISHED);
    return;
  }
  if (autoRecover && _lastSensors && _arTry(AR_ROUTE_END, "landmark route needs recovery", *_lastSensors, millis())) return;
  if (_log) _log->event(MissionLog::EV_WALL_END);
  strlcpy(_msg, why, sizeof(_msg));
  Serial.printf("[mission] END: %s\n", why);
  _ask(END_ASK, why);
}

void RouteMission::noteOutput(float l, float r, float dt) {
  _outL = l; _outR = r; _outV = 0.5f * (l + r);
#if V25_US_FWD_GATE
  if (_v25Gap < 9.0f && dt > 0 && dt < 0.2f) { _v25Gap -= _outV * 1.03f * dt; if (_v25Gap > 1.0f || _st == MANUAL) _v25Gap = 9.9f; }
#endif
  const bool odomConfirmed = (!_a1OdoGate || _a1MotionOk) && (!_hpOdoGate || _hpMotionOk); // [v21 TASK A] no command-only distance during stalled creep
  if (a1Pole && odomConfirmed && dt > 0 && dt < 0.2f) {                          // [v20_A1] world odometry: forward, reverse, manual
    const float d = (_a1HostV > -9.0f ? _a1HostV : _outV) * 1.03f * dt, h = _prevYaw * DEG_TO_RAD;
    _a1X += d * cosf(h); _a1Y += d * sinf(h);
  }
  if ((fabsf(l) > 0.02f || fabsf(r) > 0.02f) && dt > 0 && dt < 0.2f) {
    _mvT += dt;                                                                    // driving time (gyro drift clock)
    if (headAnchor && _st == L2_GO && _drift1.measured()) _base = wrap180(_base + _drift1.rate() * dt);   // [Arjun] v13 heading anchor
  }
  // [Arjun] v13 (D5 review 2): travel during a bypass pivot is not leg distance (Campus12 137-151 s: +2.4 m on leg 2)
#if V24_SIGNED_ODO   // [v24] reverse turn pieces in Open Sea give distance back (sim seed 4: back/forward pieces counted 50 m after 27 m)
  if (_leg == 2 && _outV < 0 && odomConfirmed && dt > 0 && dt < 0.2f) _dist2 = fmaxf(0.0f, _dist2 + _outV * 1.03f * dt * cosf(wrap180(_prevYaw - _base) * DEG_TO_RAD));
#endif
  if (_outV > 0 && odomConfirmed && dt > 0 && dt < 0.2f && !(_st == T1_TURN && _turnNo == 11 && _tk != TK_SHIFT)) {
    const float d = _outV * 1.03f * dt;
#if V24_SIGNED_ODO
    if (_leg == 2) _dist2 += _st == L2_GO ? d * cosf(wrap180(_prevYaw - _base) * DEG_TO_RAD) : d; else _dist += d;   // [v24] along the path only
#else
    if (_leg == 2) _dist2 += d; else _dist += d;
#endif
    if (_st == T1_TURN && (_tk == TK_SHIFT || _tk == TK_BLEND || _tk == TK_CURVE)) _tShiftD += d;
    if (_st == T1_TURN && _turnNo == 3) _t3Fx += d * cosf(wrap180(_t3YawNow - _t3Yaw0) * DEG_TO_RAD);   // [v20 A4 r2]
  }
  if (_outV < 0 && dt > 0 && dt < 0.2f && _st == T1_TURN && _turnNo == 3) _t3Fx += _outV * 1.03f * dt * cosf(wrap180(_t3YawNow - _t3Yaw0) * DEG_TO_RAD);   // [v20 A4 r2] reversing takes it back
  if (_outV < 0 && dt > 0 && dt < 0.2f && _st == T1_TURN && (_tk == TK_SHIFT || _tk == TK_BLEND || _tk == TK_CURVE)) _tShiftD += -_outV * 1.03f * dt;   // v10.3 backwards shift
#ifndef T1_NETDIST
#define T1_NETDIST 1
#endif
  // [v16.1] a reverse piece of a car-like turn takes its travel back off the leg distance (it was only ever added: T1 seed 4
  // made 8 heading realigns on leg 1 = +3.9 m of phantom distance -> T1 turned 2.7 m early, into the cobbles)
  if (T1_NETDIST && _leg == 1 && _outV < 0 && dt > 0 && dt < 0.2f && _st == T1_TURN && _tk == TK_CURVE && _turnNo == 9) _dist = fmaxf(0.0f, _dist + _outV * 1.03f * dt);   // leg 1 realigns only (the T1 distance)
  _a1OdoGate = false;
  _hpOdoGate = false;
}

void RouteMission::update(const Sensors& s, RoverLink& rover, float padL, float padR, bool padActive,
                          float& l, float& r, bool& emergency, bool& wheels) {
  const uint32_t now = millis();
  _lastSensors = &s;
  const float dt = _lastMs ? (now - _lastMs) / 1000.0f : 0; _lastMs = now;
  const float yaw = s.yawNowDeg();
  wheels = false;
  const bool climb = now - _climbReqMs < 300;           // v8: climb button held (page repeats it every 150 ms)
  if (climb) padActive = true;
  if (s.imuOk() && dt > 0 && dt < 0.2f) { const float d = wrap180(yaw - _prevYaw); if (fabsf(d) < 30) _rate += (d / dt - _rate) * (dt / (0.15f + dt)); }
  _prevYaw = yaw;
  _frontM = _front(s);
#if V25_LIFT_LOCK
  // [v25] LIFT LOCK (Campus 24, 554 s): the rover stood (HOLD, wheels 0) and the operator lifted it: vibration peak 0.4 -> 2.8-4.3 m/s^2,
  // pitch only -4 deg, so the tilt pause did not fire and the rover drove on by itself after being put down. Standing still for
  // >= 1 s + 2 vibration windows (250 ms each) above 1.8 m/s^2 = lifted / handled -> PAUSED ("tilt" cause = no auto resume);
  // only the page Resume continues. Lifting while driving is the existing tilt pause (305 s: roll -17.5).
  if (_st != PAUSED && _st != MANUAL && _st != IDLE && _st != DONE && _st != FINISHED) {
    if (fabsf(_outL) > 0.02f || fabsf(_outR) > 0.02f) _liftStillMs = now;
    if (s.vibSeq() != _liftSeq) {
      _liftSeq = s.vibSeq();
      _liftN = (now - _liftStillMs >= 1000 && s.vibLast() > 1.8f) ? _liftN + 1 : 0;
      if (_liftN >= 2) { _liftN = 0; if (_log) _log->event(MissionLog::EV_HOLD); _pause("tilt: LIFTED - put it down, then press Resume"); }
    }
  } else { _liftN = 0; _liftStillMs = now; }
#endif
  // v10 (campus_9 collision): raw nearest LiDAR return ahead (+-16 deg) and how a held obstacle leaves. Below 0.35 m
  // the LiDAR returns nothing (minMm) - an obstacle that VANISHES from < 0.45 m has not left, it is too close to see.
  {
    float raw = 9.9f; _frontFar = 0;
    for (int k = -4; k < 4; k++) {
      const uint16_t cm = s.lidarCm((uint8_t)((k + Sensors::kLidarPoints) % Sensors::kLidarPoints));
      if (!cm) continue;
      raw = fminf(raw, cm / 100.0f);
      if (cm > 100) _frontFar++;
    }
    if (_frontM < 1.2f) _obsNearMs = now;
    if (_st == HOLD) {
      if (raw < 0.6f) { _hLastNear = raw; _hReceded = false; }
      else if (_hLastNear < 0.6f && raw < 1.6f && raw > _hLastNear + 0.3f) _hReceded = true;   // seen walking away
    }
  }
  // LEVEL check for the end wall: pitch against its own 3 s average (a constant slope is fine, a bump is not)
  if (s.imuOk() && dt > 0 && dt < 0.2f) {
    _pitchLp += (s.pitchDeg() - _pitchLp) * (dt / (3.0f + dt));
    if (fabsf(s.pitchDeg() - _pitchLp) > 2.0f) _levelMs = now;
  }
  const bool level = now - _levelMs >= 1000;
  _motion(s, now);

  // ---- commands from the page
  const uint8_t c = _cmd; _cmd = C_NONE;
  if (c == C_STOP || c == C_FINISH || c == C_MANUAL) _soOn = false;     // v10.3: cancels the start orient
  // [v18.1] campus17: START after Finish (state DONE) did nothing. DONE -> IDLE first (the orient only runs in IDLE);
  // a 2nd START while the orient runs is answered (was: "no wall on the LEFT"); START while a mission runs is refused with a message.
  bool startEat = false;
  if (c == C_START && _soOn) { strlcpy(_msg, "orient running... (STOP cancels)", sizeof(_msg)); startEat = true; }
  else if (c == C_START && (_st == DONE || _st == FINISHED)) _st = IDLE;
  else if (c == C_START && _st != IDLE) { strlcpy(_msg, "Not started: mission running - press STOP or Finish first", sizeof(_msg)); startEat = true; }
  if (_soOn) _startOrient(s, now);
  if (c == C_START && !startEat && _st == IDLE) {
    _leg = 1;   // [v23.2] start orient + leg 1 drive like v20 (was: leg of the previous run until the wall was found)
    const bool soPassNow = _soPass; _soPass = false;
    WallFit w = WallFit::measure(s, true, nullptr);
#ifndef T1_GAPSTART
#define T1_GAPSTART 1
#endif
    if (T1_GAPSTART && (!w.ok || fabsf(w.angleDeg) > 20)) {             // [v16.1] placed at the B gap edge: the B wall is only BEHIND-left,
      float b = 0, d = 0;                                               // the +-20 deg left fit sees the empty gap. The longest wall line
      if (_wallLine(s, b, d, (SO_WALL6 && soPassNow) ? 600 : 400) && fabsf(wrap180(b + 90.0f)) <= 20.0f && d >= 0.3f && d <= ((SO_WALL6 && soPassNow) ? 6.0f : 2.5f)) {   // [v20 A4] after the orient found a wall up to 6 m away: start on it (leg 1 closes in)   // on the LEFT within 20 deg = the B wall
        w.ok = true; w.distM = d; w.angleDeg = -wrap180(b + 90.0f); w.rmsM = 0; w.points = 8;
      }
    }
    if (!rover.connected()) strlcpy(_msg, "Not started: rover not connected", sizeof(_msg));
    else if (!s.imuOk() || !s.lidarOk()) strlcpy(_msg, "Not started: IMU / LiDAR not ready", sizeof(_msg));
    else if (!w.ok || fabsf(w.angleDeg) > 20 || (_frontM < (T1_GAPSTART ? 0.6f : 1.0f) && !soPassNow)) {   // [v16] campus15: a wall right ahead = not lined up; [v16b] unless the orient just found the longest wall on the left (else orient -> start -> orient loops forever)
      if (startShift && !_soOn) {                                       // v10.3: not parallel on the left -> find the wall and turn
        _soOn = true; _soN = 0; _soRound = 0; _soFar = false; _soT0 = _soMs = now;
        if (_log && !_log->active()) _log->start();                     // the log records the orient too
        strlcpy(_msg, "start: looking for the B wall (standing still)", sizeof(_msg));
      } else strlcpy(_msg, "Not started: no wall on the LEFT (place the rover parallel to the B wall)", sizeof(_msg));
    } else {
      _dSet = clampf(w.distM, 0.8f, 1.6f);                              // v10.3: leg 1 wall distance 0.8-1.6 m (all 11 good starts: 0.98-1.59 m = unchanged; placed further away it closes in)
      _wallDir = wrap180(s.yawDeg() + w.angleDeg); _wall = w; _wallOk = true; _wyN = _wyI = 0;
      _tgt = _wallDir; _dist = _dist2 = 0; _leg = 1; _escN = 0; _poleUsed = false; _ihAsk = false; _poleMs = 0; _aStep = 0; _poleFound = false; _pcN = 0; _pdWallMs = 0; _a1Reset(); _arReset(); _pePh = _peN = 0; _peRefMs = _peNearMs = 0; _odX = _odY = 0; _odD = _dist; _ihTurnOn = false;   /* [v16.1] */ _pillarsN = 0; _pillarNear = false; _lastPillarM = -9; _rightOpenFrom = -1;
      _crabEst = 0; _crabN = 0; _cN = _cI = 0; _nextCrabM = 0; _askAt = turnAtM; _pitch0 = s.pitchDeg(); _pitchLp = s.pitchDeg(); _boost = 0; _tpTurn = _aimOn = false; _tpClear = 0; _tpEN = 0; _structReset();
      _wallGoodMs = now; _acqN = _jumpN = 0; _dSetPending = false; _rlMs = 0;
      _drift1.reset(); _t1At = _t1Skip = -1; _t1Back = 0;   // [v14.1]
      _ds.start(yaw, now); _ds.setTarget(_tgt);
      if (_log) { if (!_log->active()) _log->start(); _log->event(MissionLog::EV_START); }
      if (_timedMs && now - _timedMs < 90000 && _log) _log->event(MissionLog::EV_TIMER);   // [Ghanshyam] v12.5: this start came from the timer (start orient: up to 60 s)
      _timedMs = 0;
      snprintf(_msg, sizeof(_msg), "started: left wall at %.2f m, turn right after %.1f m", _dSet, _askAt);
      _go(L1_FOLLOW);
    }
  } else if (c == C_STOP && active() && _st != PAUSED) {
    _pause("STOP pressed");
  } else if (c == C_RECORD) {
    // v8: "record a manual drive" (leg 4 along the interlock): log on + event, manual mode - you drive, it records
    if (_st != MANUAL) { _prev = (_st == PAUSED) ? _prev : _st; if (_st == IDLE || _st == DONE) _prev = IDLE; }
    if (_log) { if (!_log->active()) _log->start(); _log->event(MissionLog::EV_RECORD); }
    strlcpy(_msg, "RECORDING your manual drive - drive along the interlock, then Finish", sizeof(_msg));
    _go(MANUAL);
  } else if (c == C_MANUAL) {
    if (_st != MANUAL) { _prev = (_st == PAUSED) ? _prev : _st; if (_st == IDLE || _st == DONE) { _prev = IDLE; if (_log) _log->start(); } }
    if (_log) _log->event(MissionLog::EV_MANUAL_ON);
    strlcpy(_msg, "manual driving - everything is logged", sizeof(_msg));
    _go(MANUAL);
  } else if (c == C_RESUME && _st == MANUAL && _leg == 0) {
    // campus4: "Resume" after manual driving BEFORE Start ran leg 1 without its start-up (wall distance, B
    // direction, drift reset). Not started yet -> back to ready.
    if (_log) _log->event(MissionLog::EV_MANUAL_OFF);
    strlcpy(_msg, "not started yet - place the rover and press Start mission", sizeof(_msg));
    _go(IDLE);
  } else if (c == C_RESUME && (_st == PAUSED || _st == MANUAL)) {
    if (_log) _log->event(_st == MANUAL ? MissionLog::EV_MANUAL_OFF : MissionLog::EV_RESUME);
    uint8_t back = (_prev == HOLD || _prev == PAUSED || _prev == MANUAL || _prev == IDLE)
                   ? (uint8_t)(_leg == 4 ? L4_FOLLOW : (_leg == 3 ? L3_FOLLOW : (_leg == 2 ? L2_GO : L1_FOLLOW))) : _prev;
    if (back == AVOID) back = _avBack;                               // v12.2: stopped / taken over in a bypass -> back to its leg
    if (_st == MANUAL && back == L2_GO) { _base = yaw; _tgt = yaw; _refKind = 0; _refN = _refI = 0; _frontSeen = false; _latOff = 0; _seaEi = 0; _shiftOff = 0; _shiftEndM = 0; }
    if (_st == MANUAL && (back == L1_FOLLOW || back == L3_FOLLOW || back == L4_FOLLOW)) { _tgt = yaw; _wallScanMs = 0; }
    _msg[0] = 0;
    if (back == L2_ALIGN) { _apOn = false; _base = _turnTgt; _startLeg2(s); }   // after a pause / take-over: straight on
    else if (back == L1_FOLLOW || back == L2_GO || back == L3_FOLLOW || back == L4_FOLLOW) { _ds.start(yaw, now); _ds.setTarget(_tgt); _rlMs = now; _go(back); }
    else if (back == T1_TURN || back == T1_SETTLE) {
      // the operator may have turned it (partly) by hand: finish the remaining part, or go on if it is done
      if (fabsf(wrap180(_turnTgt - yaw)) <= 6.0f) _afterTurn(s);
      else { _turnTries = 0; _startTurn(s, _turnTgt); }
    } else _go(back);
  } else if (c == C_TURN && (_st == T1_ASK || _st == L1_FOLLOW)) {
    if (_log) _log->event(MissionLog::EV_OP_TURN);
    _tpTurn = false; _turnNo = 1; _turnTries = 0; _startTurn(s, wrap180(_wallDir - 90.0f));   // v5 target: B wall - 90 (last good wall direction)
  } else if (c == C_ON1M && (_st == T1_ASK || _st == L1_FOLLOW)) {
    if (_log) _log->event(MissionLog::EV_OP_ON1M);
    _askAt = fmaxf(_askAt, _dist) + 1.0f;
    snprintf(_msg, sizeof(_msg), "turn moved to %.1f m", _askAt);
    if (_st == T1_ASK) { _ds.start(yaw, now); _ds.setTarget(_tgt); _go(L1_FOLLOW); }
  } else if (c == C_L2HERE && (_st == MANUAL || _st == PAUSED || _st == T1_ASK || _st == IDLE || _st == DONE)) {
    if ((_st == IDLE || _st == DONE) && _log) _log->start();
    if (_dist < 2.0f) _pitch0 = s.pitchDeg();
    _base = yaw;
    if (startShift) { _apBase = yaw; _apLate = 0; _tpTurn = false; _beginStartPose(s, true); _apBase = yaw; }   // v10.3: any position, any heading
    else _startLeg2(s);
  }
#if CAS_FULL_DASH
  else if (c == C_IHGO && _leg == 4 && !_poleUsed && (_st == HOLD || _st == MANUAL || _st == PAUSED || _st == END_ASK)) {
    // [v16.1] operator: "Continue I -> H" (pop-up at Block I, or from manual/paused near the pole)
    _ihAsk = false; _poleUsed = true; _poleMs = 0; _poleRoute(s, now);
  } else if (c == C_L4LOOK && _leg == 4 && _l4Lq && _st == END_ASK) {
    // [v17B] "Block I ramp not found" -> Yes: slowly on, I wall on the left (doors / glass gaps: hold the direction), pole check on
    _l4Lq = false; _l4Look = true; _corrAheadOn = false; _gWaitOn = false; _gWaitMs = 0;
    if (_l4Ph < 2) { _l4Ph = 2; _l4PhStart = _dist; _railDir = _l4Dir; _railOk = false; }
    _tgt = _railDir; _ds.start(yaw, now); _ds.setTarget(_tgt); _rlMs = now;
    strlcpy(_msg, "looking for the I wall / doors / pole - slow, wall on the left", sizeof(_msg));
    _go(L4_FOLLOW);
  } else if (c == C_KHERE && (_st == MANUAL || _st == PAUSED || _st == IDLE || _st == DONE || _st == END_ASK)) {
    // [Ghanshyam] v12.7 "Start along Building K HERE": the rover stands beside the steps, facing along Building K (phase 5 from here)
    if ((_st == IDLE || _st == DONE) && _log) _log->start();
    _pitch0 = s.pitchDeg(); _turnTgt = yaw; _startLeg4(s); _xStart(5, yaw); _khere = true; _aStep = 2;   // [v17C] arming from 1 m
    strlcpy(_msg, "started here: along Building K to the wall ahead", sizeof(_msg));
  }
#endif
  if (c == C_FINISH && _st != IDLE) {
#if AUTO_RECOVER
    // [v23.2] Finish (= save the log, stop) works like v20 on legs 1-2 and whenever the rover stands (paused / manual / asking);
    // only an autonomous run on legs 3-4 keeps it locked until PARKED at H
    if (_st != DONE && _st != FINISHED && v23Drive() && _st != PAUSED && _st != MANUAL && _st != END_ASK && _st != T1_ASK) { strlcpy(_msg, "Finish is available after PARKED at H (or press STOP first)", sizeof(_msg)); }
    else if (_st != DONE && _st != FINISHED) {
      if (_log) { _log->event(MissionLog::EV_DONE); _log->stop(); }
      strlcpy(_msg, "finished - log saved", sizeof(_msg));
      _go(DONE);
    }
#else
    if (_log) { _log->event(MissionLog::EV_DONE); _log->stop(); }
    strlcpy(_msg, "finished - log saved", sizeof(_msg));
    _go(DONE);
#endif
  }

  if (_spdEv) {                                       // v9: speed override pressed on the page
    _spdEv = false;
    if (_log) _log->event(MissionLog::EV_SPEED);
    snprintf(_msg, sizeof(_msg), "speed override %+.2f -> forward speed %.2f", speedAdj, _cruise());
  }

  // ---- safety in every moving state
  const bool moving = _st == L1_FOLLOW || _st == T1_TURN || _st == T1_SETTLE || _st == L2_ALIGN || _st == L2_GO || _st == L3_FOLLOW ||
                      _st == L4_FOLLOW || _st == AVOID || (_st == RECOVER && _arPh != 9);   // [v21_C9] RECOVER drives (STUCK = being lifted: no tilt stop)
  if (moving) {
    if (padActive) { _prev = _st; if (_log) _log->event(MissionLog::EV_MANUAL_ON); strlcpy(_msg, "you took over - manual (logging)", sizeof(_msg)); _go(MANUAL); }
    // v8: no phone heartbeat any more (you only need the phone for STOP / manual). Rover link lost: stand still and
    // go on by itself when it is back. Only STOP and a real tilt need Resume.
    else if (s.imuOk() && (fabsf(s.rollDeg()) > 15 || fabsf(s.pitchDeg() - _pitch0) > 18)) { emergency = true; _pause("tilt"); }
  }
  // [v20 A3] IMU rate/angle guards + LiDAR tipping cue in EVERY driving state (also HOLD and I->H, log2 857 s was in HOLD)
  if (safeOn) {
    const bool drv = moving || _st == HOLD || _st == IH;
    const char* why = _safety(s, now, drv);
    if (why && drv && !padActive) { emergency = true; _pause(why); }
  } else { _sfSlow = false; _sfTip = false; }
  // [v21 C5] US_BLIND (Prakash v4 SafetyGuard): something below / inside the LiDAR blind zone right at the bumper.
  // Field logs campus 2-19 (29 logs): front < 20 cm runs while driving forward are at most 2 records (500 ms) long -> 800 ms hold.
  if (US_BLIND_ON && v23Drive()) {   // [v23.3] before the I pole = v20 (no US_BLIND)
    const int uf = s.usCm(0);
    const bool fwd = (_st == L1_FOLLOW || _st == T1_TURN || _st == L2_GO || _st == L3_FOLLOW || _st == L4_FOLLOW || _st == AVOID || _st == IH) &&
                     _outL + _outR > 0.02f && !padActive;
    if (!(fwd && uf > 2 && uf < 20)) _ubMs = 0; else if (!_ubMs) _ubMs = now ? now : 1;   // NOT now|1u: that is now+1 for an even now -> now-_ubMs wraps and fires at once (bug also latent in Prakash v4)
    if (_ubMs && now - _ubMs >= 800) { _ubMs = 0; emergency = true; _pause("US_BLIND: front ultrasonic < 20 cm for 0.8 s - check, Resume"); }
  }

#if AR_TILT_RESUME   // [v21_C9] compile switch (default 0: not built)
  if (arTiltResume && _st == PAUSED && !strncmp(_msg, "tilt", 4) && _arTiltN < 2 && s.imuOk()) {   // [v21_C9] tilt stop: auto-resume
    const bool lv = fabsf(s.rollDeg()) < 4.0f && fabsf(s.pitchDeg() - _pitch0) < 4.0f && fabsf(_rate) < 2.0f;   // level + still
    if (!lv || !_arTiltMs) _arTiltMs = now ? now : 1;
    if (lv && now - _arTiltMs >= 5000 && now - _stMs >= 5000) { _arTiltN++; _arTiltMs = 0; if (_log) _log->event(MissionLog::EV_AR_TILT); _cmd = C_RESUME; }
  }
#endif
#ifdef US_BLIND_ON   // [v21_C9] built only together with C5's US_BLIND guard
  if (autoRecover && _st == PAUSED && !strncmp(_msg, "US_BLIND", 8)) {   // [v21_C9] for C5's US_BLIND stop: resume by itself once the
    const int uf = s.usCm(0);                                          // front ultrasonic reads clear (> 30 cm or no echo) for 2 s
    if (uf > 2 && uf <= 30) _arTiltMs = 0; else if (!_arTiltMs) _arTiltMs = now ? now : 1;
    if (_arTiltMs && now - _arTiltMs >= 2000 && now - _stMs >= 2000) { _arTiltMs = 0; if (_log) _log->event(MissionLog::EV_AR_AUTO); _cmd = C_RESUME; }
  }
#endif
  // pad touched while standing (ready / asking / paused / done): manual driving, logged
  if (padActive && (_st == IDLE || _st == DONE || _st == PAUSED || _st == T1_ASK || _st == END_ASK)) {
    if (_st == IDLE || _st == DONE) { _prev = IDLE; if (_log) _log->start(); } else if (_st != PAUSED) _prev = _st;
    if (_log) _log->event(MissionLog::EV_MANUAL_ON);
    strlcpy(_msg, "manual driving - everything is logged", sizeof(_msg));
    _go(MANUAL);
  }

  l = r = 0;
  // v8: rover link lost while driving -> stand still (soft stop by GentleDrive), no pause, continue when it is back
  if (moving && !rover.connected()) {
    if (!_linkWait) { _linkWait = true; if (_log) _log->event(MissionLog::EV_LINK_WAIT); strlcpy(_msg, "rover link lost - waiting, goes on by itself", sizeof(_msg)); }
    _ds.start(yaw, now);
    goto status;
  }
  if (_linkWait) { _linkWait = false; _msg[0] = 0; }
  _a1Perceive(s, now);                                    // [v20_A1] Block I pole: every state of leg 4 (HOLD, manual too)
  switch (_st) {
    case L1_FOLLOW:
      if (_guard(s, now, emergency)) break;
      // TURN (v10): the STRUCTURE (black THD sign beside the turn pillar) decides; the v5 pillar edge (+ pillarPastM =
      // 0.40 m, exactly v5) sets the moment next to it. Window from the B gap (gap end + 5.35 m), independent of where
      // the rover was started. No structure: the pillar inside that window; otherwise it STOPS AND ASKS (no blind turn).
      if (autoTurn && usePillar) {
        float lo, hi; _structWin(lo, hi);
        if (now - _tpMs >= 250) {
          _tpMs = now;
          _structAdd(s);
          if (_dist >= lo - 6.0f && (_wallOk || _lostAt < 0)) _structUpdate();   // v10.2: no sign sightings inside the B gap (left wall lost)
          if (_dist >= lo - 1.0f) {
            float nb, nr;
            if (_landmark(s, nb, nr, 162)) {           // v8 edge (exact v8 timing) - used only next to the structure
              if (_tpEN < 7) _tpEdges[_tpEN++] = _dist - nb; else { for (int i = 0; i < 6; i++) _tpEdges[i] = _tpEdges[i + 1]; _tpEdges[6] = _dist - nb; }
              _tpX = nr;
            }
            if (_landmark(s, nb, nr, 138)) {           // no follower behind-right in it
              if (_e2N < 7) _edges2[_e2N++] = _dist - nb; else { for (int i = 0; i < 6; i++) _edges2[i] = _edges2[i + 1]; _edges2[6] = _dist - nb; }
            }
          }
          const float lk = _structChoice(3, 0.8f);
          if (lk >= 0 && fabsf(lk - _sLock) > 0.3f) {
            if (_log) _log->event(MissionLog::EV_STRUCT);
            snprintf(_msg, sizeof(_msg), "turn structure locked at %.1f m (turn at ~%.1f m)", lk, lk + structPastM);
            Serial.printf("[mission] %s\n", _msg);
          }
          _sLock = lk;
        }
        auto med = [](const float* v, int n, float lo2, float hi2) -> float {
          float t[7]; int m = 0;
          for (int i = 0; i < n; i++) if (v[i] >= lo2 && v[i] <= hi2) t[m++] = v[i];
          if (!m) return -99.0f;
          for (int i = 1; i < m; i++) { float x = t[i]; int j = i - 1; while (j >= 0 && t[j] > x) { t[j + 1] = t[j]; j--; } t[j + 1] = x; }
          return t[m / 2];
        };
        float tgt = -1, lockPos = _sLock; const char* why = "";
        if (_sLock >= 0) {
          const float e = med(_tpEdges, _tpEN, _sLock - 0.8f, _sLock + 2.0f);   // v10.2: the pillar may be up to 2 m after the lock (campus_10)
          tgt = e > -90 ? e + pillarPastM : _sLock + structPastM; why = "turn structure";
        } else {
          const float soft = _structChoice(2, 0.4f);   // partly hidden (people in front of it): 0.3 m later
          if (soft >= 0) { tgt = soft + structPastM + 0.3f; lockPos = soft; why = "turn structure (partly hidden)"; }
          else if (_gapAnchor >= 0 && _dist >= lo) {   // v10: the pillar inside the B-gap window only
            const float e = med(_edges2, _e2N, lo - 0.5f, hi + 0.5f);
            if (e > -90) { tgt = e + pillarPastM; why = "pillar in the B-gap window (structure not seen)"; }
          }
        }
        // v10.3 hard failsafe: never earlier than 4.5 m after the B gap (the open space on the left) ended - the sign is
        // 5.2-6.9 m after it in all 12 logs, so no pillar before it can ever start the turn
        if (t1v14 && tgt < 0 && _gapAnchor >= 0 && _dist >= _gapAnchor + t1GapM + 0.5f) { tgt = _gapAnchor + t1GapM + 0.5f; why = "distance after the B/C gap (structure not seen)"; }   // [v14.1]: instead of asking
        const float early = (t1v14 && ((curveSet >> 1) & 1)) ? t1EarlyM : 0.0f;                                             // [v14.1]: car-like T1 starts earlier
        if (tgt >= 0 && _dist >= tgt - early && (!t1v14 || _dist >= _t1Skip) && (_gapAnchor < 0 || _dist >= _gapAnchor + 4.5f) && !_rightAhead(s)) {   // v10.2: never with the pillar still beside / ahead (v6 timing)
          _tpTurn = true; _tpY = pillarPastM + (_dist - tgt);
          // v10.3: lateness vs the STRUCTURE (good turns: lock + 0.41..0.66 m; test1 +0.99 failed in the open sea, c102_3
          // +0.92 ran 1 m off the row, c102_2 +1.89). After the right turn this is the sideways offset to the LEFT.
          _lateM = lockPos >= 0 ? (_dist - lockPos) - 0.55f : (_dist - tgt);
          if (_log) { _log->event(MissionLog::EV_TURN_PILLAR); _log->event(MissionLog::EV_OP_TURN); }
          snprintf(_msg, sizeof(_msg), "%s at %.1f m: turning right", why, _dist);
          Serial.printf("[mission] %s\n", _msg);
          _t1At = _dist; _t1WrongN = 0;                                                   // [v14.1]: for the wrong-turn recovery
          _turnNo = 1; _turnTries = 0; _startTurn(s, wrap180(_wallDir - 90.0f));   // v5 target: B wall - 90 (last good wall direction)
          wheels = true; _turn(s, _turnTgt, l, r);
          break;
        }
      }
      if (_dist >= ((autoTurn && usePillar) ? (_gapAnchor >= 0 ? _gapAnchor + 5.35f + 2.0f + 1.5f : _askAt + 15.0f) : _askAt) ||
          (autoTurn && usePillar && _sLock >= 0 && _dist >= _sLock + 3.5f)) {   // v10.2: locked but the pillar never passed -> ask
        if (_log) _log->event(MissionLog::EV_T1_ASK);
        _tpTurn = false;
        if (autoTurn && !usePillar) {
          snprintf(_msg, sizeof(_msg), "%.1f m, %u pillars: turning right", _dist, _pillarsN);
          if (_log) _log->event(MissionLog::EV_OP_TURN);
          _turnNo = 1; _turnTries = 0; _startTurn(s, wrap180(_wallDir - 90.0f));   // v5 target: B wall - 90 (last good wall direction)
          wheels = true; _turn(s, _turnTgt, l, r);
        } else {
          if (autoRecover) {                         // [v23.4] T1: no question, turns right by itself   [v21_C9] no question: the operator's answer was always "turn right here"
            if (_log) { _log->event(MissionLog::EV_AR_AUTO); _log->event(MissionLog::EV_OP_TURN); }
            strlcpy(_msg, "AUTO: turn sign not found - turning right here", sizeof(_msg));
            _turnNo = 1; _turnTries = 0; _startTurn(s, wrap180(_wallDir - 90.0f)); wheels = true; _turn(s, _turnTgt, l, r);
          } else {
          char q[96]; snprintf(q, sizeof(q), "%.1f m: turn sign NOT found. Turn RIGHT here (at the THD sign pillar)?", _dist);
          _ask(T1_ASK, q);
          }
        }
        break;
      }
      // far off the wanted heading (hand-placed, wall bend, after a stop): stop and pivot parallel BEFORE the heading
      // hold runs (v7: campus_6 leg 4 - the 12 deg failsafe fired 5 times because realign waited 3 s after Resume)
      if (fabsf(wrap180(_tgt - yaw)) > 10.0f && now - _rlMs > 1000) { _realign(s, _tgt, "off the wall line - turning parallel"); break; }
      _leg1(s, l, r);
      break;
    case T1_TURN:
      wheels = _tk != TK_SHIFT && _tk != TK_ROLL && _tk != TK_CURVE && !(_tk == TK_BLEND && _bPh == 2);
      if (_outL != 0 || _outR != 0) _aRestMs = now;                 // [v16.1] last tick with the wheels turning (see T1_SETTLE)
      if (_turnNo == 14 && _aStep == 2 && !_parkPh && fabsf(wrap180(yaw - _aDir)) >= 45.0f && now - _aChkMs >= 250) {   // [v16.1] A: the left turn ends when the
        _aChkMs = now; float ang, off; int n;                                                                   // I->H wall on the left is parallel (measured)
        if (LineRef::rowFit(s, 270, 60, 0.3f, 5.0f, 0.10f, 5, 1.0f, 0.5f, ang, off, n) && off < -1.0f && off > -3.0f) {
          float d = wrap180(yaw - ang); if (fabsf(wrap180(d - yaw)) > 90.0f) d = wrap180(d + 180.0f);
          if (fabsf(wrap180(d - yaw)) < 8.0f) _turnTgt = d;
        }
      }
      if (_turn(s, _turnTgt, l, r)) { l = r = 0; _go(T1_SETTLE); }
      else if (now - _stMs > kTurnMaxMs) {        // v8: no pause - start the turn tactics again (you can still help by hand)
        if (_log) _log->event(MissionLog::EV_RETRY);
        strlcpy(_msg, "turn still not done after 2 min - trying again", sizeof(_msg));
        _startTurn(s, _turnTgt);
      }
      break;
    case T1_SETTLE:
      wheels = true;
      if (_outL != 0 || _outR != 0) _aRestMs = now;                 // [v16.1] gearbox: an I->H turn that ended in a reverse piece (or its
      if ((_turnNo == 14 || _turnNo == 15 || ((_turnNo == 5 || _turnNo == 6 || _turnNo == 9) && _aStep)) && now - _aRestMs < curveRestMs) break;   // ramp-down) stands still curveRestMs before driving forward
      if (now - _stMs >= (((blendTurn && _turnNo >= 1 && _turnNo <= 3) || (_turnNo < 16 && (curveSet >> _turnNo) & 1)) ? 300u : 1000u)) {   // [Arjun] v13: blend turns roll on after 0.3 s
        // up to 10 deg left over is taken out by the heading hold while rolling (small pivots overshoot);
        // positioning / realign pivots: 6 deg, one retry
        // [Arjun] v13 (D5 review 4): bypass pivots (11) skip this retry - _avoid judges the REACHED angle itself (Campus12 212.8 s:
        // reached 75 of 67 planned, the retry pivoted back to 55 = one extra full-power pivot)
        const bool small = _turnNo >= 8;
        if (_turnNo != 11 && fabsf(wrap180(_turnTgt - yaw)) > (small ? 6.0f : 10.0f) && _turnTries < (small ? 1 : 3)) { _turnTries++; _startTurn(s, _turnTgt); }
        else {
          if (_log) _log->event(MissionLog::EV_TURN_DONE);
          _afterTurn(s);
        }
      }
      break;
    case L2_ALIGN: {
      // OPEN-SEA START (v4, campus_3): the signboard on the right is the reference. Roll slowly (0.18) on the
      // B-perpendicular heading until 5 consistent right-side line fits (0.35-1.8 m); then STOP and
      //   distance off by > 0.15 m -> pivot 12-30 deg towards / away, roll |e|/sin(a), pivot back = sideways move
      //   then pivot PARALLEL to the board (if > 3 deg off) -> heading locked -> open sea.
      // No board within 4 m / 30 s -> open sea on the B-perpendicular heading (as v3).
      const bool orienting = _apOn && _apPh >= 10;                     // standing still / pivoting in place: no hold (placed next to a wall)
      if (!orienting && (_frontM < 0.45f || _corner(s))) { emergency = true; _prev = L2_ALIGN; if (_log) _log->event(MissionLog::EV_HOLD); _go(HOLD); break; }
      if (!orienting && _bp != 2 && _near(holdM, now)) { _prev = L2_ALIGN; if (_log) _log->event(MissionLog::EV_HOLD); _go(HOLD); break; }
      if (_apOn) { _alignStart(s, now, l, r); break; }                // v10.3 start alignment
      if (_bp == 0) {
        if (now - _bdMs >= 250) {
          _bdMs = now;
          float dir, dist;
          if (_boardFit(s, 0.35f, 1.8f, dir, dist)) {
            if (_bdN && fabsf(wrap180(dir - _bdDir[_bdN - 1])) > 5.0f) _bdN = 0;        // not the same line: restart
            if (_bdN < 7) { _bdDir[_bdN] = dir; _bdDist[_bdN] = dist; _bdN++; }
            if (_bdN >= 5) {                                                          // first fits only see its front edge
              float rd[7], dd[7];                                                    // medians (relative directions)
              for (int i = 0; i < _bdN; i++) { rd[i] = wrap180(_bdDir[i] - _bdDir[0]); dd[i] = _bdDist[i]; }
              for (int i = 1; i < _bdN; i++) { float v = rd[i]; int j = i - 1; while (j >= 0 && rd[j] > v) { rd[j + 1] = rd[j]; j--; } rd[j + 1] = v; }
              for (int i = 1; i < _bdN; i++) { float v = dd[i]; int j = i - 1; while (j >= 0 && dd[j] > v) { dd[j + 1] = dd[j]; j--; } dd[j + 1] = v; }
              const float md = wrap180(_bdDir[0] + rd[_bdN / 2]), mdist = dd[_bdN / 2];
              _bdLockDir = wrap180(md + boardOffsetDeg);
              if (_log) _log->event(MissionLog::EV_BOARD_SEEN);
              const float e = mdist - boardSideM;                                      // + = too far -> move right
              snprintf(_msg, sizeof(_msg), "board %.2f m right, direction %.1f deg - lining up at %.2f m", mdist, md, boardSideM);
              Serial.printf("[mission] %s\n", _msg);
              _turnNo = 8; _turnTries = 0;
              if (fabsf(e) > 0.15f) {
                const float a = clampf(atan2f(fabsf(e), 1.0f) * RAD_TO_DEG, 12.0f, 30.0f);
                _bdRollM = fminf(1.5f, fabsf(e) / sinf(a * DEG_TO_RAD));
                _bp = 1;
                _startTurn(s, wrap180(md - (e > 0 ? a : -a)));                         // right = yaw minus
              } else {
                _bp = 3;
                if (fabsf(wrap180(_bdLockDir - yaw)) > 3.0f) _startTurn(s, _bdLockDir);
              }
              break;
            }
          }
        }
        if (_dist2 > 4.0f || now - _stMs > 30000) {
          _base = _turnTgt; _startLeg2(s);
          strlcpy(_msg, "no board seen - open sea on the B-perpendicular heading", sizeof(_msg));
          break;
        }
        _ds.setTarget(_base);
        if (_ds.update(s.imuOk(), yaw, 0.18f, now, l, r) == DriveStraight::FAIL) { if (_log) _log->event(MissionLog::EV_FAILSAFE); l = r = 0; _realign(s, _tgt, "heading failsafe - turning back"); }
      } else if (_bp == 1) {                          // sideways pivot done -> roll
        _bp = 2; _bdRollStart = _dist2; _tgt = yaw; _ds.start(yaw, now); _ds.setTarget(_tgt);
      } else if (_bp == 2) {                          // sideways roll
        if (_dist2 - _bdRollStart >= _bdRollM || now - _stMs > 15000 || _frontM < 1.0f) {
          _bp = 3; _turnNo = 8; _turnTries = 0; _startTurn(s, _bdLockDir);
          break;
        }
        _ds.setTarget(_tgt);
        if (_ds.update(s.imuOk(), yaw, 0.18f, now, l, r) == DriveStraight::FAIL) { if (_log) _log->event(MissionLog::EV_FAILSAFE); l = r = 0; _realign(s, _tgt, "heading failsafe - turning back"); }
      } else {                                        // parallel to the board: lock and go
        if (_log) _log->event(MissionLog::EV_BOARD_LOCK);
        _base = _bdLockDir; _startLeg2(s);
        if (_posMove) { _posMove = false; snprintf(_msg, sizeof(_msg), "lined up after the late turn: open sea heading %.1f deg", _bdLockDir); }
        else snprintf(_msg, sizeof(_msg), "locked on the board: open sea heading %.1f deg", _bdLockDir);
      }
      break;
    }
    case L2_GO: {
      if (t1v14 && _t1At >= 0 && _t1Back < 1 && _dist2 < 4.0f && now - _t1WrongMs >= 250) {   // [v14.1] wrong T1: a wide wall right ahead
        _t1WrongMs = now; _t1WrongN = (_frontM < 1.3f && _frontWallWide(s, 1.4f)) ? _t1WrongN + 1 : 0;
        if (_t1WrongN >= 6) {
          _t1Back++; _t1WrongN = 0; if (_log) _log->event(MissionLog::EV_RETRY);
          strlcpy(_msg, "wrong turn at T1 (wall ahead) - turning back, following the wall again", sizeof(_msg));
          _turnNo = 13; _turnTries = 0; _startTurn(s, _wallDir); break;
        }
      }
      const float gate = 0.85f * leg2ExpM;
#if V24_LM_CP   // [v24] Open Sea checkpoints by LANDMARK (user 05.12.: no distance / time windows): 0 start -> 1 store front -> 2 past it -> end
      const bool pastStore = _cp >= 2;
#else
      const bool pastStore = _dist2 >= gate;
#endif
      const float ew = (rollOn && leg3) ? fmaxf(endWallM, rollStartM) : endWallM;   // [Ghanshyam] v12.6: a rolling turn needs room, it starts earlier
#if V24_SEA_BOARD_SIDE
      // [v24] false run 05.12. (mis_001 (16)): T1 ended with the sign board 0.85 m AHEAD-RIGHT (its end 0.21 m right of the
      // centre line, inside the +-16 deg front cone) -> HOLD + corner stop for a board that is a landmark, and the start
      // shift (10 deg RIGHT) steered into it. Before the store front: a board/wall on the right (>= 3 LiDAR points 0.17-0.7 m
      // right, < 1.8 m ahead) with the rover's own lane (+-0.17 m) free >= 0.6 m and the front US clear = NOT an obstacle:
      // no hold, and the start shift becomes 8 deg LEFT (away from it). Anything in the lane still stops the rover.
      bool sideOnly = false;
      if ((V24_LM_CP ? !pastStore : _dist2 < 6.0f) && s.lidarOk()) {   // [v25] only in the board window (old logic: board ref < 6 m)
        float pathX = 9.9f, path1 = 9.9f; int rN = 0;   // path1 = nearest, pathX = 2nd nearest lane point (one stray return is not an obstacle)
        for (int i = 0; i < Sensors::kLidarPoints; i++) {
          const uint16_t cm = s.lidarCm(i); if (!cm || cm > 200) continue;
          const float a = (i * 4 + 2) * DEG_TO_RAD, x = cm / 100.0f * cosf(a), y = -cm / 100.0f * sinf(a);   // y LEFT
          if (x <= 0) continue;
          if (fabsf(y) < 0.17f) { if (x < path1) { pathX = path1; path1 = x; } else if (x < pathX) pathX = x; } else if (y <= -0.17f && y > -0.7f && x < 1.8f) rN++;
        }
        _sbRight = rN >= 3;
        sideOnly = _sbRight && pathX >= 0.6f && _frontM >= 0.45f && (s.usCm(0) <= 2 || s.usCm(0) > 35);
        if (sideOnly) _nearOn = false;               // the hold timer restarts when the lane is really blocked
        if (sideOnly && now - _sbMsgMs > 2000) { _sbMsgMs = now; strlcpy(_msg, "board close on the right - easing left, not an obstacle", sizeof(_msg)); }
      } else _sbRight = false;
      if (_frontM < 0.45f || (!sideOnly && _corner(s))) { emergency = true; if (_log) _log->event(MissionLog::EV_HOLD); _prev = L2_GO; _go(HOLD); break; }
#else
      const bool sideOnly = false;
      if (_frontM < 0.45f || _corner(s)) { emergency = true; if (_log) _log->event(MissionLog::EV_HOLD); _prev = L2_GO; _go(HOLD); break; }
#endif
      // end wall: after 70 % of the open sea, LEVEL for 1 s (campus_2: kerb bump +9 deg -> ground at 1.3 m = fake wall)
      // v10: leaky counter (+2 per good 250 ms tick, -1 per bad one, trigger at 6): rain / snow dropouts no longer reset it
      if (now - _endMs >= 250) {
        _endMs = now;
        if (pastStore && _frontM <= ew && level && _frontWallWide(s, ew + 0.3f)) { if (_endCnt < 8) _endCnt += 2; }
        else if (_endCnt > 0) _endCnt--;
      }
      if (_endCnt >= 6) { _endCnt = 0; _endWall(s); break; }
      if (!(V24_SEA_BOARD_SIDE && sideOnly) && _near(pastStore ? holdM * 0.6f : seaHoldM, now)) { _prev = L2_GO; if (_log) _log->event(MissionLog::EV_HOLD); _go(HOLD); break; }
      if (!V24_LM_CP && _dist2 > leg2MaxM) { if (_log) _log->event(MissionLog::EV_L2_MAX); if (_arTry(AR_L2_END, "Open Sea end landmark missing", s, now)) { l = r = 0; break; } _ask(END_ASK, "Maximum open-sea distance driven, no end wall seen."); break; }   // [v23.4] auto recovery
      // REFERENCES (v6 corridor). First match wins:
      //   4 LEFT ROW (trees/stakes/posts, 10-26 m, 4.5-8.5 m away): parallel + keep rowOffsetM -> heading AND side
      //   5 LEFT BUILDING (26-40 m): parallel + keep bldOffsetM                -> heading AND side position
      //   1 B wall BEHIND (< 14 m): perpendicular                                -> heading
      //   2 END WALL ahead (> 50 %): perpendicular, max 8 deg from where it was first used -> heading
      //   3 board (< 6 m, +-5 deg): parallel                                     -> heading (weak)
      //   none: hold the heading (NO drift correction: campus5 showed it walks the rover off the strip)
      // _base = path direction (median of 5, max 0.5 deg per scan). Side term _latOff only while a row is seen
      // (max 8 deg, 0.5 deg per scan), fades out after -> a lost row never leaves a sideways bias.
      if (now - _refMs >= 250) {
        _refMs = now;
        float ang, dist, h = 0, lat = 0; uint8_t type = 0; int npt = 0;
        const float remain = leg2ExpM - _dist2;
        auto rowDir = [&](float a) { float d = wrap180(yaw - a); if (fabsf(wrap180(d - _base)) > 90.0f) d = wrap180(d + 180.0f); return d; };
        // v7: row window 10-24.5 m (real locks end ~24.6 m; at 26 m the building front was mistaken for the row in the
        // simulation), distance 4.0-9.5 m and fit range 11 m (a rover 1.3 m off saw the row on only 1 scan in 10)
        if (useRows && (V24_LM_CP ? _cp <= 1 : (_dist2 >= 10.0f && _dist2 <= 24.5f)) &&
            (LineRef::rowFit(s, 270, 70, 1.5f, 11.0f, 0.25f, 5, 4.0f, 1.0f, ang, dist, npt) ||
             (V25_LM_RANGE && LineRef::rowFit(s, 270, 70, 1.5f, 14.0f, 0.25f, 5, 4.0f, 1.0f, ang, dist, npt))) && dist < 0) {   // [v25] 14 m only as a 2nd look when the proven 11 m fit finds nothing (same gates)
          const float d = rowDir(ang), off = -dist;
          if (fabsf(wrap180(d - _base)) <= 8.0f && off >= 4.0f && off <= 9.5f) {
            // v7: the row gives the SIDE position only (its direction wobbled +-6 deg in campus_6 and a wrong row
            // direction kept after the row was the worst simulated failure). Cross-track PID on the distance:
            const float e = off - rowOffsetM;                                 // + = too far from the row -> turn left
            const float iMax = 4.0f / fmaxf(seaKi, 0.01f);
            _seaEi = clampf(_seaEi + e * 0.25f, -iMax, iMax);
            const float eDot = -0.22f * sinf(wrap180(yaw - d) * DEG_TO_RAD);  // pointing left of the row -> closing in
            type = 4; _refOff = off;
            lat = clampf(seaKp * e + seaKi * _seaEi + seaKd * eDot, -8.0f, 8.0f);
          }
        }
        if (!type && useRows && (V24_LM_CP ? _cp >= 2 : (_dist2 >= 26.0f && _dist2 <= 40.0f)) &&
            LineRef::rowFit(s, 270, 70, 1.5f, 7.0f, 0.25f, 5, 4.0f, 1.0f, ang, dist, npt) && dist < 0) {
          const float d = rowDir(ang), off = -dist;
          if (fabsf(wrap180(d - _base)) <= 8.0f && off >= 2.0f && off <= 6.0f) {   // v7: up to 6 m (a rover 2 m off)
            type = 5; _refOff = off;
            lat = clampf(10.0f * (off - bldOffsetM), -6.0f, 6.0f);
          }
        }
        // v7: not in the first 2 m and not closer than 2.5 m (campus_6: at 0-2 m it fitted the arcade corner -> -95 deg)
        if (!type && (V24_LM_CP ? _cp == 0 : (_dist2 >= 2.0f && _dist2 < 14.0f)) && (LineRef::sectorFit(s, 180, 50, 1.0f, 12.0f, 1.5f, ang, dist) || (V25_LM_RANGE && LineRef::sectorFit(s, 180, 50, 1.0f, 16.0f, 1.5f, ang, dist))) &&
            dist >= 2.5f && (V24_LM_CP ? dist <= 14.0f : dist <= _dist2 + 6.0f)) {
          const float hh = LineRef::perpHeading(yaw, ang, _base);
          if (fabsf(wrap180(hh - _base)) <= 12.0f) { h = hh; type = 1; }
        }
        if (!type && (V24_LM_CP ? true : _dist2 > 0.5f * leg2ExpM) && (LineRef::sectorFit(s, 0, 40, 2.5f, 12.0f, 1.5f, ang, dist) || (V25_LM_RANGE && LineRef::sectorFit(s, 0, 40, 2.5f, 16.0f, 1.5f, ang, dist))) &&
            (V24_LM_CP ? (dist <= 12.0f && (_cp >= 1 || dist <= 8.0f)) : (dist >= remain - 6.0f && dist <= remain + 8.0f))) {
          const float hh = LineRef::perpHeading(yaw, ang, _base);
          if (fabsf(wrap180(hh - _base)) <= 10.0f) { h = hh; type = 2; }
        }
        if (!type && (V24_LM_CP ? _cp == 0 : _dist2 < 6.0f)) {
          float dir, bd;
          if (_boardFit(s, 0.35f, 1.8f, dir, bd) && fabsf(wrap180(dir - _base)) <= 5.0f) { h = dir; type = 3; }
        }
#if V24_LM_CP
        if (type == 4) { _cpMiss = 0; if (_cp == 0 && ++_cpHit >= 4) { _cp = 1; strlcpy(_msg, "checkpoint: store front on the left", sizeof(_msg)); } }
        else if (_cp == 1 && ++_cpMiss >= 8) { _cp = 2; strlcpy(_msg, "checkpoint: past the store front - looking for the building / end wall", sizeof(_msg)); }
        if (type == 2 && _cp == 0) _cp = 1;                       // end wall seen without the store front: it is the landmark now
        if (_cp == 1 && type == 2 && _frontM < 8.0f) _cp = 2;
#endif
        if (type == 2) _seaEi = 0;              // v7: the end wall fixes the direction - the kept integral would do it twice
        if (type) {
          if (type != _refKind) {               // a different reference (not just after a scan without one)
            _refN = _refI = 0; _refKind = type;
            if (type == 1 && !_rearSeen) { _rearSeen = true; if (_log) _log->event(MissionLog::EV_REF_REAR); }
            if (type == 2 && !_frontSeen) { _frontSeen = true; _frontBase0 = _base; if (_log) _log->event(MissionLog::EV_REF_FRONT); }
            if (type == 3 && _log) _log->event(MissionLog::EV_REF_BOARD);
            if (type == 4 && !_rowSeen) { _rowSeen = true; if (_log) _log->event(MissionLog::EV_REF_ROW); }
            if (type == 5 && !_bldSeen) { _bldSeen = true; if (_log) _log->event(MissionLog::EV_REF_BLD); }
          }
          if (type == 4 || type == 5) _frontSeen = false;     // the end-wall cap re-anchors after a row correction
          _refType = type;
          if (type != 4 && type != 5) {                         // direction references move the path direction
            _refBuf[_refI] = wrap180(h - _base); _refI = (_refI + 1) % 5; if (_refN < 5) _refN++;
            float t5[5]; for (int i = 0; i < _refN; i++) t5[i] = _refBuf[i];
            for (int i = 1; i < _refN; i++) { float v = t5[i]; int j = i - 1; while (j >= 0 && t5[j] > v) { t5[j + 1] = t5[j]; j--; } t5[j + 1] = v; }
            const float lim = type == 3 ? 0.25f : 0.5f;
            const float step = clampf(t5[_refN / 2], -lim, lim);
            _base = wrap180(_base + step);
            if (type == 2) _base = wrap180(_frontBase0 + clampf(wrap180(_base - _frontBase0), -8.0f, 8.0f));
            for (int i = 0; i < _refN; i++) _refBuf[i] -= step;
          }
        } else _refType = 0;
        // side term: PID while a row is seen; afterwards only its integral part stays (a constant sideways pull)
        _latOff += clampf(((type == 4 || type == 5) ? lat : seaKi * _seaEi) - _latOff, -0.5f, 0.5f);
        _lastMvT = _mvT;
        // sideways shift right at the start: offset ramps in / out at 1 deg per scan (the 12 deg failsafe never sees a jump)
        _shiftOff += clampf(((V24_SEA_BOARD_SIDE && _sbRight) ? -8.0f : (_dist2 < _shiftEndM ? 10.0f : 0.0f)) - _shiftOff, -1.0f, 1.0f);   // [v24] board close right -> shift LEFT
        _tgt = wrap180(_base - _shiftOff + _latOff + seaTrimDeg - _ebOff);   // v12: the end-board offset ONCE per refresh (v11 subtracted it every tick: campus_11 +102 deg jump)
      }
      // END BOARD (v10.3, campus_10.3): the board / low wall on the right is seen only in the last 3-5 m before the end wall (0.68-1.75 m in 7 logs: the
      // distance tells how wide the rover ended: rover 7 1.57, campus_9 1.74, c102_3 0.98). After the gate: a right-side line 0.4-3.0 m, parallel to the path
      // within 12 deg, 4 consistent fits -> steer to ebTarget (10 deg/m, max 12 deg, ramped 1 deg per scan); line lost -> the offset fades out (0.5 deg per scan).
      if (useEndBoard && pastStore && now - _aimMs >= 250) {
        _aimMs = now;
        float dir, dist;
        if (_boardFit(s, 0.4f, 3.0f, dir, dist) && fabsf(wrap180(dir - _base)) <= 12.0f) {
          if (!_ebOn) {
            if (_ebN && fabsf(wrap180(dir - _ebDir)) < 5.0f) _ebN++; else _ebN = 1;
            _ebDir = dir;
            if (_ebN >= 4) { _ebOn = true; if (_log) _log->event(MissionLog::EV_END_BOARD);
              snprintf(_msg, sizeof(_msg), "end board %.2f m right (target %.2f) - correcting", dist, ebTarget); }
          } else {
            _aimSeenMs = now;
            _ebOff += clampf(clampf(10.0f * (dist - ebTarget), -12.0f, 12.0f) - _ebOff, -1.0f, 1.0f);   // too far from the board -> turn right (+ offset = right)
          }
        } else if (_ebOn && now - _aimSeenMs > 1000) _ebOff += clampf(0.0f - _ebOff, -0.5f, 0.5f);
        else if (!_ebOn) _ebN = 0;
      }
      _ds.setTarget(_tgt);
      if (_ds.update(s.imuOk(), yaw, _cruise(), now, l, r) == DriveStraight::FAIL) { if (_log) _log->event(MissionLog::EV_FAILSAFE); l = r = 0; _realign(s, _tgt, "heading failsafe - turning back"); }
      break;
    }
    case L3_FOLLOW:
    case L4_FOLLOW: {
      const bool l4 = _st == L4_FOLLOW;
      if (l4 && _pePh && _peStep(s, now, yaw, l, r)) break;        // [v23.5] pole zone object escape running
      if (l4 && peOn && _l4Ph == 20 && !_pePh && _peN == 0) {        // [v23.5] the pole route starts: the user's manoeuvre instead of the
        _peStart(now, "at the Block I pole: back off, 40 deg right, straight on"); l = r = 0; break;   // arc planner (box 10 does not arc)
      }
      if (l4 && !_pePh && _peZone() && s.lidarOk()) {                // [v23.5] pole zone: something ahead = OBJECT (pole / bin), not a person
        if (_frontM < peNearM) { if (!_peNearMs) _peNearMs = now ? now : 1; } else _peNearMs = 0;
        if (_peNearMs && now - _peNearMs >= 500) { _peNearMs = 0; _peStart(now, "pole zone: object ahead - not waiting"); l = r = 0; break; }
      } else _peNearMs = 0;
      if (_rhOn) {                                                  // [v21_C9] rolling heading arc (all wheels forward, only the speeds differ)
        if (_guard(s, now, emergency)) { _rhOn = false; break; }
        const float e = wrap180(_rhTgt - yaw);
        if (fabsf(e) < 4.0f || now - _rhMs > 8000 || _frontM < 1.2f) {
          _rhOn = false; _ds.start(yaw, now);
          if (fabsf(e) < 4.0f) { _tgt = _rhTgt; _ds.setTarget(_tgt); }
          else { _rhSkip = true; _realign(s, _rhTgt, "AUTO: line up"); break; }
        } else {
          const float d = clampf(0.02f * e, -0.12f, 0.12f);           // inner >= 0.10
          l = 0.22f - d; r = 0.22f + d; break;
        }
      }
      if (l4 && a1Pole && _a1Ph && _a1Approach(s, now, l, r)) break;   // [v20_A1] pole approach (own people / path checks)
      if (l4 && _hpPh) { _hpStep(s, now, yaw, l, r); break; }            // [v20_A2] H wall park (own checks)
      if (l4 && _parkPh >= 3) { _parkBack(s, now, yaw, l, r); break; }   // [v17C] backing in at H
      if (l4 && _l4Ph == 23 && v19Glass && _kRev(s, now, yaw, l, r)) break;
      if (l4 && _l4Ph == 20 && v19Pole && _aStep == 3 && !_pmDone) {    // [v19_P] Block I pole manoeuvre (own checks: pole+bin exempt, others stop)
        if (!_pmStep(s, now)) { l = _pmL; r = _pmR; break; }
        _pmDone = true; _odX = _pmX; _odY = _pmY; _odD = _dist; _tgt = _bHd; _ds.start(yaw, now); _ds.setTarget(_tgt); _l4ScanMs = 0;
      }   // [v19_R] K turn understeers (box 10, R >= 2.3 m): reverse arc piece
      if (!(l4 && _l4Ph >= 4) && _frontM <= endWallM && level && _frontWall(s, endWallM + 0.3f)) {   // a wall right ahead: the corridor ends here
        if (!_endOn) { _endOn = true; _endMs = now; }
        if (now - _endMs >= 800) {
          if (l4 && _rampSeen && _log) _log->event(MissionLog::EV_AT_I);
          if (l4 && _rampSeen && ihAuto) { l = r = 0; _ihStart(s, now); break; }   // [Arjun] v13 (Campus12: the I stop = this rule)
          if (l4 && _arAutoI(s, now, _rampSeen ? "top of the ramp, wall ahead" : "leg 4: wall ahead")) { l = r = 0; break; }   // [v21_C9]
          _finishRoute(l4 ? (_rampSeen ? "ARRIVED: top of the ramp, door / wall ahead - stopped (Block I)" : "leg 4: wall ahead - stopped")
                          : "leg 3: wall ahead - stopped");
          break;
        }
      } else _endOn = false;
      if (_guard(s, now, emergency)) break;
      if (l4 && _l4Ph == 2 && ((!extOn && _entFrom >= 0 && _dist - _entFrom >= 1.5f) || (_corrFrom >= 0 && _dist - _corrFrom > 25.0f))) {
        if (_log) _log->event(MissionLog::EV_AT_I);
        if (ihAuto) { l = r = 0; _ihStart(s, now); break; }   // [Arjun] v13
        if (_arAutoI(s, now, _entFrom >= 0 ? "at the KARL glass" : "25 m along the railing corridor")) { l = r = 0; break; }   // [v21_C9]
        _finishRoute(_entFrom >= 0 ? "ARRIVED at the KARL glass (Block I). Drive MANUALLY to H now - the log keeps recording (Finish saves it)." : "ARRIVED: 25 m along the railing corridor. Drive MANUALLY to H now - the log keeps recording.");
        break;
      }
      if (l4 && _edgeAssist(s, now, l, r, wheels)) break;      // v9: stuck at an edge -> push / back up / push
#if AUTO_RECOVER
      if (_dist > leg3MaxM && l4 && !_poleUsed && _arAutoI(s, now, "leg 4 search window extended")) { l = r = 0; break; } // [v21 TASK A] continue to pole -> K -> H
#else
      if (_dist > leg3MaxM) { _finishRoute("maximum leg distance driven"); break; } // legacy v20 end retained only with autonomous recovery disabled
#endif
      if (!(l4 && _l4Ph >= 1) && fabsf(wrap180(_tgt - yaw)) > 18.0f && now - _rlMs > 1000) { _realign(s, _tgt, "off the wall line - turning parallel"); break; }   // v12: never a pivot on the leg-4 walkway (campus_11: 50 deg pivot at 29 m)
      _leg1(s, l, r);                               // left wall follower (leg 4 after the wall: _l4Walk)
      if (_st != L3_FOLLOW && _st != L4_FOLLOW) break;   // failsafe pause inside
      if (l4 && (_l4Ph == 1 || _corrAheadOn) && _gWaitOn) {   // [v17B] also on the corridor approach          // v10.3: step line close, not lined up with the ramp -> never enter
        l = r = 0;                                  // GentleDrive ramps the stop
        if (!_gWaitMs) { _gWaitMs = now; if (_log) _log->event(MissionLog::EV_GAP_WAIT);
          strlcpy(_msg, "step line ahead, not lined up with the ramp opening - waiting", sizeof(_msg)); }
        if (now - _gWaitMs > 20000 && _arTry(AR_RAMP_GAP, "ramp opening", s, now)) { _gWaitMs = 0; break; }
        if (now - _gWaitMs > 20000) { _gWaitMs = 0; _ask(END_ASK, AR_OLD("Ramp opening not found or blocked. Line the rover up with the ramp (MANUAL), then GO.")); }
        break;
      } else _gWaitMs = 0;
      if (l4 && _l4Ph >= 1 && _l4Ph < 3 && !_rampSeen && !_l4Look && !_l4Asked && _dist >= (_l4Ph < 2 ? l4AskM : l4AskM + 8.0f)) {   // [v17B]
        l = r = 0; _l4Asked = true; _l4Lq = true;
        if (autoRecover) {                          // [v21_C9] the 'Yes' answer by itself: look for the I wall / doors / pole
          if (_log) _log->event(MissionLog::EV_AR_AUTO);
          _l4Lq = false; _l4Look = true; _corrAheadOn = false; _gWaitOn = false; _gWaitMs = 0;
          if (_l4Ph < 2) { _l4Ph = 2; _l4PhStart = _dist; _railDir = _l4Dir; _railOk = false; }
          _tgt = _railDir; _ds.start(yaw, now); _ds.setTarget(_tgt); _rlMs = now;
          strlcpy(_msg, "AUTO: line up", sizeof(_msg));
          break;
        }
        _ask(END_ASK, "Block I ramp not found - drive forward and look for the I wall / doors / pole?");
        break;
      }
      if (l4 && _l4Ph >= 1) {                       // v9: walkway / railing / ramp - no "wall ended" stop
        if (_l4Ph == 3 && _dist - _l4PhStart > 6.0f) {
          l = r = 0; if (_log) _log->event(MissionLog::EV_AT_I);
          if (ihAuto) { _ihStart(s, now); break; }            // [Arjun] v13
          if (_arAutoI(s, now, "top of the ramp")) break;     // [v21_C9]
          _finishRoute("ARRIVED: top of the ramp (Block I). Drive MANUALLY to H now - the log keeps recording (Finish saves it).");
        }
        break;
      }
      if (_wallOk) { _l3Seen = true; _noWallFrom = -1; _t3OpenFrom = -1; }
      else {
        if (_noWallFrom < 0) _noWallFrom = _dist;
        const bool ended0 = _l3Seen && _dist - _noWallFrom >= wallEndM, none = !_l3Seen && _dist >= 4.0f;
        bool early = false;                          // [v20 A4] T3: the left is really open (no wall beside / ahead-left) -> turn now, no run-on
        if ((t3Sweep || t3Long) && !l4 && leg4 && _l3Seen && _t3LeftOpen(s)) { if (_t3OpenFrom < 0) _t3OpenFrom = _dist; early = _dist - _t3OpenFrom >= T3_OPEN_DEB; }
        else _t3OpenFrom = -1;
        const bool ended = ended0 || early;
        if (l4 && (ended || none)) {                // v9: the wall after T3 ended -> walkway along the interlock
          _l4Ph = 1; _l4PhStart = _dist; _l4Dir = _l3Seen ? _wallDir : _expDir; _l4KeepSet = false; _railN = 0; _railBits = 0;
          if (_l3Seen && _l4DirN >= 12) {                    // v10.3: the wall END (corner, edge push) distorts the last direction: campus_10.3 -24.9 vs -36.6 deg
            float t[48]; for (int i = 0; i < _l4DirN; i++) t[i] = wrap180(_l4DirBuf[i] - _wallDir);
            for (int i = 1; i < _l4DirN; i++) { float v = t[i]; int j = i - 1; while (j >= 0 && t[j] > v) { t[j + 1] = t[j]; j--; } t[j + 1] = v; }
            _l4Dir = wrap180(_wallDir + t[_l4DirN / 2]);       // median of the last 12 s of wall directions
          }
          _l4ObjSet = false; _l4Dir0 = _l4Dir;   // [v17B] the walkway direction is held near this one
          _l4Flat = s.pitchDeg(); _l4ScanMs = 0;
          if (_log) _log->event(MissionLog::EV_L4_OPEN);
          snprintf(_msg, sizeof(_msg), "leg 4: wall ended - walkway on %.0f deg, looking for the railings", _l4Dir);
          Serial.printf("[mission] %s\n", _msg);
          break;
        }
        if (ended) {
          l = r = 0;
          if (!l4 && leg4) {                        // T3: building corner -> turn LEFT around it
            if (_log) _log->event(MissionLog::EV_T3_TURN);
            strlcpy(_msg, ended0 ? "arcade wall ended - T3: turning LEFT" : "arcade wall ended, left open - T3: one wide arc LEFT", sizeof(_msg));
            _turnNo = 3; _turnTries = 0; _startTurn(s, wrap180(_wallDir + 90.0f));
          } else _finishRoute("LEFT WALL ENDED - route done");
          break;
        }
        if (none) { l = r = 0; _finishRoute("no left wall found in 4 m - stopped"); break; }
      }
      break;
    }
    case HOLD: {
      if (_poleFound && !_poleUsed && _leg == 4) {                 // [v18.2] pole found: stand and wait for the operator (pop-up)
        if (autoRecover) { _poleUsed = true; _poleRoute(s, now); if (_log) _log->event(MissionLog::EV_AR_AUTO); break; }
        _stMs = _avMs = now; strlcpy(_msg, "Block I pole found - waiting: continue I -> K -> H?", sizeof(_msg)); break; }
      if (_peZone() && !_pePh) {                                    // [v23.5] HOLD in the pole zone: a STILL thing ahead (1.5 s) is the pole /
        if (!_peRefMs || fabsf(_frontM - _peRef) > 0.06f) { _peRef = _frontM; _peRefMs = now ? now : 1; }   // bin - do not wait for it to move
        else if (now - _peRefMs >= 1500 && _frontM < 1.5f) { _peRefMs = 0; _go(L4_FOLLOW); _peStart(now, "pole zone: still object - not waiting"); break; }
      } else _peRefMs = 0;
      // v8 (test1): the end wall needs the FLAT-WALL check here too - a 0.22 m ghost during a hold was taken as the end wall
      if (_leg == 2 && _dist2 >= 0.85f * leg2ExpM && _frontM <= endWallM && level && _frontWallWide(s, endWallM + 0.3f)) { _endWall(s); break; }
      if (_leg >= 3 && !(_leg == 4 && _l4Ph >= 4) && _frontM <= endWallM && level && _frontWall(s, endWallM + 0.3f)) { if (_arAutoI(s, now, "wall ahead (hold)")) break; _finishRoute("wall ahead - stopped"); break; }
      // [v16.1] THE BLOCK I POLE = START OF I->H: a narrow object 0.35-1.6 m ahead (the hold ramps down to ~0.5 m), still for poleS -> the I->H route. While
      // it may be the pole: wait (no bypass, no retry into it). Wide / moving / gone -> the rules below (people: stop and wait).
      if (poleOn && !poleDrive && !_poleUsed && _leg == 4 && _l4Ph >= 2 && _l4Ph < 4 && _poleOk()) {   // [v18.2] off with poleDrive: it took the rail end post (0.53 m, y +0.11) for the pole   // [v17B] only after the ramp / 38 m / look mode
        float px, py, pw;
        if (_narrowAhead(s, px, py, pw) && px >= 0.35f && px <= 1.6f && fabsf(py) <= 0.5f) {
          if (!_poleMs || fabsf(px - _poleX) > 0.05f || fabsf(py - _poleY) > 0.05f) { _poleMs = now ? now : 1; _poleX = px; _poleY = py; }
          else if (now - _poleMs >= (uint32_t)(poleS * 1000.0f)) {               // [v21_INT] confirmed pole starts autonomously
            if (autoRecover) { _poleUsed = true; _poleFound = true; _poleRoute(s, now); if (_log) _log->event(MissionLog::EV_AR_AUTO); break; }
            _ihAsk = true;
          }
          snprintf(_msg, sizeof(_msg), "narrow object %.1f m ahead (%.2f m wide): Block I pole? waiting", px, pw);
          _avMs = now; _stMs = now;                  // no bypass / retry timers while it may be the pole
          break;
        } else {
          _poleMs = 0;
          if (!autoRecover && ihAskAnyHold && now - _stMs >= 8000) _ihAsk = true;   // legacy question only with AUTO_RECOVER=0
        }
      }
      // v10: at Block I (after the railing corridor) anything in the way ends the route - no retry into it
      if (_leg == 4 && _l4Ph >= 2 && !extOn) {   // [Ghanshyam] v12.7: with the longer route a stop here is an ordinary wait
        if (_log) _log->event(MissionLog::EV_AT_I);
        if (ihAuto && _frontM >= 0.45f && _frontWall(s, 2.6f)) { _ihStart(s, now); break; }   // [Arjun] v13: the I wall, not a person
        if (_arAutoI(s, now, "Block I area, something in front")) break;   // [v21_C9]
        _finishRoute("ARRIVED at Block I area: something in front - stopped");
        break;
      }
      // v10: vanished while closer than 0.45 m (not seen walking away) = still there, too close for the LiDAR
      const bool vanished = _hLastNear < 0.45f && !_hReceded;
      // v12.2 OBSTACLE BYPASS: it has not moved (+-0.12 m) for avoidS seconds and there is room -> go around it.
      // No room / not this leg -> false, and the waiting rules below go on exactly as before.
      if (fabsf(_frontM - _avRef) > 0.12f) { _avRef = _frontM; _avMs = now; }
      if (avoidOn && now - _avMs >= (uint32_t)(avoidS * 1000.0f) && _avoidStart(s, now)) break;
      // [v15] START AREA (campus14 runs 1+2: held 0.3-0.6 m in front of the B glass/wall at the start): a still thing ahead in
      // the first 1.5 m of leg 1 is the start area, not a person -> car-like turn away (reverse arc first), max 3x
      if (_leg == 1 && _dist < 1.5f && _escN < 3 && now - _stMs > 3000 && now - _avMs > 3000) {
        _escN++; if (_log) _log->event(MissionLog::EV_START_ESCAPE);
        const float yw = s.yawNowDeg();
        float wb = 0, wd = 0; const float et = _wallLine(s, wb, wd, 600) ? wrap180(yw - wrap180(wb + 90.0f)) : (fabsf(wrap180(_tgt - yw)) >= 10.0f ? _tgt : wrap180(_tgt - 20.0f));   // [v16] longest wall on the left, full angle
        _go(_prev); _wallDir = _tgt = et; _realign(s, et, "start area: wall ahead - turning to have the longest wall on the left");
        break;
      }
      if (now - _stMs > 20000) {                    // v8: no pause - line up on the target heading and try again (3x)
        if (_blockN < 3 && !vanished) {
          _blockN++;
          if (_log) _log->event(MissionLog::EV_RETRY);
          _go(_prev); _realign(s, _tgt, "blocked 20 s - lining up and trying again");
        } else if (!vanished && _arTry(AR_HOLD, "blocked ahead", s, now)) { _blockN = 0;   // [v21_C9] a still thing, not a person
        } else { _stMs = now; strlcpy(_msg, vanished ? "something RIGHT in front (too close to see) - waiting until clear"
                                                   : "still blocked - waiting until clear", sizeof(_msg)); }
        break;
      }
      // [Arjun] v13: hysteresis above the open-sea stop distance (seahold up to 1.5 > the old 1.0 clear level -> stop-go loop, and the
      // bypass timer restarted at every new HOLD)
      const bool clear = _frontM > (_prev == L2_GO ? fmaxf(1.0f, seaHoldM + 0.3f) : 1.0f) && (!vanished || _frontFar >= 4 || _usMed() >= 100);
      if (clear) {
        if (!_clearOn) { _clearOn = true; _clearMs = now; }
        if (now - _clearMs >= 2000) {
          _blockN = 0;
          if (_log) _log->event(MissionLog::EV_HOLD_END);
          _ds.start(yaw, now); _ds.setTarget(_tgt); _go(_prev);
          // turned while waiting (someone moved it): pivot back first instead of tripping the 12 deg failsafe
          if ((_prev == L1_FOLLOW || _prev == L3_FOLLOW || _prev == L4_FOLLOW || _prev == L2_GO) && fabsf(wrap180(_tgt - yaw)) > 10.0f)
            _realign(s, _tgt, "after the wait - turning back");
        }
      } else _clearOn = false;
      break;
    }
    case AVOID: _avoid(s, now, l, r); break;          // v12.2
    case IH: if (ihAuto) _ih(s, now, yaw, l, r, wheels); break;    // [Arjun] v13   [v21_C9] ihAuto constexpr false: the linker drops _ih
    case RECOVER: _arStep(s, now, yaw, l, r); break;   // [v21_C9]
    case MANUAL: {
      l = padL; r = padR;
      const bool pivot = (l > 0 && r < 0) || (l < 0 && r > 0);
      if (pivot) { const float d = r > 0 ? 1.0f : -1.0f; l = -0.5f * d; r = 0.5f * d; wheels = true; }
      // v8 CLIMB button (cobble -> interlock edge): while held, both wheels up to 0.35 (ramped in 0.3 s) for max 1.5 s,
      // then 0 until released; only with nothing within 0.35 m in front (confirmed obstacle, see _front)
      if (climb) {
        if (!_climbOn && _frontM >= 0.35f) { _climbOn = true; _climbStartMs = now; if (_log) _log->event(MissionLog::EV_CLIMB); }
        if (_climbOn) {
          const uint32_t t = now - _climbStartMs;
          const float c = t < 1500 ? 0.35f * fminf(1.0f, t / 300.0f) : 0.0f;
          l = r = (_frontM < 0.35f) ? 0.0f : c; wheels = true;
        }
      } else _climbOn = false;
      if (0.5f * (l + r) > 0 && _frontM < 0.35f) { l = r = 0; emergency = true; }
      break;
    }
    default: break;                                   // IDLE, ASK states, PAUSED, DONE: standing
  }
  if (_st == DONE || _st == FINISHED) { l = r = 0; emergency = true; }  // [v21_INT] finish is a standstill
#if V25_US_FWD_GATE
  { const int a = _usHist[0], b = _usHist[1], c = _usHist[2];
    const int lo = min(a, min(b, c)), hi = max(a, max(b, c));
    if (lo > 2 && hi < 40 && hi - lo <= 12) _v25Gap = fminf(_v25Gap, lo / 100.0f);
    else if (lo > 60) _v25Gap = 9.9f; }   // [v25] front clear again -> release (a latched gate deadlocked at the I pole / end board in the full sim; a stricter release brought the end-board deadlock back)   // [v25] front clear again -> release (a latched gate deadlocked at the I pole / end board in the full sim)
  if (_st != MANUAL && _leg <= 3 && l + r > 0.005f && _v25Gap < 0.40f) l = r = 0;   // leg 4 (pole / K / H park) has its own close-range logic
#endif
  if (wheelFloorNow()) _wheelRule(l, r);   // [v23.3] after the I pole only   [v21 C1/TASK A] every driving output, including manual, obeys same-sign inner-wheel floor
  if (safeOn && _sfSlow && _st != MANUAL) {          // [v20 A3] 12 deg: slow down; a driving wheel keeps >= 0.05 (all wheels drive)
    auto sl = [&](float v) { if (v == 0) return 0.0f; const float w = v * safeSlowK; return fabsf(w) < 0.05f ? (v > 0 ? 0.05f : -0.05f) : w; };
    l = sl(l); r = sl(r);
  }

status:
  if (now - _statusMs >= 250) {
    _statusMs = now;
    String j = _statusJson(s, rover);
    if (xSemaphoreTake(_mtx, pdMS_TO_TICKS(20)) == pdTRUE) { _status = j; xSemaphoreGive(_mtx); }
  }
}

// Pillars on the RIGHT (B facade): a short object 0.5-2.5 m to the right, abeam, not a long wall.
void RouteMission::_pillars(const Sensors& s) {
  float xs[Sensors::kLidarPoints]; int nb = 0; bool cand = false;
  float rightSec[16]; int nr = 0;
  for (int i = 0; i < Sensors::kLidarPoints; i++) {
    const uint16_t cm = s.lidarCm(i);
    const float a = (i * 4 + 2) * DEG_TO_RAD;
    const float adeg = i * 4 + 2;
    if (adeg >= 60 && adeg <= 120 && nr < 16) rightSec[nr++] = cm ? cm / 100.0f : 12.0f;
    if (!cm) continue;
    const float d = cm / 100.0f, x = d * cosf(a), y = d * sinf(a);   // x forward, y right
    if (y > 0.5f && y < 2.5f && fabsf(x) < 1.2f) { xs[nb++] = x; if (fabsf(x) < 0.3f) cand = true; }
  }
  float lo = 9, hi = -9; for (int i = 0; i < nb; i++) { lo = fminf(lo, xs[i]); hi = fmaxf(hi, xs[i]); }
  const bool pillar = cand && (nb < 2 || hi - lo < 0.9f);
  if (pillar && !_pillarNear && _dist - _lastPillarM > 2.0f) {
    _pillarsN++; _lastPillarM = _dist;
    if (_log) _log->event(MissionLog::EV_PILLAR);
    Serial.printf("[mission] pillar %u at %.1f m\n", _pillarsN, _dist);
  }
  _pillarNear = pillar;
  // right side "open" (nothing within 4 m) for >= 1 m of travel: logged (candidate turn cue for the final code)
  for (int i = 1; i < nr; i++) { float v = rightSec[i]; int j = i - 1; while (j >= 0 && rightSec[j] > v) { rightSec[j + 1] = rightSec[j]; j--; } rightSec[j + 1] = v; }
  const bool open = nr == 0 || rightSec[nr / 2] > 4.0f;
  if (!open) { _rightOpenFrom = -1; _rightOpenLogged = false; }
  else if (_rightOpenFrom < 0) _rightOpenFrom = _dist;
  else if (!_rightOpenLogged && _dist - _rightOpenFrom >= 1.0f) { _rightOpenLogged = true; if (_log) _log->event(MissionLog::EV_RIGHT_OPEN); }
}

void RouteMission::_leg1(const Sensors& s, float& l, float& r) {
  const uint32_t now = millis();
  // flat-ground pitch reference (the IMU reads ~+2.7 deg on flat ground: mounting). Leg 1 is flat (log_027).
  if (s.imuOk()) _pitch0 += 0.002f * (s.pitchDeg() - _pitch0);
  // v4 (campus_3): before, _wallMs was reset on EVERY scan, so "wall lost" never fired: after the gap at 6.3 m the
  // fit stayed glued to the old line (1.20 m) and the next wall (0.90 m, converging 5-7 deg) was never accepted.
  // Now: scan timer and last-good timer are separate; lost after 1 s without an accepted fit; a NEW wall is taken
  // after 3 consistent fresh fits; a jump > 8 deg is noise unless 3 fits in a row agree (the wall really bends).
  if (_leg == 4) { if (_l4Ph >= 1) _l4Walk(s, now); else _leg4Wall(s, now); }   // v7 wall / v9 walkway-railing-ramp
  else if (now - _wallScanMs >= 250) {              // one wall fit per LiDAR snapshot
    _wallScanMs = now;
    const WallFit w = WallFit::measure(s, true, _wallOk ? &_wall : nullptr);
    bool good = w.ok && fabsf(w.angleDeg) < 35.0f && w.rmsM < (_wallOk ? 0.08f : 0.06f);
    const float wy = wrap180(s.yawDeg() + w.angleDeg);       // wall direction in the gyro frame
    if (good && !_wallOk) {                                   // new wall: 3 consistent fits first
      if (_acqN && fabsf(wrap180(wy - _acqDir)) < 4.0f) _acqN++; else _acqN = 1;
      _acqDir = wy;
      if (_acqN < 3) good = false;
      else {
        _wallDir = wy; _wyN = _wyI = 0; _jumpN = 0; _drift1.newSegment();
        if (_dSetPending) { _dSet = clampf(w.distM, 0.7f, 2.2f); _dSetPending = false; }
      }
    } else if (good) {
      if (_wyN >= 3 && fabsf(wrap180(wy - _wallDir)) > 8.0f) {
        if (_jumpN && fabsf(wrap180(wy - _jumpDir)) < 4.0f) _jumpN++; else _jumpN = 1;
        _jumpDir = wy;
        if (_jumpN >= 3) { _wallDir = wy; _wyN = _wyI = 0; _jumpN = 0; _drift1.newSegment(); } else good = false;
      } else _jumpN = 0;
    }
    if (good) {                                               // median of the last 5 directions
      _wyBuf[_wyI] = wrap180(wy - _wallDir); _wyI = (_wyI + 1) % 5; if (_wyN < 5) _wyN++;
      float t[5]; for (int i = 0; i < _wyN; i++) t[i] = _wyBuf[i];
      for (int i = 1; i < _wyN; i++) { float v = t[i]; int j = i - 1; while (j >= 0 && t[j] > v) { t[j + 1] = t[j]; j--; } t[j + 1] = v; }
      const float med = t[_wyN / 2];
      _wallDir = wrap180(_wallDir + med);
      for (int i = 0; i < _wyN; i++) _wyBuf[i] -= med;
    }
    if (good) {
      if (!_wallOk && _log) _log->event(MissionLog::EV_WALL_FOUND);
      // v9: left wall back after the B gap (>= 3 m without it) = anchor of the turn-structure window
      if (!_wallOk && _leg == 1 && _lostAt >= 0 && _dist - _lostAt >= 3.0f && _dist >= 5.0f && _sLock < 0) {   // v10: any start
        _gapAnchor = _dist;
        float lo, hi; _structWin(lo, hi); uint8_t k = 0;               // candidates outside the new window are dropped
        for (uint8_t c = 0; c < _candN; c++) if (_cand[c].a >= lo && _cand[c].a <= hi) _cand[k++] = _cand[c];
        _candN = k;
        if (_log) _log->event(MissionLog::EV_GAP_ANCHOR);
        snprintf(_msg, sizeof(_msg), "B gap ended at %.1f m: turn structure expected at %.1f m", _dist, _dist + 5.35f);
      }
      _wallOk = true; _wallGoodMs = now; _wall = w;
      float dW = w.distM;                                     // distance used by the steering law
      if (WALL_JUMPF && v23Drive()) {   // [v23.3] before the I pole = v20 (raw fit distance)                                       // [v21 C5] Prakash v4 _wallFilter: median of the last 5 accepted distances
        if (_wyN <= 1) _wdN = _wdI = 0;                       // new wall segment (direction buffer was reset): start over
        _wdBuf[_wdI] = w.distM; _wdI = (_wdI + 1) % 5; if (_wdN < 5) _wdN++;
        float t[5]; for (int i = 0; i < _wdN; i++) t[i] = _wdBuf[i];
        for (int i = 1; i < _wdN; i++) { float v = t[i]; int j = i - 1; while (j >= 0 && t[j] > v) { t[j + 1] = t[j]; j--; } t[j + 1] = v; }
        dW = t[_wdN / 2];
      }
      if (_leg == 1 && w.rmsM < 0.04f) _drift1.add(_mvT, wy);   // straight B wall: its drift in the gyro frame
      // stay PARALLEL (wall direction) + keep the distance: too far -> turn left, too close -> turn right
      if (_leg == 3) {
        // v8: leg 3 closes in to leg3WallM while driving (law of the v7 last leg: 20 deg/m, max 15 deg, target never
        // more than 10 deg ahead of the heading, max 2 deg per scan -> no failsafe, no overshoot in the simulation)
        const float yawNow = s.yawNowDeg();
        float want = wrap180(_wallDir + clampf(20.0f * (dW - _dSet), -15.0f, 15.0f));
        want = wrap180(yawNow + clampf(wrap180(want - yawNow), -10.0f, 10.0f));
        _tgt = wrap180(_tgt + clampf(wrap180(want - _tgt), -2.0f, 2.0f));
      } else {
        const float approach = clampf(10.0f * (dW - _dSet), -8.0f, 8.0f);
        _tgt = wrap180(_wallDir + approach);
      }
      // CRAB: lateral drift towards / away from the wall vs the body angle, every 0.5 m over a 2 m window
      if (_dist >= _nextCrabM) {
        _nextCrabM = _dist + 0.5f;
        _cs[_cI] = _dist; _cd[_cI] = w.distM; _cb[_cI] = -w.angleDeg; _cI = (_cI + 1) % 10; if (_cN < 10) _cN++;
        if (_cN >= 5) {
          const int iNow = (_cI + 9) % 10, iOld = (_cI + 5) % 10;
          const float ds = _cs[iNow] - _cs[iOld], dd = _cd[iNow] - _cd[iOld];
          if (ds > 1.5f) {
            float body = 0; for (int k = 0; k < 5; k++) body += _cb[(_cI + 5 + k) % 10]; body /= 5;
            const float track = atan2f(-dd, ds) * RAD_TO_DEG;               // + = moving left (towards the wall)
            const float c = track - body;
            if (fabsf(c) < 15.0f) { _crabEst = _crabN == 0 ? c : _crabEst + 0.15f * (c - _crabEst); _crabN++; }
          }
        }
      }
    } else if (_wallOk && now - _wallGoodMs > 1000) {
      _wallOk = false; _cN = 0; _acqN = 0; _jumpN = 0; _wyN = _wyI = 0; _drift1.newSegment();
      if (_leg == 1) _lostAt = _dist;                       // v9: start of a gap (same as the logged wall_lost)
      if (_log) _log->event(MissionLog::EV_WALL_LOST);     // gap / door: keep the last target heading (gyro)
    }
    _pillars(s);
  }
  _ds.setTarget(_tgt);
  if (_ds.update(s.imuOk(), s.yawNowDeg(), _cruise(), now, l, r) == DriveStraight::FAIL) {
    if (_log) _log->event(MissionLog::EV_FAILSAFE);
    l = r = 0;
    if (s.imuOk()) _realign(s, _tgt, "heading failsafe - turning back");   // v8: no pause
    else _pause(_ds.reason());                                            // IMU gone: cannot steer -> stop
  }
}

void RouteMission::fillLog(MissionLog::Sample& d, const Sensors& s, const RoverLink& rover) const {
  d.batteryV = rover.voltage(); d.rttMs = rover.rttMs();
  d.outL = _outL; d.outR = _outR;
  d.state = _st; d.leg = _leg; d.pillars = _pillarsN; d.dsStatus = _ds.status();
  d.tgtDeg = _st == T1_TURN || _st == T1_SETTLE ? _turnTgt : _tgt; d.errDeg = _ds.errorDeg(); d.crabDeg = _crabEst;
  d.wallD = _wallOk ? _wall.distM : 0; d.wallAngDeg = _wallOk ? _wall.angleDeg : 0;
  d.distM = _leg == 2 ? _dist2 : _dist; d.frontM = _frontM;
  d.manual = _st == MANUAL; d.hold = _st == HOLD; d.slope = _slope;
  // former camera fields (decoder v3 names): turn tactic, turn cycles, speed boost (cm/s), measured motion (cm/s)
  d.camPaired = false; d.snapOk = false;
  d.camRows = _tk; d.camConf = _tk == TK_CURVE ? (uint8_t)(_kN | (_kBack ? 0x80 : 0)) : _tCycles;   // [v14.3] car-like turn: piece number, +128 = reversing d.camOff = _cruise() * 100.0f;   // v9: speed_boost field = set forward speed d.camAng = _motionM < 0 ? -1.0f : _motionM * 100.0f;
  d.snapsSent = _shifts; d.snapsOk = _refType;
  if (_leg >= 2) d.crabDeg = _drift1.rate() * 60.0f;   // leg 2+: drift seen on leg 1 (logged only, not used)
  if (_st == L2_GO) { d.wallD = _refOff; d.wallAngDeg = _latOff; }   // v6: corridor offset (m) + side term (deg)
  if (_leg == 1) d.crabDeg = _sLock;                    // v9: locked turn-structure position (m along leg 1, -1 = none)
  if (_leg == 4) d.pillars = _l4Ph * 10 + (_eaPh > 9 ? 9 : _eaPh);
  d.trimLearned = _ds.learned(); d.corr = _ds.correction(); d.yawRate = _ds.yawRateDegS(); d.crabEst = _crabEst; d.boost = _boost; d.driveS = _ds.driveSeconds();   // v10.3 new-rover data   // v9: leg-4 phase x10 + edge-assist step
}

String RouteMission::_statusJson(const Sensors& s, const RoverLink& rover) {
  String j; j.reserve(1300);
  j += "{\"st\":"; j += _st;
  j += ",\"state\":\""; j += kSt[_st < 20 ? _st : 0];
  j += "\",\"leg\":"; j += _leg;
  j += ",\"tap\":["; j += tapPh; j += ','; j += tapN; j += ','; j += tapLeft; j += ','; j += String(tapG, 1); j += ','; j += String(tapPk, 1); j += ','; j += String(tapThr, 1); j += ']';   // [v19_T]
  j += ",\"msg\":\""; jsonEsc(j, _msg);
  j += "\",\"q\":\""; jsonEsc(j, (_st == T1_ASK || _st == END_ASK) ? _q : ((_ihAsk && _st == HOLD) ? (_poleFound ? "Block I pole found - continue I -> K -> H?" : "At Block I and waiting. Continue the I -> K -> H route?") : ""));
  j += "\",\"ihask\":\""; j += (_leg == 4 && !_poleUsed && (_ihAsk || _st == MANUAL || _st == PAUSED)) ? "1" : "0";
  j += "\",\"ihok\":\""; j += _poleOk() ? "1" : "0";                 // [v17B] 0 = button "Start I -> K -> H here (I am at the Block I pole)"
  j += "\",\"l4q\":\""; j += (_l4Lq && _st == END_ASK) ? "1" : "0";   // [v17B] the "ramp not found" question
  j += "\",\"prev\":\""; j += kSt[_prev < 20 ? _prev : 0];
  j += "\",\"dist\":"; j += String(_dist, 1);
  j += ",\"dist2\":"; j += String(_dist2, 1);
  j += ",\"askAt\":"; j += String(_askAt, 1);
  j += ",\"pillars\":"; j += _pillarsN;
  j += ",\"wallOk\":"; j += _wallOk ? 1 : 0;
  j += ",\"wallD\":"; j += String(_wallOk ? _wall.distM : 0, 2);
  j += ",\"dSet\":"; j += String(_dSet, 2);
  j += ",\"crab\":"; j += String(_crabEst, 1);
  j += ",\"yaw\":"; j += String(s.yawNowDeg(), 1);
  j += ",\"tgt\":"; j += String((_st == T1_TURN || _st == T1_SETTLE) ? _turnTgt : _tgt, 1);
  j += ",\"err\":"; j += String(_ds.errorDeg(), 1);
  j += ",\"learned\":"; j += String(_ds.learned(), 3);
  j += ",\"front\":"; j += String(_frontM, 2);
  j += ",\"lidarF\":"; j += String(_lidarFront, 2);
  j += ",\"slope\":"; j += _slope ? 1 : 0;
  j += ",\"pitch\":"; j += String(s.pitchDeg() - _pitch0, 1);
  j += ",\"turnNo\":"; j += _turnNo;
  j += ",\"nearInten\":"; j += s.lidarNearInten(); j += ",\"link\":"; j += _linkWait ? 0 : 1;
  if (V24_LM_CP) { j += ",\"cp\":"; j += _cp; } j += ",\"sb\":"; j += _sbRight ? 1 : 0;   // [v24] Open Sea landmark checkpoint + board-side flag for the page
  j += ",\"ref\":"; j += _refType; j += ",\"refOff\":"; j += String(_refOff, 2); j += ",\"lat\":"; j += String(_latOff, 1); j += ",\"drift\":"; j += String(_drift1.rate() * 60.0f, 1);
  j += ",\"driftOk\":"; j += _drift1.measured() ? 1 : 0;
  j += ",\"bp\":"; j += _bp; j += ",\"board\":"; j += String(_bdLockDir, 1); j += ",\"eb\":"; j += _ebOn ? 1 : 0;
  j += ",\"aim\":"; j += _aimOn ? 1 : 0; j += ",\"aimDeg\":"; j += String(_aimDeg, 1);
  j += ",\"tac\":\""; j += kTac[_tk < 6 ? _tk : 0];
  j += "\",\"tCycles\":"; j += _tCycles;
  j += ",\"shifts\":"; j += _shifts;
  j += ",\"boost\":"; j += String(_boost, 2);
  j += ",\"adj\":"; j += String(speedAdj, 2); j += ",\"outV\":"; j += String(_outV, 2);
  j += ",\"sLock\":"; j += String(_sLock, 1); j += ",\"anchor\":"; j += String(_gapAnchor, 1); j += ",\"cand\":"; j += _candN;
  j += ",\"l4ph\":"; j += _l4Ph; j += ",\"ea\":"; j += _eaPh; j += ",\"ramp\":"; j += _rampSeen ? 1 : 0;
  j += ",\"cruise\":"; j += String(_cruise(), 2);
  j += ",\"motion\":"; j += String(_motionM, 2);
  j += ",\"rover\":"; j += rover.connected() ? 1 : 0;
  j += ",\"batt\":"; j += String(rover.voltage(), 2);
  j += ",\"imu\":"; j += s.imuOk() ? 1 : 0;
  j += ",\"lidar\":"; j += s.lidarOk() ? 1 : 0;
  j += ",\"gps\":"; j += s.gpsFix() ? 1 : 0; j += ",\"sats\":"; j += s.sats();
  j += ",\"heap\":"; j += (unsigned)(ESP.getFreeHeap() / 1024);
  j += ",\"set\":{\"speed\":"; j += String(speed, 2); j += ",\"t1\":"; j += String(turnAtM, 1); j += ",\"l2\":"; j += String(leg2ExpM, 1);
  j += ",\"end\":"; j += String(endWallM, 2); j += ",\"crab\":"; j += String(crabPriorDeg, 1);
  j += ",\"auto\":"; j += autoTurn ? 1 : 0;
  j += ",\"l3\":"; j += leg3 ? 1 : 0; j += ",\"l4\":"; j += leg4 ? 1 : 0;
  j += ",\"ppast\":"; j += String(pillarPastM, 2); j += ",\"rowoff\":"; j += String(rowOffsetM, 1);
  j += ",\"l4wall\":"; j += String(leg4WallM, 1); j += ",\"l3wall\":"; j += String(leg3WallM, 2);
  j += ",\"ninten\":"; j += (int)nearMinInten; j += ",\"kp\":"; j += String(seaKp, 1); j += ",\"ki\":"; j += String(seaKi, 2);
  j += ",\"kd\":"; j += String(seaKd, 1);
  j += ",\"spast\":"; j += String(structPastM, 2); j += ",\"l4speed\":"; j += String(l4Speed, 2); j += ",\"climbp\":"; j += String(climbPow, 2);
  j += ",\"bldoff\":"; j += String(bldOffsetM, 1); j += ",\"trim\":"; j += String(seaTrimDeg, 1); j += ",\"rows\":"; j += useRows ? 1 : 0; j += ",\"bside\":"; j += String(boardSideM, 2); j += ",\"boff\":"; j += String(boardOffsetDeg, 1); j += ",\"wend\":"; j += String(wallEndM, 1);
  j += ",\"rt\":"; j += rollOn ? 1 : 0; j += ",\"rtrate\":"; j += String(rollRate, 0); j += ",\"rtout\":"; j += String(rollOut, 2); j += ",\"rtin\":"; j += String(rollIn, 2);   // [Ghanshyam] v12.6
  j += ",\"rtstart\":"; j += String(rollStartM, 1); j += ",\"rtstall\":"; j += String(rollStallS, 1); j += ",\"rtspot\":"; j += rollSpot ? 1 : 0;
  j += ",\"curve\":"; j += curveSet; j += ",\"cback\":"; j += curveBack ? 1 : 0; j += ",\"post\":"; j += ihAuto ? 1 : (extOn ? 2 : 0);   // v14
  j += ",\"so14\":"; j += soV14 ? 1 : 0; j += ",\"t1v\":"; j += t1v14 ? 1 : 0; j += ",\"cg\":"; j += cornerGuard ? 1 : 0; j += ",\"rt\":"; j += rollOn ? 1 : 0;   // [v14.3] page switches
  j += ",\"cus\":"; j += curveUsCm; j += ",\"crest\":"; j += curveRestMs; j += ",\"cv\":"; j += String(curveV, 2); j += ",\"cvb\":"; j += String(curveVb, 2); j += ",\"crate\":"; j += String(curveRate, 0);
  j += ",\"cfwdm\":"; j += String(curveFwdM, 1); j += ",\"cbackm\":"; j += String(curveBackM, 1); j += ",\"cmaxn\":"; j += curveMaxN;
  j += ",\"ext\":"; j += extOn ? 1 : 0; j += ",\"x5wall\":"; j += String(x5WallM, 1); j += ",\"x5turn\":"; j += String(x5TurnM, 1); j += ",\"x6min\":"; j += String(x6MinM, 1);   // [Ghanshyam] v12.7
  j += ",\"x6turn\":"; j += String(x6TurnM, 1); j += ",\"x7wall\":"; j += String(x7WallM, 1); j += ",\"x7stop\":"; j += String(x7StopM, 1); j += ",\"x7max\":"; j += String(x7MaxM, 1);
  j += "}}";
  return j;
}

// ---------------------------------------------------------------------------------------------------------------
// [Arjun] v13 I -> H (wk47 D7). Taught on Campus12 manual 612-1059 s; replayed detectors fire within 0-5 s of the operator's
// actions (S/D7/replay_table.md); sim twin cas_box_mission/tools/v13sim/ih_leg.py (same phases / numbers).
// Phases: 0 turn R 80 (box) | 1 roll to the railing (left 0.8-2.6 m) | 2 railing until it ends (L > max(2, d+0.5), LF 2.3-6)
// | 3 turn L 75 from the railing heading | 4 wall to the steps (F < 3.3, wide wall, L < 1.3) | 5 turn R 85 from the wall
// | 6 steps (left ~3 m) until the glass (L < min(2.4, d-0.7)) | 7 glass (RANSAC line, gated: door gaps keep the gyro)
// until the glass-side wall (left steps OUT by 0.6-1.6 m + line) | 8 that wall until the perpendicular wall (F < 1.9, wide)
// | 9 turn R 98 from the wall (= parallel to the H wall, 8 deg out) | 10 H wall on the left at 3.15 m (+ bin homing)
// until the bin (2 beams < 0.6 m, -40..+20 deg). Pitch abort only after 9. Turns: outer wheel full power, rolling.
static const float kIhWin[11][2] = {{0, 0}, {0, 2.5f}, {1.5f, 5.0f}, {0, 0}, {3.0f, 8.5f}, {0, 0}, {12, 20}, {9, 16}, {1.5f, 6}, {0, 0}, {3.5f, 7.6f}};
static const float kIhFol[11][3] = {{0}, {0}, {0}, {0}, {3.0f, 1.6f, 2.4f}, {0}, {5.0f, 2.5f, 3.4f}, {2.2f, 1.2f, 1.8f}, {3.2f, 2.0f, 2.8f}, {0}, {4.0f, 3.15f, 3.15f}};
static const uint8_t kIhNeed[11] = {0, 3, 2, 0, 2, 0, 3, 3, 2, 0, 2};
float ihSec(const Sensors& s, int a0, int a1) {                 // min range (m) of the bins with centres in [a0, a1] deg clockwise
  float b = 99.0f;
  for (int i = 0; i < Sensors::kLidarPoints; i++) {
    const int o = ((i * 4 + 2 - a0) % 360 + 360) % 360;
    if (o <= ((a1 - a0) % 360 + 360) % 360 && s.lidarCm(i)) b = fminf(b, s.lidarCm(i) / 100.0f);
  }
  return b;
}

void RouteMission::_ihStart(const Sensors& s, uint32_t now) {
  strlcpy(_msg, "Block I reached - I -> H on its own (STOP = manual)", sizeof(_msg));
  _ihPLp = s.pitchDeg(); _ihHasDir = false; _ihHold = false;
  _ihGo(0, s.yawNowDeg()); _go(IH);
  if (_poleUsed) _ihTurnTgt = _faceDir(s, 3.0f, wrap180(s.yawNowDeg() - 90.0f), _ihTurnTgt);   // [v16.1] from the pole: first right turn along the measured face (fixed -71 if none)
}

void RouteMission::_ihGo(uint8_t ph, float yaw) {
  // [v14.1]: angles measured on the Campus12 manual drive (LEFT route, run_12.mp4): steady headings -158.3 / 130.8 / -160.5 /
  // 117.9-122.9 / 16.9 deg -> -71, +69, -82, -106 (v13 had -80, +75, -85, -98 from fewer samples)
  static const float turn[11] = {-71, 0, 0, 69, 0, -82, 0, 0, 0, -106, 0};
  if (ph == 0) _ihTgt = yaw;
  else if (_ihPh == 0 || _ihPh == 3 || _ihPh == 5 || _ihPh == 9) _ihTgt = _ihTurnTgt;   // after a turn: its target (coast <= 10 deg)
  _u45N = 0; _u45I = 0; _u45FloorN = 0; _u45Floor = 0; _u45Last = -1; _u45Crawl = false;   // [v20 A3] 45-deg US learns its floor again per phase
  _ihPh = ph; _ihCnt = 0; _ihO0 = _dist; _ihFsN = 0; _ihMs = _ihWinMs = millis(); _ihDSet = 0; _ihDRef = 0; _ihNewN = 0;
  _ihWant = _ihTgt; _ihTurnPiv = false; _ihTYaw = yaw; _ihLineO = 0; _ihCreep = false; _ihNoCurve = false; _rollD = 0; _rollMs = millis();
  if (turn[ph] != 0) {
    const float ref = (ph == 3) ? _ihRail : ((ph == 5 || ph == 9) && _ihHasDir) ? _ihWall : yaw;
    _ihTurnTgt = wrap180(ref + turn[ph]); _ihTurnD = turn[ph] > 0 ? 1.0f : -1.0f;
  }
  if (ph == 9) _ihPBase = _ihPLp;
  if (ph == 1 || ph == 4 || ph == 6 || ph == 10 || ph == 2 || ph == 7 || ph == 8) { _ds.start(yaw, millis()); _ds.setTarget(_ihTgt); }
  if (_log) _log->event(MissionLog::EV_IH);
  Serial.printf("[mission] I->H phase %u\n", ph);
}

void RouteMission::_ih(const Sensors& s, uint32_t now, float yaw, float& l, float& r, bool& wheels) {
  l = r = 0;
  const float dt = 0.02f;                                     // ~loop period; only for the pitch low-pass
  _ihPLp += (s.pitchDeg() - _ihPLp) * dt / (1.0f + dt);
  if (_ihPh >= 9) {                                           // never up the 2nd ramp (|pitch| sign-free; after PITCH_SIGN + = nose up)
    if (fabsf(_ihPLp - _ihPBase) > ihPitchAbort) {
      if (now - _ihPHiMs >= 1000) { if (_log) _log->event(MissionLog::EV_IH_ABORT); if (_arTry(AR_IH_RAMP, "I->H: 2nd ramp", s, now)) return; _finishRoute(AR_OLD("I->H ABORT: slope after H (2nd ramp?) - stopped. Drive MANUALLY.")); return; }
    } else _ihPHiMs = now;
  }
  const float o = _dist - _ihO0;
  const bool turnPh = _ihPh == 0 || _ihPh == 3 || _ihPh == 5 || _ihPh == 9;
  if (turnPh && ihCurve) {                                    // [v16.1] the car-like turn (all wheels drive, may reverse like a car)
    _turnNo = 14; _turnTries = 0; _ihTurnOn = true; _startTurn(s, _ihTurnTgt); return;
  }
  if (turnPh) {                                               // rolling turn: outer wheel 0.50, inner +0.10 for 0.8 s, then -0.15
    wheels = true;
    const float left = wrap180(_ihTurnTgt - yaw) * _ihTurnD;
    if (left <= fminf(10.0f, fmaxf(3.0f, fabsf(_rate) * 0.22f))) { _ihGo(_ihPh + 1, yaw); return; }
    if (now - _ihWinMs >= 2500) { if (fabsf(wrap180(yaw - _ihTYaw)) < 3.0f) _ihTurnPiv = true; _ihWinMs = now; _ihTYaw = yaw; }
    if (now - _ihMs > 30000) { if (_arTry(AR_IH_TURN, "I->H: turn", s, now)) return; _finishRoute(AR_OLD("I->H: turn not done in 30 s - stopped, drive MANUALLY")); return; }
    if (((curveSet >> 12) & 1) && !_ihNoCurve) {               // [v14] slow forward arc, inner side never backwards, NO reversing here
      float fwd, rear; _clear(s, fwd, rear);
      if (fwd < 0.9f || now - _ihMs > 20000) _ihNoCurve = true;  // no room ahead / too slow -> the v13 rolling turn below
      else {
        wheels = false;
        const float dtr = fminf(0.1f, (now - _rollMs) / 1000.0f); _rollMs = now;
        _rollD = clampf(_rollD + 0.02f * (curveRate - _rate * _ihTurnD) * dtr, 0.0f, curveOut);
        const float outer = fminf(curveOut, 0.22f + 0.5f * _rollD), inner = fmaxf(wheelFloor ? curveInMin : 0.0f, outer - _rollD);   // [v21 C1] inner >= curveInMin (v20: 0)
        if (_ihTurnD > 0) { l = inner; r = outer; } else { l = outer; r = inner; }
        return;
      }
    }
    float in = _ihTurnPiv ? -0.5f : (now - _ihMs < 800 ? 0.10f : -0.15f);
    if (wheelFloor) in = _ihTurnPiv ? WHEEL_MIN : 0.10f;   // [v21 C1] all wheels drive: rolling arc, inner never 0 / backwards
    if (_ihTurnD > 0) { l = in; r = 0.5f; } else { l = 0.5f; r = in; }
    return;
  }
  // people / anything ahead: stop and wait (GentleDrive ramps the stop); the bin itself ends phase 10
  if (ihPost || _ihPh != 10 || o < kIhWin[10][0]) {             // [v16.1] ihPost: the post stop is at x7StopM > holdM, so the hold stays on
    if (_frontM < holdM) {
      if (!_ihHold) { _ihHold = true; _ihHoldMs = now; if (_log) _log->event(MissionLog::EV_HOLD); strlcpy(_msg, "I->H: something in front - waiting", sizeof(_msg)); }
      _ihClearMs = now;
      if (now - _ihHoldMs > 45000 && _arTry(AR_IH_BLOCK, "blocked ahead", s, now)) return;
      if (now - _ihHoldMs > 45000) _finishRoute(AR_OLD("I->H: blocked 45 s - stopped, drive MANUALLY"));
      return;
    }
    if (_ihHold && now - _ihClearMs < 2000) return;
    if (_ihHold) { _ihHold = false; if (_log) _log->event(MissionLog::EV_HOLD_END); _ds.start(yaw, now); _ds.setTarget(_ihTgt); }
  }
  if (now - _ihChkMs >= 250) {                                // ---- landmark AND odometry window, every 250 ms
    _ihChkMs = now;
    const float L = ihSec(s, 254, 290), LF = ihSec(s, 300, 332), F = ihSec(s, -14, 14);
    const float dref = _ihPh == 2 ? _ihDSet : (_ihDRef > 0 ? _ihDRef : (_ihPh == 6 ? 3.0f : 1.2f));
    bool lm = false;
    switch (_ihPh) {
      case 1: lm = L >= 0.8f && L <= 2.6f; break;
      case 2: lm = L > fmaxf(2.0f, dref + 0.5f) && LF > 2.3f && LF < 6.0f; break;
      case 4: { const float ft = fmaxf(3.3f, x5TurnM);         // [v14] turn before the grooved strip (v12.7 x5turn 3.8 m; v13 had 3.3 m)
                if (F < 1.5f && _frontWall(s, 1.6f)) { if (_arTry(AR_IH_STEPS, "I->H: steps", s, now)) return; _finishRoute(AR_OLD("I->H: steps closer than 1.5 m - stopped, drive MANUALLY")); return; }   // [v14] hard rule
                lm = F < ft && L < 1.3f && _frontWall(s, ft + 0.1f); break; }
      case 6: lm = L < fminf(2.4f, (_ihDSet > 0 ? _ihDSet : dref) - 0.7f); break;   // [v14.1]: vs the distance SET at the start of the phase (the re-anchored dref followed the wall in; Campus12 replay)
      case 7: { float a, d; lm = L >= dref + 0.6f && L <= dref + 1.6f && LineRef::sectorFit(s, 270, 45, 0.4f, dref + 2.0f, 1.0f, a, d) &&
                               d >= dref + 0.5f && d <= dref + 1.7f && fabsf(LineRef::wrap180(a + 90) - 90) < 25; break; }
      case 8: lm = F < 1.9f && _frontWall(s, 2.0f); break;
      case 10: if (ihPost) { float px, py, pw; lm = _narrowAhead(s, px, py, pw) && px <= x7StopM && fabsf(py) <= 0.8f; break; }   // [v16.1] the H post
               { int n = 0; for (int i = 80; i < 95; i++) { const uint16_t c = s.lidarCm(i % 90); if (c && c < 60) n++; }
                 const int us = s.usCm(0); lm = n >= 2 || (us > 2 && us < 50 && F < 0.9f); break; }
    }
    _ihCnt = (lm && o >= kIhWin[_ihPh][0] && o <= kIhWin[_ihPh][1]) ? _ihCnt + 1 : 0;
    if (_ihCnt >= kIhNeed[_ihPh]) {
      if (_ihPh == 10) { if (_log) _log->event(MissionLog::EV_DONE); _finishRoute(ihPost ? "ARRIVED at the H post - stopped (I->H autonomous)" : "ARRIVED at H: bin ahead - stopped (I->H autonomous)"); return; }
      _ihGo(_ihPh + 1, yaw); return;
    }
    if (o > kIhWin[_ihPh][1] && _arTry(AR_IH_WIN, "I->H: landmark", s, now)) return;
    if (o > kIhWin[_ihPh][1]) { snprintf(_msg, sizeof(_msg), AR_OLD("I->H phase %u: landmark not found within %.1f m - drive MANUALLY"), _ihPh, kIhWin[_ihPh][1]); _finishRoute(_msg); return; }
    // ---- steering reference
    if (_ihPh == 1) _ihRail = _ihWant = _ihTgt;                // roll on the turn heading
    else if (_ihPh == 2) {                                      // railing posts (2-3 beams, no line): keep the distance
      if (L >= 0.6f && L <= 2.6f) { if (_ihDSet <= 0) _ihDSet = clampf(L, 0.9f, 1.8f); _ihWant = wrap180(_ihRail + clampf(12.0f * (L - _ihDSet), -8, 8)); }
      if (L < 0.45f) _ihWant = wrap180(_ihRail - 10);
    } else {                                                    // wall line (RANSAC): gated by direction + distance, re-anchor after 5
      const float* fp = kIhFol[_ihPh]; float a, d;
      if (LineRef::sectorFit(s, 270, 45, 0.4f, fp[0], 1.0f, a, d)) {
        _ihLineO = o;                                           // [v14] curb keep-out: left line seen here
        a = LineRef::wrap180(a + 90) - 90;                      // -90..90
        const float dm = wrap180(yaw - a);
        if (_ihDRef > 0 && fabsf(wrap180(dm - _ihDir0)) < 8 && fabsf(d - _ihDRef) < 0.4f) { _ihWall = wrap180(_ihWall + 0.3f * wrap180(dm - _ihWall)); _ihDRef = d; _ihNewN = 0; }
        else if (fabsf(a) < 20) {
          _ihNewN = (_ihNewN && fabsf(wrap180(dm - _ihNewA)) < 4 && fabsf(d - _ihNewD) < 0.15f) ? _ihNewN + 1 : 1; _ihNewA = dm; _ihNewD = d;
          if (_ihNewN >= (_ihDRef > 0 ? 5 : 3)) { _ihDir0 = _ihWall = dm; _ihDRef = d; _ihNewN = 0; _ihHasDir = true; if (_ihDSet <= 0) _ihDSet = clampf(d, fp[1], fp[2]); }
        }
      }
      if (_ihDRef > 0) _ihWant = wrap180(_ihWall + clampf(15.0f * (_ihDRef - _ihDSet), _ihPh == 10 ? -20.0f : -12.0f, 12.0f));
      if (_ihPh == 10) {                                        // bin homing: nearest compact return 0.6-2.5 m, -44..+30 deg, off the wall
        float bd = 99, ba = 0;
        for (int k = -11; k < 8; k++) {
          const uint16_t c = s.lidarCm((k + 90) % 90); if (c < 60 || c > 250) continue;
          const float ang = -(k * 4 + 2.0f), dd = c / 100.0f;     // + = left
          if (_ihDRef > 0 && dd * sinf(ang * DEG_TO_RAD) > _ihDRef - 1.0f) continue;
          if (dd < bd) { bd = dd; ba = ang; }
        }
        if (bd < 99) _ihWant = wrap180(yaw + clampf(ba, -20, 20));
      }
      if (L < 0.45f) _ihWant = wrap180((_ihDRef > 0 ? _ihWall : _ihTgt) - 10);
    }
    // [v14] HARD RULE curb keep-out (V12_VS_PRAKASH_V3 5/6.4: a 2-3 step drop to the road on the RIGHT, invisible to LiDAR
    // and side ultrasonics): the left line is the only distance reference. Lost > 2 m -> creep, heading held, no right steer;
    // lost > 4 m -> gentle stop, manual.
    if (_ihPh >= 4 && _ihPh != 5 && _ihPh != 9) {
      const float lost = o - _ihLineO;
      if (lost > 4.0f) { if (_arTry(AR_IH_LOST, "I->H: wall lost", s, now)) return; _finishRoute(AR_OLD("I->H: left wall lost for 4 m (curb side) - stopped, drive MANUALLY")); return; }
      _ihCreep = lost > 2.0f;
      if (_ihCreep && wrap180(_ihWant - _ihTgt) < 0) _ihWant = _ihTgt;   // never steer toward the drop without a reference
    } else _ihCreep = false;
    _ihTgt = wrap180(_ihTgt + clampf(wrap180(_ihWant - _ihTgt), -1.5f, 1.5f));   // 6 deg/s: DriveStraight failsafe stays quiet
    _ds.setTarget(_ihTgt);
  }
  if (_ihPh == 10) _us45(s, _outL, _outR); else _u45Crawl = false;   // [v20 A3] 45-deg ultrasonic: ONLY in the H-wall phase, advisory crawl
  if (_ds.update(s.imuOk(), yaw, _ihCreep ? 0.14f : (_ihPh == 10 ? (_u45Crawl ? 0.10f : 0.15f) : 0.20f), now, l, r) == DriveStraight::FAIL) {
    if (_log) _log->event(MissionLog::EV_FAILSAFE); l = r = 0;
    if (ihCurve && _ihFsN < 3) { _ihFsN++; _ihRealign = true; _ihTurnOn = true; _turnNo = 14; _turnTries = 0; _startTurn(s, _ihTgt); return; }   // [v16.1] car-like turn back onto the heading (max 3 per phase)
    if (_arTry(AR_IH_FS, "I->H: heading", s, now)) return;
    _finishRoute(AR_OLD("I->H: heading failsafe - stopped, drive MANUALLY"));
  }
}

// ===================================================================================================================
// [v19_P] BLOCK I POLE MANOEUVRE. _pmStep runs every control tick in L4_FOLLOW phase 20 (before the guards) from the detection
// (EV_I_POLE, _poleWX/_poleWY set) until it returns true; wheels in _pmL/_pmR (wheels=false: GentleDrive ramps).
// true = pole + bin >= 0.5 m behind the rear and heading within 10 deg of _bCorr-45 (the caller then holds _bHd straight).
//  * tracks the pole (r 0.06) and the bin beside it (r 0.15, the small blob <= 0.6 m from the pole) in its OWN odometry
//    (also counts reversing), refreshed from LiDAR returns near the predicted places; kept when they fall in the blind zone
//  * every scan plans car-like arcs (|k| <= 1/2.3 m, all wheels forward or all backwards, inner >= 0.05): 7 first arcs of
//    1.2 m, each followed by the arc toward _bCorr-45, swept body 0.53 x 0.42 m vs pole/bin (>= 0.35 m) and vs every other
//    LiDAR return (>= 0.25 m). Best = ends on the goal heading with pole+bin behind, smooth
//  * only the pole+bin are exempt from the guards: a blocked path by anything else = stop and wait (people)
//  * no forward arc keeps 0.35 m (or < 0.25 m now) -> 0.6 s standstill, reverse arc (rear US + rear LiDAR checked) chosen
//    so a clean forward arc exists from its end, 0.6 s standstill, forward again (max 6 reversals, then the operator)
static const float kPmKmax = 1.0f / 2.3f, kPmHL = 0.265f, kPmHW = 0.21f, kPmV = 0.275f, kPmVb = 0.20f, kPmMps = 1.03f;
static float g_pmRearX = -99.0f;
static uint32_t g_pmStallMs = 0, g_pmGripMs = 0;
// a stalled arc (gyro shows no turn the wanted way for 2 s: the wheels lock on the paving, campus_2): 0.75 s straight = a new grip
static float pmGrip(float k, float rate, uint32_t now, float w) {
  if (now - g_pmGripMs < 750 && g_pmGripMs) return 0.0f;
  if (fabsf(k) < 0.2f || rate * (k > 0 ? 1.0f : -1.0f) > 2.0f) { g_pmStallMs = now; return w; }
  if (now - g_pmStallMs > 2000) { g_pmGripMs = now ? now : 1; g_pmStallMs = now; return 0.0f; }
  return w;
}
static float g_pmPass = 0;   // [v20_A1] lateral side (left +) the last planned path passes the pole on (0 = not reached)
static float g_pmPx[90], g_pmPy[90]; static int g_pmN = 0; static float g_pmTx[2], g_pmTy[2], g_pmTr[2]; static int g_pmTn = 0;

static float pmBoxD(float px, float py, float x, float y, float h) {   // point -> body rectangle at pose (x, y, h), m (0 inside)
  const float c = cosf(h), sn = sinf(h), dx = px - x, dy = py - y, u = dx * c + dy * sn, v = -dx * sn + dy * c;
  const float eu = fmaxf(0.0f, fabsf(u) - kPmHL), ev = fmaxf(0.0f, fabsf(v) - kPmHW);
  return sqrtf(eu * eu + ev * ev);
}

float RouteMission::_pmClr(float x, float y, float h, float& oth, const Sensors& s, bool useLidar) const {
  float m = 9.9f;
  for (int j = 0; j < g_pmTn; j++) m = fminf(m, pmBoxD(g_pmTx[j], g_pmTy[j], x, y, h) - g_pmTr[j]);
  oth = 9.9f;
  if (useLidar) for (int i = 0; i < g_pmN; i++) oth = fminf(oth, pmBoxD(g_pmPx[i], g_pmPy[i], x, y, h));
  return m;
}

// Campus21 visual/LiDAR alignment: the I ramp edge lies about 7.5 m from the pole,
// roughly 7 deg to the right of the corridor axis. Keep a padded pole-relative sector.
bool RouteMission::_v22RampZoneLocal(float x, float y, float yaw, float poleX, float poleY) const {
#if V22_RAMP_KEEP_OUT
  const float dx = x - poleX, dy = y - poleY;
  const float range = hypotf(dx, dy);
  const float bearing = wrap180(yaw + atan2f(dy, dx) * RAD_TO_DEG - _bCorr);
  return range >= V22_RAMP_RANGE_MIN_M && range <= V22_RAMP_RANGE_MAX_M &&
         fabsf(wrap180(bearing - V22_RAMP_BEARING_OFFSET_DEG)) <= V22_RAMP_BEARING_HALF_DEG;
#else
  (void)x; (void)y; (void)yaw; (void)poleX; (void)poleY; return false;
#endif
}

// one candidate from (x0, y0, h0) (rover frame now): arc k for len (sg -1 = backwards), then (tail) the arc to the goal heading
float RouteMission::_pmPlan(const Sensors& s, float x0, float y0, float h0, float k, float sg, float len, bool tail, bool& trOk, bool& otOk,
                            float thr, float& endH, bool& behind) const {
  const float goal = wrap180(_pmGoal - s.yawNowDeg()) * DEG_TO_RAD;
  float x = x0, y = y0, h = h0, mc = 9.9f, o; trOk = otOk = true; g_pmPass = 0;
  const float yawNow = s.yawNowDeg();
  // Keep the complete pole escape outside the Campus21 pole-relative ramp
  // sector.  Phase 22 also guards this sector, but that is too late: an arc
  // selected here may already have entered the I-building ramp approach.
  const float poleLX = g_pmTx[0], poleLY = g_pmTy[0];
  const bool startsInRamp = _v22RampZoneLocal(x0, y0, yawNow, poleLX, poleLY);
  const float rampA = wrap180(_bCorr + V22_RAMP_BEARING_OFFSET_DEG - yawNow) * DEG_TO_RAD;
  const float rampX = poleLX + 0.5f * (V22_RAMP_RANGE_MIN_M + V22_RAMP_RANGE_MAX_M) * cosf(rampA);
  const float rampY = poleLY + 0.5f * (V22_RAMP_RANGE_MIN_M + V22_RAMP_RANGE_MAX_M) * sinf(rampA);
  float prevRampD = hypotf(x0 - rampX, y0 - rampY);
  const float ds = 0.08f; const int nA = (int)(len / ds + 0.5f), nB = tail ? 50 : 0;
  for (int i = 0; i < nA + nB; i++) {
    float kk = k, sgn = sg;
    if (i >= nA) { sgn = 1.0f; float e = wrap180((goal - h) * RAD_TO_DEG) * DEG_TO_RAD; kk = fmaxf(-kPmKmax, fminf(kPmKmax, 2.0f * e)); }
    h += kk * ds * sgn; x += sgn * ds * cosf(h); y += sgn * ds * sinf(h);
    // v23 pole pass is right-turn-only: forward curvature is right (negative);
    // reverse curvature is positive because reversing flips yaw response.
    if (kk * sgn > 0.0001f) trOk = false; // v23: rightward yaw change only, including reverse arcs
    if (g_pmPass == 0 && g_pmTn > 0 && x >= g_pmTx[0]) g_pmPass = (y >= g_pmTy[0]) ? 1.0f : -1.0f;   // [v20_A1]
    const float c = _pmClr(x, y, h, o, s, i < nA + 20);              // other returns: the first ~1.6 m beyond the arc start
    mc = fminf(mc, c);
    if (c < (i < nA || a1Pole ? thr : fminf(thr, 0.30f))) trOk = false;   // [v20_A1] the tail keeps the full clearance too
    const float rampD = hypotf(x - rampX, y - rampY);
    if (!V23_STRAIGHT_TO_K_WALL && _v22RampZoneLocal(x, y, yawNow, poleLX, poleLY) && (!startsInRamp || rampD + 0.02f < prevRampD)) trOk = false;
    prevRampD = rampD; // If already inside, only a path moving outwards is valid.
    if (o < (sg < 0 && i < nA ? 0.15f : 0.25f)) otOk = false;
    if (sg < 0 && i < nA && pmBoxD(g_pmRearX, 0.0f, x, y, h) < 0.15f) otOk = false;   // rear ultrasonic echo behind
  }
  endH = h; behind = true;
  for (int j = 0; j < g_pmTn; j++) {                                 // pole/bin behind the rear by >= 0.5 m at the end pose
    const float dx = g_pmTx[j] - x, dy = g_pmTy[j] - y;
    if (dx * cosf(h) + dy * sinf(h) > -(kPmHL + 0.5f)) behind = false;
  }
  return mc;
}

// [v23.5] POLE ZONE OBJECT ESCAPE (user, campus run 01.12.: the pole was approached, the arc around it did not turn, the rover
// stopped in front of it and waited for it to move like for a person). Stand, reverse straight, stand, turn 40 deg right, go on.
void RouteMission::_peStart(uint32_t now, const char* why) {
  _pePh = 1; _peMs = _peTickMs = now; _peRev = 0; _a1Ph = 0; _pmOn = false;
  if (_log) _log->event(MissionLog::EV_BACKUP);
  strlcpy(_msg, why, sizeof(_msg)); Serial.printf("[mission] %s\n", _msg);
}

bool RouteMission::_peStep(const Sensors& s, uint32_t now, float yaw, float& l, float& r) {
  l = r = 0;
  const float dt = fminf(0.2f, (now - _peTickMs) / 1000.0f); _peTickMs = now;
  if (_pePh == 1 || _pePh == 3) {                                    // standstill: wheels really at 0 for 0.65 s (gearbox)
    if (_outL != 0 || _outR != 0) _peMs = now;
    if (now - _peMs < 650) return true;
    if (_pePh == 1) { if (_frontM >= 1.6f) { _pePh = 3; _peMs = now - 650; return true; } _pePh = 2; _peMs = now; _peRev = 0; return true; }   // room enough: no reverse
    _pePh = 0; _peN++; _peD0 = _dist;
    if (_l4Ph < 20) _bStart(s);                                      // pole route not started yet (approach / creep): start it now
    _a1Ph = 0; _a1Used = true; _pmOn = false; _pmDone = false; _poleFound = _poleUsed = true; _v22PolePassed = true;
    _bHd = wrap180(yaw - (_peN == 1 ? peTurnDeg : 0.6f * peTurnDeg));
    _l4Ph = 22; _aStep = 3; _bD0 = _dist; _bnN = 0; _gBits = 0; _gFaceN = 0; _l4ScanMs = 0; _tgt = _bHd;
    if (_st != L4_FOLLOW) _go(L4_FOLLOW);
    char m[72]; snprintf(m, sizeof(m), "pole zone: object - reversed %.2f m, turning right", _peRev);
    _realign(s, _bHd, m);
    return true;
  }
  _peRev += fabsf(_outV) * 1.03f * dt;                               // phase 2: reverse straight
  float lr = 9.9f;
  for (int i = 41; i <= 49; i++) { const uint16_t cm = s.lidarCm(i); if (cm) lr = fminf(lr, cm / 100.0f); }
  const int us = s.usCm(3);
  if (_peRev >= peRevM || now - _peMs > 6000 || lr < 0.45f || (us > 2 && us < 30)) { _pePh = 3; _peMs = now; return true; }
  l = r = -0.18f;
  strlcpy(_msg, "pole zone: object ahead - reversing", sizeof(_msg));
  (void)yaw; return true;
}

bool RouteMission::_pmStep(const Sensors& s, uint32_t now) {
  const float PMT = a1Pole ? fminf(a1PmClrM, V22_POLE_CLEARANCE_M) : 0.35f; // v22: 0.50 m planned clearance at pole/bin
  const float yaw = s.yawNowDeg(), yr = yaw * DEG_TO_RAD, c = cosf(yr), sn = sinf(yr);
  if (!_pmOn) {                                                      // ---- start: pole from the detector, bin from this scan
    _pmOn = true; _pmPh = 1; _pmRev = 0; _pmK = 0; _pmX = _odX; _pmY = _odY; _pmPX = _poleWX; _pmPY = _poleWY; _pmBinOk = 0;
    _pmGoal = wrap180(_bCorr - 45.0f + _v22PoleGoalOffset); _pmMs = _pmT0 = now; _pmScanMs = 0; _pmTickMs = now; _pmMinC = 9.9f; _pmWaitMs = 0;
    float bx = 0, by = 0; int bn = 0;
    for (int i = 0; i < Sensors::kLidarPoints; i++) {
      const uint16_t cm = s.lidarCm(i); if (cm < 20 || cm > 500) continue;
      const float a = (i * 4 + 2) * DEG_TO_RAD, lx = cm / 100.0f * cosf(a), ly = -cm / 100.0f * sinf(a);
      const float wx = _pmX + lx * c - ly * sn, wy = _pmY + lx * sn + ly * c, d = hypotf(wx - _pmPX, wy - _pmPY);
      if (d > 0.15f && d < 0.65f) { bx += wx; by += wy; bn++; }
    }
    if (bn && bn <= (a1Pole ? 14 : 6)) { _pmBX = bx / bn; _pmBY = by / bn; _pmBinOk = 1; }   // [round 2] a bin seen from 1.2 m gives up to ~12 returns
    if (_log) _log->event(MissionLog::EV_X_LEG);
  }
  // Pole motion has its own bounded manoeuvre/retry ladder. The cumulative
  // pole-to-K cap is checked only after EV_PASSED transitions to phase 22.
  const float dt = fminf(0.1f, (now - _pmTickMs) / 1000.0f); _pmTickMs = now;   // own odometry (+ reversing)
  _pmX += _outV * kPmMps * dt * c; _pmY += _outV * kPmMps * dt * sn;
  if (_pmPh == 3 || _pmPh == 5) {                                    // ---- standstill before / after reversing: timed EVERY tick
    _pmL = _pmR = 0;
    if (_outL != 0 || _outR != 0) _pmMs = now;
    if (now - _pmMs < 650) return false;                             // >= 0.6 s at exactly 0 (+ margin)
    if (_pmPh == 3) { _pmPh = 4; _pmRD = 0; } else _pmPh = 1;
    _pmScanMs = 0;                                                   // plan at once
  }
  if (now - _pmScanMs < 250 && _pmScanMs) return false;              // wheels as planned until the next scan
  _pmScanMs = now;
  // ---- tracked objects in the rover frame + LiDAR refresh; other returns (<= 3 m) kept for the people / wall check
  if (a1Pole && _a1Conf) {                                           // pole is a fixed landmark in the A1 world frame.
    // Do not add the rover's odometry delta here: doing so made the physical pole
    // translate with the rover, which corrupted both clearance and the Campus21
    // pole-relative ramp sector.  LiDAR below may refine this fixed estimate.
    _pmPX = _a1PX; _pmPY = _a1PY;                                    // bin = re-fit every scan from the returns 0.15-0.65 m from it
    float bx = 0, by = 0; int bn = 0;
    for (int i = 0; i < Sensors::kLidarPoints; i++) {
      const uint16_t cm = s.lidarCm(i); if (cm < 20 || cm > 500) continue;
      const float a = (i * 4 + 2) * DEG_TO_RAD, d = cm / 100.0f, lx = d * cosf(a), ly = -d * sinf(a);
      const float wx = _pmX + lx * c - ly * sn, wy = _pmY + lx * sn + ly * c, dp = hypotf(wx - _pmPX, wy - _pmPY);
      if (dp > 0.15f && dp < 0.65f) { bx += wx + 0.2f * (wx - _pmX) / d; by += wy + 0.2f * (wy - _pmY) / d; bn++; }   // surface + r = centre
    }
    if (bn && bn <= 14) { _pmBX = bx / bn; _pmBY = by / bn; _pmBinOk = 1; }
  }
  float wX[2] = {_pmPX, _pmBX}, wY[2] = {_pmPY, _pmBY};
  const float rr[2] = {a1Pole ? 0.06f + 0.15f : 0.06f, a1Pole ? 0.20f + 0.15f : 0.15f};   // [round 3] + 0.15 m uncertainty margin
  float liveMin = 9.9f;                                              // [round 3] measured body clearance to the pole / bin returns
  g_pmTn = _pmBinOk ? 2 : 1;
  float ax[2] = {0, 0}, ay[2] = {0, 0}; int an[2] = {0, 0}; g_pmN = 0;
  for (int j = 0; j < g_pmTn; j++) { const float dx = wX[j] - _pmX, dy = wY[j] - _pmY; g_pmTx[j] = dx * c + dy * sn; g_pmTy[j] = -dx * sn + dy * c; g_pmTr[j] = rr[j]; }
  for (int i = 0; i < Sensors::kLidarPoints; i++) {
    const uint16_t cm = s.lidarCm(i); if (cm < 20 || cm > 300) continue;
    const float a = (i * 4 + 2) * DEG_TO_RAD, lx = cm / 100.0f * cosf(a), ly = -cm / 100.0f * sinf(a);
    bool tr = false;
    for (int j = 0; j < g_pmTn; j++) { const float d = hypotf(lx - g_pmTx[j], ly - g_pmTy[j]);
      if (d < rr[j] + 0.25f) { tr = true; liveMin = fminf(liveMin, pmBoxD(lx, ly, 0, 0, 0)); if (!a1Pole && d < rr[j] + 0.15f) { ax[j] += lx + rr[j] * lx / (cm / 100.0f); ay[j] += ly + rr[j] * ly / (cm / 100.0f); an[j]++; } } }
    if (!tr) { g_pmPx[g_pmN] = lx; g_pmPy[g_pmN] = ly; g_pmN++; }
    if (a1Pole && !tr) for (int j = 0; j < g_pmTn; j++) if (hypotf(lx - g_pmTx[j], ly - g_pmTy[j]) < 1.5f) liveMin = fminf(liveMin, pmBoxD(lx, ly, 0, 0, 0));   // [round 3] the
                                                                     // live check also counts returns up to 1.5 m from the estimates (estimate drift)
  }
  for (int j = 0; j < g_pmTn; j++) if (an[j]) {                       // surface returns pushed by r = centre; gentle update
    const float lx = ax[j] / an[j], ly = ay[j] / an[j];
    g_pmTx[j] += 0.3f * (lx - g_pmTx[j]); g_pmTy[j] += 0.3f * (ly - g_pmTy[j]);
    const float nx = _pmX + g_pmTx[j] * c - g_pmTy[j] * sn, ny = _pmY + g_pmTx[j] * sn + g_pmTy[j] * c;
    if (j == 0) { _pmPX = nx; _pmPY = ny; } else { _pmBX = nx; _pmBY = ny; }
  }
  { const int us = s.usCm(3); g_pmRearX = (us > 2 && us < 80) ? -kPmHL - us / 100.0f : -99.0f; }   // rear ultrasonic (reverse checks only)
  float o; const float c0 = _pmClr(0, 0, 0, o, s, false); _pmMinC = fminf(_pmMinC, c0);
  // ---- done?
  bool behind = true;
  for (int j = 0; j < g_pmTn; j++) if (g_pmTx[j] > -(kPmHL + 0.5f)) behind = false;
  // The K approach is a straight, IMU-held 45 degree course.  End the pole
  // maneuver once the nose has turned onto that course and the pole/bin are
  // geometrically clear of the body; don't require them to be 0.5 m behind
  // the rear, which caused repeated reverse-search loops at the pole.
  const bool polePastCenter = g_pmTn > 0 && g_pmTx[0] < -0.30f && g_pmTy[0] > (kPmHW + 0.05f) &&
                              (!_pmBinOk || g_pmTn < 2 || (g_pmTx[1] < -0.30f && g_pmTy[1] > (kPmHW + 0.05f)));
  if (fabsf(wrap180(yaw - _pmGoal)) <= 8.0f && c0 >= PMT && liveMin >= PMT && polePastCenter) {
    snprintf(_msg, sizeof(_msg), "pole passed (min clearance %.2f m, %d reversals) - on to K", _pmMinC, _pmRev);
    Serial.printf("[mission] %s\n", _msg); _bHd = _pmGoal; _v22PoleGoalOffset = 0; _v22PolePassed = true; _pmOn = false; _pmPh = 0; _pmL = _pmR = 0; return true;
  }
  if (now - _pmT0 > 120000 && _arTry(AR_POLE_T, "pole manoeuvre", s, now)) { _pmL = _pmR = 0; return false; }
  if (now - _pmT0 > 120000) { _pmL = _pmR = 0; _ask(END_ASK, AR_OLD("Pole manoeuvre not done in 120 s - drive MANUALLY past the pole")); _pmOn = false; return false; }
  if (_pmPh == 4) {                                                  // ---- reverse arc piece
    _pmRD += fabsf(_outV) * kPmMps * 0.25f;
    bool tO, oO, bh; float eh; const float m = _pmPlan(s, 0, 0, 0, _pmRK, -1.0f, 0.24f, false, tO, oO, fminf(a1Pole ? PMT : 0.25f, c0 - 0.01f), eh, bh);
    (void)m;
    bool fwdOk = false;
    if (_pmRD >= 0.3f) for (int q = -V22_POLE_ARC_DIVISIONS; q <= V22_POLE_ARC_DIVISIONS && !fwdOk; q++) { bool a, b, bb; float e; _pmPlan(s, 0, 0, 0, q * kPmKmax / V22_POLE_ARC_DIVISIONS, 1, 1.2f, false, a, b, PMT, e, bb); fwdOk = a && b && c0 >= PMT; }
    static float live0 = 9.9f; if (_pmRD < 0.01f) live0 = liveMin;   // [round 3] reversing must not bring the pole / bin closer once inside 0.7
    const bool liveRev = a1Pole && liveMin < PMT && liveMin < live0 - 0.03f;
    if (!tO || !oO || _pmRD >= _pmRMax || fwdOk || liveRev) { _pmPh = 5; _pmMs = now; _pmL = _pmR = 0; return false; }
    const float w = clampf(_pmRK / kPmKmax * 0.15f, -0.15f, 0.15f);  // backwards: yaw rate = k * v, v < 0 -> sign flips
    _pmL = -kPmVb + w; _pmR = -kPmVb - w;
    snprintf(_msg, sizeof(_msg), "pole: reversing on an arc for room (%d)", _pmRev); return false;
  }
  // ---- forward planning
  float bestS = 1e9f, bestK = 0; bool any = false, trOnly = false;
  const bool liveBad = a1Pole && liveMin < PMT;                     // [round 3] measured < 0.7: stop, rest, reverse arc, re-plan
  for (int q = -V22_POLE_ARC_DIVISIONS; q <= V22_POLE_ARC_DIVISIONS && !liveBad; q++) {
    const float k = q * kPmKmax / V22_POLE_ARC_DIVISIONS; bool tO, oO, bh; float eh;
    // A candidate is only driven for the current scan interval.  Score and safety-check
    // this first 1.2 m right arc, then re-plan from the next LiDAR scan; forcing a
    // hypothetical immediate 45-degree tail rejected valid pole exits.
    _pmPlan(s, 0, 0, 0, k, 1.0f, 1.2f, false, tO, oO, a1Pole ? PMT : fminf(PMT, c0 - 0.01f), eh, bh);
    if (!tO || c0 < (a1Pole ? PMT : 0.25f)) continue;                 // keep measured pole/bin clearance
    const float sideP = (a1Pole && _pmBinOk && g_pmTn > 1 && g_pmTx[0] > 0 && g_pmPass != 0 && (g_pmTy[1] - g_pmTy[0]) * g_pmPass > 0) ? 1.5f : 0.0f;   // [v20_A1] pass away from the bin
    if (!oO) { trOnly = true; continue; }
    const float sc = fabsf(wrap180((eh * RAD_TO_DEG + yaw) - _pmGoal)) / 45.0f + (bh ? 0.0f : 2.0f) + 0.3f * fabsf(k - _pmK) / kPmKmax
                   + (behind ? 2.0f * fabsf(k - clampf(2.0f * wrap180(_pmGoal - yaw) * DEG_TO_RAD, -kPmKmax, kPmKmax)) / kPmKmax : 0.0f) + sideP;   // past: turn onto the goal now
    if (sc < bestS) { bestS = sc; bestK = k; any = true; }
  }
  if (any) {
    _pmWaitMs = 0; _pmK = bestK;
    const float rDes = bestK * kPmV * kPmMps * RAD_TO_DEG;           // wanted yaw rate (deg/s); the rover under/oversteers
    const float w = clampf(bestK / kPmKmax * 0.225f + 0.006f * (rDes - _rate), -0.225f, 0.225f);
    float wg = pmGrip(bestK, _rate, now, w);
    if (wg > 0.0f) wg = 0.0f;                                     // v23: feedback must not reverse the right-only arc direction
    _pmL = kPmV - wg; _pmR = kPmV + wg;
    snprintf(_msg, sizeof(_msg), "pole: arc %+.2f /m, clearance %.2f m", bestK, c0); return false;
  }
  _pmL = _pmR = 0;
  if (trOnly) {                                                      // the pole path is fine, something else is in it: people rule
    if (!_pmWaitMs) { _pmWaitMs = now ? now : 1; if (_log) _log->event(MissionLog::EV_HOLD); }
    if (now - _pmWaitMs < 10000) { strlcpy(_msg, "pole: something in the way - waiting", sizeof(_msg)); return false; }
    _pmWaitMs = 0;                                                   // still there after 10 s (a post, not a person): back off from it
  }
  if (_pmRev >= 6 && _arTry(AR_POLE_REV, "pole manoeuvre", s, now)) { _pmL = _pmR = 0; return false; }
  if (_pmRev >= 6) { _ask(END_ASK, AR_OLD("Pole: no clean way around after 6 reversals - drive MANUALLY")); _pmOn = false; return false; }
  float bR = -1e9f; _pmRK = 0; _pmRMax = 0.8f; bool rOk = false;     // v23: search short reverse-right staging arcs before the longer fallback
  const float revLens[] = {0.32f, 0.48f, 0.64f, 0.80f};
  for (int r = -V22_POLE_ARC_DIVISIONS; r <= V22_POLE_ARC_DIVISIONS; r++) {
    const float kr = r * kPmKmax / V22_POLE_ARC_DIVISIONS;
    for (float len : revLens) {
      bool tO, oO, bh; float eh;
      const float mr = _pmPlan(s, 0, 0, 0, kr, -1.0f, len, false, tO, oO, fminf(a1Pole ? PMT : 0.25f, c0 - 0.01f), eh, bh);
      if (!tO || !oO) continue;
      float x = 0, y = 0, h = 0; const int n = (int)(len / 0.08f + 0.5f);
      for (int i = 0; i < n; i++) { h -= kr * 0.08f; x -= 0.08f * cosf(h); y -= 0.08f * sinf(h); }
      float sc = mr; bool opensForward = false;
      for (int q = -V22_POLE_ARC_DIVISIONS; q <= V22_POLE_ARC_DIVISIONS; q++) {
        bool a, b, bb; float e; const float mf = _pmPlan(s, x, y, h, q * kPmKmax / V22_POLE_ARC_DIVISIONS, 1, 1.2f, false, a, b, PMT, e, bb);
        if (a && b) { sc = fmaxf(sc, 2.0f + mf); opensForward = true; }
      }
      // Prefer a short reverse arc that opens a rightward forward plan; otherwise maximize clearance.
      if (opensForward) sc += 0.5f - 0.1f * len;
      if (sc > bR) { bR = sc; _pmRK = kr; _pmRMax = len; rOk = true; }
    }
  }
  if (!rOk) {
    // A static geometry dead-end must not leave the rover in HOLD forever.  Re-scan
    // briefly (a pedestrian can clear), then use safe lift/set-down continuation.
    // The bounded local arc search above is the pole recovery ladder; it preserves
    // the ramp keep-out and rejects every unsafe arc before reaching this rung.
    if (!_pmWaitMs) { _pmWaitMs = now ? now : 1; if (_log) _log->event(MissionLog::EV_HOLD); }
    if (now - _pmWaitMs < 10000) { strlcpy(_msg, "pole: boxed in - re-scanning", sizeof(_msg)); return false; }
    _pmWaitMs = 0;
    // `_pmPlan` has already tried the bounded set of clearance-checked right-side
    // reverse staging arcs.  Do not send a geometry-dead-end into a blind generic
    // recovery arc: in closed-loop testing that was the route which left the
    // campus model.  Safe lift/set-down continuation is the defined final rung.
    _pmL = _pmR = 0;
    strlcpy(_msg, "STUCK: pole exit unsafe - lift rover forward; it continues", sizeof(_msg));
    return false;
  }
  _pmRev++; _pmPh = 3; _pmMs = now; if (_log) _log->event(MissionLog::EV_HOLD);
  return false;
}

// ===================================================================================================================
// [v20_A1] BLOCK I POLE - SCENE-GATED DETECTOR (no distance windows) + AUTONOMOUS APPROACH (see v20_tests/A1/REPORT.md)
//  Gate: the Block I scene, latched for the rest of the mission (not reset by leg-4 restarts, HOLD, manual): the railing
//  corridor (phase 2 / railing fit / corridor ahead / look mode) or the ramp (pitch step either sign, 1 s).
//  Candidate (every scan, +-90 deg): a LiDAR segment of 1-6 beams, 0.05-0.30 m wide, Kasa circle r <= 0.12 m when >= 3 beams,
//  no wide segment (> 0.30 m) within 0.4 m and at most ONE small segment (<= 0.6 m: the bin) within 0.6 m (if that one is
//  narrower, it is the pole candidate, not this one); a hit only within a1AcceptM (4 m).
//  Track: world frame (own odometry from the wheel commands: reverse and manual included), alpha 0.3, gate 0.4 m;
//  confirmed at >= 3 hits within 2 s; a track that moved > 0.3 m from its first place = a person (never the pole).
//  Approach: forward arcs (all wheels forward, inner >= 0.05) until the pole is on the heading line and the LiDAR range is
//  a1StopM (front ultrasonic compared), a reverse arc (0.6 s standstill before/after) when it is beside the rover, stop 1 s,
//  then the v19 pole manoeuvre (_pmStep, pole/bin clearance a1PmClrM, side away from the bin) -> +45 -> v19 K glass.
// ===================================================================================================================
void RouteMission::_a1Reset() {
  _a1Tn = 0; _a1Scene = _a1Conf = _a1Used = _a1Person = _a1UsOk = false; _a1Ph = _a1Rev = _a1RailN = 0; _a1CreepDone = false; _a1X = _a1Y = 0; _a1RampMs = _a1WaitMs = _a1ProgMs = _a1RawMs = 0; _a1StopR = 0; _a1ProgR = _a1RawR = 9.9f; _a1MotionOk = _a1OdoGate = false;
}

int RouteMission::_a1Cands(const Sensors& s, float* ox, float* oy, float* ow) const {
  if (!s.lidarOk()) return 0;
  const int K0 = -23, NB = 46;                                     // beams at -90 .. +90 deg (4 deg each)
  float px[NB], py[NB], pr[NB]; bool ok[NB]; int s0[NB], s1[NB], ns = 0;
  for (int j = 0; j < NB; j++) {
    const int k = j + K0; const uint16_t cm = s.lidarCm((uint8_t)((k + Sensors::kLidarPoints) % Sensors::kLidarPoints));
    ok[j] = cm >= 20 && cm <= 600; if (!ok[j]) continue;
    const float a = (k * 4 + 2) * DEG_TO_RAD; pr[j] = cm / 100.0f; px[j] = pr[j] * cosf(a); py[j] = -pr[j] * sinf(a);   // y LEFT
    const float gap = fmaxf(0.15f, 1.2f * pr[j] * 0.0698f);        // break: 1.2 beam spacings (pole and bin split from the side; a far wall
                                                                   // falls into pieces: the isolation / bin rules below reject those)
    if (j > 0 && ok[j - 1] && hypotf(px[j] - px[j - 1], py[j] - py[j - 1]) < gap) s1[ns - 1] = j;
    else { s0[ns] = s1[ns] = j; ns++; }
  }
  float sw[NB], scx[NB], scy[NB]; bool cand[NB];
  for (int q = 0; q < ns; q++) {
    const int nb = s1[q] - s0[q] + 1; float cx = 0, cy = 0;
    for (int j = s0[q]; j <= s1[q]; j++) { cx += px[j]; cy += py[j]; }
    cx /= nb; cy /= nb; scx[q] = cx; scy[q] = cy;
    const float r = hypotf(cx, cy);
    sw[q] = hypotf(px[s1[q]] - px[s0[q]], py[s1[q]] - py[s0[q]]) + 0.5f * r * 0.0698f;   // chord + half a beam footprint
    cand[q] = s0[q] > 0 && s1[q] < NB - 1 && nb <= 6 && sw[q] >= 0.05f && sw[q] <= 0.30f && r >= 0.3f && r <= a1AcceptM;
    if (cand[q] && nb >= 3) {                                      // Kasa circle fit: x^2+y^2 + D x + E y + F = 0
      double S[3][4] = {{0}};
      for (int j = s0[q]; j <= s1[q]; j++) {
        const double x = px[j] - cx, y = py[j] - cy, z = -(x * x + y * y), v[3] = {x, y, 1.0};
        for (int a = 0; a < 3; a++) { for (int b = 0; b < 3; b++) S[a][b] += v[a] * v[b]; S[a][3] += v[a] * z; }
      }
      bool sing = false;                                           // Gauss elimination 3x3
      for (int c = 0; c < 3 && !sing; c++) {
        int p = c; for (int a = c + 1; a < 3; a++) if (fabs(S[a][c]) > fabs(S[p][c])) p = a;
        if (fabs(S[p][c]) < 1e-9) { sing = true; break; }
        for (int b = 0; b < 4; b++) { const double t = S[c][b]; S[c][b] = S[p][b]; S[p][b] = t; }
        for (int a = 0; a < 3; a++) if (a != c) { const double f = S[a][c] / S[c][c]; for (int b = 0; b < 4; b++) S[a][b] -= f * S[c][b]; }
      }
      if (sing) cand[q] = false;                                   // collinear = flat face, not a pole
      else {
        const double D = S[0][3] / S[0][0], E = S[1][3] / S[1][1], F = S[2][3] / S[2][2];
        const double rr = D * D / 4 + E * E / 4 - F, ccx = cx - D / 2, ccy = cy - E / 2;
        if (rr <= 0 || sqrt(rr) > 0.12 || hypot(ccx, ccy) < r) cand[q] = false;   // radius <= 0.12 and convex toward the LiDAR
      }
    }
  }
  const int FN = Sensors::kLidarPoints; float fx[FN], fy[FN]; bool fo[FN];   // full 360 deg (line-end check: the railing behind too)
  for (int i = 0; i < FN; i++) { const uint16_t cm = s.lidarCm(i); fo[i] = cm >= 20 && cm <= 600; const float a = (i * 4 + 2) * DEG_TO_RAD;
    fx[i] = cm / 100.0f * cosf(a); fy[i] = -cm / 100.0f * sinf(a); }
  int sm[NB], nsm = 0;                                             // small segments (posts, poles, legs) up to 6 m: row check
  for (int q = 0; q < ns; q++) {                                  // ... each one free (no other return within 0.4 m: not a wall piece)
    if (sw[q] > 0.30f || s1[q] - s0[q] >= 6) continue;
    bool fr = true; for (int j = 0; j < NB && fr; j++) if (ok[j] && (j < s0[q] || j > s1[q]) && hypotf(px[j] - scx[q], py[j] - scy[q]) < 0.4f) fr = false;
    if (fr) sm[nsm++] = q;
  }
  int n = 0;
  for (int q = 0; q < ns && n < 4; q++) {
    if (!cand[q]) continue;
    if (a1Row) {                                                   // a ROW of posts (railing posts, facade pillars): >= 3 small segments
      bool row = false;                                            // on one line (+-0.12 m), neighbours 0.4-2.5 m apart = not the pole
      for (int i = 0; i < nsm && !row; i++) for (int j = i + 1; j < nsm && !row; j++) {
        const int a = sm[i], bq = sm[j]; if (a == q || bq == q) continue;
        float X[3] = {scx[q], scx[a], scx[bq]}, Y[3] = {scy[q], scy[a], scy[bq]};
        int f = 0, g = 1; float L = 0;                             // line through the two farthest apart
        for (int u = 0; u < 3; u++) for (int v = u + 1; v < 3; v++) { const float d = hypotf(X[v] - X[u], Y[v] - Y[u]); if (d > L) { L = d; f = u; g = v; } }
        if (L < 0.8f || L > 5.0f) continue;
        const float ux = (X[g] - X[f]) / L, uy = (Y[g] - Y[f]) / L; const int m = 3 - f - g;
        const float dev = fabsf(-uy * (X[m] - X[f]) + ux * (Y[m] - Y[f])), al = ux * (X[m] - X[f]) + uy * (Y[m] - Y[f]);
        row = dev <= 0.12f && al >= 0.4f && L - al >= 0.4f && al <= 2.5f && L - al <= 2.5f;
      }
      if (row) continue;
    }
    if (a1LineEnd) {                                               // a post on the continuation of a straight line of >= 5 returns
      bool onLine = false;                                         // (railing / wall end), <= 2.5 m past its end: not the pole
      for (int u = 0; u < FN && !onLine; u++) {                    // (campus17/18/19 replays: the first-ramp railing end, 28-29 m)
        if (!fo[u] || hypotf(fx[u] - scx[q], fy[u] - scy[q]) < 0.3f) continue;
        for (int v = u + 3; v < FN && !onLine; v++) {
          if (!fo[v] || hypotf(fx[v] - scx[q], fy[v] - scy[q]) < 0.3f) continue;
          const float L = hypotf(fx[v] - fx[u], fy[v] - fy[u]); if (L < 0.8f) continue;
          const float ux = (fx[v] - fx[u]) / L, uy = (fy[v] - fy[u]) / L;
          if (fabsf(-uy * (scx[q] - fx[u]) + ux * (scy[q] - fy[u])) > 0.15f) continue;
          int in = 0; float lo = 1e9f, hi = -1e9f;
          for (int w = 0; w < FN; w++) {
            if (!fo[w] || hypotf(fx[w] - scx[q], fy[w] - scy[q]) < 0.3f) continue;
            if (fabsf(-uy * (fx[w] - fx[u]) + ux * (fy[w] - fy[u])) > 0.08f) continue;
            const float al = ux * (fx[w] - fx[u]) + uy * (fy[w] - fy[u]); in++; lo = fminf(lo, al); hi = fmaxf(hi, al);
          }
          const float aq = ux * (scx[q] - fx[u]) + uy * (scy[q] - fy[u]);
          onLine = in >= 5 && hi - lo >= 0.8f && ((aq > hi && aq - hi <= 2.5f) || (aq < lo && lo - aq <= 2.5f));
        }
      }
      if (onLine) continue;
    }
    int nearN = 0, nearQ = -1; bool bad = false;
    for (int o = 0; o < ns && !bad; o++) {
      if (o == q) continue;
      float m = 99.0f; for (int j = s0[o]; j <= s1[o]; j++) m = fminf(m, hypotf(px[j] - scx[q], py[j] - scy[q]));
      if (m >= 0.6f) continue;
      if (sw[o] > 0.6f || ++nearN > 1) bad = true; else nearQ = o;   // only ONE small thing (the bin, <= 0.6 m) within 0.6 m
    }
    if (bad) continue;
    if (nearQ >= 0 && cand[nearQ] && sw[nearQ] < sw[q]) continue;  // pole + bin: the narrower one is the pole
    if (nearQ >= 0) {                                              // the 'bin' must be alone too (not a piece of a broken wall / hedge)
      bool chain = false;
      for (int o = 0; o < ns && !chain; o++) {
        if (o == q || o == nearQ) continue;
        float m = 99.0f; for (int j = s0[o]; j <= s1[o]; j++) m = fminf(m, hypotf(px[j] - scx[nearQ], py[j] - scy[nearQ]));
        chain = m < 0.6f;
      }
      if (chain) continue;
    }
    ox[n] = scx[q]; oy[n] = scy[q]; ow[n] = sw[q]; n++;
  }
  return n;
}

void RouteMission::_a1Perceive(const Sensors& s, uint32_t now) {
  if (!a1Pole || (_a1Used && !_pmOn) || (_leg != 4 && !_a1Force)) return;   // [round 3] keeps tracking during the v19 manoeuvre
  if (now - _a1ScanMs < 250 && _a1ScanMs) return;
  _a1ScanMs = now ? now : 1;
  if (_leg == 4 && !_a1Scene) {                                    // the Block I scene, latched
    const bool rampNow = _l4Ph >= 1 && _l4Ph < 4 && fabsf(s.pitchDeg() - _l4Flat) > 3.0f;   // either sign (box 10 IMU)
    if (rampNow) { if (!_a1RampMs) _a1RampMs = now ? now : 1; } else _a1RampMs = 0;
    float ra, ro; int rn;                                          // railing ABEAM on the right (the v9 railing row fit, 0.3-1.8 m),
    const bool railAb = _l4Ph >= 2 && _l4Ph < 20 && LineRef::rowFit(s, 90, 40, 0.3f, 1.8f, 0.08f, 4, 0.8f, 0.4f, ra, ro, rn) && ro > 0;   // 4 scans:
    if (railAb) { if (_a1RailN < 255) _a1RailN++; } else if (_a1RailN && _a1RailN < 4) _a1RailN = 0;   // the corridor start corner post is behind then
    if (_rampSeen || _l4Look || _a1RailN >= 4 || (_a1RampMs && now - _a1RampMs >= 1000)) {
      _a1Scene = true; Serial.printf("[mission] A1: Block I scene (phase %d, ramp %d, rail %d) - pole detector on\n", _l4Ph, _rampSeen, _railOk);
    }
  }
  if (!_a1Scene && !_a1Force) { _a1Tn = 0; return; }
  const float yr = s.yawDeg() * DEG_TO_RAD, c = cosf(yr), sn = sinf(yr);
  float cx[4], cy[4], cw[4]; const int n = _a1Cands(s, cx, cy, cw);
  for (int i = 0; i < n; i++) {
    const float wx = _a1X + cx[i] * c - cy[i] * sn, wy = _a1Y + cx[i] * sn + cy[i] * c;
    int b = -1; float bd = 0.4f;
    for (int t = 0; t < _a1Tn; t++) { const float d = hypotf(wx - _a1T[t].x, wy - _a1T[t].y); if (d < bd) { bd = d; b = t; } }
    if (b < 0) {                                                   // new track (replace the oldest when full)
      if (_a1Tn < 4) b = _a1Tn++; else { b = 0; for (int t = 1; t < 4; t++) if (_a1T[t].tl < _a1T[b].tl) b = t; }
      A1Trk& T = _a1T[b]; T.x = T.x0 = wx; T.y = T.y0 = wy; T.w = cw[i]; T.t0 = now; T.n = 0; T.rx = _a1X; T.ry = _a1Y; T.mv = false;
    } else { A1Trk& T = _a1T[b]; T.x += 0.3f * (wx - T.x); T.y += 0.3f * (wy - T.y); T.w += 0.3f * (cw[i] - T.w); }
    A1Trk& T = _a1T[b]; T.tl = now; T.hit[T.n % 6] = now; if (T.n < 250) T.n++;
    if (hypotf(T.x - T.x0, T.y - T.y0) > 0.3f) {                   // it moves: a person (stop and wait), restart the track
      _a1Person = true; _a1WaitMs = now ? now : 1; T.x0 = T.x; T.y0 = T.y; T.n = 1; T.hit[0] = now; continue;
    }
    int h = 0; for (int k = 0; k < (T.n < 6 ? T.n : 6); k++) if (now - T.hit[k] <= 2000) h++;
    if (hypotf(_a1X - T.rx, _a1Y - T.ry) >= 0.3f) T.mv = true;       // [round 3] seen from >= 2 rover places >= 0.3 m apart
    if (!_a1Conf && h >= 3 && T.w <= 0.30f && (T.mv || !a1TwoPos || (T.n >= 6 && now - T.t0 >= 2000))) {   // or a standing rover: >= 6 hits over >= 2 s
      _a1Conf = true; _a1PX = T.x; _a1PY = T.y; _a1Corr = _railOk ? _railDir : s.yawDeg();
      const float dx = T.x - _a1X, dy = T.y - _a1Y;
      _poleX = dx * c + dy * sn; _poleY = -(-dx * sn + dy * c);    // rover frame, y RIGHT (as v18.2)
      if (_log) _log->event(MissionLog::EV_I_POLE);
      snprintf(_msg, sizeof(_msg), "Block I pole: x %.2f y %+.2f m (w %.2f) - approaching", _poleX, _poleY, T.w);
      Serial.printf("[mission] A1 %s\n", _msg);
    }
  }
  int m = 0; for (int t = 0; t < _a1Tn; t++) if (now - _a1T[t].tl <= 2500) _a1T[m++] = _a1T[t];   // drop stale tracks
  _a1Tn = m;
  if (_a1Conf) {                                                   // keep refining: the NARROWEST live track within 0.7 m (pole, not bin)
    int b = -1, bh = 0;                                            // [round 2] the MOST CONSISTENT one (hits in 2 s; tie: narrower):
    for (int t = 0; t < _a1Tn; t++) {                              // the bin is mostly rejected (> 0.30 m), the pole is a hit every scan
      if (now - _a1T[t].tl > 600 || hypotf(_a1T[t].x - _a1PX, _a1T[t].y - _a1PY) >= 0.7f) continue;
      int h = 0; for (int k = 0; k < (_a1T[t].n < 6 ? _a1T[t].n : 6); k++) if (now - _a1T[t].hit[k] <= 2000) h++;
      if (h < 2) continue;
      if (b < 0 || h > bh || (h == bh && _a1T[t].w < _a1T[b].w)) { b = t; bh = h; }
    }
    if (b >= 0) { _a1PX = _a1T[b].x; _a1PY = _a1T[b].y; }
    // Keep a direct sensor-frame pole measurement. Transforming the tracked world
    // point back through command odometry can make a stationary pole appear to move
    // when the gearbox is stalled (Campus22 at 1.28 m).
    const float dx = _a1PX - _a1X, dy = _a1PY - _a1Y;
    const float ex = dx * c + dy * sn, ey = -dx * sn + dy * c;
    float best = 0.55f; int bi = -1;
    for (int i = 0; i < n; i++) {
      const float e = hypotf(cx[i] - ex, cy[i] - ey);
      if (cw[i] <= 0.30f && e < best) { best = e; bi = i; }
    }
    if (bi >= 0) { _a1RawR = hypotf(cx[bi], cy[bi]); _a1RawB = atan2f(cy[bi], cx[bi]) * RAD_TO_DEG; _a1RawMs = now ? now : 1; }
  }
  if (_a1Person && now - _a1WaitMs > 1500) _a1Person = false;
  // start the approach (never ask): driving or holding on leg 4 before the pole route; manual / paused: when it is back
  if (!_a1Conf && !_a1Ph && _a1Scene && !_a1CreepDone && _leg == 4 && _l4Ph < 20 && _st == HOLD && now - _stMs > 3000 && _frontM > 1.5f) {
    _a1Ph = 6; _a1CX = _a1X; _a1CY = _a1Y; _a1CH = s.yawDeg(); _go(L4_FOLLOW);   // [round 2] HOLD in the scene, no pole yet: creep on (<= 6 m)
    strlcpy(_msg, "Block I: no pole within 4 m - creeping on slowly", sizeof(_msg));
  }
  if (_a1Conf && _a1Ph == 6) _a1Ph = 0;                            // creep found it: approach below
  if (_a1Conf && !_a1Ph && _leg == 4 && _l4Ph < 20 && (_st == L4_FOLLOW || _st == HOLD)) {
    _a1Ph = 1; _a1Rev = 0; _a1Ms = now; _poleFound = true;         // _poleFound: the v18.2 HOLD rule / old detector stay quiet
    if (_st == HOLD) _go(L4_FOLLOW);
  }
}

bool RouteMission::_a1Approach(const Sensors& s, uint32_t now, float& l, float& r) {
  if (!_a1Ph) return false;
  const float yaw = s.yawNowDeg(), yr = yaw * DEG_TO_RAD, c = cosf(yr), sn = sinf(yr);
  const float dx = _a1PX - _a1X, dy = _a1PY - _a1Y, px = dx * c + dy * sn, pl = -dx * sn + dy * c;
  const float rng = hypotf(px, pl), b = atan2f(pl, px) * RAD_TO_DEG;
  float lr = 9.9f; const float hw = atan2f(0.15f, fmaxf(rng, 0.3f)) * RAD_TO_DEG + 4.0f;   // LiDAR range at the pole bearing
  float oth = 9.9f, cl = 9.9f;                                     // anything else in the lane to the pole; nearest return of pole + bin
  for (int i = 0; i < Sensors::kLidarPoints; i++) {
    const uint16_t cm = s.lidarCm(i); if (cm < 20) continue;
    float a = i * 4 + 2; if (a > 180) a -= 360; const float al = -a, d = cm / 100.0f;   // al: left +
    const float lx = d * cosf(al * DEG_TO_RAD), ly = d * sinf(al * DEG_TO_RAD);
    const bool onPole = hypotf(lx - px, ly - pl) < 0.35f;
    if (hypotf(lx - px, ly - pl) < 0.7f) cl = fminf(cl, d);         // [round 2] nearest return of the pole + bin group
    if (onPole && fabsf(wrap180(al - b)) <= hw && fabsf(d - rng) < 0.4f) lr = fminf(lr, d);
    if (!onPole && rng > 0.3f) {                                   // [round 2] in the lane TOWARD the pole (not +-25 deg of the heading:
      const float ux = px / rng, uy = pl / rng, t = lx * ux + ly * uy;   // a wall corner beside the nose blocked the +2 m start)
      if (t > 0.30f && t < fminf(rng - 0.3f, 1.2f) && fabsf(-uy * lx + ux * ly) < 0.35f) oth = fminf(oth, t);   // ahead of the nose only
    }
  }
  const bool rawFresh = _a1RawMs && now - _a1RawMs <= 500;
  const float R = lr < 9.0f ? lr : rng; l = r = 0;
  const float lidarFront = lr < 9.0f ? lr : _lidarFront;
  _a1OdoGate = _a1Ph == 1 || _a1Ph == 6;
  _a1MotionOk = false;
  if (_a1OdoGate && rawFresh) {
    if (!_a1ProgMs) { _a1ProgMs = now ? now : 1; _a1ProgR = _a1RawR; _a1ProgYaw = yaw; }
    const bool moved = fabsf(_a1RawR - _a1ProgR) >= 0.04f || fabsf(wrap180(yaw - _a1ProgYaw)) >= 1.5f;
    if (moved) { _a1MotionOk = true; _a1ProgMs = now ? now : 1; _a1ProgR = _a1RawR; _a1ProgYaw = yaw; }
  } else if (_a1OdoGate && !_a1ProgMs) { _a1ProgMs = now ? now : 1; _a1ProgR = 9.9f; _a1ProgYaw = yaw; }
  const int us = s.usCm(0);
  if (_a1Ph == 1) {                                                // align the rover nose to the confirmed pole before departure
    if (_a1Person || oth < 0.7f || (us > 2 && us < 35 && R > 0.9f)) {   // a person / something else in the way: stop and wait
      if (!_a1WaitMs) _a1WaitMs = now ? now : 1;
      if (!_a1Person && now - _a1WaitMs > 3000 && _a1Rev < 3) { _a1Ph = 2; _a1Ms = now; _a1WaitMs = 0; _a1RevStr = true; return true; }   // [round 2] a still thing (wall corner): reverse arc for room
      if (!_a1Person && now - _a1WaitMs > 10000) { _a1Ph = 5; _a1Ms = now; _a1StopR = R; _a1WaitMs = 0; return true; }   // a still thing for 10 s: the v19 manoeuvre (own reversing) from here
      strlcpy(_msg, "pole approach: something in the way - waiting", sizeof(_msg)); return true;
    }
    _a1WaitMs = 0;
    if (fabsf(b) > 50.0f && rng < 2.0f && _a1Rev < 3) { _a1Ph = 2; _a1Ms = now; _a1RevStr = false; return true; }   // beside: reverse arc for room
    const float sr = fminf(rng, cl);                               // retain the established target range for approach and stop distance
    if (lidarFront <= a1StopM + 0.02f && fabsf(b) > 15.0f && _a1Rev < 3) { _a1Ph = 2; _a1Ms = now; _a1RevStr = false; return true; }   // return to safe range before realigning
    const bool stalledNearPole = lidarFront <= a1StopM + 0.15f && !_a1MotionOk && _a1ProgMs && now - _a1ProgMs >= 2000;
    if (stalledNearPole) {
      // Devil's advocate: starting the pole arc closer reduces its clearance margin, so keep the original 1.2 m target
      // whenever the lidar confirms motion; accept 1.35 m only when the measured range and yaw have both stalled.
      _a1Ph = 0; _a1Used = true; _poleFound = true; _poleUsed = true;
      _odX = _a1X; _odY = _a1Y; _odD = _dist; _poleWX = _a1PX; _poleWY = _a1PY; _bCorr = _a1Corr; _poleX = px; _poleY = -pl;
      if (_arTry(AR_POLE_T, "pole approach stalled", s, now)) return true;
      _a1Ph = 5; _a1Ms = now; _a1StopR = lidarFront;
      snprintf(_msg, sizeof(_msg), "pole approach stopped at %.2f m - starting pole arc", lidarFront);
      return true;
    }
    if (lidarFront <= a1StopM + 0.02f) {                         // lidar-confirmed target arrival
      _a1Ph = 5; _a1Ms = now; _a1StopR = sr; _a1UsOk = us > 2 && fabsf(us / 100.0f - sr) <= 0.25f;
      snprintf(_msg, sizeof(_msg), "pole %.2f m ahead (US %d cm %s) - stop 1 s", R, us, _a1UsOk ? "agrees" : "no match");
      Serial.printf("[mission] A1 %s\n", _msg); return true;
    }
    // Breakaway-aware pole approach: Campus22 stalled at 0.215-0.25. Preserve
    // the slow LiDAR approach, then add a small bounded step after a second of
    // direct-scan no-progress; the 1.22 m LiDAR target still ends the creep.
    const float bump = (!_a1MotionOk && _a1ProgMs && now - _a1ProgMs >= 1000) ? 0.04f : 0.0f;
    const float v = fminf(0.32f, clampf(0.22f + 0.15f * (sr - a1StopM), 0.22f, 0.28f) + bump);
    const float w = clampf(0.008f * b, -(v - 0.05f), v - 0.05f);  // established sensor-centered pole approach
    l = v - w; r = v + w;
    snprintf(_msg, sizeof(_msg), "pole approach: %.2f m, bearing %+.0f deg", R, b); return true;
  }
  if (_a1Ph == 2 || _a1Ph == 4) {                                  // standstill >= 0.6 s before / after reversing
    if (_outL != 0 || _outR != 0) _a1Ms = now;
    if (now - _a1Ms < 650) return true;
    if (_a1Ph == 2) { _a1Ph = 3; _a1RevD = 0; _a1Rev++; } else _a1Ph = 1;
    _a1Ms = now; return true;
  }
  if (_a1Ph == 3) {                                                // reverse arc: nose swings toward the pole, distance grows
    float rl = 9.9f; for (int i = 36; i <= 54; i++) { const uint16_t cm = s.lidarCm(i); if (cm >= 20) rl = fminf(rl, cm / 100.0f); }
    const int ub = s.usCm(3);
    { static uint32_t lt = 0; const float dt = (lt && now - lt < 200) ? (now - lt) / 1000.0f : 0.0f; lt = now; _a1RevD += fabsf(_outV) * 1.03f * dt; }
    if ((fabsf(b) < 25.0f && rng >= 1.6f) || _a1RevD >= 1.0f || rl < 0.45f || (ub > 2 && ub < 40) || now - _a1Ms > 8000) { _a1Ph = 4; _a1Ms = now; return true; }
    const float d = _a1RevStr ? 0.0f : (b > 0 ? 1.0f : -1.0f);    // pole left: right wheel slower backwards -> nose left; blocked: straight back
    l = -0.17f - 0.05f * d; r = -0.17f + 0.05f * d;
    strlcpy(_msg, "pole beside: reverse arc for room", sizeof(_msg)); return true;
  }
  if (_a1Ph == 5) {                                                // stop 1 s, then enter the right-side pole exit
    if (_outL != 0 || _outR != 0) _a1Ms = now;
    if (now - _a1Ms < 1000) return true;
    _a1Ph = 0; _a1Used = true; _poleFound = true; _poleUsed = true;
    _odX = _a1X; _odY = _a1Y; _odD = _dist; _poleWX = _a1PX; _poleWY = _a1PY; _bCorr = _a1Corr; _poleX = px; _poleY = -pl;
    _poleRoute(s, now);
    return false;
  }
  if (_a1Ph == 6) {                                                // gentle breakaway creep on the hold heading; use lidar progress, not command odometry
    const int uf = s.usCm(0);
    if (hypotf(_a1X - _a1CX, _a1Y - _a1CY) >= 6.0f || _frontM < 1.2f || (uf > 2 && uf < 60)) { _a1Ph = 0; _a1CreepDone = true; _go(HOLD); return true; }
    if (!_a1MotionOk && _a1ProgMs && now - _a1ProgMs >= 2000 && _arTry(AR_POLE_T, "pole search creep stalled", s, now)) return true;
    const float w = clampf(0.004f * wrap180(_a1CH - yaw), -0.08f, 0.08f); l = 0.22f - w; r = 0.22f + w; return true;
  }
  _a1Ph = 0; return false;
}

// ---------------------------------------------------------------------------------------------------------------
// [v20 A3] SAFETY GUARDS. Evidence: Campus19 log2 849-862 s - in HOLD the nose went to -18 deg at 857 s (front LiDAR beams all
// at ~2 m = the ground), the near returns were dropped as 'ghosts', the rover was released into a reversing T1 turn and rolled to
// 26-47 deg at 862 s; the old tilt stop (|roll| > 15, only in 'moving' states) came at 861.8 s. Frame (sign-corrected): + = nose
// UP (the Block I ramp reads + on box 7 and box 10), so nose DOWN = negative. Replay of all field logs: a3_replay.py (v20_tests/A3).
const char* RouteMission::_safety(const Sensors& s, uint32_t now, bool drv) {
  if (!s.imuOk()) { _sfSlow = false; _sfTip = false; return nullptr; }
  if (now - _sfMs < 20) return nullptr;                       // 50 Hz
  const float dt = _sfInit ? (now - _sfMs) / 1000.0f : 0.02f; _sfMs = now;
  const float p = s.pitchNowDeg(), ro = s.rollNowDeg();
  if (!_sfInit) { _sfInit = true; _sfPf = _sfPs = _sfPp = p; _sfRf = _sfRs = _sfRp = ro; }
  const float pr = fabsf(p - _sfPp) / fmaxf(dt, 0.005f), rr = fabsf(ro - _sfRp) / fmaxf(dt, 0.005f);
  _sfPp = p; _sfRp = ro;
  if (fmaxf(pr, rr) < 8.0f && dt < 0.2f) {                   // calm: the level baselines follow (4 s and 20 s)
    float k = dt / (4.0f + dt); _sfPf += k * (p - _sfPf); _sfRf += k * (ro - _sfRf);
    k = dt / (20.0f + dt); _sfPs += k * (p - _sfPs); _sfRs += k * (ro - _sfRs);
  }
  if (!drv) { _sfLevelSet = false; _sfRateMs = 0; _sfArmMs = 0; _sfSlow = false; _sfTip = false; return nullptr; }
  if (!_sfLevelSet) { _sfLevelSet = true; _sfPl = _sfPf; _sfRl = _sfRf; }   // level reference: when driving starts
  _sfDp = fmaxf(p - _sfPf, fmaxf(p - _sfPs, p - _sfPl));                 // nose-down deviation vs the LOWEST baseline
  float dr = ro - _sfRf; if (fabsf(ro - _sfRs) < fabsf(dr)) dr = ro - _sfRs; if (fabsf(ro - _sfRl) < fabsf(dr)) dr = ro - _sfRl;
  _sfDr = dr;
  // rate > safeRate for >= 150 ms while the angle has really moved
  // the 'moved' test of the rate guard is against the FAST (4 s) baseline: what changed in the last seconds
  const bool hit = (pr > safeRate && p - _sfPf <= -6.0f) || (rr > safeRate && fabsf(ro - _sfRf) >= 13.0f);
  if (hit && !_sfRateMs) _sfRateMs = now;
  if (!hit && _sfRateMs && !_sfArmMs) _sfRateMs = 0;
  if (_sfRateMs && !_sfArmMs && hit && now - _sfRateMs >= 150) _sfArmMs = now;       // 150 ms fast: armed
  const bool held = p - _sfPf <= -6.0f || fabsf(ro - _sfRf) >= 13.0f;
  if (_sfArmMs && !held) { _sfArmMs = 0; _sfRateMs = 0; }                             // came straight back = a curb / bump
  if (_sfArmMs && now - _sfArmMs >= 100) {                                             // still off 100 ms later = tipping
    snprintf(_msg, sizeof(_msg), "tilt: fast %s %.0f deg/s - STOPPED, check the rover, Resume", pr > rr ? "pitch" : "roll", fmaxf(pr, rr)); return _msg; }
  const float dev = fmaxf(-_sfDp, fabsf(_sfDr));
  if (dev > safeStopDeg) { snprintf(_msg, sizeof(_msg), "tilt: %.0f deg off level - STOPPED, check the rover, Resume", dev); return _msg; }
  _sfSlow = dev > safeSlowDeg;
  // LiDAR tipping cue (once per new scan, 4 Hz snapshot)
  if (safeTip && s.lidarOk() && now - _sfScanMs >= 240) {
    _sfScanMs = now;
    uint8_t n = 0; uint16_t lo = 9999, hi = 0;
    for (int k = -4; k < 4; k++) {
      const uint16_t cm = s.lidarCm((uint8_t)((k + Sensors::kLidarPoints) % Sensors::kLidarPoints));
      if (cm && cm < 150) { n++; lo = cm < lo ? cm : lo; hi = cm > hi ? cm : hi; }
    }
    const uint8_t dense = (n && hi - lo <= 40) ? n : 0;
    _sfTip = _sfPrevNear < 2 && dense >= 5 && _sfDp <= -6.0f;
    _sfPrevNear = n;
    if (_sfTip) { snprintf(_msg, sizeof(_msg), "tilt: ground ahead while nose down %.0f deg - STOPPED, check the rover, Resume", -_sfDp); return _msg; }
  }
  return nullptr;
}

// [v20 A3] 45-deg front ultrasonic (usCm(4)), I->H H-wall phase only. A10 (v20_tests/A10/REPORT.md): NOT reliable for drop
// detection (16-18 cm are real floor echoes, 300 = specular miss) -> no stop; advisory CRAWL behind us45Crawl (default OFF):
// floor learned from the first 4 valid readings of the phase (|pitch| < 5), then 3 of the last 4 valid readings > 1.8x floor while
// the motors drive = crawl. 300 / no echo is never read as a drop; a value stuck for 8 readings is dropped.
void RouteMission::_us45(const Sensors& s, float l, float r) {
  if (!us45Crawl) { _u45Crawl = false; return; }
  static uint32_t lastMs = 0; static uint8_t same = 0;
  if (millis() - lastMs < 300) return;                          // one sweep of the 5 sensors ~0.3 s
  lastMs = millis();
  const int u = s.usCm(4);
  if (u <= 2 || u >= Sensors::kUsMaxCm) return;                 // no echo / out of range: never a drop
  same = (u == _u45Last) ? same + 1 : 0; _u45Last = u;
  if (same >= 8) { _u45Crawl = false; return; }                 // stuck value: no information
  if (_u45FloorN < 4) { if (fabsf(s.pitchDeg()) < 5.0f) { _u45Floor = (_u45Floor * _u45FloorN + u) / (_u45FloorN + 1); _u45FloorN++; } return; }
  if (0.5f * (l + r) <= 0.02f || fabsf(s.pitchDeg()) >= 5.0f) return;   // only while driving forward on the level
  _u45[_u45I] = u; _u45I = (_u45I + 1) % 4; if (_u45N < 4) _u45N++;
  int c = 0; for (int i = 0; i < _u45N; i++) if (_u45[i] > 1.8f * _u45Floor) c++;
  _u45Crawl = _u45N >= 4 && c >= 3;
}

// ===================================================================================================================
// [v21_C9] AUTO RECOVERY (AUTO_RECOVER). Every site that used to stop and ask the operator ("drive MANUALLY", "turn it by
// hand, Resume", "Line the rover up ... GO", "Start along Building K HERE") calls _arTry first. The ladder (state RECOVER):
//   0 stand still (rescan; blocked/people sites stand 10 s = wait and retry)
//   1 0.6 s standstill, gentle REVERSE ARC 0.5 -> 1.0 m (both wheels back, inner >= 0.10, side alternates per attempt),
//     rear LiDAR + rear ultrasound checked: something behind = stop and wait (8 s), then skip the piece
//   2 >= 1 s standstill
//   3 optional slow forward probe (park: away from H), heading held, front < 0.8 m ends it
//   4 back to the phase that failed with fresh counters, widened windows / alternated search heading (_arResume)
// Bounded: arMax attempts and arCapS seconds per site from its first attempt -> final SAFE STOP (logged EV_AR_FAIL),
// never thrash. Every attempt: EV_AR_START + serial line; every return to the phase: EV_AR_RESUME.
void RouteMission::_arReset() {
  for (int i = 0; i < AR_N; i++) { _arN[i] = 0; _arT0[i] = 0; }
  _arGOk = false; _arSite = 0; _arPh = 0; _arExt = 0; _rhOn = _rhSkip = false; _arBaseSet = false; _arTiltN = 0; _arTiltP = false; _arTiltMs = 0;
}

bool RouteMission::_arTry(uint8_t site, const char* why, const Sensors& s, uint32_t now) {
  if (!autoRecover || site >= AR_N) return false;   // [v23.4] auto recovery on the WHOLE route (user decision)
  if (!_arN[site]) { _arT0[site] = now ? now : 1; if (site != _arSite) _arBaseSet = false; }
  if (_arN[site] >= arMax || now - _arT0[site] > (uint32_t)(arCapS * 1000.0f)) {   // ladder exhausted: STUCK (no button needed)
    if (_log) _log->event(MissionLog::EV_AR_FAIL);
    _arSite = site; _arRet = _st; _arPh = 9; _arMs = now ? now : 1; _arWaitMs = 0; _arTiltP = false;
    for (int i = 0; i < 90; i++) _arScan[i] = s.lidarCm(i);
    strlcpy(_arWhy, why, sizeof(_arWhy));
    strlcpy(_msg, "STUCK: lift the rover and place it a little further ahead - it continues by itself", sizeof(_msg));
    _go(RECOVER); return true;
  }
  const uint8_t n = ++_arN[site];
  _arSite = site; _arRet = _st; _arPh = 0; _arMs = _arWaitMs = 0; _arD = 0; _arTickMs = now;
  _arSide = (n & 1) ? 1.0f : -1.0f;                                // reverse arc nose sense: alternate per attempt
  _arRev = fminf(1.0f, 0.35f + 0.15f * n); _arFwd = 0; _arStand = 1500; _arHd = s.yawNowDeg(); _arRevHold = false;
  switch (site) {                                                    // per site: what the ladder may do
    case AR_POLE_T: case AR_POLE_REV: _arSide = -1.0f; _arRev = n >= 2 ? 0.8f : 0.0f; _arStand = 2000; break;   // pole retries always use a right-yaw reverse arc
    case AR_HOLD: _arRev = 0; _arStand = 10000; break; // may be a person: wait and retry on the same line
    case AR_KLOST: if (_arGOk) { _arRevHold = true; _arHd = _arGDir;               // [v21_C9 r2] back to the last good wall fit
        _arRev = clampf(hypotf(_odX - _arGX, _odY - _arGY), 0.5f, 10.0f); } break;
    case AR_KGLASS: case AR_KWALL: if (n >= 2) { _arRevHold = true; _arRev = clampf(_dist - _bD0, 0.5f, 10.0f); } break;   // back toward the search start                           // HOLD waited 3 x 20 s already (people had their time)
    case AR_HP_BLOCK: case AR_HP_US: case AR_PARK_BLOCK: case AR_IH_BLOCK: _arRev = 0; _arStand = 10000;   // people: stand and wait
      if (n >= 2 && (site == AR_HP_US || site == AR_HP_BLOCK)) { _arFwd = 1.5f; _arHd = wrap180(_hpAway + _arSide * 20.0f); }   // [v21_C9 r2] shift the park line ~0.5 m sideways
      else if (n >= 3) { _arFwd = 0.6f; } break;                    // a still thing: pull forward 0.6 m, back in again
    case AR_HP_NOLINE: _arRev = 0; _arFwd = 1.5f; break;             // backed 4 m without the H line: forward again, re-check
    case AR_IH_RAMP: _arRev = 1.0f; break;                           // off the 2nd ramp backwards
    case AR_TURN_ROOM: _arRev = 0; _arStand = 5000; break;           // no room either way: wait, then the turn again
    default: break;
  }
  strlcpy(_arWhy, why, sizeof(_arWhy));
  snprintf(_msg, sizeof(_msg), "AUTO try %u/%u: %s", n, arMax, why);
  if (_log) _log->event(MissionLog::EV_AR_START);
  _go(RECOVER);
  return true;
}

void RouteMission::_arStep(const Sensors& s, uint32_t now, float yaw, float& l, float& r) {
  l = r = 0;
  const float dt = fminf(0.1f, (now - _arTickMs) / 1000.0f); _arTickMs = now;
  _arD += fabsf(_outV) * 1.03f * dt;
  const bool still = _outL == 0 && _outR == 0;
  switch (_arPh) {
    case 0:                                                          // stand + rescan (wheels at exactly 0 the whole time)
      if (!still || !_arMs) _arMs = now ? now : 1;
      if (now - _arMs < (uint32_t)_arStand) return;
      _arPh = _arRev > 0 ? 1 : 3; _arD = 0; _arWaitMs = 0; _arMs = now; return;
    case 1: {                                                        // reverse arc (all wheels backwards, only the speeds differ)
      float rr = 9.9f;
      for (int i = 40; i <= 50; i++) { const uint16_t cm = s.lidarCm(i); if (cm >= 20) rr = fminf(rr, cm / 100.0f); }
      const int us = s.usCm(3);
      if (rr < 0.55f || (us > 2 && us < 40)) {                       // something behind: stop and wait, then skip the piece
        if (!_arWaitMs) { _arWaitMs = now ? now : 1; strlcpy(_msg, "parking: something behind - waiting", sizeof(_msg)); }
        if (now - _arWaitMs > 8000) { _arPh = 2; _arMs = now; }
        return;
      }
      _arWaitMs = 0;
      if (_arD >= _arRev || now - _arMs > (_arRevHold ? 90000u : 9000u)) { _arPh = 2; _arMs = now; return; }
      { const float dd = fabsf(_outV) * 1.03f * dt; _odX -= dd * cosf(yaw * DEG_TO_RAD); _odY -= dd * sinf(yaw * DEG_TO_RAD); }   // odometry backwards too
      if (_arRevHold) { const float k = clampf(0.006f * wrap180(_arHd - yaw), -0.05f, 0.05f); l = -0.18f - k; r = -0.18f + k; }   // straight back, heading held
      else if (_arSide > 0) { l = -0.22f; r = -0.10f; } else { l = -0.10f; r = -0.22f; }
      
      return; }
    case 2:                                                          // standstill before forward again
      if (!still) _arMs = now;
      if (now - _arMs < 1000) return;
      _arPh = 3; _arD = 0; _arMs = now; return;
    case 3: {                                                        // optional slow forward probe on the held heading
      if (_arFwd <= 0 || _arD >= _arFwd || _frontM < 0.8f || now - _arMs > 12000) { if (_arFwd > 0 && _arD > 0.01f) { _arPh = 4; _arMs = now; return; } _arPh = 5; return; }
      const float k = clampf(0.01f * wrap180(_arHd - yaw), -0.10f, 0.10f);   // inner >= 0.08
      l = 0.18f - k; r = 0.18f + k; return; }
    case 4:
      if (!still) _arMs = now;
      if (now - _arMs < 700) return;
      _arPh = 5; return;
    case 9: {                                                        // STUCK: wait to be lifted / placed, or retry by itself every 3 min
      uint32_t& mv = _arWaitMs;                                      // 0 = not moved yet; else time it was last seen moving
      const bool tilted = s.imuOk() && (fabsf(s.rollDeg()) > 8.0f || fabsf(s.pitchDeg() - _pitch0) > 8.0f);
      int nd = 0, nb = 0;
      if (s.lidarOk() && now - _arTickMs < 1000) for (int i = 0; i < 90; i++) { const uint16_t a = s.lidarCm(i), b = _arScan[i];
        if (a && b) { nb++; if (abs((int)a - (int)b) > 30) nd++; } }
      const bool scanMoved = nb >= 20 && nd * 3 >= nb;               // >= 1/3 of the beams changed by > 0.3 m = placed elsewhere
      if (tilted || fabsf(_rate) > 15.0f) { mv = now ? now : 1; _arTiltP = true; }
      if (scanMoved) { if (!mv) mv = now ? now : 1; _arTiltP = true; }
      const bool level = s.imuOk() && fabsf(s.rollDeg()) < 5.0f && fabsf(s.pitchDeg() - _pitch0) < 5.0f && fabsf(_rate) < 3.0f;
      const bool placed = _arTiltP && level && mv && now - mv >= 3000;
      if (!level && mv) mv = now;
      if (placed || now - _arMs > 180000) {                          // placed (level + still 3 s) or 3 min: everything again
        if (_log) _log->event(placed ? MissionLog::EV_AR_AUTO : MissionLog::EV_AR_START);
        const uint8_t site = _arSite; _arN[site] = 0; _arT0[site] = now ? now : 1; _arTiltP = false;
        if (placed) { _tgt = yaw; }
        _arPh = 10; return;
      }
      l = r = 0; return; }
    default:
      if (_log) _log->event(MissionLog::EV_AR_RESUME);
      _arResume(s, now, yaw); return;
  }
}

void RouteMission::_arResume(const Sensors& s, uint32_t now, float yaw) {
  const uint8_t site = _arSite, n = _arN[site < AR_N ? site : 0];
  strlcpy(_msg, "AUTO: back on route", sizeof(_msg));
  _tgt = yaw; _ds.start(yaw, now); _ds.setTarget(_tgt); _rlMs = now; _l4ScanMs = 0;
  const float alt = (n & 1) ? 1.0f : -1.0f, step = n <= 2 ? 10.0f : 20.0f;   // search heading: +-10, then +-20 deg around the first one
  switch (site) {
    case AR_TURN: case AR_TURN_ROOM:
      if (arRollArc && _turnNo == 9 && (_rlBack == L3_FOLLOW || _rlBack == L4_FOLLOW) && fabsf(wrap180(_turnTgt - yaw)) < 25.0f) {   // small realign: rolling arc
        _go(_rlBack); _rhOn = true; _rhTgt = _turnTgt; _rhMs = now; return; }
      _turnTries = 0; _startTurn(s, _turnTgt); return;
    case AR_POLE_T: case AR_POLE_REV:                                // fresh manoeuvre from here (odometry of the old one first)
      if (_pmOn) { _odX = _pmX; _odY = _pmY; _odD = _dist; _poleWX = _pmPX; _poleWY = _pmPY; }
      // Campus21 exhausted six reversals by repeating the same -45 degree exit. On each bounded
      // retry, rescan a wider car-like exit fan around the intended 45 degree K approach.
      _v22PoleGoalOffset = -fminf(25.0f, 10.0f + 5.0f * n);      // v23: widen only right; never retry the ramp-side left exit
      _pmOn = false; _pmDone = false; _l4Ph = 20; _go(L4_FOLLOW); return;
    case AR_KGLASS: case AR_KWALL:                                   // widen: alternate the search heading, search distance again
      if (!_arBaseSet) { _arBase = _bHd; _arBaseSet = true; }
      _bHd = wrap180(_arBase + alt * step); _l4Ph = 22; _bD0 = _dist; _bnN = 0; _gBits = 0; _gFaceN = 0; _gHeld = false; _gSlow = false;
      _tgt = yaw; _go(L4_FOLLOW); return;
    case AR_KLOST:                                                   // toward the last wall heading (left), then the other way
      if (!_arBaseSet) { _arBase = _xDir; _arBaseSet = true; }
      if (_arGOk) { _arBase = _arGDir; _xDir = wrap180(_arGDir + ((n & 1) ? 3.0f : -3.0f)); _arExt = 6.0f * n; }   // the gap may be longer: hold the heading 6 m further per try   // [v21_C9 r2] back at the last good fit: its heading, a little more left per try
      else if (n <= 3) _xDir = wrap180(_arBase + 4.0f + 8.0f * n);   // 1-3: more and more to the wall side (left) of the last wall heading
      else _xDir = wrap180(_bCorr - 90.0f + (n & 1 ? 10.0f : -10.0f));   // 4+: the phase-22 expectation (perpendicular to the I corridor) +-10
      _aLineAt = _dist; _l4Ph = 23; _go(L4_FOLLOW);
      if (fabsf(wrap180(_xDir - yaw)) > 6.0f) _realign(s, _xDir, "AUTO: line up");
      return;
    case AR_KFACE:                                                   // re-approach from further back, lined up along K; from try 2 the
      _l4Ph = 23; _bKD0 = _dist; _hpN = 0; _aLineAt = _dist; _go(L4_FOLLOW);   // H line may be up to 45 deg off square (slanted view)
      if (fabsf(wrap180(_xDir - yaw)) > 6.0f) _realign(s, _xDir, "AUTO: line up");
      return;
    case AR_HP_NOLINE: _hpPh = 5; _hpMs = now; _hpWaitMs = 0; _go(L4_FOLLOW); return;               // re-check the rear line, back in again
    case AR_HP_BLOCK: case AR_HP_US: _hpPairs = 0; _hpPh = _arFwd > 0 ? 5 : 6; _hpMs = now; _hpWaitMs = 0; _hpD0 = _dist; _hpScanMs = 0; _go(L4_FOLLOW); return;
    case AR_PARK_BLOCK: _parkPh = 3; _parkMs = now; _parkWaitMs = 0; _parkD0 = _dist; _go(L4_FOLLOW); return;
    case AR_RAMP_GAP:                                                // line up again on the walkway heading; 3rd try: look mode (I wall / pole)
      _gWaitMs = 0;
      if (n >= 3) { _l4Look = true; _corrAheadOn = false; _gWaitOn = false; if (_l4Ph < 2) { _l4Ph = 2; _l4PhStart = _dist; _railDir = _l4Dir; _railOk = false; } _tgt = _railDir; _ds.setTarget(_tgt); _go(L4_FOLLOW); return; }
      _go(L4_FOLLOW); _realign(s, _l4Dir, "AUTO: line up"); return;
    case AR_AJOG: case AR_XSTEPS: case AR_XPOST: _arExt += 4.0f; _go(L4_FOLLOW); return;       // search 4 m further
    case AR_XLOST: _aLineAt = _dist; _aLostN = 0; _go(L4_FOLLOW); return;
    case AR_IH_FS: _ihFsN = 0; // fall through
    case AR_IH_WIN: case AR_IH_TURN: case AR_IH_BLOCK: case AR_IH_STEPS: case AR_IH_LOST: case AR_IH_RAMP:
      _ihHold = false; _ihPHiMs = now; _ihPBase = _ihPLp; _go(IH); _ihGo(_ihPh, yaw); return;
    case AR_HOLD: _go(_prev == HOLD || !_prev ? (uint8_t)L4_FOLLOW : _prev); _realign(s, wrap180(_arHd + alt * step), "AUTO: line up"); return;
    case AR_L2_END: _base = _tgt = yaw; _refKind = 0; _refN = _refI = 0; _frontSeen = false; _seaEi = 0; _go(L2_GO); return;
    default: _go(_arRet ? _arRet : (uint8_t)L4_FOLLOW); return;
  }
}

// Block I reached (wall / glass / ramp top / something ahead) but the pole route never started (pole missed): start it here,
// as the operator's 'Continue' did (the route assumes the pole beside the rover if it does not see it). No stop, no question.
bool RouteMission::_arAutoI(const Sensors& s, uint32_t now, const char* why) {
  if (!autoRecover || !extOn || _leg != 4 || _poleUsed || !(_rampSeen || _l4Ph >= 2 || _l4Look)) return false;
  if (_log) _log->event(MissionLog::EV_AR_AUTO);
  _poleUsed = true; _poleRoute(s, now);
  strlcpy(_msg, why, sizeof(_msg));
  return true;
}
