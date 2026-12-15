#include "LocalLocalizer.h"
#include <math.h>
#include <string.h>
#include "LocalPath.h"
#include "LocalPathSnow.h"   // 10.12.: snow mode maps
#include "SnowMode.h"

using namespace LocalPathMap;

static const float kRes = 0.10f, kStep = 0.25f;
static const float kInvRes = 1.0f / kRes;   // 25.11.: multiply instead of divide in scoreAt (hot loop)
static const float kRmax = 10.0f;   // = localpath.py RMAX (open areas: half the points are 6-11 m away)
static const int8_t kDthWide[] = {-20, -16, -12, -8, -4, 0, 4, 8, 12, 16, 20};
static const int8_t kDthCoarse[] = {-4, -2, 0, 2, 4};
static const int8_t kDthFine[] = {-1, 0, 1};
static const int8_t kDthZero[] = {0};
static const float kDeg = 0.01745329252f;

// 10.12.: snow mode - the leg as the localiser sees it: the snow drive's path (LocalPathSnow::kPath) when "snow path" is
// on and the leg has one (legs 1, 3-6), else the taught path. Frames, origins and hand-over poses are the same.
static Leg legOf(uint8_t i) {
  Leg L = kLeg[i];
  if (SnowMode::pathLeg() && i < sizeof(LocalPathSnow::kPathN) / sizeof(LocalPathSnow::kPathN[0]) && LocalPathSnow::kPath[i] &&
      LocalPathSnow::kPathN[i] >= 2) {
    L.path = LocalPathSnow::kPath[i]; L.nPath = LocalPathSnow::kPathN[i]; L.sEnd = LocalPathSnow::kPathS[i];
  }
  return L;
}

static inline float wrapPi(float a) {
  a = fmodf(a + 3.14159265f, 6.28318531f);
  if (a < 0) a += 6.28318531f;
  return a - 3.14159265f;
}

bool LocalLocalizer::hasMap() const { return kLegs > 0; }
uint8_t LocalLocalizer::legs() const { return kLegs; }
float LocalLocalizer::sEnd() const { return legOf(_leg).sEnd; }

// 27.11. (IMU curve legs): taught path direction at s (m from the leg start), over +-0.5 m (2 points of 0.25 m)
float LocalLocalizer::tangentAt(float s) const {
  const Leg L = legOf(_leg);
  if (L.nPath < 2) return 0;
  int k = (int)(s / kStep + 0.5f);
  if (k < 0) k = 0;
  if (k > (int)L.nPath - 1) k = L.nPath - 1;
  int a = k - 2, b = k + 2;
  if (a < 0) a = 0;
  if (b > (int)L.nPath - 1) b = L.nPath - 1;
  if (a == b) { if (a > 0) a--; else b++; }
  return atan2f((float)(L.path[2 * b + 1] - L.path[2 * a + 1]), (float)(L.path[2 * b] - L.path[2 * a]));
}
float LocalLocalizer::nextThOf(uint8_t leg) const { return leg < kLegs ? kLeg[leg].nextTh : 0.0f; }
bool LocalLocalizer::legOrigin(uint8_t leg, float& x, float& y, float& th) const {
  if (leg >= kLegs) return false;
  x = kLeg[leg].origX; y = kLeg[leg].origY; th = kLeg[leg].origTh;
  return true;
}
uint16_t LocalLocalizer::legPathN(uint8_t leg) const { return leg < kLegs ? legOf(leg).nPath : 0; }
void LocalLocalizer::legPathLocal(uint8_t leg, uint16_t i, float& x, float& y) const {
  x = y = 0;
  if (leg >= kLegs || i >= legOf(leg).nPath) return;
  const Leg L2 = legOf(leg); x = L2.path[2 * i] * 0.01f; y = L2.path[2 * i + 1] * 0.01f;
}
void LocalLocalizer::legPathMap(uint8_t leg, uint16_t i, float& x, float& y) const {
  x = y = 0;
  if (leg >= kLegs || i >= legOf(leg).nPath) return;
  const Leg L = legOf(leg);
  const float px = L.path[2 * i] * 0.01f, py = L.path[2 * i + 1] * 0.01f, c = cosf(L.origTh), s = sinf(L.origTh);
  x = L.origX + c * px - s * py;
  y = L.origY + s * px + c * py;
}

void LocalLocalizer::begin(uint8_t leg) {
  SnowMode::pathLeg() = SnowMode::path();   // 10.12.: snow path choice for this leg
  _leg = leg < kLegs ? leg : 0;
  _x = _y = _th = 0;
  _pi = 0;
  _first = true;
  _atEnd = false;
  _lost = 0;
  _ok = false;
  _score = 0;
  _off = 0;
  _histN = 0;
  _histI = 0;
  _relocWait = 0;
  _goodAge = 255;
  _buildWp();
}

// Douglas-Peucker on the taught path of this leg: keep the point farthest from the chord while it is
// > 12 cm off, recursively (explicit stack, no recursion). Result: corner indices in path order.
void LocalLocalizer::_buildWp() {
  const Leg L = legOf(_leg);
  const int n = L.nPath;
  _nWp = 0;
  if (n < 2) { _wp[_nWp++] = 0; return; }
  static uint8_t keep[512];
  const int m = n < 512 ? n : 512;
  memset(keep, 0, m);
  keep[0] = keep[m - 1] = 1;
  int16_t st[64];
  int sp = 0;
  st[sp++] = 0; st[sp++] = (int16_t)(m - 1);
  while (sp >= 2) {
    const int b = st[--sp], a = st[--sp];
    if (b - a < 2) continue;
    const float ax = L.path[2 * a] * 0.01f, ay = L.path[2 * a + 1] * 0.01f;
    const float bx = L.path[2 * b] * 0.01f, by = L.path[2 * b + 1] * 0.01f;
    const float dx = bx - ax, dy = by - ay, len = sqrtf(dx * dx + dy * dy);
    float worst = 0;
    int wk = -1;
    for (int k = a + 1; k < b; k++) {
      const float px = L.path[2 * k] * 0.01f - ax, py = L.path[2 * k + 1] * 0.01f - ay;
      const float d = len > 1e-3f ? fabsf(dx * py - dy * px) / len : sqrtf(px * px + py * py);
      if (d > worst) { worst = d; wk = k; }
    }
    if (wk >= 0 && worst > 0.12f && sp <= 60) {
      keep[wk] = 1;
      st[sp++] = (int16_t)a; st[sp++] = (int16_t)wk;
      st[sp++] = (int16_t)wk; st[sp++] = (int16_t)b;
    }
  }
  for (int k = 0; k < m && _nWp < kMaxWp; k++) if (keep[k]) _wp[_nWp++] = (uint16_t)k;
  if (_wp[_nWp - 1] != m - 1) _wp[_nWp - 1] = (uint16_t)(m - 1);   // always end at the leg end
}

uint16_t LocalLocalizer::_wpAt(float minAheadM) const {
  const int need = (int)_pi + (int)(minAheadM / kStep + 0.5f);
  for (uint8_t k = 0; k < _nWp; k++) if (_wp[k] >= need) return _wp[k];
  return _nWp ? _wp[_nWp - 1] : 0;
}

// carrot on the STRAIGHT-LINE path: the polyline through the corners (waypoints). Project the pose on
// the straight piece it is on, then walk lookM along the straight pieces (round the next corner if the
// piece ends first). The carrot is always on a straight line between two corners -> a steady heading
// on straight pieces (the scan-match noise of the taught path is gone), and it cuts the corners a bit.
void LocalLocalizer::waypoint(float lookM, float& lx, float& ly) const {
  const Leg L = legOf(_leg);
  if (_nWp < 2) { lx = L.path[0] * 0.01f; ly = L.path[1] * 0.01f; return; }
  uint8_t k = 0;                                   // piece k = corner k -> corner k+1, holds _pi
  while (k + 2 < _nWp && _wp[k + 1] <= _pi) k++;
  float ax = L.path[2 * _wp[k]] * 0.01f, ay = L.path[2 * _wp[k] + 1] * 0.01f;
  float bx = L.path[2 * _wp[k + 1]] * 0.01f, by = L.path[2 * _wp[k + 1] + 1] * 0.01f;
  float dx = bx - ax, dy = by - ay, len = sqrtf(dx * dx + dy * dy);
  float t = len > 1e-3f ? ((_x - ax) * dx + (_y - ay) * dy) / len : 0;   // along the piece (m)
  if (t < 0) t = 0;
  float rest = lookM;
  for (;;) {
    if (t + rest <= len || k + 2 >= _nWp) {
      // last piece: the carrot goes PAST the leg end along the last direction (never closer than
      // lookM). log_017: the carrot sat on the end point under the rover -> heading to it swung
      // 60-140 deg -> a big wrong turn at every leg hand-over.
      const float u = len > 1e-3f ? (t + rest) / len : 1.0f;
      lx = ax + u * dx; ly = ay + u * dy;
      return;
    }
    rest -= (len - t);
    k++;
    ax = bx; ay = by;
    bx = L.path[2 * _wp[k + 1]] * 0.01f; by = L.path[2 * _wp[k + 1] + 1] * 0.01f;
    dx = bx - ax; dy = by - ay; len = sqrtf(dx * dx + dy * dy); t = 0;
  }
}

float LocalLocalizer::crossTrack() const {
  const Leg L = legOf(_leg);
  if (_nWp < 2) return 0;
  uint8_t k = 0;
  while (k + 2 < _nWp && _wp[k + 1] <= _pi) k++;
  const float ax = L.path[2 * _wp[k]] * 0.01f, ay = L.path[2 * _wp[k] + 1] * 0.01f;
  const float dx = L.path[2 * _wp[k + 1]] * 0.01f - ax, dy = L.path[2 * _wp[k + 1] + 1] * 0.01f - ay;
  const float len = sqrtf(dx * dx + dy * dy);
  if (len < 1e-3f) return 0;
  return (dx * (_y - ay) - dy * (_x - ax)) / len + shiftAt(s());   // 10.12.: from the shifted line (+ = left of it)
}

float LocalLocalizer::shiftAt(float sM) const {
  if (_leg >= kShiftLegs) return 0;
  if (SnowMode::pathLeg() && _leg < sizeof(LocalPathSnow::kPath) / sizeof(LocalPathSnow::kPath[0]) && LocalPathSnow::kPath[_leg])
    return 0;                                      // snow drive path: its own line, no shift
  float sum = 0;
  for (uint8_t k = 0; k < 2; k++) {
    const float* w = _sh[_leg][k];
    if (w[4] == 0 || sM <= w[0] || sM >= w[3]) continue;
    float f = 1.0f;
    if (sM < w[1]) f = (w[1] > w[0]) ? (sM - w[0]) / (w[1] - w[0]) : 1.0f;
    else if (sM > w[2]) f = (w[3] > w[2]) ? (w[3] - sM) / (w[3] - w[2]) : 0.0f;
    sum += w[4] * f;
  }
  return sum;
}

float LocalLocalizer::headingErrorToWaypoint(float lookM) const {
  float tx, ty;
  waypoint(lookM, tx, ty);
  // 10.12.: shifted line - move the target sideways by the shift at the target (right normal of the path there)
  const float sh = shiftAt(s() + lookM);
  if (sh != 0) {
    const Leg L = legOf(_leg);
    int i = (int)((s() + lookM) * 4.0f);
    if (i > (int)L.nPath - 2) i = (int)L.nPath - 2;
    if (i < 0) i = 0;
    const float dx = (L.path[2 * i + 2] - L.path[2 * i]) * 0.01f, dy = (L.path[2 * i + 3] - L.path[2 * i + 1]) * 0.01f;
    const float len = sqrtf(dx * dx + dy * dy);
    if (len > 1e-3f) { tx += sh * dy / len; ty -= sh * dx / len; }
  }
  const float dx = tx - _x, dy = ty - _y;
  if (dx * dx + dy * dy < 0.04f) return 0;     // on top of the leg end: hold the heading
  return wrapPi(atan2f(dy, dx) - _th);
}

void LocalLocalizer::waypointGlobal(float minAheadM, float& gx, float& gy) const {
  const Leg L = legOf(_leg);
  float lx, ly;
  waypoint(minAheadM, lx, ly);
  const float c = cosf(L.origTh), s = sinf(L.origTh);
  gx = L.origX + c * lx - s * ly;
  gy = L.origY + s * lx + c * ly;
}

// sum of the 4-bit likelihood under the points / 15 / n
float LocalLocalizer::scoreAt(const float* px, const float* py, int n, float x, float y, float th) const {
  const Leg L = legOf(_leg);
  const float c = cosf(th), s = sinf(th), lx = L.loX * 0.01f, ly = L.loY * 0.01f;
  const uint8_t* G = (SnowMode::on() && _leg < sizeof(LocalPathSnow::kGrid) / sizeof(LocalPathSnow::kGrid[0])) ? LocalPathSnow::kGrid[_leg] : L.grid;   // 10.12.
  int sum = 0;
  for (int k = 0; k < n; k++) {
    const float wx = x + c * px[k] - s * py[k], wy = y + s * px[k] + c * py[k];
    const int i = (int)((wx - lx) * kInvRes), j = (int)((wy - ly) * kInvRes);
    if (i < 0 || i >= L.nx || j < 0 || j >= L.ny) continue;
    const uint32_t idx = (uint32_t)i * L.ny + j;
    const uint8_t b = G[idx >> 1];
    sum += (idx & 1) ? (b >> 4) : (b & 15);
  }
  return n ? (sum / 15.0f) / n : 0;
}

// grid search around (cx, cy, ct): offsets -nh..nh * step in x and y, headings ct + dth
LocalLocalizer::Best LocalLocalizer::_search(const float* px, const float* py, int n, float cx, float cy,
                                             float ct, float step, int nh, const int8_t* dthDeg, int nth,
                                             float prx, float pry, float prth, float lam, float thW) const {
  Best b{cx, cy, ct, -1e9f};
  for (int t = 0; t < nth; t++) {
    const float th = ct + dthDeg[t] * kDeg;
    const float pth = thW * (th - prth) * (th - prth);
    for (int ix = -nh; ix <= nh; ix++) {
      const float x = cx + ix * step;
      for (int iy = -nh; iy <= nh; iy++) {
        const float y = cy + iy * step;
        const float sc = scoreAt(px, py, n, x, y, th) - lam * ((x - prx) * (x - prx) + (y - pry) * (y - pry)) - pth;
        if (sc > b.sc) b = Best{x, y, th, sc};
      }
    }
  }
  return b;
}

void LocalLocalizer::_match(const float* px, const float* py, int n, bool wide) {
  const float prx = _x, pry = _y, prth = _th;
  float cx = _x, cy = _y, ct = _th;
  Best b;
  if (wide) {
    b = _search(px, py, n, cx, cy, ct, 0.10f, 15, kDthWide, 11, prx, pry, prth, 1.0f, 0.3f);
    cx = b.x; cy = b.y; ct = b.th;
  }
  // heading: the gyro is good to < 1 deg over seconds; log_023 leg 1: weak matches (score 0.5-0.7)
  // turned the heading away from the gyro by 4 deg per scan, -30 deg in 3 s -> wrong path direction.
  // So a heading change against the gyro costs thPrior per rad^2 (4 deg = 0.2 of score); the first
  // (wide) match of a route is free, it finds how the rover was put down.
  const float thW = wide ? 0.3f : thPrior;
  b = _search(px, py, n, cx, cy, ct, 0.05f, 8, kDthCoarse, 5, prx, pry, prth, 1.0f, thW);
  b = _search(px, py, n, b.x, b.y, b.th, 0.02f, 3, kDthFine, 3, prx, pry, prth, 1.0f, thW);
  _score = b.sc;
  if (b.sc > accept) {
    _x = b.x; _y = b.y; _th = b.th;
    _ok = true;
    _first = false;
    _lost = 0;
  } else if (_lost < 255) {
    _lost++;
  }
}

// 25.11. (log_054, box 10 / rover 10): the old search (13 path points x 5 headings x 228 poses, every
// pose scored with all ~65 scan points = ~1 M point lookups) blocked loop() for 0.6-1.1 s. While the
// match stayed weak (campus store pillars, box 10 matching the box-7 map worse) it ran on EVERY scan:
// IMU sample older than 0.5 s -> Sensors::imuOk() false -> RouteFollow "IMU invalid - standing" ->
// soft brake, ramp up, next freeze = the start-stop jerking. 100 % of the IMU-invalid records in
// log_054 come right after such a gap. Now:
//   coarse  every 2nd scan point, same candidates (path points x headings x 9x9 grid)
//   fine    all points, only for the best kRelocTop coarse candidates
//   rate    at most one search per kRelocEvery scans (4 Hz -> once per second) while lost
void LocalLocalizer::_relocate(const float* px, const float* py, int n) {
  if (_relocWait > 0) { _relocWait--; return; }
  _relocWait = kRelocEvery - 1;
  const Leg L = legOf(_leg);
  float hx[(kN + 1) / 2], hy[(kN + 1) / 2];   // every 2nd point (stack: loop task)
  int hn = 0;
  for (int k = 0; k < n; k += 2) { hx[hn] = px[k]; hy[hn] = py[k]; hn++; }
  const int span = 12;  // 3 m / 0.25 m
  Best top[kRelocTop], pri[kRelocTop];   // best coarse poses and the path pose each one started from (prior)
  for (int k = 0; k < kRelocTop; k++) top[k] = pri[k] = Best{0, 0, 0, -1e9f};
  const int q0 = (int)_pi - span < 0 ? 0 : (int)_pi - span;
  const int q1 = (int)_pi + span + 1 < (int)L.nPath ? (int)_pi + span + 1 : (int)L.nPath;
  for (int q = q0; q < q1; q += 2) {
    const int qa = q + 1 < L.nPath ? q + 1 : L.nPath - 1, qb = q - 1 > 0 ? q - 1 : 0;
    const float ax = (L.path[2 * qa] - L.path[2 * qb]) * 0.01f, ay = (L.path[2 * qa + 1] - L.path[2 * qb + 1]) * 0.01f;
    const float th0 = atan2f(ay, ax);
    for (int d = -20; d <= 20; d += 10) {
      const float cx = L.path[2 * q] * 0.01f, cy = L.path[2 * q + 1] * 0.01f, ct = th0 + d * kDeg;
      const Best b1 = _search(hx, hy, hn, cx, cy, ct, 0.05f, 4, kDthZero, 1, cx, cy, ct, 0.3f, 0.3f);
      int k = kRelocTop;                                   // insert into the sorted top list
      while (k > 0 && b1.sc > top[k - 1].sc) k--;
      if (k >= kRelocTop) continue;
      for (int m = kRelocTop - 1; m > k; m--) { top[m] = top[m - 1]; pri[m] = pri[m - 1]; }
      top[k] = b1; pri[k] = Best{cx, cy, ct, 0};
    }
  }
  Best best{0, 0, 0, -9.0f};
  for (int k = 0; k < kRelocTop; k++) {
    if (top[k].sc < -1e8f) break;
    const Best b2 = _search(px, py, n, top[k].x, top[k].y, top[k].th, 0.02f, 3, kDthFine, 3,
                            pri[k].x, pri[k].y, pri[k].th, 0.3f, 0.3f);
    if (b2.sc > best.sc) best = b2;
  }
  const bool trusted = _goodAge <= relocTrustScans;   // 15.12.: gyro gate while the pose was matched well just now
  if (best.sc > acceptReloc && (!trusted || fabsf(wrapPi(best.th - _th)) <= relocMaxDthDeg * kDeg)) {
    _x = best.x; _y = best.y; _th = best.th;
    _ok = true;
    _score = best.sc;
    _lost = 0;
  }
}

void LocalLocalizer::_project() {
  const Leg L = legOf(_leg);
  const int lo = (int)_pi - 8 > 0 ? (int)_pi - 8 : 0;
  const int hi = (int)_pi + 40 < (int)L.nPath ? (int)_pi + 40 : (int)L.nPath;
  float bd = 1e9f;
  int bk = lo;
  for (int k = lo; k < hi; k++) {
    const float dx = L.path[2 * k] * 0.01f - _x, dy = L.path[2 * k + 1] * 0.01f - _y;
    const float d = sqrtf(dx * dx + dy * dy);
    if (d < bd) { bd = d; bk = k; }
  }
  _pi = (uint16_t)bk;
  _off = bd;
}

// scene unchanged for 1 s (median point change < 2.5 cm): not moving, whatever the wheels do
bool LocalLocalizer::_still(const uint16_t* scanCm) {
  bool still = false;
  if (_histN >= 4) {
    const uint16_t* b = _hist[_histI];  // the oldest of the 4 = 4 steps ago
    float d[kN];
    int m = 0;
    for (int i = 0; i < kN; i++) {
      const uint16_t a = scanCm[i], c = b[i];
      if (a > 25 && c > 25 && a < 500 && c < 500) d[m++] = fabsf((float)a - (float)c);
    }
    if (m >= 15) {
      for (int x = 1; x < m; x++) for (int q = x; q > 0 && d[q - 1] > d[q]; q--) { const float t = d[q]; d[q] = d[q - 1]; d[q - 1] = t; }
      const float med = (m & 1) ? d[m / 2] : 0.5f * (d[m / 2 - 1] + d[m / 2]);
      still = med < 2.5f;
    }
  }
  memcpy(_hist[_histI], scanCm, sizeof(_hist[0]));
  _histI = (_histI + 1) & 3;
  if (_histN < 4) _histN++;
  return still;
}

void LocalLocalizer::step(const uint16_t* scanCm, float dyawRad, float effDelta, bool tilted) {
  _ok = false;
  _atEnd = false;
  const bool still = _still(scanCm);
  _th = wrapPi(_th + dyawRad);
  // tilted (ramp): no scan match (the LiDAR plane hits the ground / the sky), but keep counting the
  // distance - log_017: the pose froze for seconds on the ramp while the rover drove on
  if (!still && effDelta > 0) {
    const float d = kSpeed * effDelta;
    _x += d * cosf(_th);
    _y += d * sinf(_th);
  }
  // scan points (rover frame), rear sector (130-230 deg) = the operator: left out
  float px[kN], py[kN];
  int n = 0;
  for (int i = 0; i < kN; i++) {
    const float deg = i * 4 + 2.0f;
    if (deg > 130 && deg < 230) continue;
    const float r = scanCm[i] / 100.0f;
    if (r <= 0.3f || r >= kRmax) continue;
    const float a = -deg * kDeg;
    px[n] = r * cosf(a);
    py[n] = r * sinf(a);
    n++;
  }
  _score = 0;
  if (n >= 12) {
    const float kx = _x, ky = _y, kth = _th;
    _match(px, py, n, _first);
    if (_score >= relocTrustScore) _goodAge = 0; else if (_goodAge < 255) _goodAge++;   // 15.12.
    if (tilted && _score < tiltAccept) { _x = kx; _y = ky; _th = kth; _ok = false; _score = 0; }   // 05.12.
    if (!tilted) {
      const uint16_t keep = _pi;
      _project();
      const float offNow = _off;
      _pi = keep;
      if ((_lost >= 8 || (offNow > relocOffM && _score < relocKeepScore)) && n >= 20) _relocate(px, py, n);   // 15.12.
    }
  }
  _project();
  if (_pi * kStep >= legOf(_leg).sEnd - 0.25f) _atEnd = true;   // last leg too: route done
}

void LocalLocalizer::nextLeg() {
  SnowMode::pathLeg() = SnowMode::path();   // 10.12.: snow path choice for the next leg (taken before it starts)
  if (_leg + 1 >= kLegs) return;
  const Leg L = legOf(_leg);
  // pose into the next frame (origin = L.next in this frame)
  const float c = cosf(-L.nextTh), s = sinf(-L.nextTh);
  const float dx = _x - L.nextX, dy = _y - L.nextY;
  _x = c * dx - s * dy;
  _y = s * dx + c * dy;
  _th = wrapPi(_th - L.nextTh);
  _leg++;
  _pi = 0;
  _atEnd = false;
  _buildWp();
}

uint8_t LocalLocalizer::newPointsAhead(const uint16_t* scanCm, float half, float look) const {
  const Leg L = legOf(_leg);
  const float c = cosf(_th), s = sinf(_th), lx = L.loX * 0.01f, ly = L.loY * 0.01f;
  uint8_t n = 0;
  for (int i = 0; i < kN; i++) {
    if (scanCm[i] <= 25) continue;
    const float a = -(i * 4 + 2.0f) * kDeg, r = scanCm[i] / 100.0f;
    const float al = r * cosf(a), la = r * sinf(a);
    if (al <= 0.05f || al >= look || fabsf(la) >= half) continue;
    const float wx = _x + c * al - s * la, wy = _y + s * al + c * la;
    const int gi = (int)((wx - lx) / kRes), gj = (int)((wy - ly) / kRes);
    int v = 0;
    if (gi >= 0 && gi < L.nx && gj >= 0 && gj < L.ny) {
      const uint32_t idx = (uint32_t)gi * L.ny + gj;
      const uint8_t b = L.grid[idx >> 1];
      v = (idx & 1) ? (b >> 4) : (b & 15);
    }
    if (v < 6 && n < 255) n++;   // < 6/15: no taught wall within ~20 cm
  }
  return n;
}

float LocalLocalizer::newAhead(const uint16_t* scanCm, float half, float look, float* latM) const {
  const Leg L = legOf(_leg);
  const float c = cosf(_th), s = sinf(_th), lx = L.loX * 0.01f, ly = L.loY * 0.01f;
  float b1 = 99, b2 = 99, l1 = 0, l2 = 0;
  for (int i = 0; i < kN; i++) {
    if (scanCm[i] <= 25) continue;
    const float a = -(i * 4 + 2.0f) * kDeg, r = scanCm[i] / 100.0f;
    const float al = r * cosf(a), la = r * sinf(a);
    if (al <= 0.05f || al >= look || fabsf(la) >= half) continue;
    const float wx = _x + c * al - s * la, wy = _y + s * al + c * la;
    const int gi = (int)((wx - lx) / kRes), gj = (int)((wy - ly) / kRes);
    int v = 0;
    if (gi >= 0 && gi < L.nx && gj >= 0 && gj < L.ny) {
      const uint32_t idx = (uint32_t)gi * L.ny + gj;
      const uint8_t b = L.grid[idx >> 1];
      v = (idx & 1) ? (b >> 4) : (b & 15);
    }
    if (v >= 6) continue;                       // a taught wall
    if (al < b1) { b2 = b1; l2 = l1; b1 = al; l1 = la; } else if (al < b2) { b2 = al; l2 = la; }
  }
  if (latM) *latM = l2;
  return b2;
}

float LocalLocalizer::headingErrorTo(float lookM) const {
  const Leg L = legOf(_leg);
  int q = _pi + (int)(lookM / kStep + 0.5f);
  if (q >= L.nPath) q = L.nPath - 1;
  const float tx = L.path[2 * q] * 0.01f, ty = L.path[2 * q + 1] * 0.01f;
  return wrapPi(atan2f(ty - _y, tx - _x) - _th);
}

void LocalLocalizer::global(float& gx, float& gy, float& gth) const {
  const Leg L = legOf(_leg);
  const float c = cosf(L.origTh), s = sinf(L.origTh);
  gx = L.origX + c * _x - s * _y;
  gy = L.origY + s * _x + c * _y;
  gth = wrapPi(L.origTh + _th);
}

// ---- v3: start align ---------------------------------------------------------------------------
bool LocalLocalizer::alignSearch(const uint16_t* scanCm, uint8_t leg, float maxOffM, float& ox, float& oy,
                                 float& oth, float& best, float& second) const {
  return alignSearchAt(scanCm, leg, 0.0f, 0.0f, maxOffM, ox, oy, oth, best, second);
}

bool LocalLocalizer::alignSearchAt(const uint16_t* scanCm, uint8_t leg, float cx, float cy, float maxOffM, float& ox,
                                   float& oy, float& oth, float& best, float& second) const {
  // all directions (the operator may stand anywhere; a few wrong points only lower the score a bit)
  float px[kN], py[kN];
  int n = 0;
  for (int i = 0; i < kN; i++) {
    const float r = scanCm[i] / 100.0f;
    if (r <= 0.3f || r >= kRmax) continue;
    const float a = -(i * 4 + 2.0f) * kDeg;
    px[n] = r * cosf(a); py[n] = r * sinf(a); n++;
  }
  best = second = 0;
  if (n < 12 || leg >= kLegs) return false;
  // scoreAt / _search read kLeg[_leg]: point them at `leg` for the search, restore after (no copy:
  // the object holds 1 kB of scan history, too much for the loop stack)
  LocalLocalizer& tmp = *const_cast<LocalLocalizer*>(this);
  const uint8_t legKeep = _leg;
  tmp._leg = leg;
  // coarse: every 4 deg, position grid 0.2 m
  const int nh = (int)(maxOffM / 0.2f + 0.5f);
  // 18.11. (random start pose): the closer-is-likelier penalty is scaled to the search range, else a rover put down
  // 1.5 m off is always matched at the nearest grid points
  const float pen = 0.3f / fmaxf(1.0f, maxOffM * maxOffM);
  // 25.11.: the coarse full-circle pass scores every 2nd point (half the time; the refine below uses all)
  float hx[(kN + 1) / 2], hy[(kN + 1) / 2];   // every 2nd point (stack: loop task)
  int hn = 0;
  for (int k = 0; k < n; k += 2) { hx[hn] = px[k]; hy[hn] = py[k]; hn++; }
  float sc[90];
  float bx[90], by[90];
  for (int t = 0; t < 90; t++) {
    const float th = (t * 4 - 180) * kDeg;
    sc[t] = -9; bx[t] = by[t] = 0;
    for (int ix = -nh; ix <= nh; ix++) for (int iy = -nh; iy <= nh; iy++) {
      const float v = tmp.scoreAt(hx, hy, hn, cx + ix * 0.2f, cy + iy * 0.2f, th) - pen * (ix * ix + iy * iy) * 0.04f;
      if (v > sc[t]) { sc[t] = v; bx[t] = cx + ix * 0.2f; by[t] = cy + iy * 0.2f; }
    }
  }
  int tb = 0;
  for (int t = 1; t < 90; t++) if (sc[t] > sc[tb]) tb = t;
  // second best: the best heading at least 30 deg (8 steps) away from the winner
  float sec = 0;
  for (int t = 0; t < 90; t++) {
    int dt = t - tb; if (dt < 0) dt = -dt; if (dt > 45) dt = 90 - dt;
    if (dt >= 8 && sc[t] > sec) sec = sc[t];
  }
  // refine the winner
  Best b = tmp._search(px, py, n, bx[tb], by[tb], (tb * 4 - 180) * kDeg, 0.05f, 4, kDthCoarse, 5,
                       bx[tb], by[tb], (tb * 4 - 180) * kDeg, 0.3f, 0.0f);
  b = tmp._search(px, py, n, b.x, b.y, b.th, 0.02f, 3, kDthFine, 3, b.x, b.y, b.th, 0.3f, 0.0f);
  ox = b.x; oy = b.y; oth = wrapPi(b.th);
  best = tmp.scoreAt(px, py, n, b.x, b.y, b.th);
  second = sec;
  tmp._leg = legKeep;
  return best >= alignMinScore && best - second >= alignMinMargin;
}

void LocalLocalizer::setPose(float x, float y, float th) {
  _x = x; _y = y; _th = wrapPi(th);
  _first = false;     // pose known: narrow matching from now on
  _lost = 0;
  _relocWait = 0;
  _project();
}
