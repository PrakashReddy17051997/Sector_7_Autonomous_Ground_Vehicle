#pragma once
// LiftGuard - "somebody lifted the rover" -> wheels stop at once, the web page shows it (add-on, 30.11.2026).
// Separate from MotionUi.h (the acceleration card): each works without the other.
//
// Works next to the main code: it takes the BNO055 linear acceleration + gravity vector that ImuManager reads
// anyway (01.12.: no own I2C reads) and only sets the wheel commands to 0 while it is latched.
// 01.12.: a rise above wifiLiftM (0.40 m) or a tip also opens the Wi-Fi for the phone (MissionRadio::wake, in the
// sketch) - professor's request 24.11.: "lifting the rover turns the Wi-Fi on". The web page no longer stops the
// mission (the wheels are held at 0 by the firmware; with the phone off the page is not open anyway).
//
// RULE (30.11.): it is a LIFT only if the rover goes up MORE THAN THE HIGHEST RAMP IN OUR LOGS.
//   Ramp heights from the drive logs (height = sum of sin(slope) x distance driven, slope from the IMU pitch,
//   distance from the wheel output x 1.07 m/s):
//       ramp 1 (leg 2):  log_037 0.44 m, log_038 0.24 m, log_039 0.48 m, log_048 0.93 m, log_049 1.15 m, log_052 0.69 m
//       ramp 3 (leg 6):  log_037 1.03 m, log_038 0.60 m, log_042 0.36 m, log_048 1.06 m, log_049 0.57 m
//       biggest rise/fall within 60 s in any log: 1.21 m (log_037, ramp 3)
//   -> rampMaxM = 1.20 m, lift limit hLift = rampMaxM + marginM (0.10) = 1.30 m.
//   (These estimates are rough, +-30 %: pitch offset and wheel slip. Change rampMaxM if you measure the ramps.)
//
// HOW IT MEASURES THE HEIGHT (100 times per second):
//   The BNO055 gives the linear acceleration (gravity removed, 0x28..0x2D) and the gravity vector (0x2E..0x33),
//   both in the sensor frame. "Up" = against gravity, so the mounting of the chip does not matter:
//       aUp = (lin . grav) / |grav|                    m/s^2, + = accelerating upwards
//   Low-pass aUp (fTau 0.08 s: a lift is slow, vibration is fast) -> aF.
//   A RISE starts when aF > max(aStart 0.8, kNoise 1.2 x RMS of aUp)  (rough ground needs a clearer push up).
//   During the rise (max riseMs 2.2 s, ends early when it moves down faster than 0.3 m/s):
//       vUp += aF * dt      upward speed, m/s
//       hUp += vUp * dt     height gained since the rise started, m
//   LIFT = hUp > hLift (1.30 m) AND the rise was faster than vMin (0.6 m/s) at some point.
//     - driving up a ramp: constant speed = NO vertical acceleration, so a ramp never starts a rise,
//       whatever its height; even if it did, a ramp is lower than hLift by definition
//     - kerb / bump: a short push up and straight back down, ~0.04 m -> no
//   PC test (30.11., synthetic): lifts to 1.37-1.44 m detected, 1.0 m lift NOT (by design: lower than the limit),
//   kerb, ramp entry: no; 40 min of random vibration at 2.5 m/s^2 RMS: no false stop, at 4 m/s^2: 2 in 40 min.
//   NOT yet checked on the real rover - test first!
//   TIPPED = |roll| or |pitch| > tipDeg (40 deg): held at an angle / fell over -> same stop.
//   Once latched it STAYS stopped (no driving off when put down). Clear on the web page ("Clear lift stop"),
//   allowed only when the rover is level (< levelDeg) and still (|a| < stillMs2) for stillMs.
//
// Hook lines in cas_box_v3_box_10.ino (marked "LiftGuard"):
//   #include "LiftGuard.h"   +   LiftGuard lift;
//   setup(): lift.begin(hmi.server());
//   loop():  lift.update(sensors);   right after sensors.update()
//            if (lift.wifiLifts() != seen) radio.wake("lifted")
//            lift.apply(l, r);       before guard.apply(...)  (the shaper ramps its own state down to 0)
//            lift.apply(l, r);       right before rover.setDrive(l, r)  (the wheels stop at once)
//   Mission.cpp (page loader, next to /cal.js): load '/lift.js'
// Web card "Lift stop": /lift.js, data /lift.json, buttons /lift?clear=1, /lift?on=0|1
#include <Arduino.h>
#include <ESPAsyncWebServer.h>
#include "Sensors.h"

static const char kLiftJs[] PROGMEM = R"rawjs((function(){
const $=id=>document.getElementById(id);
const card=document.createElement('div');card.className='card';
card.innerHTML="<div class='sectionTitle'>Lift stop</div>"
 +"<div id='lfState' style='font-weight:bold;padding:6px;border-radius:6px'>-</div>"
 +"<table class='table' id='lfTab'></table>"
 +"<div style='display:flex;gap:8px;margin-top:8px'><button class='btn' id='lfClr' style='flex:1'>Clear lift stop</button>"
 +"<label style='flex:1'><input type='checkbox' id='lfOn'> lift stop ON</label></div>";
const host=document.querySelector('.wrap')||document.body;host.appendChild(card);
$('lfClr').onclick=()=>fetch('/lift?clear=1',{cache:'no-store'}).catch(()=>{});
$('lfOn').onchange=e=>fetch('/lift?on='+(e.target.checked?1:0),{cache:'no-store'}).catch(()=>{});
async function st(){try{const j=await (await fetch('/lift.json',{cache:'no-store'})).json();
 const s=$('lfState');
 if(!j.imu){s.textContent='IMU: no data - lift stop not watching';s.style.background='#e5e7eb';s.style.color='#111827';}
 else if(j.lifted){s.textContent='STOP: '+j.why+' ('+j.ago+' s ago) - wheels held at 0';s.style.background='#fecaca';s.style.color='#991b1b';}
 else{s.textContent=j.on?'OK - watching for a lift':'lift stop OFF';s.style.background=j.on?'#dcfce7':'#fef3c7';s.style.color='#14532d';}
 $('lfTab').innerHTML="<tr><td class='k'>rising now</td><td><b>"+(j.rise?'yes':'no')+"</b>, up speed <b>"+j.vUp.toFixed(2)+"</b> m/s</td><td class='k'>height gained</td><td><b>"+j.hMax.toFixed(2)+"</b> m</td></tr>"
  +"<tr><td class='k'>lift limit</td><td colspan='3'><b>"+j.hLift.toFixed(2)+" m</b> = highest ramp in the logs "+j.ramp.toFixed(2)+" m + 0.10 m, rise faster than "+j.vMin.toFixed(1)+" m/s; or tilted &gt; "+j.tip+"&deg;</td></tr>"
  +"<tr><td class='k'>lifts counted</td><td><b>"+j.n+"</b></td><td class='k'>can clear</td><td><b>"+(j.canClear?'yes':'no (level + still 1.5 s)')+"</b></td></tr>";
 $('lfClr').disabled=!(j.lifted&&j.canClear);$('lfOn').checked=!!j.on;
}catch(e){}}
setInterval(()=>{if(!document.hidden)st();},250);st();
})();)rawjs";

class LiftGuard {
public:
  // ---- settings (change here, or test with the values shown on the card)
  bool  on = true;
  float rampMaxM = 1.20f;  // m: highest ramp in the logs (see above)
  float marginM = 0.10f;   // m: lift limit = rampMaxM + marginM
  float hLift = 1.30f;     // m: = rampMaxM + marginM (set in begin())
  float vMin = 0.60f;      // m/s: the rise must have been at least this fast once (a lift, not drift)
  float aStart = 0.8f;     // m/s^2: a rise starts above this ...
  float kNoise = 1.2f;     // ... or above kNoise x RMS of aUp (rough ground)
  float fTau = 0.08f;      // s: low-pass of aUp
  uint32_t riseMs = 2200;  // ms: longest rise that is measured (a lift to 1.3 m takes ~1-2 s)
  float tipDeg = 40.0f;    // deg: roll or pitch beyond this = held at an angle / tipped over
  float levelDeg = 6.0f;   // clear only when roll and pitch are below this ...
  float stillMs2 = 0.5f;   // ... and |a| below this ...
  uint32_t stillMs = 1500; // ... for this long
  float wifiLiftM = 0.40f;  // m: 01.12.: a rise this high (and > vMin) opens the Wi-Fi (no wheel stop below hLift)
  // 04.12. (log_084): driving fast over the water drain before ramp 2, then up the ramp (pitch +6 -> -7 deg in 0.5 s) latched "lifted higher than any
  // ramp" while the rover DROVE - wheels held at 0 for 130 s, the route only saw "obstacle - cannot get round". The
  // height rule needs the rover standing: the sketch sets driving = wheels commanded in the last 2 s. Tipped (> tipDeg)
  // stops in both cases.
  bool driving = false;
  // 10.12. Wi-Fi only (never a wheel stop): picking the rover up is usually slower than vMin and lower than 0.40 m, and the
  // rover tilts in the hands. Standing (not driving): a rise above wifiLiftLowM at wifiVMin, OR roll / pitch more than
  // wifiTiltDeg away from the last still standing attitude -> open the Wi-Fi. A false wake only opens the Wi-Fi.
  float wifiLiftLowM = 0.15f;   // m
  float wifiVMin = 0.30f;       // m/s
  float wifiTiltDeg = 15.0f;    // deg against the standing attitude

  void begin(AsyncWebServer* server) {
    hLift = rampMaxM + marginM;
    if (!server) return;
    server->on("/lift.js", HTTP_GET, [](AsyncWebServerRequest* req) {
      req->send(200, "application/javascript", kLiftJs);
    });
    server->on("/lift.json", HTTP_GET, [this](AsyncWebServerRequest* req) {
      char b[320];
      const uint32_t now = millis();
      snprintf(b, sizeof(b),
               "{\"on\":%s,\"imu\":%s,\"lifted\":%s,\"why\":\"%s\",\"ago\":%lu,\"vUp\":%.2f,\"hMax\":%.2f,"
               "\"rise\":%s,\"vMin\":%.2f,\"hLift\":%.2f,\"ramp\":%.2f,\"tip\":%.0f,\"n\":%u,\"canClear\":%s}",
               on ? "true" : "false", _imu ? "true" : "false", _lifted ? "true" : "false", _why,
               _lifted ? (unsigned long)((now - _liftMs) / 1000) : 0UL, _vUp, _hMaxOut, _rise ? "true" : "false",
               vMin, hLift, rampMaxM, tipDeg, (unsigned)_count, _canClear() ? "true" : "false");
      _hMaxOut = 0;    // highest rise since the last page poll
      req->send(200, "application/json", b);
    });
    server->on("/lift", HTTP_GET, [this](AsyncWebServerRequest* req) {
      if (req->hasParam("on")) { on = req->getParam("on")->value().toInt() != 0; if (!on) _reqClear = true; }
      if (req->hasParam("clear")) _reqClear = true;   // done in update() (loop task)
      req->send(200, "application/json", "{\"ok\":true}");
    });
  }

  // every loop pass, after sensors.update()
  void update(const Sensors& s) {
    const uint32_t now = millis();
    if (_reqClear) {
      _reqClear = false;
      if (!on || _canClear()) {
        if (_lifted) Serial.println("[lift] cleared");
        _lifted = false; _vUp = 0; _hUp = 0; _vMax = 0; _rise = false;
      }
    }
    if (now - _lastMs < 10) return;   // 100 Hz like ImuManager
    float dt = (now - _lastMs) * 0.001f;
    _lastMs = now;
    if (dt > 0.05f) dt = 0.05f;       // after a pause: no big jump

    _imu = s.imuOk();
    float lx, ly, lz, gx, gy, gz;   // 01.12.: from ImuManager (read with every IMU sample, no own I2C read)
    if (!_imu || !s.imu().linGrav(lx, ly, lz, gx, gy, gz)) { _vUp = 0; _hUp = 0; _rise = false; return; }
    const float g = sqrtf(gx * gx + gy * gy + gz * gz);
    if (g < 7.0f || g > 12.5f) return;                      // not a sane gravity vector: skip this sample

    const float aUp = (lx * gx + ly * gy + lz * gz) / g;    // + = accelerating upwards
    const float aAll = sqrtf(lx * lx + ly * ly + lz * lz);
    _aUp = aUp;

    // low-pass; a rise starts on a clear push upwards; during the rise: up speed and height gained
    _aF += (aUp - _aF) * dt / fTau;
    _r2 = 0.99f * _r2 + 0.01f * aUp * aUp;
    if (!_rise && _aF > fmaxf(aStart, kNoise * sqrtf(_r2))) {
      _rise = true; _riseMs = now; _vUp = 0; _hUp = 0; _vRise = 0;
    }
    if (_rise) {
      _vUp += _aF * dt;
      _hUp += _vUp * dt;
      if (_vUp > _vRise) _vRise = _vUp;
      if (_vUp > _vMax) _vMax = _vUp;
      if (_hUp > _hMaxOut) _hMaxOut = _hUp;
      if (!_wifiDone && _hUp > wifiLiftM && _vRise > vMin && !driving) { _wifiDone = true; _wifiN++; Serial.println("[lift] rise > wifiLiftM -> Wi-Fi"); }   // 04.12.: not while driving
      if (!_wifiDone && _hUp > wifiLiftLowM && _vRise > wifiVMin && !driving) { _wifiDone = true; _wifiN++; Serial.println("[lift] picked up (low rise) -> Wi-Fi"); }   // 10.12.
      if (now - _riseMs > riseMs || _vUp < -0.3f) { _rise = false; _vUp = 0; _hUp = 0; _wifiDone = false; }   // rise over
    }

    // still + level (needed to clear)
    const bool level = fabsf(s.rollDeg()) < levelDeg && fabsf(s.pitchDeg()) < levelDeg;
    if (!level || aAll > stillMs2) _stillSince = now;
    _level = level;
    _stillOk = now - _stillSince >= stillMs;
    // 10.12.: standing attitude (taken while still and not driving); tilted away from it while standing -> Wi-Fi
    if (aAll <= stillMs2 && !driving && now - _stillSince >= 500) { _refRoll = s.rollDeg(); _refPitch = s.pitchDeg(); _refOk = true; }
    if (driving) _refOk = false;
    const bool tiltAway = _refOk && (fabsf(s.rollDeg() - _refRoll) > wifiTiltDeg || fabsf(s.pitchDeg() - _refPitch) > wifiTiltDeg);
    if (tiltAway && !_tiltWoke) { _tiltWoke = true; _wifiN++; Serial.println("[lift] tilted in the hands -> Wi-Fi"); }
    if (!tiltAway && now - _stillSince >= 500) _tiltWoke = false;

    if (!on || _lifted) return;
    const char* why = nullptr;
    if (_rise && _hUp > hLift && _vRise > vMin && !driving) why = "lifted higher than any ramp";
    else if (fabsf(s.rollDeg()) > tipDeg || fabsf(s.pitchDeg()) > tipDeg) why = "tipped / held at an angle";
    if (why) {
      _lifted = true; _liftMs = now; _why = why; _count++; _wifiN++;
      Serial.printf("[lift] STOP: %s (up %.2f m/s, %.0f cm, roll %.0f pitch %.0f)\n", why, _vUp, _hUp * 100.0f,
                    s.rollDeg(), s.pitchDeg());
    }
  }

  // wheel commands -> 0 while latched (call before guard.apply and right before rover.setDrive)
  void apply(float& l, float& r) const { if (on && _lifted) { l = 0; r = 0; } }

  bool lifted() const { return on && _lifted; }
  // 04.12. (log_086): carried to the start -> latched; Start / Resume did nothing for 33 s. The sketch calls this while a
  // mission runs: the rover standing level and still (as for the card's Clear) = it was put down -> clear.
  bool clearIfDown() {
    if (!_lifted || !_canClear()) return false;
    _lifted = false; _vUp = 0; _hUp = 0; _vMax = 0; _rise = false;
    Serial.println("[lift] cleared: mission running, rover level and still");
    return true;
  }
  uint16_t wifiLifts() const { return _wifiN; }   // 01.12.: counts lifts (> wifiLiftM) and stops -> Wi-Fi on
  const char* why() const { return _why; }

private:
  bool _canClear() const { return _level && _stillOk; }

  volatile bool _lifted = false, _reqClear = false;
  bool _imu = false, _level = false, _stillOk = false;
  const char* _why = "-";
  uint32_t _lastMs = 0, _liftMs = 0, _stillSince = 0, _riseMs = 0;
  bool _rise = false, _wifiDone = false;
  bool _refOk = false, _tiltWoke = false;   // 10.12.
  float _refRoll = 0, _refPitch = 0;        // 10.12.
  uint16_t _count = 0, _wifiN = 0;
  float _aUp = 0, _vUp = 0, _hUp = 0, _vMax = 0, _vRise = 0, _aF = 0, _r2 = 0;
  volatile float _hMaxOut = 0;
};
