#pragma once
// MotionUi - shows the rover's ACCELERATION on the web page (add-on, 30.11.2026). Display only: it never
// changes a wheel command, so it cannot change how the rover drives.
//
// What it uses (BNO055, read by ImuManager with every sample - 01.12.: no own I2C read):
//   0x28..0x2D linear acceleration (gravity removed), 0x2E..0x33 gravity vector, 100 LSB = 1 m/s^2,
//   both in the sensor frame. Split into parts that do not depend on how the chip is mounted:
//       up / down    aUp  = (lin . grav) / |grav|              + = accelerating upwards
//       horizontal   aHor = sqrt(|lin|^2 - aUp^2)              speeding up, braking, turning, bumps
//       total        |lin|
//   plus the peak of |lin| and the vibration level (RMS of |lin| over ~1 s) since the last page update.
//   Updated 50 times per second.
//
// Hook lines (marked "MotionUi"):
//   cas_box_v3_box_10.ino:  #include "MotionUi.h"   +   MotionUi motionUi;
//                           setup(): motionUi.begin(hmi.server());
//                           loop():  motionUi.update(sensors);   right after sensors.update()
//   Mission.cpp (page loader, next to /cal.js):  load '/motion.js'
// Web card "Acceleration (IMU)": /motion.js, data /motion.json
#include <Arduino.h>
#include <ESPAsyncWebServer.h>
#include "Sensors.h"

static const char kMotionJs[] PROGMEM = R"rawjs((function(){
const $=id=>document.getElementById(id);
const card=document.createElement('div');card.className='card';
card.innerHTML="<div class='sectionTitle'>Acceleration (IMU)</div>"
 +"<table class='table' id='mvTab'></table>"
 +"<canvas id='mvCv' width='320' height='110' style='width:100%;max-width:480px;background:#f3f4f6;border-radius:6px'></canvas>"
 +"<div class='k'>last 12 s, m/s&sup2;: <span style='color:#2563eb'>up/down</span>, <span style='color:#16a34a'>horizontal</span>, <span style='color:#9333ea'>peak</span></div>";
const host=document.querySelector('.wrap')||document.body;host.appendChild(card);
const H=[];
function draw(){const c=$('mvCv'),g=c.getContext('2d'),w=c.width,h=c.height,m=h/2,sc=m/5;g.clearRect(0,0,w,h);
 g.strokeStyle='#d1d5db';[-4,-2,0,2,4].forEach(v=>{g.beginPath();g.moveTo(0,m-v*sc);g.lineTo(w,m-v*sc);g.stroke();});
 [['u','#2563eb'],['o','#16a34a'],['p','#9333ea']].forEach(([k,col])=>{g.strokeStyle=col;g.beginPath();
  H.forEach((q,i)=>{const x=i*w/60,y=m-Math.max(-5,Math.min(5,q[k]))*sc;i?g.lineTo(x,y):g.moveTo(x,y);});g.stroke();});}
async function st(){try{const j=await (await fetch('/motion.json',{cache:'no-store'})).json();
 if(!j.imu){$('mvTab').innerHTML="<tr><td>IMU: no data</td></tr>";return;}
 const f=v=>"<b>"+v.toFixed(2)+"</b> m/s&sup2;";
 $('mvTab').innerHTML="<tr><td class='k'>up / down</td><td>"+f(j.up)+"</td><td class='k'>horizontal</td><td>"+f(j.hor)+"</td></tr>"
  +"<tr><td class='k'>total</td><td>"+f(j.tot)+"</td><td class='k'>peak (0.2 s)</td><td>"+f(j.peak)+"</td></tr>"
  +"<tr><td class='k'>vibration (RMS)</td><td>"+f(j.rms)+"</td><td class='k'>highest since start</td><td>"+f(j.max)+"</td></tr>";
 H.push({u:j.up,o:j.hor,p:j.peak});if(H.length>60)H.shift();draw();
}catch(e){}}
setInterval(()=>{if(!document.hidden)st();},200);st();
})();)rawjs";

class MotionUi {
public:
  void begin(AsyncWebServer* server) {
    if (!server) return;
    server->on("/motion.js", HTTP_GET, [](AsyncWebServerRequest* req) {
      req->send(200, "application/javascript", kMotionJs);
    });
    server->on("/motion.json", HTTP_GET, [this](AsyncWebServerRequest* req) {
      char b[200];
      snprintf(b, sizeof(b), "{\"imu\":%s,\"up\":%.2f,\"hor\":%.2f,\"tot\":%.2f,\"peak\":%.2f,\"rms\":%.2f,\"max\":%.2f}",
               _ok ? "true" : "false", _up, _hor, _tot, _peak, sqrtf(_r2), _max);
      _peak = 0;   // peak since the last page update
      req->send(200, "application/json", b);
    });
  }

  // every loop pass, after sensors.update()
  void update(const Sensors& s) {
    const uint32_t now = millis();
    if (now - _lastMs < 20) return;   // 50 Hz
    _lastMs = now;
    float lx, ly, lz, gx, gy, gz;
    _ok = s.imuOk() && s.imu().linGrav(lx, ly, lz, gx, gy, gz);
    if (!_ok) return;
    const float g = sqrtf(gx * gx + gy * gy + gz * gz);
    if (g < 7.0f || g > 12.5f) return;   // not a sane gravity vector
    _tot = sqrtf(lx * lx + ly * ly + lz * lz);
    _up = (lx * gx + ly * gy + lz * gz) / g;
    _hor = sqrtf(fmaxf(0.0f, _tot * _tot - _up * _up));
    _r2 = 0.98f * _r2 + 0.02f * _tot * _tot;   // ~1 s
    if (_tot > _peak) _peak = _tot;
    if (_tot > _max) _max = _tot;
  }

  float up() const { return _up; }
  float horizontal() const { return _hor; }

private:
  bool _ok = false;
  uint32_t _lastMs = 0;
  float _up = 0, _hor = 0, _tot = 0, _r2 = 0, _max = 0;
  volatile float _peak = 0;
};
