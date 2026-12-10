#pragma once
// SnowMode - SNOW MODE switch (10.12.2026). On: the LiDAR localiser matches the live scan against the SNOW wall maps
// (LocalPathSnow.h: taught walls + the snow piles of the snow drive Snow_log_merged), so the taught path and the leg
// ends keep their lock between the snow piles. Off: the taught maps as before.
// Only the MATCH (LocalLocalizer::scoreAt) uses the snow maps. The obstacle checks (newAhead / unknown points ahead)
// keep the taught maps, so a snow pile on the path is still seen as an obstacle and the safety stops are unchanged.
// 10.12. (log_101): the snow maps hold ONLY new objects (snow cells > 0.6 m from every taught wall, weight <= 12/15).
// The first version also held shifted copies of the walls: on leg 2 the match locked 0.8 m (median) off the taught
// walls = the rover steered too far right. Re-checked on log_101 leg 2: offset to the taught-wall pose 0.12 m median.
// SNOW PATH (second switch, only with snow mode on): legs 1, 3, 4, 5 and 6 follow the path of the snow drive instead of
// the taught path (leg 2 and the IMU curve legs 7-8 keep theirs; leg 2: the snow drive did not pass its origin).
// Snow paths vs taught: leg 1 0.56 m mean off (max 0.93), leg 3 0.14, leg 4 0.14, leg 5 0.87 (max 1.76), leg 6 0.21 m.
// Web: a "Driving mode" drop-down in the Mission (full auto) card and in the Countdown card (Normal / Snow / Snow +
// snow drive path) -> /snow?mode=0|1|2, data /snow.json. (/snow?on= and /snow?path= still work.) Kept across restarts (Preferences "snow"),
// but Erase All Flash clears it (default OFF).
#include <Arduino.h>
#include <ESPAsyncWebServer.h>
#include <Preferences.h>

namespace SnowMode {
inline volatile bool& on() { static volatile bool m = false; return m; }     // snow wall maps for the LiDAR match
inline volatile bool& path() { static volatile bool m = false; return m; }   // snow drive path on legs 1, 3-6 (needs on())
inline volatile bool& pathLeg() { static volatile bool m = false; return m; }   // path() latched at each leg start (no switch mid-leg)

static const char kSnowJs[] PROGMEM = R"rawjs((function(){
const $=id=>document.getElementById(id);
const card=document.createElement('div');card.className='card';
card.innerHTML="<div class='sectionTitle'>Snow mode</div>"
 +"<div id='snState' style='font-weight:bold;padding:6px;border-radius:6px'>-</div>"
 +"<div style='display:flex;gap:8px;margin-top:8px'><button class='btn' id='snOn' style='flex:1'>Snow mode ON</button>"
 +"<button class='btn' id='snOff' style='flex:1'>Snow mode OFF</button></div>"
 +"<label style='display:block;margin-top:8px'><input type='checkbox' id='snPath'> follow the SNOW DRIVE path (legs 1, 3-6)</label>"
 +"<div class='k'>ON: the LiDAR localiser uses the snow drive maps (walls + snow piles). Obstacle stops are unchanged.</div>";
document.body.appendChild(card);
function show(j){const s=$('snState');s.textContent=j.on?('SNOW MODE ON - snow wall maps'+(j.path?' + snow drive path':'')):'snow mode off - taught wall maps';$('snPath').checked=!!j.path;$('snPath').disabled=!j.on;
 s.style.background=j.on?'#dbeafe':'#f3f4f6';}
function poll(){fetch('/snow.json').then(r=>r.json()).then(show).catch(()=>{});}
$('snOn').onclick=()=>fetch('/snow?on=1').then(poll);
$('snOff').onclick=()=>fetch('/snow?on=0').then(poll);
$('snPath').onchange=e=>fetch('/snow?path='+(e.target.checked?1:0)).then(poll);
poll();setInterval(poll,3000);
})();)rawjs";

inline void save() { Preferences p; if (p.begin("snow", false)) { p.putBool("on", on()); p.putBool("path", path()); p.end(); } }
inline const char* json() { return on() ? (path() ? "{\"on\":true,\"path\":true}" : "{\"on\":true,\"path\":false}") : "{\"on\":false,\"path\":false}"; }

inline void begin(AsyncWebServer* server) {
  { Preferences p; if (p.begin("snow", true)) { on() = p.getBool("on", false); path() = on() && p.getBool("path", false); p.end(); } }
  Serial.printf("[snow] snow mode %s%s\n", on() ? "ON (snow wall maps)" : "off", path() ? " + snow drive path" : "");
  if (!server) return;
  server->on("/snow.js", HTTP_GET, [](AsyncWebServerRequest* req) { req->send(200, "application/javascript", kSnowJs); });
  server->on("/snow.json", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "application/json", json());
  });
  server->on("/snow", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (req->hasParam("on")) {
      const bool v = req->getParam("on")->value().toInt() != 0;
      on() = v; if (!v) path() = false;
      Serial.printf("[snow] snow mode %s (page)\n", v ? "ON" : "off");
    }
    if (req->hasParam("mode")) {                // 10.12.: drop-down in the Mission / Countdown cards: 0 normal, 1 snow, 2 snow + path
      const int m = req->getParam("mode")->value().toInt();
      on() = m >= 1; path() = m >= 2;
      Serial.printf("[snow] driving mode %s (page)\n", m >= 2 ? "SNOW + snow drive path" : (m == 1 ? "SNOW" : "normal"));
    }
    if (req->hasParam("path")) {
      path() = on() && req->getParam("path")->value().toInt() != 0;
      Serial.printf("[snow] snow drive path %s (page)\n", path() ? "ON" : "off");
    }
    save();
    req->send(200, "application/json", json());
  });
}
}  // namespace SnowMode
