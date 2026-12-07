// =============================================================================================
//  cas_box_mission v20 (2026-11-29, A8 integration: Block I pole any side without distance gates (A1_POLE/a1Pole), H wall reverse park without H pole (v20HPark), IMU/LiDAR safety guards (sg, stip; us45 off), 3 taps in 1.5 s + tap spike log v7 (TAP_WINDOW_MS), start search 6 m (SO_WALL6) + v17A turn fix (V17A_FIX), T3 long pieces (T3_LONG, T3_FWD 1.5), D1 RoverLink + minimal page (CAS_FULL_DASH 0); avoidance unchanged from v19). Was v19 (2026-11-29: no ask at pole, pole avoidance, K glass detector, park, 3-tap start). Was v18 (2026-11-29: start after Finish, box pitch sign, pole while driving, sweep route to K wall, park at H). Was v17 (2026-11-28: box 10, I->K->H landmark route + park at H, T1/start fixes, turn fixes). Was v16 (2026-11-19: smooth car-like turn - all wheels drive, long forward arc, real reverse, 0.6 s standstill, longest-wall start; was v15: 2026-11-19: ONE version, car-like turns only, start-area escape, I->K->H; built from v14.3: 2026-11-19: gentle turn, ultrasound + corner guard, gzip page; 2026-11-18: v13 + Ghanshyam v12.4-v12.7 + v14 turns; NOT flashed, NOT tested). Was: v13 (2026-11-16, built on the user's v12.3) - AUTONOMOUS mission B -> right turn -> open sea -> leg 3 -> T3 -> leg 4 to the KARL glass (Block I), then a
//  prompt to drive MANUALLY to H with the log still recording (2026-11-10). Box ESP32 ("ESP32 Dev Module", partition Default). NO camera.
// =============================================================================================
//  Phone: Wi-Fi CAS-Box-<NN> / CASbox<NN> -> http://192.168.<10+NN>.1  (box 10: CAS-Box-10 / CASbox10 -> 192.168.20.1)
//  Kept from the tested programs: gentle ramps for every command (GentleDrive), pivots only at 0.50,
//  steady 10 Hz rover link with 3 decimals, ultrasonic pings 50 ms apart, checked IMU reads, measured
// [Kethan] trim + Kethan's heading hold + failsafe (DriveStraight). Turns: per-wheel ramps (GentleDrive turn mode).
//  Stop rules of the starter program kept: page heartbeat, RoverLink deadman 0.5 s, rover's own 3 s stop.
//  The rover firmware is not changed and nothing is written to the rover.
// =============================================================================================
#include "BuildConfig.h"     // [v23.1] FIRST: build switches shared by every file (reboot-loop fix)
#include "WebHMI.h"
#include "RoverLink.h"
#include "Sensors.h"
#include "DisplayManager.h"
#include "GentleDrive.h"
#include "RoverCal.h"   // [v25] self-calibration
#include "MissionLog.h"
#include "RouteMission.h"
#if CAS_FULL_DASH
#include "MissionPageGz.h"   // [v14.3] memory: gzip of MissionPage.h (tools/gz_page.py)
#else
#include "MissionPageMinGz.h"   // [v20_A12] minimal page (default), gzip of MissionPageMin.h
#endif
#include "StartTimer.h"
#include "TapStart.h"      // [v19_T] three-tap start
static float lastCmdL = 0, lastCmdR = 0;
#include <esp_wifi.h>
#include <esp_system.h>

const int BOX_ID = BOX_NO;   // set in RoverTrim.h
#define WIFI_TX_START WIFI_POWER_8_5dBm
#define WIFI_TX_RUN WIFI_POWER_15dBm
const float MAX_SPEED = 0.30f;
const uint32_t PAD_TIMEOUT_MS = 400;
// 07.11. (campus run + log_027, two days, two drivers): the LiDAR sits 7 deg rotated in the box. With 90 every wall
// looked 7 deg turned -> "parallel" was 7 deg off (wall distance grew 1.55 -> 2.23 m on leg 1; the team's "crab -7.6").
// Rotating the bearings by 7 deg makes the apparent sideways slide 0.1 deg on both days. 90 - 7 = 83.
const int LIDAR_OFFSET_DEG = 83;

WebHMI hmi;
RoverLink rover;
Sensors sensors;
DisplayManager disp;
GentleDrive gentle;
RoverCal rcal;            // [v25]
MissionLog mlog;
RouteMission mission;
StartTimer tmr;                                   // [Ghanshyam] v12.5: scheduled mission start
bool oledReady = false;
char boxSsid[16], boxPassword[16];

static const char* resetText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power on";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_PANIC: return "CRASH";
    case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "WATCHDOG";
    case ESP_RST_SW: return "software";
    case ESP_RST_EXT: return "reset button";
    default: return "other";
  }
}

void updateOled() {
  static uint32_t lastTry = 0;
  if (!oledReady) {
    if (millis() - lastTry < 5000) return;
    lastTry = millis();
    if (!i2cPresent(0x3C)) return;
    oledReady = disp.begin();
  }
  char tS[24], tB[12];                              // [Ghanshyam] v12.5: countdown screen, alternating with the normal one
  if (tmr.screen(tS, sizeof(tS), tB, sizeof(tB))) { disp.showBig(tS, tB); return; }
  String r = rover.connected() ? "Rover " + String(rover.voltage(), 1) + "V" : "Rover: search";
  disp.show(boxSsid, WiFi.softAPIP().toString().c_str(), r.c_str());
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.printf("[boot] cas_box_mission, reset: %s\n", resetText());
  snprintf(boxSsid, sizeof(boxSsid), "CAS-Box-%02d", BOX_ID);
  snprintf(boxPassword, sizeof(boxPassword), "CASbox%02d", BOX_ID);
  const uint8_t channel = (BOX_ID % 2) ? 1 : 11;
  hmi.setTitle(String("CAS Box ") + BOX_ID + " - mission v25");
  hmi.enableDrivePad(MAX_SPEED);                 // limits /drive (manual buttons)
#if CAS_FULL_DASH
  hmi.setCustomPageGz(kMissionPageGz, kMissionPageGzLen);
#else
  hmi.setCustomPageGz(kMissionPageMinGz, kMissionPageMinGzLen);   // [v20_A12]
#endif
  WiFi.mode(WIFI_AP);
  WiFi.setTxPower(WIFI_TX_START);
  hmi.begin(boxSsid, boxPassword, IPAddress(192, 168, 10 + BOX_ID, 1), channel);
  wifi_config_t apCfg;
  if (esp_wifi_get_config(WIFI_IF_AP, &apCfg) == ESP_OK) { apCfg.ap.dtim_period = 1; esp_wifi_set_config(WIFI_IF_AP, &apCfg); }
  WiFi.setTxPower(WIFI_TX_RUN);
  mlog.begin(hmi.server());
  mission.begin(hmi.server(), &mlog);
  rcal.begin(); if (rcal.valid()) mission.applyCal(rcal.rec().trim, rcal.rec().crab);   // [v25] stored values, else compile defaults
  hmi.server()->on("/cal", HTTP_GET, [](AsyncWebServerRequest* q) {           // [v25] show / reset (= recalibrate on the next leg 1)
    if (q->hasParam("reset")) rcal.reset();
    q->send(200, "application/json", rcal.json()); });
  tmr.begin(hmi.server());   // [v25] timer start on the default page too (GPS clock -> Europe time)
  Serial.println("[boot] web ready, starting sensors (LiDAR motor) in 0.5 s");
  delay(500);
  sensors.begin(LIDAR_OFFSET_DEG);   // also starts I2C (Wire.begin(21, 22))
  if (i2cPresent(0x3C)) oledReady = disp.begin();   // [v23.1] OLED on right at boot (was: first loop pass only)
  Serial.printf("[boot] OLED %s\n", oledReady ? "ok" : "not found at 0x3C (check SDA 21 / SCL 22 / power)");
  if (oledReady) disp.show(boxSsid, "booting ...", "");
  rover.begin(100);
  Serial.println("[boot] setup done");
}

void loop() {
  const uint32_t t0 = micros();
  hmi.tick();
  sensors.update();
  { static uint8_t calLeg = 0; const uint8_t lg = mission.leg();                 // [v25] leg 1 -> 2 (Open Sea entry): store calibration
    if (calLeg == 1 && lg == 2) rcal.leg1End(mission.calTrimTotal(), mission.calLearned(), mission.calCrab(), mission.calCrabN(), mission.calDriveS(), mission.calPitch0());
    calLeg = lg; }

  float padL, padR; uint32_t age;
  hmi.getDrive(padL, padR, age);
  if (age > PAD_TIMEOUT_MS) padL = padR = 0;
  const bool padActive = padL != 0 || padR != 0;

  {                                                 // [Ghanshyam] v12.5: start timer (clock from the GPS); true once = start the mission now
    uint32_t gpsEpoch = 0, gpsAge = 0;
    const bool gpsOk = sensors.gpsUtc(gpsEpoch, gpsAge);
    tmr.setSats(sensors.gpsSats());
    if (tmr.update(gpsOk, gpsEpoch, gpsAge, !mission.active() && !mission.orienting(), rover.connected(), sensors.imuOk() && sensors.lidarOk())) mission.startRequest();
  }
  {                                                 // [v19_T] three-tap start (TapStart.h): knocks on the lid -> 3 s -> START
    static TapStart tap; static uint32_t seq = 0, moveMs = 0;
    const uint32_t ms = millis(), sq = sensors.imuSeq();
    if (lastCmdL != 0 || lastCmdR != 0 || padActive || moveMs == 0) moveMs = ms ? ms : 1;
    const bool ok = !mission.active() && !mission.orienting() && !tmr.armed() && sensors.imuOk() && ms - moveMs >= 1000;
    const bool cancel = mission.tapCancel; mission.tapCancel = false;
    tap.thrG = mission.tapG; mission.tapThr = tap.threshold();
    if (tap.update(ms, sq != seq, sensors.imuAccMag(), ok, cancel)) mission.tapStartRequest();
    if (tap.spikeDone() && (ok || tap.phase() == TapStart::COUNT)) { mlog.spike(tap.spikeMs(), tap.spikePeak(), tap.spikeWidthMs()); mission.tapPk = tap.spikePeak(); }   // [v20_A11] tap spike log (standing only)
    seq = sq; mission.tapPh = tap.phase(); mission.tapN = tap.taps(); mission.tapLeft = tap.leftS(ms);
  }
  sensors.setLidarNearMinInten((uint8_t)mission.nearMinInten);   // v8: LiDAR near-point intensity filter (0 = off)
  float l = 0, r = 0; bool emergency = false, wheels = false;
  mission.update(sensors, rover, padL, padR, padActive, l, r, emergency, wheels);
  const float cmdL = l, cmdR = r;
#if V17A_FIX
  gentle.turnCtx = mission.gdTurn();             // [v20 A8] v17A fast rises only in turns / manoeuvres
#endif
  gentle.wheelFloor = mission.wheelFloorNow();   // [v23.3] v20 drive until the Block I pole is detected, v23 after it
  gentle.apply(l, r, emergency, wheels);         // every command ramped (gearbox rule); turns: per wheel
  rover.setDrive(l, r);
  lastCmdL = l; lastCmdR = r;   // [v19_T] tap start: wheel commands (after the ramps) 0 for >= 1 s
  static uint32_t lastUs = 0;
  const float dt = lastUs ? (micros() - lastUs) / 1e6f : 0; lastUs = micros();
  mission.noteOutput(l, r, dt);

  static float loopMaxMs = 0;
  MissionLog::Sample smp;
  mission.fillLog(smp, sensors, rover);
  smp.cmdL = cmdL; smp.cmdR = cmdR; smp.outL = l; smp.outR = r; smp.loopMaxMs = loopMaxMs;
  mlog.update(sensors, smp);

  const uint32_t now = millis();
  static uint32_t lastOled = 0, lastRep = 0, lastWin = 0;
  if (now - lastOled >= (tmr.armed() ? 250u : 1000u)) { lastOled = now; updateOled(); }
  loopMaxMs = fmaxf(loopMaxMs * 0.999f, (micros() - t0) / 1000.0f);
  if (now - lastRep >= 10000) {
    lastRep = now;
    Serial.printf("[sys] heap %u kB (min %u), rover %s %.2f V, loop max %.1f ms\n",
                  (unsigned)(ESP.getFreeHeap() / 1024), (unsigned)(ESP.getMinFreeHeap() / 1024), rover.connected() ? "ok" : "searching",
                  rover.voltage(), loopMaxMs);
  }
  (void)lastWin;
  delay(2);
}
