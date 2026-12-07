#include "GpsManager.h"

static const int kRxPin = 16;  // ESP32 RX2 <- GPS TX
static const int kTxPin = 17;  // ESP32 TX2 -> GPS RX
static const uint32_t kBaud = 9600;
static const uint32_t kMaxFixAgeMs = 3000;

void GpsManager::begin() { Serial2.begin(kBaud, SERIAL_8N1, kRxPin, kTxPin); }

void GpsManager::poll() {
  while (Serial2.available()) _gps.encode(Serial2.read());
}

bool GpsManager::hasFix() { return _gps.location.isValid() && _gps.location.age() < kMaxFixAgeMs; }
double GpsManager::latDeg() { return _gps.location.lat(); }
double GpsManager::lonDeg() { return _gps.location.lng(); }
int GpsManager::satellites() { return _gps.satellites.isValid() ? (int)_gps.satellites.value() : 0; }
float GpsManager::hdop() { return _gps.hdop.isValid() ? (float)_gps.hdop.hdop() : 0.0f; }
uint32_t GpsManager::charsReceived() { return _gps.charsProcessed(); }

// [Ghanshyam] v12.5: date + time -> seconds since 1970-01-01 (days-from-civil calendar formula, valid for every Gregorian date)
bool GpsManager::utc(uint32_t& epoch, uint32_t& ageMs) {
  if (!_gps.date.isValid() || !_gps.time.isValid() || _gps.date.year() < 2025 || _gps.time.age() > 2000) return false;
  // [v25] NEO-6M datasheet / u-blox protocol: before a fix the time comes from the module's RTC (can be wrong), and until the
  // almanac's UTC parameters arrive (up to 12.5 min after a cold start) the GPS-UTC leap seconds may be off by a few seconds.
  // Use the GPS time only with a position fix; without one the start timer falls back to the phone's clock.
  if (!_gps.location.isValid() || _gps.location.age() > 3000) return false;
  int y = _gps.date.year();
  const int m = _gps.date.month(), d = _gps.date.day();
  if (m <= 2) y--;
  const uint32_t era = y / 400, yoe = y - era * 400;
  const uint32_t doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
  const uint32_t days = era * 146097UL + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719468UL;
  epoch = days * 86400UL + _gps.time.hour() * 3600UL + _gps.time.minute() * 60UL + _gps.time.second();
  ageMs = _gps.time.age();
  return true;
}
