// SentinelNav  --  UNTESTED ON HARDWARE
#include "SentinelNav.h"

#include <math.h>

uint8_t navFlags(const NavSample& s, bool homeSet) {
  uint8_t f = 0;
  if (s.gpsPresent) f |= NAV_GPS_PRESENT;
  if (s.compassPresent) f |= NAV_COMPASS_PRESENT;
  if (s.compassCalibrated) f |= NAV_COMPASS_CALIBRATED;
  if (s.simulated) f |= NAV_SIMULATED;
  if (homeSet) f |= NAV_HOME_SET;
  return f;
}

uint16_t navFaultBits(uint8_t flags) {
  uint16_t bits = 0;
  if (!(flags & NAV_GPS_PRESENT)) bits |= FAULT_GPS_MISSING;
  if (!(flags & NAV_COMPASS_PRESENT)) bits |= FAULT_COMPASS_MISSING;
  return bits;
}

uint16_t headingCdeg(const NavSample& s) {
  if (!s.headingValid) return HEADING_INVALID;
  long c = lroundf(s.headingDeg * 100.0f) % 36000;
  return static_cast<uint16_t>(c < 0 ? c + 36000 : c);
}

uint8_t hdopX10(const NavSample& s) {
  if (s.hdop < 0) return 255;
  const long v = lroundf(s.hdop * 10.0f);
  return static_cast<uint8_t>(v > 254 ? 254 : v);
}

// ---- RealNav -------------------------------------------------------------------------
bool RealNav::begin() {
  port_.begin(NAV_GPS_BAUD, SERIAL_8N1, NAV_GPS_RX_PIN, NAV_GPS_TX_PIN);
  delay(50);
  ubx::configureNeo6m(port_, NAV_GPS_RATE_HZ);         // NEO-6M forgets settings: re-send every boot
  wire_.begin(NAV_I2C_SDA_PIN, NAV_I2C_SCL_PIN, NAV_I2C_HZ);
  compass_.begin(wire_);
  s_ = NavSample();
  s_.compassPresent = compass_.present();
  s_.compassCalibrated = compass_.calibrated();
  return true;
}

void RealNav::update() {
  const uint32_t now = millis();
  while (port_.available()) gps_.encode(static_cast<char>(port_.read()));
  if (gps_.charsProcessed() != lastChars_) {
    lastChars_ = gps_.charsProcessed();
    lastCharsMs_ = now;
  }
  s_.gpsPresent = lastCharsMs_ != 0 && now - lastCharsMs_ < NAV_GPS_PRESENT_MS;
  if (gps_.location.isUpdated() || gps_.satellites.isUpdated()) {
    s_.hasFixTime = true;
    s_.fixMs = now;
  }
  s_.fixValid = s_.gpsPresent && gps_.location.isValid() && gps_.location.age() < NAV_FIX_MAX_AGE_MS;
  if (s_.fixValid) {
    s_.lat = gps_.location.lat();
    s_.lon = gps_.location.lng();
    s_.fixQuality = 1;
  } else {
    s_.fixQuality = 0;
  }
  s_.sats = gps_.satellites.isValid() ? static_cast<uint8_t>(gps_.satellites.value()) : 0;
  s_.hdop = gps_.hdop.isValid() ? static_cast<float>(gps_.hdop.hdop()) : -1.0f;

  if (now - lastHeadingMs_ >= 1000 / NAV_HEADING_HZ) {
    lastHeadingMs_ = now;
    float h;
    s_.compassPresent = compass_.present();
    s_.compassCalibrated = compass_.calibrated();
    s_.headingValid = s_.compassPresent && compass_.headingDeg(h);
    if (s_.headingValid) s_.headingDeg = h;
  }
  s_.simulated = false;                                 // never, on real hardware
}

// ---- SimNav (Wokwi only) ---------------------------------------------------------------
#ifdef NAV_SIM
namespace {
constexpr double SIM_HOME_LAT = 40.3777;               // settings.SIM_HOME
constexpr double SIM_HOME_LON = 49.8920;
constexpr float SIM_RADIUS_M = 12.0f;
constexpr float SIM_SPEED_MPS = 0.45f;
constexpr float SIM_SIGMA_M = 2.5f / 1.1774f;          // CEP 2.5 m
constexpr float SIM_TAU_S = 60.0f;

float gauss() {                                         // Box-Muller
  float u1 = (random(1, 10000) / 10000.0f), u2 = (random(0, 10000) / 10000.0f);
  return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * static_cast<float>(M_PI) * u2);
}
}  // namespace

bool SimNav::begin() {
  s_ = NavSample();
  s_.gpsPresent = s_.compassPresent = s_.compassCalibrated = true;
  s_.simulated = true;
  gmE_ = gauss() * SIM_SIGMA_M;
  gmN_ = gauss() * SIM_SIGMA_M;
  return true;
}

void SimNav::update() {
  const uint32_t now = millis();
  const float t = now / 1000.0f;
  const float w = SIM_SPEED_MPS / SIM_RADIUS_M;          // rad/s around the circle (CCW)
  const float e = SIM_RADIUS_M * cosf(w * t), n = SIM_RADIUS_M * sinf(w * t);
  float heading = fmodf(90.0f - (w * t * 180.0f / static_cast<float>(M_PI) + 90.0f), 360.0f);
  if (heading < 0) heading += 360.0f;
  s_.headingValid = true;
  s_.headingDeg = fmodf(heading + 3.0f + gauss(), 360.0f);   // bias 3 deg + noise 1 deg
  if (now - lastFixMs_ >= 1000) {                      // 1 Hz fixes
    const float dt = lastFixMs_ ? (now - lastFixMs_) / 1000.0f : 1.0f;
    lastFixMs_ = now;
    const float a = expf(-dt / SIM_TAU_S), k = SIM_SIGMA_M * sqrtf(1 - a * a);
    gmE_ = gmE_ * a + k * gauss();
    gmN_ = gmN_ * a + k * gauss();
    const double me = e + gmE_ + 0.3f * gauss(), mn = n + gmN_ + 0.3f * gauss();
    s_.lat = SIM_HOME_LAT + (mn / 6371008.8) * 180.0 / M_PI;
    s_.lon = SIM_HOME_LON + (me / (6371008.8 * cos(SIM_HOME_LAT * M_PI / 180.0))) * 180.0 / M_PI;
    s_.fixValid = true;
    s_.fixQuality = 1;
    s_.sats = 8;
    s_.hdop = 1.2f;
    s_.hasFixTime = true;
    s_.fixMs = now;
  }
  s_.simulated = true;                                  // always: the app shows SIMULATED NAV
}
#endif
