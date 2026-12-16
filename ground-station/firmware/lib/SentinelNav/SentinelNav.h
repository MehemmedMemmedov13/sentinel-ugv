// =============================================================================
//  SentinelNav: GPS + compass for the Sentinel ESP32-S3  --  UNTESTED ON HARDWARE
// =============================================================================
//  NavProvider: begin(), update() (non-blocking, call from the control loop),
//  sample(), present(), simulated().
//    RealNav  GY-NEO6MV2 on UART2 via TinyGPSPlus + GY-271 compass on I2C
//    SimNav   built only with -DNAV_SIM (Wokwi); a simplified copy of
//             sentinel_command/sim/nav_model.py; ALWAYS reports simulated()
//  The real firmware never falls back to simulation silently: a missing module
//  means gpsPresent / compassPresent = false, not fake data.
//
//  Telemetry helpers navFlags() / navFaultBits() match protocol.py
//  (nav_flags is the single source of truth for the GPS/compass fault bits).
// =============================================================================
#pragma once
#include <Arduino.h>
#include <TinyGPSPlus.h>
#include <Wire.h>

#include "Compass.h"
#include "ReturnHome.h"
#include "Ubx.h"
#include "nav_config.h"

struct NavSample {
  bool fixValid = false;
  double lat = 0, lon = 0;
  uint8_t fixQuality = 0;      // 0 none, 1 GPS, 2 DGPS
  uint8_t sats = 0;
  float hdop = -1;             // < 0 = unknown
  uint32_t fixMs = 0;          // millis() of the newest GPS epoch
  bool hasFixTime = false;
  bool headingValid = false;
  float headingDeg = 0;        // true heading
  bool gpsPresent = false;
  bool compassPresent = false;
  bool compassCalibrated = false;
  bool simulated = false;
};

// ICD nav_flags bits (PROPOSED, see proposals/ICD-groundstation-nav.md)
constexpr uint8_t NAV_GPS_PRESENT = 1 << 0;
constexpr uint8_t NAV_COMPASS_PRESENT = 1 << 1;
constexpr uint8_t NAV_COMPASS_CALIBRATED = 1 << 2;
constexpr uint8_t NAV_SIMULATED = 1 << 3;
constexpr uint8_t NAV_HOME_SET = 1 << 4;
constexpr uint16_t FAULT_GPS_MISSING = 1 << 10;
constexpr uint16_t FAULT_COMPASS_MISSING = 1 << 11;
constexpr uint16_t HEADING_INVALID = 0xFFFF;

uint8_t navFlags(const NavSample& s, bool homeSet);
uint16_t navFaultBits(uint8_t flags);                          // same as protocol.nav_fault_bits()
uint16_t headingCdeg(const NavSample& s);                       // 0xFFFF when invalid
uint8_t hdopX10(const NavSample& s);                           // 255 when unknown

class NavProvider {
 public:
  virtual ~NavProvider() = default;
  virtual bool begin() = 0;
  virtual void update() = 0;                                   // non-blocking
  virtual const NavSample& sample() const = 0;
  virtual bool present() const = 0;                            // GPS or compass found
  virtual bool simulated() const = 0;
};

class RealNav : public NavProvider {
 public:
  explicit RealNav(HardwareSerial& gpsPort = Serial2, TwoWire& wire = Wire) : port_(gpsPort), wire_(wire) {}
  bool begin() override;
  void update() override;
  const NavSample& sample() const override { return s_; }
  bool present() const override { return s_.gpsPresent || s_.compassPresent; }
  bool simulated() const override { return false; }
  Compass& compass() { return compass_; }
  TinyGPSPlus& gps() { return gps_; }

 private:
  HardwareSerial& port_;
  TwoWire& wire_;
  TinyGPSPlus gps_;
  Compass compass_;
  NavSample s_;
  uint32_t lastChars_ = 0;
  uint32_t lastCharsMs_ = 0;
  uint32_t lastHeadingMs_ = 0;
};

#ifdef NAV_SIM
// Wokwi only. Drives in a 12 m circle around a fixed home with GPS-like noise.
class SimNav : public NavProvider {
 public:
  bool begin() override;
  void update() override;
  const NavSample& sample() const override { return s_; }
  bool present() const override { return true; }
  bool simulated() const override { return true; }

 private:
  NavSample s_;
  uint32_t lastFixMs_ = 0;
  float gmE_ = 0, gmN_ = 0;
};
#endif
