// =============================================================================
//  GY-271 compass driver  --  UNTESTED ON HARDWARE
// =============================================================================
//  Autodetect at boot:
//    ACK at 0x0D                      -> QMC5883L
//    ACK at 0x1E and ID bytes "H43"   -> HMC5883L
//    ACK at 0x2C                      -> probably QMC5883P (newer GY-271 clones):
//                                        reported as "unsupported compass at 0x2C",
//                                        compass_present = false, registers NOT guessed
//    nothing                          -> compass_present = false
//  Calibration: hard-iron offsets (max+min)/2 and a simple per-axis scale,
//  stored in NVS (Preferences, namespace "nav").
//  No tilt compensation (no IMU): heading drifts when the robot is on a slope.
// =============================================================================
#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>

class Compass {
 public:
  enum Chip : uint8_t { NONE = 0, QMC5883L, HMC5883L, UNSUPPORTED };

  bool begin(TwoWire& wire);                 // autodetect + configure; false if nothing usable
  Chip chip() const { return chip_; }
  const char* chipTag() const;               // "QMC" | "HMC" | "NONE" (for $PSNHDG)
  const char* description() const;          // e.g. "QMC5883L at 0x0D"
  bool present() const { return chip_ == QMC5883L || chip_ == HMC5883L; }

  bool readRaw(int16_t raw[3]);              // counts, sensor axes X Y Z
  bool read(float mag[3]);                   // calibrated, sensor axes
  bool headingDeg(float& out);               // true heading (axis map + declination), [0, 360)

  // calibration (bench console: c / s / r)
  void startCalibration();
  void stopCalibration();
  bool calibrating() const { return calibrating_; }
  void calibrationSample(const int16_t raw[3]);
  void printCalibration(Stream& out) const;
  bool save();                               // to NVS
  void reset();                              // clears NVS too
  bool calibrated() const { return calibrated_; }

  void setDeclination(float deg);
  float declination() const { return declination_; }

 private:
  void load();
  bool writeReg(uint8_t reg, uint8_t val);
  bool readRegs(uint8_t reg, uint8_t* buf, size_t n);

  TwoWire* wire_ = nullptr;
  Chip chip_ = NONE;
  uint8_t addr_ = 0;
  bool calibrated_ = false;
  bool calibrating_ = false;
  float offset_[3] = {0, 0, 0};
  float scale_[3] = {1, 1, 1};
  int16_t min_[3] = {0, 0, 0};
  int16_t max_[3] = {0, 0, 0};
  float declination_ = 0;
  Preferences prefs_;
};
