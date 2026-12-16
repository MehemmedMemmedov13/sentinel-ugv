// GY-271 compass driver  --  UNTESTED ON HARDWARE
#include "Compass.h"

#include <math.h>

#include "nav_config.h"

namespace {
constexpr uint8_t QMC_ADDR = 0x0D;
constexpr uint8_t HMC_ADDR = 0x1E;
constexpr uint8_t QMCP_ADDR = 0x2C;

bool ack(TwoWire& w, uint8_t addr) {
  w.beginTransmission(addr);
  return w.endTransmission() == 0;
}
}  // namespace

bool Compass::writeReg(uint8_t reg, uint8_t val) {
  wire_->beginTransmission(addr_);
  wire_->write(reg);
  wire_->write(val);
  return wire_->endTransmission() == 0;
}

bool Compass::readRegs(uint8_t reg, uint8_t* buf, size_t n) {
  wire_->beginTransmission(addr_);
  wire_->write(reg);
  if (wire_->endTransmission(false) != 0) return false;
  if (wire_->requestFrom(addr_, static_cast<uint8_t>(n)) != n) return false;
  for (size_t i = 0; i < n; ++i) buf[i] = wire_->read();
  return true;
}

bool Compass::begin(TwoWire& wire) {
  wire_ = &wire;
  chip_ = NONE;
  declination_ = NAV_DECLINATION_DEG;
  if (ack(wire, QMC_ADDR)) {
    addr_ = QMC_ADDR;
    chip_ = QMC5883L;
    writeReg(0x0B, 0x01);      // SET/RESET period (datasheet recommendation)
    writeReg(0x09, 0x1D);      // continuous, 200 Hz ODR, 8 G range, OSR 512
  } else if (ack(wire, HMC_ADDR)) {
    addr_ = HMC_ADDR;
    uint8_t id[3] = {0, 0, 0};
    if (readRegs(10, id, 3) && id[0] == 'H' && id[1] == '4' && id[2] == '3') {
      chip_ = HMC5883L;
      writeReg(0x00, 0x70);    // 8-sample average, 15 Hz, normal measurement
      writeReg(0x01, 0x20);    // gain 1.3 Ga
      writeReg(0x02, 0x00);    // continuous measurement
    }
  } else if (ack(wire, QMCP_ADDR)) {
    addr_ = QMCP_ADDR;
    chip_ = UNSUPPORTED;       // QMC5883P: different registers, do not guess
  }
  load();
  return present();
}

const char* Compass::chipTag() const {
  switch (chip_) {
    case QMC5883L: return "QMC";
    case HMC5883L: return "HMC";
    default: return "NONE";
  }
}

const char* Compass::description() const {
  switch (chip_) {
    case QMC5883L: return "QMC5883L at 0x0D";
    case HMC5883L: return "HMC5883L at 0x1E";
    case UNSUPPORTED: return "unsupported compass at 0x2C (QMC5883P?)";
    default: return "no compass found";
  }
}

bool Compass::readRaw(int16_t raw[3]) {
  if (!present()) return false;
  uint8_t b[6];
  if (chip_ == QMC5883L) {
    if (!readRegs(0x00, b, 6)) return false;           // X L, X H, Y L, Y H, Z L, Z H
    raw[0] = static_cast<int16_t>(b[0] | (b[1] << 8));
    raw[1] = static_cast<int16_t>(b[2] | (b[3] << 8));
    raw[2] = static_cast<int16_t>(b[4] | (b[5] << 8));
  } else {
    if (!readRegs(0x03, b, 6)) return false;           // X H, X L, Z H, Z L, Y H, Y L
    raw[0] = static_cast<int16_t>((b[0] << 8) | b[1]);
    raw[2] = static_cast<int16_t>((b[2] << 8) | b[3]);
    raw[1] = static_cast<int16_t>((b[4] << 8) | b[5]);
  }
  if (calibrating_) calibrationSample(raw);
  return true;
}

bool Compass::read(float mag[3]) {
  int16_t raw[3];
  if (!readRaw(raw)) return false;
  for (int i = 0; i < 3; ++i) mag[i] = (raw[i] - offset_[i]) * scale_[i];
  return true;
}

bool Compass::headingDeg(float& out) {
  float m[3];
  if (!read(m)) return false;
  const float front = NAV_SIGN_FRONT * m[NAV_AXIS_FRONT];
  const float right = NAV_SIGN_RIGHT * m[NAV_AXIS_RIGHT];
  // field points to magnetic north: front = B cos(h), right = -B sin(h)
  float h = atan2f(-right, front) * 180.0f / static_cast<float>(M_PI) + declination_;
  h = fmodf(h, 360.0f);
  if (h < 0) h += 360.0f;
  out = h;
  return true;
}

void Compass::startCalibration() {
  calibrating_ = true;
  for (int i = 0; i < 3; ++i) {
    min_[i] = INT16_MAX;
    max_[i] = INT16_MIN;
  }
}

void Compass::calibrationSample(const int16_t raw[3]) {
  for (int i = 0; i < 3; ++i) {
    if (raw[i] < min_[i]) min_[i] = raw[i];
    if (raw[i] > max_[i]) max_[i] = raw[i];
  }
}

void Compass::stopCalibration() {
  calibrating_ = false;
  float half[3];
  float avg = 0;
  for (int i = 0; i < 3; ++i) {
    offset_[i] = (max_[i] + min_[i]) / 2.0f;           // hard iron
    half[i] = (max_[i] - min_[i]) / 2.0f;
    avg += half[i];
  }
  avg /= 3.0f;
  for (int i = 0; i < 3; ++i) scale_[i] = half[i] > 1.0f ? avg / half[i] : 1.0f;   // simple soft iron
  calibrated_ = true;
}

void Compass::printCalibration(Stream& out) const {
  out.printf("# cal min %d %d %d  max %d %d %d  offset %.0f %.0f %.0f  scale %.2f %.2f %.2f\n",
             min_[0], min_[1], min_[2], max_[0], max_[1], max_[2],
             offset_[0], offset_[1], offset_[2], scale_[0], scale_[1], scale_[2]);
}

bool Compass::save() {
  if (!prefs_.begin("nav", false)) return false;
  prefs_.putFloat("ox", offset_[0]);
  prefs_.putFloat("oy", offset_[1]);
  prefs_.putFloat("oz", offset_[2]);
  prefs_.putFloat("sx", scale_[0]);
  prefs_.putFloat("sy", scale_[1]);
  prefs_.putFloat("sz", scale_[2]);
  prefs_.putBool("cal", calibrated_);
  prefs_.putFloat("decl", declination_);
  prefs_.end();
  return true;
}

void Compass::load() {
  if (!prefs_.begin("nav", true)) return;
  calibrated_ = prefs_.getBool("cal", false);
  offset_[0] = prefs_.getFloat("ox", 0);
  offset_[1] = prefs_.getFloat("oy", 0);
  offset_[2] = prefs_.getFloat("oz", 0);
  scale_[0] = prefs_.getFloat("sx", 1);
  scale_[1] = prefs_.getFloat("sy", 1);
  scale_[2] = prefs_.getFloat("sz", 1);
  declination_ = prefs_.getFloat("decl", NAV_DECLINATION_DEG);
  prefs_.end();
}

void Compass::reset() {
  calibrated_ = false;
  for (int i = 0; i < 3; ++i) {
    offset_[i] = 0;
    scale_[i] = 1;
  }
  if (prefs_.begin("nav", false)) {
    prefs_.clear();
    prefs_.end();
  }
}

void Compass::setDeclination(float deg) { declination_ = deg; }
