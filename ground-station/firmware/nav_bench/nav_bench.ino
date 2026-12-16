// =============================================================================
//  Sentinel nav_bench  --  UNTESTED ON HARDWARE (modules not on the bench yet)
// =============================================================================
//  Turns the ESP32-S3 into a USB bridge for the GPS + compass bench test.
//  No USB-UART adapter needed: the ESP32-S3's own USB port (USB CDC on boot).
//
//  Boot:  I2C scan with names, GPS check for 3 s.
//  Run:   every GPS NMEA line passed through to USB, plus
//         $PSNHDG,<heading_true|empty>,<mx>,<my>,<mz>,<QMC|HMC|NONE>,<cal 0|1>*CS at 10 Hz
//         -> Sentinel Command reads this with NAV_SOURCE = serial:COMx@115200
//  Console (type in the serial monitor, then Enter):
//         c  start calibration (turn the robot slowly through 2 full turns; prints min/max)
//         s  stop calibration and save to NVS
//         r  reset calibration
//         d <deg>  set declination (e.g. d 6.0)
//         i  re-scan I2C
//         h  help
//  Every console reply starts with '#', which the app's NMEA parser ignores.
//
//  Needs the SentinelNav library (firmware/lib/SentinelNav) and TinyGPSPlus.
//  Board: "ESP32S3 Dev Module", USB CDC On Boot: Enabled, 115200 baud.
// =============================================================================
#include <SentinelNav.h>

static Compass compass;
static HardwareSerial& gpsPort = Serial2;
static char gpsLine[120];
static size_t gpsLen = 0;
static uint32_t lastHdgMs = 0, lastCalPrintMs = 0;
static String cmd;

static const char* i2cName(uint8_t addr) {
  switch (addr) {
    case 0x0D: return "QMC5883L (compass)";
    case 0x1E: return "HMC5883L (compass)";
    case 0x2C: return "unsupported compass (QMC5883P?)";
    case 0x10: return "TF-Luna (lidar)";
    case 0x68: return "MPU-6050 / RTC";
    default: return "unknown";
  }
}

static void i2cScan() {
  Serial.println("# I2C scan (SDA " + String(NAV_I2C_SDA_PIN) + ", SCL " + String(NAV_I2C_SCL_PIN) + "):");
  int found = 0;
  for (uint8_t a = 1; a < 127; ++a) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("# 0x%02X %s\n", a, i2cName(a));
      found++;
    }
  }
  if (!found) Serial.println("# no I2C devices: check SDA/SCL wiring and 3.3 V to the GY-271");
  compass.begin(Wire);
  Serial.printf("# compass: %s, %s\n", compass.description(),
                compass.calibrated() ? "calibrated" : "NOT calibrated (press c)");
}

static void gpsCheck() {
  Serial.printf("# listening for GPS on RX GPIO%d at %d baud for 3 s...\n", NAV_GPS_RX_PIN, NAV_GPS_BAUD);
  uint32_t t0 = millis(), bytes = 0;
  while (millis() - t0 < 3000) {
    while (gpsPort.available()) {
      gpsPort.read();
      bytes++;
    }
    delay(5);
  }
  if (bytes > 0)
    Serial.printf("# GPS talking at %d (%lu bytes in 3 s)\n", NAV_GPS_BAUD, static_cast<unsigned long>(bytes));
  else
    Serial.println("# no GPS data: check TX->RX wiring (GPS TX to GPIO18) and 5 V");
}

static void sendPsnhdg() {
  int16_t raw[3] = {0, 0, 0};
  float h = 0;
  const bool haveRaw = compass.readRaw(raw);
  const bool haveHdg = compass.calibrated() && compass.headingDeg(h);
  char body[96];
  if (haveHdg)
    snprintf(body, sizeof(body), "PSNHDG,%.1f,%d,%d,%d,%s,%d", h, raw[0], raw[1], raw[2],
             compass.chipTag(), compass.calibrated() ? 1 : 0);
  else
    snprintf(body, sizeof(body), "PSNHDG,,%d,%d,%d,%s,%d", haveRaw ? raw[0] : 0, haveRaw ? raw[1] : 0,
             haveRaw ? raw[2] : 0, compass.chipTag(), compass.calibrated() ? 1 : 0);
  uint8_t cs = 0;
  for (const char* p = body; *p; ++p) cs ^= static_cast<uint8_t>(*p);
  Serial.printf("$%s*%02X\r\n", body, cs);
}

static void help() {
  Serial.println("# commands: c = calibrate, s = save, r = reset, d <deg> = declination, i = I2C scan, h = help");
}

static void handleCommand(String line) {
  line.trim();
  if (line.isEmpty()) return;
  const char c = line[0];
  if (c == 'c') {
    compass.startCalibration();
    Serial.println("# calibrating: turn the robot slowly through 2 full turns, keep it level, then press s");
  } else if (c == 's') {
    if (compass.calibrating()) compass.stopCalibration();
    compass.printCalibration(Serial);
    Serial.println(compass.save() ? "# calibration saved to NVS" : "# save FAILED");
  } else if (c == 'r') {
    compass.reset();
    Serial.println("# calibration reset");
  } else if (c == 'd') {
    const float d = line.substring(1).toFloat();
    compass.setDeclination(d);
    compass.save();
    Serial.printf("# declination %.1f deg saved\n", d);
  } else if (c == 'i') {
    i2cScan();
  } else {
    help();
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);                                           // let the USB CDC port enumerate
  Serial.println("# Sentinel nav_bench (UNTESTED ON HARDWARE)");
  Wire.begin(NAV_I2C_SDA_PIN, NAV_I2C_SCL_PIN, NAV_I2C_HZ);
  i2cScan();
  gpsPort.begin(NAV_GPS_BAUD, SERIAL_8N1, NAV_GPS_RX_PIN, NAV_GPS_TX_PIN);
  ubx::configureNeo6m(gpsPort, 1);                       // 1 Hz on the bench
  gpsCheck();
  help();
}

void loop() {
  // 1. GPS NMEA lines straight through to USB
  while (gpsPort.available()) {
    const char ch = static_cast<char>(gpsPort.read());
    if (ch == '\n' || gpsLen >= sizeof(gpsLine) - 1) {
      gpsLine[gpsLen] = '\0';
      if (gpsLen > 0) Serial.println(gpsLine);
      gpsLen = 0;
    } else if (ch != '\r') {
      gpsLine[gpsLen++] = ch;
    }
  }
  // 2. heading at 10 Hz
  const uint32_t now = millis();
  if (now - lastHdgMs >= 1000 / NAV_HEADING_HZ) {
    lastHdgMs = now;
    sendPsnhdg();
  }
  // 3. live calibration progress
  if (compass.calibrating() && now - lastCalPrintMs >= 500) {
    lastCalPrintMs = now;
    compass.printCalibration(Serial);
  }
  // 4. console
  while (Serial.available()) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\n' || ch == '\r') {
      handleCommand(cmd);
      cmd = "";
    } else {
      cmd += ch;
    }
  }
}
