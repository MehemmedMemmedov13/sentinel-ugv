// UBX configuration for the u-blox NEO-6M  --  UNTESTED ON HARDWARE
#include "Ubx.h"
#include "nav_config.h"

namespace ubx {

void checksum(const uint8_t* buf, size_t n, uint8_t& ckA, uint8_t& ckB) {
  ckA = 0;
  ckB = 0;
  for (size_t i = 0; i < n; ++i) {
    ckA = static_cast<uint8_t>(ckA + buf[i]);
    ckB = static_cast<uint8_t>(ckB + ckA);
  }
}

size_t build(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len, uint8_t* out, size_t outCap) {
  const size_t total = 8 + static_cast<size_t>(len);   // sync(2) + cls + id + len(2) + payload + ck(2)
  if (outCap < total) return 0;
  out[0] = 0xB5;
  out[1] = 0x62;
  out[2] = cls;
  out[3] = id;
  out[4] = static_cast<uint8_t>(len & 0xFF);
  out[5] = static_cast<uint8_t>(len >> 8);
  for (uint16_t i = 0; i < len; ++i) out[6 + i] = payload[i];
  uint8_t a, b;
  checksum(out + 2, 4 + len, a, b);                    // over class, id, length, payload
  out[6 + len] = a;
  out[7 + len] = b;
  return total;
}

void send(Stream& port, uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
  uint8_t frame[64];
  const size_t n = build(cls, id, payload, len, frame, sizeof(frame));
  if (n) {
    port.write(frame, n);
    port.flush();
  }
}

void setNmeaRate(Stream& port, uint8_t nmeaId, uint8_t rate) {
  const uint8_t p[3] = {0xF0, nmeaId, rate};           // 3-byte form: current port
  send(port, 0x06, 0x01, p, sizeof(p));
}

void setMeasRate(Stream& port, uint16_t periodMs) {
  const uint8_t p[6] = {
      static_cast<uint8_t>(periodMs & 0xFF), static_cast<uint8_t>(periodMs >> 8),
      0x01, 0x00,                                      // navRate = 1 cycle
      0x01, 0x00};                                     // timeRef = GPS time
  send(port, 0x06, 0x08, p, sizeof(p));
}

void setUartBaud(Stream& port, uint32_t baud) {
  uint8_t p[20] = {0};
  p[0] = 0x01;                                          // portID = UART1
  p[4] = 0xD0;                                          // mode: 8 data bits, no parity, 1 stop
  p[5] = 0x08;
  p[8] = static_cast<uint8_t>(baud & 0xFF);
  p[9] = static_cast<uint8_t>((baud >> 8) & 0xFF);
  p[10] = static_cast<uint8_t>((baud >> 16) & 0xFF);
  p[11] = static_cast<uint8_t>((baud >> 24) & 0xFF);
  p[12] = 0x03;                                         // inProtoMask: UBX + NMEA
  p[14] = 0x03;                                         // outProtoMask: UBX + NMEA
  send(port, 0x06, 0x00, p, sizeof(p));
}

void configureNeo6m(HardwareSerial& port, int rateHz) {
  if (rateHz <= 1) {
    setMeasRate(port, 1000);                            // defaults otherwise: re-sent every boot
    return;
  }
  // 5 Hz: the default GGA+GLL+GSA+GSV+RMC+VTG set does not fit 9600 baud.
  setNmeaRate(port, NMEA_GSV, 0);
  setNmeaRate(port, NMEA_GLL, 0);
  setNmeaRate(port, NMEA_VTG, 0);
  setNmeaRate(port, NMEA_GSA, 0);
  setNmeaRate(port, NMEA_GGA, 1);
  setNmeaRate(port, NMEA_RMC, 1);
  setMeasRate(port, static_cast<uint16_t>(1000 / rateHz));
#if NAV_GPS_FAST_BAUD > NAV_GPS_BAUD
  // optionally raise the baud as well, then follow it on our side
  setUartBaud(port, NAV_GPS_FAST_BAUD);
  delay(100);
  port.updateBaudRate(NAV_GPS_FAST_BAUD);
#endif
}

}  // namespace ubx
