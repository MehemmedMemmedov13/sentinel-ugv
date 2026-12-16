// =============================================================================
//  UBX configuration for the u-blox NEO-6M  --  UNTESTED ON HARDWARE
// =============================================================================
//  The NEO-6M keeps its settings only in battery-backed RAM, so the firmware
//  re-sends this configuration on every boot.
//  UBX checksums (8-bit Fletcher over class, id, length, payload) are COMPUTED
//  here, never pasted as hard-coded bytes.
// =============================================================================
#pragma once
#include <Arduino.h>

namespace ubx {

// NMEA message ids (class 0xF0)
constexpr uint8_t NMEA_GGA = 0x00;
constexpr uint8_t NMEA_GLL = 0x01;
constexpr uint8_t NMEA_GSA = 0x02;
constexpr uint8_t NMEA_GSV = 0x03;
constexpr uint8_t NMEA_RMC = 0x04;
constexpr uint8_t NMEA_VTG = 0x05;

// Build one UBX frame into out[]; returns its length (0 if out is too small).
size_t build(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len, uint8_t* out, size_t outCap);

// Compute the 2-byte Fletcher checksum over buf[0..n).
void checksum(const uint8_t* buf, size_t n, uint8_t& ckA, uint8_t& ckB);

void send(Stream& port, uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len);

// CFG-MSG (0x06 0x01): output rate of one NMEA sentence on the current port (0 = off).
void setNmeaRate(Stream& port, uint8_t nmeaId, uint8_t rate);

// CFG-RATE (0x06 0x08): measurement period in ms (1000 = 1 Hz, 200 = 5 Hz).
void setMeasRate(Stream& port, uint16_t periodMs);

// CFG-PRT (0x06 0x00): UART1 baud, 8N1, UBX+NMEA in, UBX+NMEA out.
void setUartBaud(Stream& port, uint32_t baud);

// Full boot configuration for the given rate. At 5 Hz the default sentence set
// does not fit 9600 baud: GSV, GLL, VTG (and GSA) are turned off first; GGA and
// RMC stay on. Call with the port already open at NAV_GPS_BAUD.
void configureNeo6m(HardwareSerial& port, int rateHz);

}  // namespace ubx
