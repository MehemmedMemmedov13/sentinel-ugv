// =============================================================================
//  SentinelNav configuration  --  UNTESTED ON HARDWARE
// =============================================================================
//  Pins are PROPOSED: the pin map is still TBD (ICD section 5, Electronics).
//  None of them is a strapping, USB or flash/PSRAM pin on the ESP32-S3
//  (avoid 0, 3, 19, 20, 26-32, 45, 46).
//
//  The RTH_* values MUST match sentinel_command/settings.py; the Python test
//  tests/test_nav_firmware_config.py parses this file and compares.
// =============================================================================
#pragma once

// ---- GPS: GY-NEO6MV2 on UART2 (PROPOSED) --------------------------------------
#define NAV_GPS_RX_PIN        18        // ESP32-S3 RX  <- GPS TX
#define NAV_GPS_TX_PIN        17        // ESP32-S3 TX  -> GPS RX
#define NAV_GPS_BAUD          9600      // NEO-6M default; GPS VCC to 5 V
#define NAV_GPS_FAST_BAUD     38400     // used only for 5 Hz (see Ubx.cpp)
#define NAV_GPS_RATE_HZ       1         // 1 or 5
#define NAV_GPS_PRESENT_MS    3000      // no NMEA this long -> gps_present = false
#define NAV_FIX_MAX_AGE_MS    2000      // older location -> no fix

// ---- Compass: GY-271 on I2C (PROPOSED, DevKitC-1 defaults) ----------------------
#define NAV_I2C_SDA_PIN       8
#define NAV_I2C_SCL_PIN       9
#define NAV_I2C_HZ            100000    // shared with TF-Luna (0x10); GY-271 VCC to 3.3 V
#define NAV_HEADING_HZ        10

// Declination (true = magnetic + declination). Baku about +6.0 deg E: check NOAA.
#define NAV_DECLINATION_DEG   6.0f

// Axis map: which magnetometer axis points to the robot FRONT and which to its
// RIGHT, and their signs (ICD section 6: the compass X arrow points to the front).
// 0 = X, 1 = Y, 2 = Z. Check on the bench: facing north ~0 deg, facing east ~90 deg.
#define NAV_AXIS_FRONT        0
#define NAV_SIGN_FRONT        1
#define NAV_AXIS_RIGHT        1
#define NAV_SIGN_RIGHT        -1        // GY-271 silkscreen Y points LEFT when X points forward

// ---- Return-home: MUST match settings.py -------------------------------------------
#define RTH_ARRIVE_M            3.0f
#define RTH_ARRIVE_CONSECUTIVE  3
#define RTH_AVG_FIXES           3
#define RTH_ALIGN_DEG           20.0f
#define RTH_REALIGN_DEG         45.0f
#define RTH_TURN_CMD            450
#define RTH_DRIVE_CMD           500
#define RTH_KP                  8.0f
#define RTH_MIN_SATS            5
#define RTH_MAX_HDOP            4.0f
#define RTH_FIX_TIMEOUT_S       3.0f
#define RTH_UPDATE_HZ           5.0f

// The firmware refuses return-home (mode 2) on simulated nav unless built with
// -DNAV_SIM_ALLOW_RTH (Wokwi only).
