#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include "opentherm_mitm.h"

// Portable BLE GATT protocol shared between ESP32 and XIAO nRF52840.
// Standard 128-bit UUID strings (for ESP32 BLE & Python bleak):
static const char* OT_GATT_SVC_UUID_STR  = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
static const char* OT_GATT_CMD_UUID_STR  = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
static const char* OT_GATT_STAT_UUID_STR = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";

// Little-endian 128-bit UUID bytes (for Adafruit Bluefruit on nRF52840):
static const uint8_t OT_GATT_SVC_UUID_LE[16]  = {0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x01,0x00,0x40,0x6e};
static const uint8_t OT_GATT_CMD_UUID_LE[16]  = {0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x02,0x00,0x40,0x6e};
static const uint8_t OT_GATT_STAT_UUID_LE[16] = {0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x03,0x00,0x40,0x6e};

// 4-byte GATT command format (identical on ESP32 and nRF52):
//   byte 0: mode (0=fake, 1=mirror, 2=mitm, 0xFF=keep current)
//   byte 1: chOn (0=off, 1=on)
//   byte 2: tSet * 2 (0.5 C steps, e.g. 110 = 55.0 C)
//   byte 3: watchdog timeout in minutes (0 = do not activate override)
static inline bool otApplyGattCommand(OpenThermMitm& mitm,
                                      const uint8_t* data,
                                      size_t len,
                                      uint32_t nowMs) {
  if (!data || len < 4) return false;
  if (data[0] <= MODE_MITM) {
    mitm.setMode((MitmMode)data[0]);
  }
  bool chOn      = data[1] != 0;
  float tSet     = data[2] * 0.5f;
  uint32_t wdSec = (uint32_t)data[3] * 60UL;
  if (wdSec > 0) {
    mitm.setRemoteCommand(chOn, tSet, wdSec, nowMs);
  }
  return true;
}

static inline size_t otBuildGattStatus(char* out, size_t maxLen, const OpenThermMitm& mitm) {
  int n = snprintf(out, maxLen, "M%d F%d %.1f/%.1f",
                   (int)mitm.mode,
                   mitm.cache.flameOn ? 1 : 0,
                   mitm.cache.boilerTemp,
                   mitm.cache.returnTemp);
  return (n > 0 && (size_t)n < maxLen) ? (size_t)n : (maxLen > 0 ? maxLen - 1 : 0);
}
