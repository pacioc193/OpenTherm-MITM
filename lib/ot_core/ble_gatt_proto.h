#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "opentherm_mitm.h"

// Portable BLE GATT protocol shared between ESP32 and XIAO nRF52840.
// Standard 128-bit UUID strings (for ESP32 BLE & Python bleak):
__attribute__((unused)) static const char* OT_GATT_SVC_UUID_STR  = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
__attribute__((unused)) static const char* OT_GATT_CMD_UUID_STR  = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
__attribute__((unused)) static const char* OT_GATT_STAT_UUID_STR = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";

// Little-endian 128-bit UUID bytes (for Adafruit Bluefruit on nRF52840):
static const uint8_t OT_GATT_SVC_UUID_LE[16]  = {0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x01,0x00,0x40,0x6e};
static const uint8_t OT_GATT_CMD_UUID_LE[16]  = {0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x02,0x00,0x40,0x6e};
static const uint8_t OT_GATT_STAT_UUID_LE[16] = {0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x03,0x00,0x40,0x6e};

// Parse "a:b" (decimal or 0x hex). False when there is no ':' separator.
static inline bool otParsePair(const char* s, long& a, long& b) {
  const char* colon = strchr(s, ':');
  if (!colon) return false;
  char* end = nullptr;
  a = strtol(s, &end, 0);
  if (end != colon) return false;
  b = strtol(colon + 1, &end, 0);
  return end != colon + 1;
}

// Apply a single key=val setting (works for MITM overrides, Fake Boiler values, and mode).
static inline bool otApplyKeyValue(OpenThermMitm& mitm,
                                   const char* key,
                                   const char* valStr,
                                   uint32_t nowMs) {
  if (!key || !valStr || !key[0] || !valStr[0]) return false;

  if (strcmp(key, "mode") == 0) {
    if (strcmp(valStr, "fake") == 0 || strcmp(valStr, "0") == 0)        mitm.setMode(MODE_FAKE_BOILER);
    else if (strcmp(valStr, "mirror") == 0 || strcmp(valStr, "1") == 0) mitm.setMode(MODE_MIRROR);
    else if (strcmp(valStr, "mitm") == 0 || strcmp(valStr, "2") == 0)   mitm.setMode(MODE_MITM);
    else return false;
    return true;
  }

  float val = (float)atof(valStr);
  BoilerCache& c = mitm.cache;
  RemoteCommand& r = mitm.cmd;

  // MITM remote override settings
  // ch/dhw: MITM override flags; in Fake Boiler mode they also force the simulated boiler state
  bool fake = (mitm.mode == MODE_FAKE_BOILER);
  if      (strcmp(key, "ch")         == 0) { r.chEnable = (val != 0);  if (fake) { c.chActive = r.chEnable; c.manualOverride = true; } }
  else if (strcmp(key, "dhw")        == 0) { r.dhwEnable = (val != 0); if (fake) { c.dhwActive = r.dhwEnable; c.manualOverride = true; } }
  else if (strcmp(key, "tset")       == 0) { r.tSet = otSafeFlow(val); }
  else if (strcmp(key, "max_mod")    == 0) { r.maxMod = val; c.maxModulation = val; }
  else if (strcmp(key, "wd")         == 0) {
    if (val <= 0.0f) { r.active = false; }
    else { r.active = true; r.expiresMs = nowMs + (uint32_t)(val * 60.0f) * 1000UL; }
  }
  else if (strcmp(key, "dhw_set")    == 0) {
    if (fake) c.dhwSetpoint = val;
    r.dhwSetpoint = val; r.overrideDhwSet = true;
  }
  else if (strcmp(key, "max_ch")     == 0) { val = otSafeFlow(val); c.maxChSetpoint = val; r.maxChSetpoint = val; r.overrideMaxCh = true; }
  // Fake Boiler / diagnostics settings
  else if (strcmp(key, "boiler_t")   == 0) { c.boilerTemp = val; c.manualOverride = true; }
  else if (strcmp(key, "return_t")   == 0) { c.returnTemp = val; c.manualOverride = true; }
  else if (strcmp(key, "dhw_t")      == 0) { c.dhwTemp = val; }
  else if (strcmp(key, "out_t")      == 0) { c.outsideTemp = val; }
  else if (strcmp(key, "mod")        == 0) { c.modulation = val; }
  else if (strcmp(key, "bar")        == 0) { c.pressure = val; }
  else if (strcmp(key, "flame")      == 0) { c.flameOn = (val != 0); c.manualOverride = true; }
  else if (strcmp(key, "fault")      == 0) { c.fault = (val != 0); }
  else if (strcmp(key, "fault_code") == 0) { c.faultCode = (uint8_t)val; c.fault = (val > 0); }
  else if (strcmp(key, "manual")       == 0) { c.manualOverride = (val != 0); }
  // scan=1 -> IDs 0..255, scan=128:255 -> ID range, scan=0 -> stop
  else if (strcmp(key, "scan")         == 0) {
    long a = 0, b = 0;
    if (otParsePair(valStr, a, b)) mitm.startBoilerScan((uint8_t)a, (uint8_t)b);
    else if (val != 0)             mitm.startBoilerScan();
    else                           mitm.stopBoilerScan();
  }
  // iscan=11:42 -> READ ID 11 with index 0..41 in the high byte
  else if (strcmp(key, "iscan")        == 0) {
    long id = 0, count = 0;
    if (!otParsePair(valStr, id, count) || id < 0 || id > 255 || count < 1 || count > 256) return false;
    mitm.startIndexedScan((uint8_t)id, (uint16_t)count);
  }
  else if (strcmp(key, "reset_boiler") == 0) { if (val != 0) mitm.requestBoilerReset(); }
  // probe=19 -> READ ID 19, probe=11:5 -> READ ID 11 with index 5 in the high byte
  else if (strcmp(key, "probe")        == 0) {
    long id = 0, idx = 0;
    if (otParsePair(valStr, id, idx)) mitm.requestProbeId((uint8_t)id, (uint16_t)((idx & 0xFF) << 8));
    else                              mitm.requestProbeId((uint8_t)val);
  }
  // write=57:70 -> one WRITE_DATA (f8.8 value) to test which setpoints the boiler accepts.
  // Only standard setpoint IDs: 1 TSet, 14 MaxMod, 56 DHW setpoint, 57 max CH setpoint.
  else if (strcmp(key, "write")        == 0) {
    long id = 0, v = 0;
    if (!otParsePair(valStr, id, v) || !(id == 1 || id == 14 || id == 56 || id == 57)) return false;
    float fv = (float)v;
    if (id == 1 || id == 57) fv = otSafeFlow(fv);
    if (fv < 0.0f || fv > 100.0f) return false;
    mitm.requestWriteId((uint8_t)id, otFromFloat(fv));
  }
  else if (strcmp(key, "extra_poll")   == 0) { mitm.extraPoll = (val != 0); }
  else return false;

  return true;
}

// Parse space- or comma-separated "key=val" pairs (e.g. "mode=mitm ch=1 tset=58.5 max_mod=80 wd=15").
// Also supports legacy 4-byte binary format: [mode(0..2|0xFF), chOn(0/1), tSet_x2, wd_min].
static inline bool otApplyGattCommand(OpenThermMitm& mitm,
                                      const uint8_t* data,
                                      size_t len,
                                      uint32_t nowMs) {
  if (!data || len == 0) return false;

  // Legacy 4-byte binary packet
  if (len == 4 && (data[0] <= MODE_MITM || data[0] == 0xFF)) {
    if (data[0] <= MODE_MITM) mitm.setMode((MitmMode)data[0]);
    bool chOn      = data[1] != 0;
    float tSet     = data[2] * 0.5f;
    uint32_t wdSec = (uint32_t)data[3] * 60UL;
    if (wdSec > 0) mitm.setRemoteCommand(chOn, tSet, wdSec, nowMs);
    else           mitm.cmd.active = false; // wd_min = 0 disables the override
    return true;
  }

  // Generic ASCII "key=val key2=val2 ..." (works from Shelly mJS, HA, Python, nRF Connect)
  char buf[128];
  size_t n = len < sizeof(buf) - 1 ? len : sizeof(buf) - 1;
  memcpy(buf, data, n);
  buf[n] = '\0';

  bool anyOk = false;
  char* p = buf;
  while (*p) {
    while (*p == ' ' || *p == ',' || *p == ';' || *p == '\r' || *p == '\n') p++;
    if (!*p) break;
    char* tok = p;
    while (*p && *p != ' ' && *p != ',' && *p != ';' && *p != '\r' && *p != '\n') p++;
    if (*p) *p++ = '\0';

    char* eq = strchr(tok, '=');
    if (eq) {
      *eq = '\0';
      if (otApplyKeyValue(mitm, tok, eq + 1, nowMs)) anyOk = true;
    }
  }
  return anyOk;
}

static inline size_t otBuildGattStatus(char* out, size_t maxLen, const OpenThermMitm& mitm) {
  const BoilerCache& c = mitm.cache;
  int n = snprintf(out, maxLen,
                   "M%d C%d F%d E%u B%.1f R%.1f D%.1f T%.1f",
                   (int)mitm.mode,
                   mitm.cmd.active ? 1 : 0,
                   c.flameOn ? 1 : 0,
                   c.fault ? (unsigned)c.faultCode : 0U,
                   c.boilerTemp, c.returnTemp, c.dhwTemp, c.tSet);
  return (n > 0 && (size_t)n < maxLen) ? (size_t)n : (maxLen > 0 ? maxLen - 1 : 0);
}
