#include <Arduino.h>
#include <bluefruit.h>

#include "pins.h"
#include "opentherm_mitm.h"
#include "bthome_v2.h"

// Seeed Studio XIAO nRF52840 entry point (Steps 2, 5, 6):
// - Reuses 100% of lib/ot_core (Fake Boiler / Mirror / MITM)
// - Step 5: BTHome v2 BLE advertising (UUID 0xFCD2) for Shelly BLU Gateway Gen3
// - Step 6: Custom BLE GATT service for remote commands (ch, tset, mode, watchdog)

// Custom 128-bit UUIDs for GATT control (Step 6)
static const uint8_t OT_SVC_UUID[16]  = {0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x01,0x00,0x40,0x6e};
static const uint8_t OT_CMD_UUID[16]  = {0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x02,0x00,0x40,0x6e};
static const uint8_t OT_STAT_UUID[16] = {0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x03,0x00,0x40,0x6e};

static BLEService        otService(OT_SVC_UUID);
static BLECharacteristic otCmdChar(OT_CMD_UUID);
static BLECharacteristic otStatChar(OT_STAT_UUID);

// nRF52840 pin callbacks (only these 6 lines differ from ESP32!)
static bool     readThermostatTx()         { return digitalRead(PIN_THERM_TX) != 0; }
static void     writeBoilerTx(bool high)   { digitalWrite(PIN_BOILER_TX, high ? HIGH : LOW); }
static bool     readBoilerRx()             { return digitalRead(PIN_BOILER_RX) != 0; }
static void     writeThermostatRx(bool hi) {
  // Open-drain emulation on nRF52: INPUT = release (392 pull-up pulls high), OUTPUT LOW = pull low
  if (hi) { pinMode(PIN_THERM_RX, INPUT); }
  else    { pinMode(PIN_THERM_RX, OUTPUT); digitalWrite(PIN_THERM_RX, LOW); }
}
static uint32_t microsNow()                { return (uint32_t)micros(); }
static void     delayUs(uint32_t us)       { delayMicroseconds(us); }

static OpenThermMitm mitm = {
  { readThermostatTx, writeBoilerTx, readBoilerRx, writeThermostatRx, microsNow, delayUs }
};

static uint8_t  bthomePacketId = 0;
static uint32_t lastAdvMs      = 0;

void handleThermostatPin() { mitm.onThermostatTxChange(); }
void handleBoilerPin()     { mitm.onBoilerRxChange(); }

// GATT write format (4 bytes): [mode(0=fake,1=mirror,2=mitm), chOn(0/1), tSet_x2, wd_min]
static void onGattCmdWrite(uint16_t connHdl, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  (void)connHdl; (void)chr;
  if (len < 4) return;
  if (data[0] <= MODE_MITM) mitm.setMode((MitmMode)data[0]);
  bool chOn      = data[1] != 0;
  float tSet     = data[2] * 0.5f;
  uint32_t wdSec = (uint32_t)data[3] * 60UL;
  if (wdSec > 0) mitm.setRemoteCommand(chOn, tSet, wdSec, millis());
}

static void updateBTHomeAdvertising() {
  uint8_t svcData[28];
  // 16-bit Service Data UUID 0xFCD2 (little-endian: 0xD2, 0xFC) + BTHome v2 payload
  svcData[0] = 0xD2;
  svcData[1] = 0xFC;
  size_t n = buildBTHomeV2(svcData + 2, sizeof(svcData) - 2, ++bthomePacketId, 100, mitm.cache);

  Bluefruit.Advertising.stop();
  Bluefruit.Advertising.clearData();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addData(BLE_GAP_AD_TYPE_SERVICE_DATA, svcData, 2 + n);
  Bluefruit.ScanResponse.clearData();
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.setInterval(800, 1600); // 500 ms .. 1 s (low power on 2xAA)
  Bluefruit.Advertising.start(0);
}

static void setupBle() {
  Bluefruit.begin();
  Bluefruit.setTxPower(0);
  Bluefruit.setName("OT-MITM");

  otService.begin();

  otCmdChar.setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP);
  otCmdChar.setPermission(SECMODE_OPEN, SECMODE_OPEN);
  otCmdChar.setFixedLen(4);
  otCmdChar.setWriteCallback(onGattCmdWrite);
  otCmdChar.begin();

  otStatChar.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  otStatChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  otStatChar.setMaxLen(20);
  otStatChar.begin();

  updateBTHomeAdvertising();
}

void setup() {
  pinMode(PIN_THERM_TX, INPUT);
  pinMode(PIN_BOILER_TX, OUTPUT);
  pinMode(PIN_BOILER_RX, INPUT_PULLUP);
  pinMode(PIN_THERM_RX, INPUT); // Open-drain idle

  mitm.mode = MODE_FAKE_BOILER; // Switch to MODE_MIRROR / MODE_MITM via GATT or code
  mitm.start();

  attachInterrupt(digitalPinToInterrupt(PIN_THERM_TX), handleThermostatPin, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_BOILER_RX), handleBoilerPin, CHANGE);

  setupBle();
}

void loop() {
  uint32_t now = millis();
  mitm.loop(now);

  // Refresh BTHome v2 advertising & GATT status every 5 seconds
  if (now - lastAdvMs >= 5000UL) {
    lastAdvMs = now;
    updateBTHomeAdvertising();

    char stat[20];
    snprintf(stat, sizeof(stat), "M%d F%d %.1f/%.1f",
             (int)mitm.mode, mitm.cache.flameOn ? 1 : 0,
             mitm.cache.boilerTemp, mitm.cache.returnTemp);
    otStatChar.write(stat);
  }
}
