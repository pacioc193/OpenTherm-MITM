#include <Arduino.h>
#include <bluefruit.h>

#include "pins.h"
#include "opentherm_mitm.h"
#include "bthome_v2.h"
#include "ble_gatt_proto.h"
#include "ble_cmd_beacon.h"

// Seeed Studio XIAO nRF52840 entry point (Steps 2, 5, 6):
// - Reuses 100% of lib/ot_core (Fake Boiler / Mirror / MITM)
// - Step 5: BTHome v2 BLE advertising (UUID 0xFCD2) for Shelly BLU Gateway Gen3
// - Step 6: Custom BLE GATT service for remote commands (ch, tset, mode, watchdog)

static BLEDfu            bledfu;
static BLEService        otService(OT_GATT_SVC_UUID_LE);
static BLECharacteristic otCmdChar(OT_GATT_CMD_UUID_LE);
static BLECharacteristic otStatChar(OT_GATT_STAT_UUID_LE);

// Read internal VDD voltage (2xAA on 3V3 pin) via nRF52840 SAADC (timeout-safe, no external wires)
static uint8_t readVddBatteryPct() {
  static volatile int16_t raw = 0;
  raw = 0;
  NRF_SAADC->ENABLE = SAADC_ENABLE_ENABLE_Disabled;
  for (int i = 0; i < 8; i++) {
    NRF_SAADC->CH[i].PSELP = SAADC_CH_PSELP_PSELP_NC;
    NRF_SAADC->CH[i].PSELN = SAADC_CH_PSELN_PSELN_NC;
  }
  NRF_SAADC->RESOLUTION = SAADC_RESOLUTION_VAL_10bit;
  NRF_SAADC->OVERSAMPLE = SAADC_OVERSAMPLE_OVERSAMPLE_Bypass;
  NRF_SAADC->SAMPLERATE = SAADC_SAMPLERATE_MODE_Task << SAADC_SAMPLERATE_MODE_Pos;
  NRF_SAADC->CH[0].CONFIG = (SAADC_CH_CONFIG_GAIN_Gain1_6 << SAADC_CH_CONFIG_GAIN_Pos) |
                            (SAADC_CH_CONFIG_REFSEL_Internal << SAADC_CH_CONFIG_REFSEL_Pos) |
                            (SAADC_CH_CONFIG_TACQ_10us << SAADC_CH_CONFIG_TACQ_Pos);
  NRF_SAADC->CH[0].PSELP = SAADC_CH_PSELP_PSELP_VDD;
  NRF_SAADC->RESULT.PTR = (uint32_t)&raw;
  NRF_SAADC->RESULT.MAXCNT = 1;
  NRF_SAADC->ENABLE = SAADC_ENABLE_ENABLE_Enabled;

  uint32_t t0 = micros();
  NRF_SAADC->EVENTS_STARTED = 0;
  NRF_SAADC->TASKS_START = 1;
  while (!NRF_SAADC->EVENTS_STARTED && (micros() - t0 < 2000UL)) {}
  NRF_SAADC->EVENTS_END = 0;
  NRF_SAADC->TASKS_SAMPLE = 1;
  while (!NRF_SAADC->EVENTS_END && (micros() - t0 < 4000UL)) {}
  NRF_SAADC->TASKS_STOP = 1;
  NRF_SAADC->ENABLE = SAADC_ENABLE_ENABLE_Disabled;

  // 10-bit, 0.6V ref, 1/6 gain => full scale 3.6V -> mV = raw * 3600 / 1024
  int32_t mv = ((int32_t)raw * 3600L) / 1024L;
  if (mv <= 2000) return 0;
  if (mv >= 3000) return 100;
  return (uint8_t)(((mv - 2000L) * 100L) / 1000L);
}

// nRF52840 pin callbacks (only these 6 lines differ from ESP32!)
static bool     readThermostatTx()         { return digitalRead(PIN_THERM_TX) != 0; }
static void     writeBoilerTx(bool high)   { digitalWrite(PIN_BOILER_TX, high ? HIGH : LOW); }
static bool     readBoilerRx()             { return digitalRead(PIN_BOILER_RX) != 0; }
static void     writeThermostatRx(bool hi) {
  // Open-drain emulation on nRF52: INPUT = release (392 pull-up pulls high), OUTPUT LOW = pull low
  if (hi) { pinMode(PIN_THERM_RX, INPUT); }
  else    { pinMode(PIN_THERM_RX, OUTPUT); digitalWrite(PIN_THERM_RX, LOW); }
}
// Hardware 32.768 kHz RTC2 (free on nRF52840: SoftDevice=RTC0, FreeRTOS=RTC1)
// Gives 30.5 us resolution at 0.1 uA and NEVER stops during FreeRTOS tickless sleep!
// (Arduino micros() on Adafruit nRF52 falls back to 976 us RTOS ticks when DWT is off.)
static void setupRtc2Micros() {
  NRF_RTC2->TASKS_STOP  = 1;
  NRF_RTC2->TASKS_CLEAR = 1;
  NRF_RTC2->PRESCALER   = 0; // 32768 Hz -> 30.517578 us / tick
  NRF_RTC2->TASKS_START = 1;
}

static uint32_t microsNow() {
  // Exact conversion: counter * 1,000,000 / 32,768 == (counter * 15625) >> 9
  return (uint32_t)(((uint64_t)NRF_RTC2->COUNTER * 15625ULL) >> 9);
}
static void     delayUs(uint32_t us)       { delayMicroseconds(us); }

static OpenThermMitm mitm = {
  { readThermostatTx, writeBoilerTx, readBoilerRx, writeThermostatRx, microsNow, delayUs }
};

static uint8_t  bthomePacketId = 0;
static uint8_t  lastBeaconSeq  = 0;
static uint32_t lastAdvMs      = 0;

static void onBleScanRx(ble_gap_evt_adv_report_t* report) {
  uint8_t buf[31];
  uint8_t len = Bluefruit.Scanner.parseReportByType(report, BLE_GAP_AD_TYPE_MANUFACTURER_SPECIFIC_DATA, buf, sizeof(buf));
  if (len >= 12) {
    otApplyBleBeacon(mitm, buf, len, lastBeaconSeq, millis());
  }
  Bluefruit.Scanner.resume();
}

void handleThermostatPin() { mitm.onThermostatTxChange(); }
void handleBoilerPin()     { mitm.onBoilerRxChange(); }

static const char* dirName(uint8_t d) {
  if (d == DIR_THERM_TO_ESP)  return "T->E";
  if (d == DIR_ESP_TO_BOILER) return "E->B";
  if (d == DIR_BOILER_TO_ESP) return "B->E";
  return "E->T";
}

static void bleNotifyLine(const char* line) {
  if (!Bluefruit.connected() || !line) return;
  char buf[80];
  size_t len = strlen(line);
  if (len > sizeof(buf) - 2) len = sizeof(buf) - 2;
  memcpy(buf, line, len);
  buf[len] = '\n';
  otStatChar.notify(buf, (uint16_t)(len + 1));
}

static void onBleLogFrame(const FrameLogEntry& e) {
  if (!Bluefruit.connected()) return;
  OpenThermFrame f = otDecode(e.raw);
  char bLine[64];
  snprintf(bLine, sizeof(bLine), "%s %s %03u(%s) 0x%04X %.1f %s",
           dirName(e.dir), otMsgTypeName(f.type), f.id, otIdName(f.id),
           f.value, otToFloat(f.value), f.parityOk ? "OK" : "BAD");
  bleNotifyLine(bLine);
}

static void onBleScanResult(uint8_t id, uint32_t rawRep) {
  if (!Bluefruit.connected()) return;
  if (id == 255) { bleNotifyLine("SCAN:DONE"); return; }
  if (rawRep == 0) return;
  OpenThermFrame f = otDecode(rawRep);
  char line[64];
  snprintf(line, sizeof(line), "SCAN:%03u %s 0x%04X %s",
           id, otMsgTypeName(f.type), f.value, f.parityOk ? "OK" : "BAD");
  bleNotifyLine(line);
}

// GATT write format: ASCII "key=val ..." or legacy 4-byte binary
static void onGattCmdWrite(uint16_t connHdl, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  (void)connHdl; (void)chr;
  if (otApplyGattCommand(mitm, data, len, millis())) {
    char stat[64];
    snprintf(stat, sizeof(stat), "OK: ");
    otBuildGattStatus(stat + 4, sizeof(stat) - 4, mitm);
    bleNotifyLine(stat);
  }
}

static uint8_t cachedBatPct = 100;
static uint32_t lastBatReadMs = 0;

static uint8_t getCachedBatteryPct(uint32_t nowMs) {
  if (lastBatReadMs == 0 || (nowMs - lastBatReadMs >= 60000UL)) {
    lastBatReadMs = nowMs ? nowMs : 1;
    cachedBatPct = readVddBatteryPct();
  }
  return cachedBatPct;
}

// 15-second hardware Watchdog (runs on 32.768 kHz LFCLK, ~0.1 uA) for 24/7 wall-thermostat reliability
static void setupWatchdog15s() {
  NRF_WDT->CONFIG      = (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos) |
                         (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos);
  NRF_WDT->CRV         = 15UL * 32768UL; // 15 seconds
  NRF_WDT->RREN        = WDT_RREN_RR0_Enabled << WDT_RREN_RR0_Pos;
  NRF_WDT->TASKS_START = 1;
}

static inline void feedWatchdog() {
  NRF_WDT->RR[0] = WDT_RR_RR_Reload;
}

static void updateBTHomeAdvertising(uint32_t nowMs) {
  if (Bluefruit.connected()) return; // Never mutate advertising while peripheral slot is connected

  uint8_t svcData[28];
  // 16-bit Service Data UUID 0xFCD2 (little-endian: 0xD2, 0xFC) + alternating BTHome v2 payload
  svcData[0] = 0xD2;
  svcData[1] = 0xFC;
  ++bthomePacketId;
  bool isTemps = (bthomePacketId & 1U) == 0;
  size_t n = isTemps
      ? buildBTHomeTemps(svcData + 2, sizeof(svcData) - 2, bthomePacketId, mitm.cache)
      : buildBTHomeBoiler(svcData + 2, sizeof(svcData) - 2, bthomePacketId, getCachedBatteryPct(nowMs), mitm.cache);

  if (Bluefruit.Advertising.isRunning()) {
    Bluefruit.Advertising.stop();
    delay(15); // Let SoftDevice finish any active radio event before modifying _data[]
  }
  Bluefruit.Advertising.clearData();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addData(BLE_GAP_AD_TYPE_SERVICE_DATA, svcData, 2 + n);
  // Workaround for Adafruit BLEAdvertising::_start() static gap_adv.adv_data.len bug:
  // BOILER is 29 bytes total (3 flags + 26 svcData); TEMPS is 25 bytes (3 flags + 22 svcData).
  // Adding a 4-byte Short Local Name ("OT") makes TEMPS also exactly 29 bytes!
  if (isTemps) {
    const uint8_t shortName[2] = {'O', 'T'};
    Bluefruit.Advertising.addData(BLE_GAP_AD_TYPE_SHORT_LOCAL_NAME, shortName, 2);
  }
  Bluefruit.ScanResponse.clearData();
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(1200, 2000); // 750 ms .. 1.25 s (ultra low power on 2xAA)
  Bluefruit.Advertising.start(0);
}

static void setupBle() {
  Bluefruit.autoConnLed(false);
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX); // Larger MTU so full OpenTherm log lines fit in 1 notify
  Bluefruit.begin(1, 1); // 1 peripheral (BTHome/GATT/DFU) + 1 central (Shelly beacon scanner)
  sd_power_dcdc_mode_set(NRF_POWER_DCDC_ENABLE); // Enable internal DC-DC (~35-40% radio/CPU savings)
  Bluefruit.setTxPower(0);
  Bluefruit.setName("OT-MITM");

  // Enable Adafruit/Nordic BLE DFU service for wireless Bluetooth OTA updates
  bledfu.begin();

  otService.begin();

  otCmdChar.setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP);
  otCmdChar.setPermission(SECMODE_OPEN, SECMODE_OPEN);
  otCmdChar.setMaxLen(64);
  otCmdChar.setWriteCallback(onGattCmdWrite);
  otCmdChar.begin();

  otStatChar.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  otStatChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  otStatChar.setMaxLen(80);
  otStatChar.begin();

  // Passive low-power scanner for Shelly BLE.advertiseOnce() command beacons (3s broadcast)
  Bluefruit.Scanner.setRxCallback(onBleScanRx);
  Bluefruit.Scanner.restartOnDisconnect(true);
  Bluefruit.Scanner.setInterval(3200, 160); // 100ms window every 2.0s (5% duty cycle, ~0.2mA)
  Bluefruit.Scanner.useActiveScan(false);
  Bluefruit.Scanner.start(0);

  updateBTHomeAdvertising(millis());
}

void setup() {
  // Active-LOW onboard RGB LEDs: brief 200ms green boot blink, then all OFF for 2xAA battery life
  pinMode(LED_RED, OUTPUT);   digitalWrite(LED_RED, HIGH);
  pinMode(LED_BLUE, OUTPUT);  digitalWrite(LED_BLUE, HIGH);
  pinMode(LED_GREEN, OUTPUT); digitalWrite(LED_GREEN, LOW);
  delay(200);
  digitalWrite(LED_GREEN, HIGH);

  pinMode(PIN_THERM_TX, INPUT);
  pinMode(PIN_BOILER_TX, OUTPUT);
  pinMode(PIN_BOILER_RX, INPUT_PULLUP);
  pinMode(PIN_THERM_RX, INPUT); // Open-drain idle

  mitm.mode = MODE_MITM; // Transparent passthrough to real boiler until Shelly/GATT override (switchable to fake/mirror)
  mitm.onLogFrame = onBleLogFrame;
  mitm.onScanResult = onBleScanResult;
  mitm.start();

  setupBle();
  setupRtc2Micros(); // Start after Bluefruit.begin() so 32.768 kHz LFCLK is already running
  setupWatchdog15s();

  attachInterrupt(digitalPinToInterrupt(PIN_THERM_TX), handleThermostatPin, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_BOILER_RX), handleBoilerPin, CHANGE);
}

void loop() {
  feedWatchdog();

  uint32_t now = millis();
  mitm.loop(now);

  // Refresh alternating BTHome v2 advertising & GATT status every 6 seconds
  if (now - lastAdvMs >= 6000UL) {
    lastAdvMs = now;
    if (!Bluefruit.connected()) {
      updateBTHomeAdvertising(now);
    }

    char stat[48];
    otBuildGattStatus(stat, sizeof(stat), mitm);
    otStatChar.write(stat);
  }

  // Yield to FreeRTOS tickless System-ON low-power sleep (GPIO interrupts still wake instantly)
  delay(5);
}
