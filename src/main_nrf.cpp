#include <Arduino.h>
#include <bluefruit.h>
#include <InternalFileSystem.h>
#include <nrf_nvic.h>

#include "pins.h"
#include "opentherm_mitm.h"
#include "bthome_v2.h"
#include "ble_gatt_proto.h"
#include "ble_cmd_beacon.h"

// Seeed Studio XIAO nRF52840 ultra-low-power entry point:
// - Reuses 100% of lib/ot_core (Fake Boiler / Mirror / MITM)
// - GPIOTE PORT (PIN_CNF.SENSE, ~0.5 uA) instead of attachInterrupt (GPIOTE IN, ~450 uA)
// - Direct NRF_P0->IN/OUTSET/OUTCLR/DIRSET/DIRCLR registers (~31 ns pin I/O)
// - Onboard QSPI flash (P25Q16H) put into Deep Power-Down (0xB9) at boot (~20 uA saved)
// - Hardware 32.768 kHz RTC2 with monotonic wrap tracking for Manchester RX & SAADC timeout
// - Thread-safe deferred BLE beacon & GATT command handling (zero cross-task race)
// - Event-driven FreeRTOS tickless sleep via ulTaskNotifyTake (replaces 200 Hz polling)
// - 300s hardware WDT (safe across 180s BLE DFU OTA)

// Direct nRF52840 Port 0 bit numbers matching D0..D3 in pins.h (verified in XIAO variant.cpp)
static constexpr uint8_t P0_THERM_TX  = 2;  // D0 -> P0.02
static constexpr uint8_t P0_BOILER_TX = 3;  // D1 -> P0.03
static constexpr uint8_t P0_THERM_RX  = 28; // D2 -> P0.28
static constexpr uint8_t P0_BOILER_RX = 29; // D3 -> P0.29

static constexpr uint32_t MASK_THERM_TX  = (1UL << P0_THERM_TX);
static constexpr uint32_t MASK_BOILER_TX = (1UL << P0_BOILER_TX);
static constexpr uint32_t MASK_THERM_RX  = (1UL << P0_THERM_RX);
static constexpr uint32_t MASK_BOILER_RX = (1UL << P0_BOILER_RX);

static_assert(PIN_THERM_TX == D0 && PIN_BOILER_TX == D1 && PIN_THERM_RX == D2 && PIN_BOILER_RX == D3,
              "P0_* pin constants in main_nrf.cpp must stay aligned with pins.h D0..D3");

static BLEDfu            bledfu;
static BLEService        otService(OT_GATT_SVC_UUID_LE);
static BLECharacteristic otCmdChar(OT_GATT_CMD_UUID_LE);
static BLECharacteristic otStatChar(OT_GATT_STAT_UUID_LE);

static TaskHandle_t loopTaskHandle = nullptr;

// Zero-overhead runtime power profiler (uses already-running 32.768 kHz NRF_RTC2)
static uint32_t pwrStartMs    = 0;
static uint64_t pwrSleepTicks = 0; // RTC2 ticks (32768 Hz) spent sleeping in FreeRTOS
static uint32_t pwrPwmTxCnt   = 0; // Number of 34ms NRF_PWM0 hardware TX frames
static uint32_t pwrLoopWakes  = 0; // Number of loop() wakeups
static uint32_t pwrEdgesBase  = 0; // Edge count baseline on reset
static uint32_t pwrLastVddMv  = 3000;

static inline void timedTaskSleep(uint32_t ms) {
  uint32_t s0 = NRF_RTC2->COUNTER & 0xFFFFFFUL;
  ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(ms));
  pwrSleepTicks += (NRF_RTC2->COUNTER - s0) & 0xFFFFFFUL;
}

// Hardware 32.768 kHz RTC2 (free on nRF52840: SoftDevice=RTC0, FreeRTOS=RTC1).
// Gives 30.5 us resolution at 0.1 uA and NEVER stops during FreeRTOS tickless sleep.
static void setupRtc2Micros() {
  NRF_RTC2->TASKS_STOP  = 1;
  NRF_RTC2->TASKS_CLEAR = 1;
  NRF_RTC2->PRESCALER   = 0; // 32768 Hz -> 30.517578 us / tick
  NRF_RTC2->TASKS_START = 1;
}

// Monotonic 32-bit microsecond clock with 24-bit RTC2 wrap tracking (zero 512s glitch).
// Called strictly from GPIOTE_IRQHandler (single-context, lock-free).
static uint32_t microsNow() {
  static uint32_t rtcLastCnt    = 0;
  static uint64_t rtcTotalTicks = 0;

  uint32_t cnt   = NRF_RTC2->COUNTER & 0xFFFFFFUL;
  uint32_t delta = (cnt - rtcLastCnt) & 0xFFFFFFUL;
  rtcLastCnt = cnt;
  rtcTotalTicks += delta;
  return (uint32_t)((rtcTotalTicks * 15625ULL) >> 9);
}

// Put onboard P25Q16H QSPI flash into Deep Power-Down (0xB9) to save ~20 uA standby current.
static void sleepQspiFlash() {
  constexpr uint8_t P0_QSPI_DI   = 20;
  constexpr uint8_t P0_QSPI_SCK  = 21;
  constexpr uint8_t P0_QSPI_WP   = 22;
  constexpr uint8_t P0_QSPI_HOLD = 23;
  constexpr uint8_t P0_QSPI_DO   = 24;
  constexpr uint8_t P0_QSPI_CSN  = 25;

  const uint32_t outMask = (1UL << P0_QSPI_DI) | (1UL << P0_QSPI_SCK) |
                           (1UL << P0_QSPI_WP) | (1UL << P0_QSPI_HOLD) | (1UL << P0_QSPI_CSN);
  NRF_P0->PIN_CNF[P0_QSPI_DO] = (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
                                (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos);
  NRF_P0->OUTSET = (1UL << P0_QSPI_WP) | (1UL << P0_QSPI_HOLD) | (1UL << P0_QSPI_CSN);
  NRF_P0->OUTCLR = (1UL << P0_QSPI_SCK) | (1UL << P0_QSPI_DI);
  NRF_P0->DIRSET = outMask;
  delayMicroseconds(5);

  // Assert CSN low and clock out 0xB9 (Deep Power-Down) MSB-first
  NRF_P0->OUTCLR = (1UL << P0_QSPI_CSN);
  delayMicroseconds(1);
  uint8_t cmd = 0xB9;
  for (int bit = 7; bit >= 0; bit--) {
    if ((cmd >> bit) & 1U) NRF_P0->OUTSET = (1UL << P0_QSPI_DI);
    else                   NRF_P0->OUTCLR = (1UL << P0_QSPI_DI);
    delayMicroseconds(1);
    NRF_P0->OUTSET = (1UL << P0_QSPI_SCK);
    delayMicroseconds(1);
    NRF_P0->OUTCLR = (1UL << P0_QSPI_SCK);
  }
  NRF_P0->OUTSET = (1UL << P0_QSPI_CSN);
  delayMicroseconds(10);

  // Disconnect unused QSPI data/clock pins while keeping CSN driven HIGH
  const uint8_t unusedPins[] = {P0_QSPI_DI, P0_QSPI_SCK, P0_QSPI_WP, P0_QSPI_HOLD, P0_QSPI_DO};
  for (uint8_t p : unusedPins) {
    NRF_P0->DIRCLR     = (1UL << p);
    NRF_P0->PIN_CNF[p] = (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
                         (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos);
  }
}

// Read internal VDD voltage (2xAA on 3V3 pin) via nRF52840 SAADC (Errata 86 clean shutdown).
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

  // ~4 ms timeout in 32.768 kHz RTC2 ticks (131 * 30.5 us = 4.0 ms)
  uint32_t t0 = NRF_RTC2->COUNTER & 0xFFFFFFUL;
  NRF_SAADC->EVENTS_STARTED = 0;
  NRF_SAADC->TASKS_START = 1;
  while (!NRF_SAADC->EVENTS_STARTED && (((NRF_RTC2->COUNTER - t0) & 0xFFFFFFUL) < 131UL)) {}

  t0 = NRF_RTC2->COUNTER & 0xFFFFFFUL;
  NRF_SAADC->EVENTS_END = 0;
  NRF_SAADC->TASKS_SAMPLE = 1;
  while (!NRF_SAADC->EVENTS_END && (((NRF_RTC2->COUNTER - t0) & 0xFFFFFFUL) < 131UL)) {}

  // Errata 86: wait for EVENTS_STOPPED before disabling SAADC to prevent ~200 uA leak
  t0 = NRF_RTC2->COUNTER & 0xFFFFFFUL;
  NRF_SAADC->EVENTS_STOPPED = 0;
  NRF_SAADC->TASKS_STOP = 1;
  while (!NRF_SAADC->EVENTS_STOPPED && (((NRF_RTC2->COUNTER - t0) & 0xFFFFFFUL) < 131UL)) {}
  NRF_SAADC->ENABLE = SAADC_ENABLE_ENABLE_Disabled;

  int32_t sample = (raw < 0) ? 0 : (int32_t)raw;
  // 10-bit, 0.6V ref, 1/6 gain => full scale 3.6V -> mV = sample * 3600 / 1024
  int32_t mv = (sample * 3600L) / 1024L;
  pwrLastVddMv = (uint32_t)mv;
  if (mv <= 2100) return 0;
  if (mv >= 3000) return 100;
  return (uint8_t)(((mv - 2100L) * 100L) / 900L);
}

// Direct Port 0 OpenTherm pin callbacks (fast ~31 ns register access)
static bool readThermostatTx()       { return (NRF_P0->IN & MASK_THERM_TX) != 0; }
static void writeBoilerTx(bool high) { if (high) NRF_P0->OUTSET = MASK_BOILER_TX; else NRF_P0->OUTCLR = MASK_BOILER_TX; }
static bool readBoilerRx()           { return (NRF_P0->IN & MASK_BOILER_RX) != 0; }
static void writeThermostatRx(bool hi) {
  // Hardware open-drain (DRIVE_S0D1): OUT=1 disconnects pin (392 pull-up), OUT=0 pulls low
  if (hi) NRF_P0->OUTSET = MASK_THERM_RX;
  else    NRF_P0->OUTCLR = MASK_THERM_RX;
}
static void delayUs(uint32_t us) {
  if (us >= 2000UL) {
    uint32_t s0 = NRF_RTC2->COUNTER & 0xFFFFFFUL;
    vTaskDelay(pdMS_TO_TICKS(us / 1000UL));
    pwrSleepTicks += (NRF_RTC2->COUNTER - s0) & 0xFFFFFFUL;
    uint32_t rem = us % 1000UL;
    if (rem) delayMicroseconds(rem);
  } else {
    delayMicroseconds(us);
  }
}

// Hardware NRF_PWM0 EasyDMA Manchester TX (1 MHz, COUNTERTOP=1000 -> 1000 us/bit, 68B RAM)
static uint16_t      pwmSeq[34]; // Start bit (1) + 32 data bits + Stop bit (1)
static volatile bool pwmTxDone = true;

extern "C" void PWM0_IRQHandler(void) {
  if (NRF_PWM0->EVENTS_STOPPED) {
    NRF_PWM0->EVENTS_STOPPED = 0;
    (void)NRF_PWM0->EVENTS_STOPPED;
    NRF_PWM0->ENABLE = PWM_ENABLE_ENABLE_Disabled;
    NRF_PWM0->PSEL.OUT[0] = 0xFFFFFFFFUL;
    pwmTxDone = true;
    if (loopTaskHandle) {
      BaseType_t hpw = pdFALSE;
      vTaskNotifyGiveFromISR(loopTaskHandle, &hpw);
      portYIELD_FROM_ISR(hpw);
    }
  }
  __DSB();
}

static void sendOpenThermPwm(uint8_t p0Pin, uint32_t frame32, bool idleHigh, bool invert) {
  auto enc = [&](bool bit) -> uint16_t {
    bool hiFirst = invert ? !bit : bit;
    return hiFirst ? (0x8000U | 500U) : 500U;
  };
  pwmSeq[0] = enc(true); // Start bit
  for (int i = 0; i < 32; i++) {
    pwmSeq[1 + i] = enc(((frame32 >> (31 - i)) & 1UL) != 0);
  }
  pwmSeq[33] = enc(true); // Stop bit

  // Pre-set GPIO idle level so pin returns seamlessly to idle when PWM0 stops
  if (idleHigh) NRF_P0->OUTSET = (1UL << p0Pin);
  else          NRF_P0->OUTCLR = (1UL << p0Pin);

  NRF_PWM0->ENABLE          = PWM_ENABLE_ENABLE_Disabled;
  NRF_PWM0->PSEL.OUT[0]     = p0Pin;
  NRF_PWM0->PSEL.OUT[1]     = 0xFFFFFFFFUL;
  NRF_PWM0->PSEL.OUT[2]     = 0xFFFFFFFFUL;
  NRF_PWM0->PSEL.OUT[3]     = 0xFFFFFFFFUL;
  NRF_PWM0->MODE            = PWM_MODE_UPDOWN_Up;
  NRF_PWM0->PRESCALER       = PWM_PRESCALER_PRESCALER_DIV_16; // 1 MHz = 1 us/tick
  NRF_PWM0->COUNTERTOP      = 1000;                           // 1000 us / OpenTherm bit
  NRF_PWM0->LOOP            = 0;
  NRF_PWM0->DECODER         = (PWM_DECODER_LOAD_Common << PWM_DECODER_LOAD_Pos) |
                              (PWM_DECODER_MODE_RefreshCount << PWM_DECODER_MODE_Pos);
  NRF_PWM0->SEQ[0].PTR      = (uint32_t)pwmSeq;
  NRF_PWM0->SEQ[0].CNT      = 34;
  NRF_PWM0->SEQ[0].REFRESH  = 0;
  NRF_PWM0->SEQ[0].ENDDELAY = 0;
  NRF_PWM0->SHORTS          = PWM_SHORTS_SEQEND0_STOP_Msk;
  NRF_PWM0->EVENTS_SEQEND[0] = 0;
  NRF_PWM0->EVENTS_STOPPED   = 0;
  NRF_PWM0->INTEN            = PWM_INTEN_STOPPED_Msk;

  NVIC_ClearPendingIRQ(PWM0_IRQn);
  NVIC_SetPriority(PWM0_IRQn, 3);
  NVIC_EnableIRQ(PWM0_IRQn);

  pwrPwmTxCnt++;
  pwmTxDone = false;
  NRF_PWM0->ENABLE = PWM_ENABLE_ENABLE_Enabled;
  NRF_PWM0->TASKS_SEQSTART[0] = 1;

  // Sleep in FreeRTOS tickless mode while PWM0 EasyDMA transmits all 34 bits (34 ms) in hardware
  uint32_t t0 = millis();
  while (!pwmTxDone && (millis() - t0 < 60UL)) {
    timedTaskSleep(40);
  }
  if (!pwmTxDone) {
    NRF_PWM0->TASKS_STOP = 1;
    NRF_PWM0->ENABLE = PWM_ENABLE_ENABLE_Disabled;
    NRF_PWM0->PSEL.OUT[0] = 0xFFFFFFFFUL;
    pwmTxDone = true;
  }
}

static void sendBoilerTxPwm(uint32_t frame32, bool idleHigh, bool invert) {
  sendOpenThermPwm(P0_BOILER_TX, frame32, idleHigh, invert);
}

static void sendThermostatRxPwm(uint32_t frame32, bool idleHigh, bool invert) {
  sendOpenThermPwm(P0_THERM_RX, frame32, idleHigh, invert);
}

static OpenThermMitm mitm = {
  { readThermostatTx, writeBoilerTx, readBoilerRx, writeThermostatRx, microsNow, delayUs,
    sendBoilerTxPwm, sendThermostatRxPwm }
};

// GPIOTE PORT (PIN_CNF.SENSE) interrupt state (~0.5 uA instead of ~450 uA GPIOTE IN)
static volatile bool lastThermLvl = false;
static volatile bool lastBoilLvl  = true;

static inline void armPinSense(uint8_t pin, uint32_t pullCfg, bool currentHigh) {
  uint32_t sense = currentHigh ? GPIO_PIN_CNF_SENSE_Low : GPIO_PIN_CNF_SENSE_High;
  NRF_P0->PIN_CNF[pin] = (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
                         (GPIO_PIN_CNF_INPUT_Connect << GPIO_PIN_CNF_INPUT_Pos) |
                         (pullCfg << GPIO_PIN_CNF_PULL_Pos) |
                         (sense << GPIO_PIN_CNF_SENSE_Pos);
}

static void setupOpenThermPortIrq() {
  uint32_t in = NRF_P0->IN;
  lastThermLvl = (in & MASK_THERM_TX) != 0;
  lastBoilLvl  = (in & MASK_BOILER_RX) != 0;

  armPinSense(P0_THERM_TX, GPIO_PIN_CNF_PULL_Disabled, lastThermLvl);
  armPinSense(P0_BOILER_RX, GPIO_PIN_CNF_PULL_Pullup, lastBoilLvl);

  NRF_P0->DETECTMODE     = GPIO_DETECTMODE_DETECTMODE_Default;
  NRF_GPIOTE->EVENTS_PORT = 0;
  NRF_GPIOTE->INTENSET    = GPIOTE_INTENSET_PORT_Msk;

  NVIC_DisableIRQ(GPIOTE_IRQn);
  NVIC_ClearPendingIRQ(GPIOTE_IRQn);
  NVIC_SetPriority(GPIOTE_IRQn, 3); // Compatible with SoftDevice S140 & FreeRTOS FromISR (>= 2)
  NVIC_EnableIRQ(GPIOTE_IRQn);
}

extern "C" void GPIOTE_IRQHandler(void) {
  NRF_GPIOTE->EVENTS_PORT = 0;
  (void)NRF_GPIOTE->EVENTS_PORT;

  for (int iter = 0; iter < 4; iter++) {
    bool changed = false;
    uint32_t in = NRF_P0->IN;

    bool tLvl = (in & MASK_THERM_TX) != 0;
    if (tLvl != lastThermLvl) {
      lastThermLvl = tLvl;
      armPinSense(P0_THERM_TX, GPIO_PIN_CNF_PULL_Disabled, tLvl);
      mitm.onThermostatTxChange();
      changed = true;
    }

    bool bLvl = (in & MASK_BOILER_RX) != 0;
    if (bLvl != lastBoilLvl) {
      lastBoilLvl = bLvl;
      armPinSense(P0_BOILER_RX, GPIO_PIN_CNF_PULL_Pullup, bLvl);
      mitm.onBoilerRxChange();
      changed = true;
    }

    if (!changed) break;
  }

  if (loopTaskHandle && (mitm.thermRx.frameReady || mitm.boilerRx.frameReady)) {
    BaseType_t hpw = pdFALSE;
    vTaskNotifyGiveFromISR(loopTaskHandle, &hpw);
    portYIELD_FROM_ISR(hpw);
  }
  __DSB();
}

// Deferred thread-safe slots for BLE Scanner & GATT Write callbacks
static uint8_t          pendingBeacon[31];
static volatile uint8_t pendingBeaconLen = 0;
static uint8_t          pendingGatt[64];
static volatile uint8_t pendingGattLen   = 0;

static uint8_t  bthomePacketId  = 0;
static uint8_t  bthomeSlot      = 0;
static uint8_t  lastBeaconSeq   = 0;
static OtBeaconStats beaconStats;
static uint32_t lastAdvMs       = 0;
static uint32_t advCalls        = 0;
static uint32_t advSkipConn     = 0;
static uint32_t advSetErr       = 0;

// Bluefruit's BLEAdvertising::_start() keeps a function-static ble_gap_adv_data_t whose length is captured on the
// FIRST start only, so a later, longer payload would be truncated (boot starts with flags only = 3 bytes).
// Update the payload directly through the SoftDevice instead; while advertising, SD v6+ requires new buffers on
// every update, hence the double buffering.
static uint8_t advBuf[2][BLE_GAP_ADV_SET_DATA_SIZE_MAX];
static uint8_t srBuf[2][BLE_GAP_ADV_SET_DATA_SIZE_MAX];
static uint8_t advBufIdx = 0;

static bool setAdvPayload(const uint8_t* svc, size_t svcLen) {
  uint8_t* a = advBuf[advBufIdx];
  uint8_t* s = srBuf[advBufIdx];
  size_t i = 0;
  a[i++] = 2;
  a[i++] = BLE_GAP_AD_TYPE_FLAGS;
  a[i++] = BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE;
  if (svcLen > 0) {
    if (i + 2 + svcLen > BLE_GAP_ADV_SET_DATA_SIZE_MAX) return false;
    a[i++] = (uint8_t)(svcLen + 1);
    a[i++] = BLE_GAP_AD_TYPE_SERVICE_DATA;
    memcpy(a + i, svc, svcLen);
    i += svcLen;
  }
  uint8_t sl = Bluefruit.ScanResponse.count();
  memcpy(s, Bluefruit.ScanResponse.getData(), sl);
  ble_gap_adv_data_t d;
  d.adv_data.p_data      = a;
  d.adv_data.len         = (uint16_t)i;
  d.scan_rsp_data.p_data = s;
  d.scan_rsp_data.len    = sl;
  uint8_t hdl = 0; // The SoftDevice supports a single advertising set (handle 0, configured by Bluefruit)
  uint32_t err = sd_ble_gap_adv_set_configure(&hdl, &d, NULL);
  advBufIdx ^= 1U;
  return err == NRF_SUCCESS;
}
static uint32_t bootResetReas   = 0;
static uint32_t lastStatMs      = 0;

static void onBleScanRx(ble_gap_evt_adv_report_t* report) {
  uint8_t buf[31];
  uint8_t len = Bluefruit.Scanner.parseReportByType(report, BLE_GAP_AD_TYPE_MANUFACTURER_SPECIFIC_DATA, buf, sizeof(buf));
  if (len >= 12 && buf[0] == 0xFF && buf[1] == 0xFF && buf[2] == 'O' && buf[3] == 'T') {
    taskENTER_CRITICAL();
    memcpy(pendingBeacon, buf, len);
    pendingBeaconLen = len;
    taskEXIT_CRITICAL();
    if (loopTaskHandle) xTaskNotifyGive(loopTaskHandle);
  }
  Bluefruit.Scanner.resume();
}

static const char* dirName(uint8_t d) {
  if (d == DIR_THERM_TO_ESP)  return "T->E";
  if (d == DIR_ESP_TO_BOILER) return "E->B";
  if (d == DIR_BOILER_TO_ESP) return "B->E";
  return "E->T";
}

static void bleNotifyLine(const char* line) {
  if (!Bluefruit.connected() || !otStatChar.notifyEnabled() || !line) return;
  char buf[128];
  size_t len = strlen(line);
  if (len > sizeof(buf) - 2) len = sizeof(buf) - 2;
  memcpy(buf, line, len);
  buf[len] = '\n';
  otStatChar.notify(buf, (uint16_t)(len + 1));
}

static void onBleLogFrame(const FrameLogEntry& e) {
  if (!Bluefruit.connected() || !otStatChar.notifyEnabled()) return;
  OpenThermFrame f = otDecode(e.raw);
  char bLine[64];
  snprintf(bLine, sizeof(bLine), "%s %s %03u(%s) 0x%04X %.1f %s",
           dirName(e.dir), otMsgTypeName(f.type), f.id, otIdName(f.id),
           f.value, otToFloat(f.value), f.parityOk ? "OK" : "BAD");
  bleNotifyLine(bLine);
}

// "SCAN:033 READ_ACK 0x1D33 OK", indexed: "SCAN:011[05] READ_ACK 0x0524 OK", no reply: "... NO_REPLY"
static void onBleScanResult(uint8_t id, uint16_t reqData, uint32_t rawRep, bool done) {
  if (!Bluefruit.connected() || !otStatChar.notifyEnabled()) return;
  if (done) { bleNotifyLine("SCAN:DONE"); return; }
  char tag[16];
  if (mitm.scanIndexed) snprintf(tag, sizeof(tag), "%03u[%02u]", id, (unsigned)(reqData >> 8));
  else                  snprintf(tag, sizeof(tag), "%03u", id);
  char line[64];
  if (rawRep == 0) {
    snprintf(line, sizeof(line), "SCAN:%s NO_REPLY", tag);
  } else {
    OpenThermFrame f = otDecode(rawRep);
    snprintf(line, sizeof(line), "SCAN:%s %s 0x%04X %s",
             tag, otMsgTypeName(f.type), f.value, f.parityOk ? "OK" : "BAD");
  }
  bleNotifyLine(line);
}

// Queue GATT command from Bluefruit callback context to main loop()
static void onGattCmdWrite(uint16_t connHdl, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  (void)connHdl; (void)chr;
  if (!data || len == 0) return;
  uint8_t n = (len > sizeof(pendingGatt)) ? (uint8_t)sizeof(pendingGatt) : (uint8_t)len;
  taskENTER_CRITICAL();
  memcpy(pendingGatt, data, n);
  pendingGattLen = n;
  taskEXIT_CRITICAL();
  if (loopTaskHandle) xTaskNotifyGive(loopTaskHandle);
}

static uint8_t  cachedBatPct  = 100;
static uint32_t lastBatReadMs = 0;

static uint8_t getCachedBatteryPct(uint32_t nowMs) {
  if (lastBatReadMs == 0 || (nowMs - lastBatReadMs >= 300000UL)) { // 5-minute SAADC cache
    lastBatReadMs = nowMs ? nowMs : 1;
    cachedBatPct = readVddBatteryPct();
  }
  return cachedBatPct;
}

// Compute datasheet-calibrated power estimate from live RTC2 sleep ticks & PWM0 burst count
static void buildPowerReport(char* out, size_t maxLen, uint32_t nowMs) {
  cachedBatPct = readVddBatteryPct();
  lastBatReadMs = nowMs ? nowMs : 1;

  uint32_t upMs    = (nowMs > pwrStartMs) ? (nowMs - pwrStartMs) : 1UL;
  uint64_t sleepUs = (pwrSleepTicks * 15625ULL) >> 9;
  uint64_t upUs    = (uint64_t)upMs * 1000ULL;
  if (sleepUs > upUs) sleepUs = upUs;

  uint32_t edges = (mitm.thermostatEdges + mitm.boilerEdges) - pwrEdgesBase;
  uint64_t cpuUs = (upUs - sleepUs) + (uint64_t)edges * 2ULL; // ~2 us per GPIOTE PORT ISR edge
  if (cpuUs > upUs) cpuUs = upUs;

  uint64_t pwmUs = (uint64_t)pwrPwmTxCnt * 34000ULL;
  if (pwmUs > upUs) pwmUs = upUs;

  // nRF52840 PS v1.1 (3.0V, DC-DC ON): base=12uA, cpu=3300uA, pwm+hfint=400uA, scan 10%=460uA, adv 100ms +4dBm=70uA
  uint32_t uaBase = 12;
  uint32_t uaCpu  = (uint32_t)((3300ULL * cpuUs) / upUs);
  uint32_t uaPwm  = (uint32_t)((400ULL * pwmUs) / upUs);
  uint32_t uaScan = 460;
  uint32_t uaAdv  = Bluefruit.connected() ? 45 : 70;
  uint32_t estUa  = uaBase + uaCpu + uaPwm + uaScan + uaAdv;
  uint32_t months = (estUa > 0) ? (2500000UL / (estUa * 720UL)) : 99UL; // 2xAA 2500 mAh

  uint32_t cpuPctX100 = (uint32_t)((cpuUs * 10000ULL) / upUs);
  uint32_t pwmPctX10  = (uint32_t)((pwmUs * 1000ULL) / upUs);

  snprintf(out, maxLen,
           "PWR: up=%lus vdd=%lumV cpu=%lu.%02lu%% pwm=%lu.%lu%% tx=%lu wk=%lu est=%luuA (~%lum)",
           (unsigned long)(upMs / 1000UL),
           (unsigned long)pwrLastVddMv,
           (unsigned long)(cpuPctX100 / 100UL), (unsigned long)(cpuPctX100 % 100UL),
           (unsigned long)(pwmPctX10 / 10UL), (unsigned long)(pwmPctX10 % 10UL),
           (unsigned long)pwrPwmTxCnt,
           (unsigned long)pwrLoopWakes,
           (unsigned long)estUa,
           (unsigned long)months);
}

// 300-second hardware Watchdog (runs on 32.768 kHz LFCLK, ~0.1 uA) — safe across 180s BLE OTA
static void setupWatchdog300s() {
  if ((NRF_WDT->RUNSTATUS & WDT_RUNSTATUS_RUNSTATUS_Msk) == 0) {
    NRF_WDT->CONFIG      = (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos) |
                           (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos);
    NRF_WDT->CRV         = 300UL * 32768UL; // 300 seconds
    NRF_WDT->RREN        = WDT_RREN_RR0_Enabled << WDT_RREN_RR0_Pos;
    NRF_WDT->TASKS_START = 1;
  }
}

static inline void feedWatchdog() {
  NRF_WDT->RR[0] = WDT_RR_RR_Reload;
}

static const uint8_t BLE_FALLBACK_MAGIC = 0xB1;
static uint8_t blePeriphMax = 1;

static bool advAllowed() {
  return Bluefruit.Periph.connected() < blePeriphMax;
}

static void updateBTHomeAdvertising(uint32_t nowMs) {
  advCalls++;
  if (!advAllowed()) { advSkipConn++; return; } // No free peripheral link: the SoftDevice cannot advertise

  lastAdvMs = nowMs;

  uint8_t svcData[28];
  // 16-bit Service Data UUID 0xFCD2 (little-endian: 0xD2, 0xFC) + 4-slot BTHome v2 payload (<= 24 B)
  svcData[0] = 0xD2;
  svcData[1] = 0xFC;

  // Pick the next slot whose OpenTherm data is already known (no boot-time zeros in Home Assistant)
  size_t n = 0;
  for (uint8_t tries = 0; tries < 4 && n == 0; tries++) {
    uint8_t slot = bthomeSlot;
    bthomeSlot = (bthomeSlot + 1U) % 4U;
    if (!bthomeSlotReady(slot, mitm.cache, nowMs)) continue;
    uint8_t pid = (uint8_t)(bthomePacketId + 1U);
    if (slot == 0) {
      uint32_t vdd = pwrLastVddMv ? pwrLastVddMv : 3000UL;
      n = buildBTHomeTemps(svcData + 2, sizeof(svcData) - 2, pid, mitm.cache, vdd);
    } else if (slot == 1) {
      n = buildBTHomeBoiler(svcData + 2, sizeof(svcData) - 2, pid, getCachedBatteryPct(nowMs), mitm.cache);
    } else if (slot == 2) {
      n = buildBTHomeCounts(svcData + 2, sizeof(svcData) - 2, pid, mitm.cache, mitm.cmd.active);
    } else {
      n = buildBTHomeExtra(svcData + 2, sizeof(svcData) - 2, pid, mitm.cache);
    }
    if (n > 0) bthomePacketId = pid;
  }

  if (!Bluefruit.Advertising.isRunning()) {
    // Bluefruit only starts the (connectable) advertising set; its payload is replaced right below
    Bluefruit.Advertising.restartOnDisconnect(true);
    Bluefruit.Advertising.setInterval(160, 192); // 100 ms .. 120 ms (~9-10 broadcasts per 1s slot)
    if (!Bluefruit.Advertising.start(0)) {
      delay(25);
      Bluefruit.Advertising.start(0);
    }
  }
  if (!setAdvPayload(svcData, n > 0 ? 2 + n : 0)) advSetErr++; // <= 24B (+3B flags +4B AD/UUID <= 31B)
}

// 2 peripheral links: while one client (Home Assistant, ble_tool) is connected, the free link keeps
// the connectable BTHome advertising running, so HA sensors never freeze during a GATT command.
// If the SoftDevice cannot fit 2 links in the linker's RAM reservation, begin() fails: we mark it in
// GPREGRET2 and soft-reset into the proven 1-link configuration, so BLE (and OTA) is never lost.
static void beginBle() {
  bool fallback = (NRF_POWER->GPREGRET2 == BLE_FALLBACK_MAGIC); // SoftDevice not enabled yet: direct access is fine
  NRF_POWER->GPREGRET2 = 0;
  if (!fallback) {
    Bluefruit.configPrphBandwidth(BANDWIDTH_HIGH); // MTU 128: a full OpenTherm log line still fits in 1 notify
    if (Bluefruit.begin(2, 1)) { blePeriphMax = 2; return; }
    sd_power_gpregret_set(1, BLE_FALLBACK_MAGIC); // SoftDevice is enabled now: POWER is restricted
    sd_nvic_SystemReset();
  }
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX); // Larger MTU so full OpenTherm log lines fit in 1 notify
  Bluefruit.begin(1, 1); // 1 peripheral (BTHome/GATT/DFU) + 1 central (Shelly beacon scanner)
  blePeriphMax = 1;
}

static void setupBle() {
  Bluefruit.autoConnLed(false);
  beginBle();
  sd_power_dcdc_mode_set(NRF_POWER_DCDC_ENABLE); // Enable internal DC-DC (~35-40% radio/CPU savings)
  Bluefruit.setTxPower(4);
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
  otStatChar.setMaxLen(96);
  otStatChar.begin();

  // Passive scanner for the Shelly BLE.advertiseOnce() command beacon bursts
  Bluefruit.Scanner.setRxCallback(onBleScanRx);
  Bluefruit.Scanner.restartOnDisconnect(true);
  Bluefruit.Scanner.setInterval(1600, 160); // 100ms window every 1s (10% duty): the Shelly repeats each command 5x over ~6s
  Bluefruit.Scanner.useActiveScan(false);
  Bluefruit.Scanner.start(0);

  Bluefruit.Advertising.clearData();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.ScanResponse.clearData();
  Bluefruit.ScanResponse.addName();

  getCachedBatteryPct(millis()); // Populate pwrLastVddMv immediately on boot
  updateBTHomeAdvertising(millis());
}

// Persistent settings in the internal flash (LittleFS, shared with Bluefruit bonding).
// Only the DHW setpoint for now: it survives reboots and Shelly/BLE outages.
// Written only when the value changed and stayed stable for 30 s (flash wear, ~85 ms CPU stall).
static const char*    CFG_PATH       = "/otcfg.bin";
static const uint32_t CFG_MAGIC      = 0x4F544331UL; // "OTC1"
static const uint32_t CFG_SETTLE_MS  = 30000UL;
struct PersistCfg { uint32_t magic; uint8_t dhwSet; uint8_t pad[3]; };
static uint8_t  cfgSavedDhw   = 0;
static uint8_t  cfgSeenDhw    = 0;
static uint32_t cfgChangedMs  = 0;

static void loadPersistCfg() {
  using namespace Adafruit_LittleFS_Namespace;
  InternalFS.begin();
  PersistCfg cfg = {};
  File f(InternalFS);
  if (f.open(CFG_PATH, FILE_O_READ)) {
    if (f.read(&cfg, sizeof(cfg)) == (int)sizeof(cfg) && cfg.magic == CFG_MAGIC &&
        cfg.dhwSet >= 30 && cfg.dhwSet <= 65) {
      mitm.cmd.dhwSetpoint = (float)cfg.dhwSet;
    }
    f.close();
  }
  cfgSavedDhw = cfgSeenDhw = (uint8_t)(mitm.cmd.dhwSetpoint + 0.5f);
}

static void maybeSavePersistCfg(uint32_t nowMs) {
  using namespace Adafruit_LittleFS_Namespace;
  uint8_t dhw = (uint8_t)(mitm.cmd.dhwSetpoint + 0.5f);
  if (dhw != cfgSeenDhw) { cfgSeenDhw = dhw; cfgChangedMs = nowMs; return; }
  if (dhw == cfgSavedDhw || nowMs - cfgChangedMs < CFG_SETTLE_MS) return;
  if (dhw < 30 || dhw > 65) return;
  PersistCfg cfg = { CFG_MAGIC, dhw, {0, 0, 0} };
  InternalFS.remove(CFG_PATH);
  File f(InternalFS);
  if (f.open(CFG_PATH, FILE_O_WRITE)) {
    f.write((const uint8_t*)&cfg, sizeof(cfg));
    f.close();
  }
  cfgSavedDhw = dhw; // even on failure: never retry in a tight loop
}

void setup() {
  bootResetReas = NRF_POWER->RESETREAS; // bit0 pin, bit1 WDT, bit2 soft reset, bit3 lockup
  NRF_POWER->RESETREAS = 0xFFFFFFFFUL;
  // Active-LOW onboard RGB LEDs: brief 200ms green boot blink, then all OFF for 2xAA battery life
  pinMode(LED_RED, OUTPUT);   digitalWrite(LED_RED, HIGH);
  pinMode(LED_BLUE, OUTPUT);  digitalWrite(LED_BLUE, HIGH);
  pinMode(LED_GREEN, OUTPUT); digitalWrite(LED_GREEN, LOW);
  delay(200);
  digitalWrite(LED_GREEN, HIGH);

  sleepQspiFlash();

  // Configure OpenTherm I/O directions cleanly via Port 0 registers
  NRF_P0->PIN_CNF[P0_THERM_TX]  = (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
                                  (GPIO_PIN_CNF_INPUT_Connect << GPIO_PIN_CNF_INPUT_Pos) |
                                  (GPIO_PIN_CNF_PULL_Disabled << GPIO_PIN_CNF_PULL_Pos);
  NRF_P0->PIN_CNF[P0_BOILER_TX] = (GPIO_PIN_CNF_DIR_Output << GPIO_PIN_CNF_DIR_Pos) |
                                  (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos);
  NRF_P0->PIN_CNF[P0_BOILER_RX] = (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
                                  (GPIO_PIN_CNF_INPUT_Connect << GPIO_PIN_CNF_INPUT_Pos) |
                                  (GPIO_PIN_CNF_PULL_Pullup << GPIO_PIN_CNF_PULL_Pos);
  NRF_P0->OUTSET                = MASK_THERM_RX; // Idle released (392 pull-up)
  NRF_P0->PIN_CNF[P0_THERM_RX]  = (GPIO_PIN_CNF_DIR_Output << GPIO_PIN_CNF_DIR_Pos) |
                                  (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos) |
                                  (GPIO_PIN_CNF_PULL_Disabled << GPIO_PIN_CNF_PULL_Pos) |
                                  (GPIO_PIN_CNF_DRIVE_S0D1 << GPIO_PIN_CNF_DRIVE_Pos);

  loopTaskHandle = xTaskGetCurrentTaskHandle();

  mitm.mode = MODE_MITM; // Transparent passthrough to real boiler until Shelly/GATT override (switchable to fake/mirror)
  mitm.onLogFrame = onBleLogFrame;
  mitm.onScanResult = onBleScanResult;
  mitm.start();

  setupBle();
  loadPersistCfg(); // after Bluefruit.begin(): InternalFS is already mounted for bonding
  setupRtc2Micros(); // Start after Bluefruit.begin() so 32.768 kHz LFCLK is already running
  pwrStartMs   = millis();
  pwrEdgesBase = 0;
  setupWatchdog300s();
  setupOpenThermPortIrq();
}

void loop() {
  feedWatchdog();
  pwrLoopWakes++;
  uint32_t now = millis();

  // 1) Drain deferred Shelly BLE beacon commands safely in loop() context
  if (pendingBeaconLen > 0) {
    uint8_t localBuf[31];
    taskENTER_CRITICAL();
    uint8_t n = pendingBeaconLen;
    if (n > 0) {
      memcpy(localBuf, pendingBeacon, n);
      pendingBeaconLen = 0;
    }
    taskEXIT_CRITICAL();
    if (n >= 12 && otApplyBleBeacon(mitm, localBuf, n, lastBeaconSeq, now)) {
      otCountBeacon(beaconStats, lastBeaconSeq, now);
      char stat[48];
      otBuildGattStatus(stat, sizeof(stat), mitm);
      otStatChar.write(stat);
    }
  }

  // 2) Drain deferred BLE GATT commands safely in loop() context
  if (pendingGattLen > 0) {
    char localCmd[65];
    taskENTER_CRITICAL();
    uint8_t n = pendingGattLen;
    if (n > 0) {
      memcpy(localCmd, pendingGatt, n);
      pendingGattLen = 0;
    }
    taskEXIT_CRITICAL();
    localCmd[n] = '\0';
    if (n > 0) {
      const char* cmd = localCmd;
      while (*cmd == ' ' || *cmd == '\t' || *cmd == '\r' || *cmd == '\n') cmd++;
      if (strncmp(cmd, "pwr=1", 5) == 0) {
        char pwrLine[128];
        buildPowerReport(pwrLine, sizeof(pwrLine), now);
        otStatChar.write(pwrLine);
        bleNotifyLine(pwrLine);
        char pktLine[96];
        snprintf(pktLine, sizeof(pktLine), "PKT: rx=%lu lost=%lu resync=%lu maxgap=%lus",
                 (unsigned long)beaconStats.rx, (unsigned long)beaconStats.lost,
                 (unsigned long)beaconStats.resync, (unsigned long)(beaconStats.maxGapMs / 1000UL));
        bleNotifyLine(pktLine);
      } else if (strncmp(cmd, "pwr=0", 5) == 0) {
        beaconStats   = OtBeaconStats();
        pwrStartMs    = now;
        pwrSleepTicks = 0;
        pwrPwmTxCnt   = 0;
        pwrLoopWakes  = 0;
        pwrEdgesBase  = mitm.thermostatEdges + mitm.boilerEdges;
        otStatChar.write("PWR: RESET");
        bleNotifyLine("PWR: RESET");
      } else if (strncmp(cmd, "dbg=1", 5) == 0) {
        const BoilerCache& c = mitm.cache;
        char dbg[128];
        snprintf(dbg, sizeof(dbg), "DBG now=%lu first=%lu rdy=%d%d%d%d conn=%u/%u adv=%d last=%lu calls=%lu skip=%lu err=%lu rst=%lX wk=%lu",
                 (unsigned long)now, (unsigned long)c.firstDataMs,
                 bthomeSlotReady(0, c, now) ? 1 : 0, bthomeSlotReady(1, c, now) ? 1 : 0, bthomeSlotReady(2, c, now) ? 1 : 0, bthomeSlotReady(3, c, now) ? 1 : 0,
                 (unsigned)Bluefruit.Periph.connected(), (unsigned)blePeriphMax, Bluefruit.Advertising.isRunning() ? 1 : 0, (unsigned long)lastAdvMs,
                 (unsigned long)advCalls, (unsigned long)advSkipConn, (unsigned long)advSetErr, (unsigned long)bootResetReas,
                 (unsigned long)pwrLoopWakes);
        otStatChar.write(dbg);
        bleNotifyLine(dbg);
      } else if (otApplyGattCommand(mitm, (const uint8_t*)localCmd, n, now)) {
        char stat[64];
        snprintf(stat, sizeof(stat), "OK: ");
        otBuildGattStatus(stat + 4, sizeof(stat) - 4, mitm);
        otStatChar.write(stat + 4);
        bleNotifyLine(stat);
      }
    }
  }

  // 3) Process OpenTherm frames & MITM / Fake Boiler / Scanner state machine
  mitm.loop(now);
  maybeSavePersistCfg(now);

  // 4) Fixed 1-second 4-packet round-robin BTHome v2 rotation & 10s GATT status refresh
  if (advAllowed() && (!Bluefruit.Advertising.isRunning() || (now - lastAdvMs >= 1000UL))) {
    updateBTHomeAdvertising(now);
  }
  if (now - lastStatMs >= 10000UL) {
    lastStatMs = now;
    char stat[48];
    otBuildGattStatus(stat, sizeof(stat), mitm);
    otStatChar.write(stat);
  }

  // 5) Event-driven FreeRTOS tickless sleep (GPIOTE PORT ISR / BLE commands wake immediately)
  uint32_t nextAdvIn = !advAllowed()
      ? 1000UL
      : ((now - lastAdvMs >= 1000UL) ? 0UL : (1000UL - (now - lastAdvMs)));
  uint32_t sleepMs = (nextAdvIn > 1000UL ? 1000UL : nextAdvIn);
  uint32_t otIn = mitm.msUntilNextAction(now); // bus timeouts, idle-gap injections, extra poll, watchdog expiry
  if (otIn < sleepMs) sleepMs = otIn;

  if (sleepMs > 0 &&
      !mitm.thermRx.frameReady && !mitm.boilerRx.frameReady &&
      pendingBeaconLen == 0 && pendingGattLen == 0) {
    timedTaskSleep(sleepMs);
  }
}
