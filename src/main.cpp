#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <ESPmDNS.h>
#include <esp_ota_ops.h>

#include "pins.h"
#include "opentherm_mitm.h"
#include "secrets.h" // Copy include/secrets.h.example to include/secrets.h

static const char* FW_VERSION = "0.1.0";

// ESP32 pin functions (on nRF52, only these 4 functions change)
static bool IRAM_ATTR readThermostatTx()         { return digitalRead(PIN_THERM_TX) != 0; }
static void IRAM_ATTR writeBoilerTx(bool high)   { digitalWrite(PIN_BOILER_TX, high ? HIGH : LOW); }
static bool IRAM_ATTR readBoilerRx()             { return digitalRead(PIN_BOILER_RX) != 0; }
static void IRAM_ATTR writeThermostatRx(bool hi) { digitalWrite(PIN_THERM_RX, hi ? HIGH : LOW); }

static OpenThermMitm mitm = {
  { readThermostatTx, writeBoilerTx, readBoilerRx, writeThermostatRx }
};

static WebServer server(80);
static bool otaSuccess = false;

void IRAM_ATTR handleThermostatPin() { mitm.onThermostatTxChange(); }
void IRAM_ATTR handleBoilerPin()     { mitm.onBoilerRxChange(); }

static void setupPins() {
  pinMode(PIN_THERM_TX, INPUT);
  pinMode(PIN_BOILER_TX, OUTPUT);
  pinMode(PIN_BOILER_RX, INPUT_PULLUP);
  pinMode(PIN_THERM_RX, OUTPUT_OPEN_DRAIN);

  mitm.start();

  attachInterrupt(digitalPinToInterrupt(PIN_THERM_TX), handleThermostatPin, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_BOILER_RX), handleBoilerPin, CHANGE);
}

static void onHomePage() {
  static const char PAGE[] PROGMEM =
    "<!doctype html><html><body style='font-family:sans-serif;max-width:400px;margin:2rem auto'>"
    "<h3>OpenTherm-MITM</h3>"
    "<p><a href='/status'>Status (JSON)</a></p>"
    "<form method='POST' action='/ota' enctype='multipart/form-data'>"
    "<input type='file' name='fw' accept='.bin' required> "
    "<button type='submit'>Update OTA</button></form>"
    "</body></html>";
  server.send_P(200, "text/html", PAGE);
}

static void onStatus() {
  char json[256];
  snprintf(json, sizeof(json),
    "{\"version\":\"%s\",\"uptime_s\":%lu,\"rssi\":%d,\"ip\":\"%s\","
    "\"passthrough\":%s,\"thermostat_edges\":%lu,\"boiler_edges\":%lu}",
    FW_VERSION,
    (unsigned long)(millis() / 1000UL),
    WiFi.RSSI(),
    WiFi.localIP().toString().c_str(),
    mitm.passthrough ? "true" : "false",
    (unsigned long)mitm.thermostatEdges,
    (unsigned long)mitm.boilerEdges);
  server.send(200, "application/json", json);
}

static void onReboot() {
  server.send(200, "application/json", "{\"ok\":true}");
  delay(250);
  ESP.restart();
}

static void onOtaFinish() {
  if (otaSuccess) {
    server.send(200, "application/json", "{\"ok\":true}");
    delay(300);
    ESP.restart();
  } else {
    server.send(500, "application/json", "{\"ok\":false}");
  }
}

static void onOtaUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    otaSuccess = false;
    Update.begin(UPDATE_SIZE_UNKNOWN);
  } else if (up.status == UPLOAD_FILE_WRITE) {
    Update.write(up.buf, up.currentSize);
  } else if (up.status == UPLOAD_FILE_END) {
    otaSuccess = Update.end(true);
  }
}

static void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(DEVICE_HOST);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000UL) {
    delay(250);
  }
  if (WiFi.status() == WL_CONNECTED) {
    MDNS.begin(DEVICE_HOST);
  }
}

void setup() {
  Serial.begin(115200);
  esp_ota_mark_app_valid_cancel_rollback();

  setupPins();
  connectWiFi();

  server.on("/", HTTP_GET, onHomePage);
  server.on("/status", HTTP_GET, onStatus);
  server.on("/reboot", HTTP_POST, onReboot);
  server.on("/ota", HTTP_POST, onOtaFinish, onOtaUpload);
  server.begin();
}

void loop() {
  server.handleClient();
}
