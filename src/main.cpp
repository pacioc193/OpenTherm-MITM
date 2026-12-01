#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <Update.h>
#include <ESPmDNS.h>
#include <esp_ota_ops.h>

#include "pins.h"
#include "opentherm_mitm.h"
#include "secrets.h" // Copy include/secrets.h.example to include/secrets.h

#ifndef BOARD_NAME
  #define BOARD_NAME "esp32dev"
#endif

static const char* FW_VERSION = "0.2.0";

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

// Find the numeric asset ID for "firmware-<board>.bin" inside GitHub release JSON
static String findAssetId(const String& json, const String& assetName) {
  int namePos = json.indexOf("\"" + assetName + "\"");
  if (namePos < 0) return "";
  int idPos = json.lastIndexOf("\"id\":", namePos);
  if (idPos < 0) return "";
  idPos += 5;
  while (idPos < (int)json.length() && json[idPos] == ' ') idPos++;
  int end = idPos;
  while (end < (int)json.length() && isDigit(json[end])) end++;
  return json.substring(idPos, end);
}

// Download and flash firmware-<BOARD_NAME>.bin from GitHub Release "latest"
static bool updateFromGitHub(String& errOut) {
  WiFiClientSecure client;
  client.setInsecure(); // Keeps firmware small (no root CA bundle needed)

  HTTPClient http;
  String releaseUrl = String("https://api.github.com/repos/") + GITHUB_REPO + "/releases/tags/latest";
  if (!http.begin(client, releaseUrl)) { errOut = "begin_release_failed"; return false; }
  http.addHeader("User-Agent", DEVICE_HOST);
  http.addHeader("Accept", "application/vnd.github+json");
  if (strlen(GITHUB_TOKEN) > 0) http.addHeader("Authorization", String("Bearer ") + GITHUB_TOKEN);

  int code = http.GET();
  if (code != 200) { errOut = "release_http_" + String(code); http.end(); return false; }
  String body = http.getString();
  http.end();

  String assetName = String("firmware-") + BOARD_NAME + ".bin";
  String assetId = findAssetId(body, assetName);
  body = "";
  if (assetId.length() == 0) { errOut = "asset_not_found"; return false; }

  // Ask GitHub API for the signed download redirect (302)
  String assetUrl = String("https://api.github.com/repos/") + GITHUB_REPO + "/releases/assets/" + assetId;
  const char* hdrs[] = { "Location" };
  if (!http.begin(client, assetUrl)) { errOut = "begin_asset_failed"; return false; }
  http.setFollowRedirects(HTTPC_DISABLE_REDIRECTS);
  http.collectHeaders(hdrs, 1);
  http.addHeader("User-Agent", DEVICE_HOST);
  http.addHeader("Accept", "application/octet-stream");
  if (strlen(GITHUB_TOKEN) > 0) http.addHeader("Authorization", String("Bearer ") + GITHUB_TOKEN);

  code = http.GET();
  String downloadUrl = http.header("Location");
  http.end();
  if ((code != 302 && code != 301) || downloadUrl.length() == 0) {
    errOut = "redirect_http_" + String(code);
    return false;
  }

  // Stream firmware binary from the signed URL (no Authorization header)
  if (!http.begin(client, downloadUrl)) { errOut = "begin_dl_failed"; return false; }
  code = http.GET();
  int len = http.getSize();
  if (code != 200 || len <= 0) { errOut = "dl_http_" + String(code); http.end(); return false; }

  if (!Update.begin(len)) { errOut = "update_begin_failed"; http.end(); return false; }
  size_t written = Update.writeStream(*http.getStreamPtr());
  http.end();

  if (written != (size_t)len || !Update.end(true)) {
    errOut = "update_write_failed";
    return false;
  }
  return true;
}

static void onHomePage() {
  static const char PAGE[] PROGMEM =
    "<!doctype html><html><body style='font-family:sans-serif;max-width:420px;margin:2rem auto'>"
    "<h3>OpenTherm-MITM (" BOARD_NAME ")</h3>"
    "<p><a href='/status'>Status (JSON)</a></p>"
    "<form method='POST' action='/ota/github'>"
    "<button type='submit' style='padding:8px 14px;font-weight:bold'>Update from GitHub (latest)</button></form>"
    "<hr>"
    "<form method='POST' action='/ota' enctype='multipart/form-data'>"
    "<input type='file' name='fw' accept='.bin' required> "
    "<button type='submit'>Upload .bin</button></form>"
    "</body></html>";
  server.send_P(200, "text/html", PAGE);
}

static void onStatus() {
  char json[280];
  snprintf(json, sizeof(json),
    "{\"version\":\"%s\",\"board\":\"%s\",\"uptime_s\":%lu,\"rssi\":%d,\"ip\":\"%s\","
    "\"passthrough\":%s,\"thermostat_edges\":%lu,\"boiler_edges\":%lu}",
    FW_VERSION, BOARD_NAME,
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

static void onOtaGitHub() {
  String err;
  if (updateFromGitHub(err)) {
    server.send(200, "application/json", "{\"ok\":true,\"reboot\":true}");
    delay(300);
    ESP.restart();
  } else {
    server.send(500, "application/json", "{\"ok\":false,\"error\":\"" + err + "\"}");
  }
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
  server.on("/ota/github", HTTP_POST, onOtaGitHub);
  server.on("/ota", HTTP_POST, onOtaFinish, onOtaUpload);
  server.begin();
}

void loop() {
  server.handleClient();
}
