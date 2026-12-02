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

static const char* FW_VERSION = "0.3.0";

// ESP32 pin callbacks for portable OpenThermMitm core
static bool     IRAM_ATTR readThermostatTx()         { return digitalRead(PIN_THERM_TX) != 0; }
static void     IRAM_ATTR writeBoilerTx(bool high)   { digitalWrite(PIN_BOILER_TX, high ? HIGH : LOW); }
static bool     IRAM_ATTR readBoilerRx()             { return digitalRead(PIN_BOILER_RX) != 0; }
static void     IRAM_ATTR writeThermostatRx(bool hi) { digitalWrite(PIN_THERM_RX, hi ? HIGH : LOW); }
static uint32_t IRAM_ATTR microsNow()                { return (uint32_t)micros(); }
static void               delayUs(uint32_t us)       { delayMicroseconds(us); }

static OpenThermMitm mitm = {
  { readThermostatTx, writeBoilerTx, readBoilerRx, writeThermostatRx, microsNow, delayUs }
};

static WebServer server(80);
static bool otaSuccess = false;

void IRAM_ATTR handleThermostatPin() { mitm.onThermostatTxChange(); }
void IRAM_ATTR handleBoilerPin()     { mitm.onBoilerRxChange(); }

static const char* modeName(MitmMode m) {
  if (m == MODE_FAKE_BOILER) return "fake";
  if (m == MODE_MIRROR)      return "mirror";
  return "mitm";
}

static void setupPins() {
  pinMode(PIN_THERM_TX, INPUT);
  pinMode(PIN_BOILER_TX, OUTPUT);
  pinMode(PIN_BOILER_RX, INPUT_PULLUP);
  pinMode(PIN_THERM_RX, OUTPUT_OPEN_DRAIN);

  mitm.mode = MODE_FAKE_BOILER; // Step 1 default: bench emulator
  mitm.start();

  attachInterrupt(digitalPinToInterrupt(PIN_THERM_TX), handleThermostatPin, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_BOILER_RX), handleBoilerPin, CHANGE);
}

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

static bool updateFromGitHub(String& errOut) {
  WiFiClientSecure client;
  client.setInsecure();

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

  String assetId = findAssetId(body, String("firmware-") + BOARD_NAME + ".bin");
  body = "";
  if (assetId.length() == 0) { errOut = "asset_not_found"; return false; }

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

  if (!http.begin(client, downloadUrl)) { errOut = "begin_dl_failed"; return false; }
  code = http.GET();
  int len = http.getSize();
  if (code != 200 || len <= 0) { errOut = "dl_http_" + String(code); http.end(); return false; }

  if (!Update.begin(len)) { errOut = "update_begin_failed"; http.end(); return false; }
  size_t written = Update.writeStream(*http.getStreamPtr());
  http.end();

  if (written != (size_t)len || !Update.end(true)) { errOut = "update_write_failed"; return false; }
  return true;
}

static void onHomePage() {
  static const char PAGE[] PROGMEM =
    "<!doctype html><html><body style='font-family:sans-serif;max-width:460px;margin:2rem auto'>"
    "<h3>OpenTherm-MITM (" BOARD_NAME ")</h3>"
    "<p><a href='/status'>Status (JSON)</a></p>"
    "<p><b>Mode:</b> "
    "<form style='display:inline' method='POST' action='/mode?set=fake'><button>Fake Boiler</button></form> "
    "<form style='display:inline' method='POST' action='/mode?set=mirror'><button>Mirror</button></form> "
    "<form style='display:inline' method='POST' action='/mode?set=mitm'><button>MITM</button></form></p>"
    "<hr><form method='POST' action='/ota/github'>"
    "<button type='submit' style='padding:8px 14px;font-weight:bold'>Update from GitHub (latest)</button></form>"
    "<br><form method='POST' action='/ota' enctype='multipart/form-data'>"
    "<input type='file' name='fw' accept='.bin' required> "
    "<button type='submit'>Upload .bin</button></form>"
    "</body></html>";
  server.send_P(200, "text/html", PAGE);
}

static void onStatus() {
  const BoilerCache& c = mitm.cache;
  char json[420];
  snprintf(json, sizeof(json),
    "{\"version\":\"%s\",\"board\":\"%s\",\"mode\":\"%s\",\"uptime_s\":%lu,\"rssi\":%d,"
    "\"ch\":%s,\"dhw\":%s,\"flame\":%s,\"tset\":%.1f,\"boiler_t\":%.1f,\"return_t\":%.1f,"
    "\"dhw_t\":%.1f,\"mod\":%.0f,\"bar\":%.2f,\"cmd_active\":%s,"
    "\"therm_frames\":%lu,\"boil_frames\":%lu,"
    "\"last_therm\":\"0x%08lX\",\"last_boil\":\"0x%08lX\"}",
    FW_VERSION, BOARD_NAME, modeName(mitm.mode),
    (unsigned long)(millis() / 1000UL), WiFi.RSSI(),
    c.chActive ? "true" : "false", c.dhwActive ? "true" : "false", c.flameOn ? "true" : "false",
    c.tSet, c.boilerTemp, c.returnTemp, c.dhwTemp, c.modulation, c.pressure,
    mitm.cmd.active ? "true" : "false",
    (unsigned long)mitm.thermRx.frameCount, (unsigned long)mitm.boilerRx.frameCount,
    (unsigned long)c.lastThermFrame, (unsigned long)c.lastBoilFrame);
  server.send(200, "application/json", json);
}

static void onMode() {
  String m = server.arg("set");
  if (m == "fake")        mitm.setMode(MODE_FAKE_BOILER);
  else if (m == "mirror") mitm.setMode(MODE_MIRROR);
  else if (m == "mitm")   mitm.setMode(MODE_MITM);
  else { server.send(400, "application/json", "{\"error\":\"use fake|mirror|mitm\"}"); return; }
  server.send(200, "application/json", String("{\"mode\":\"") + modeName(mitm.mode) + "\"}");
}

// Endpoint ready for Shelly script comandaCaldaia(): /ot?ch=1&tset=48.5&wd=300
static void onOtCommand() {
  bool chOn   = server.arg("ch") == "1" || server.arg("ch") == "true";
  float tset  = server.hasArg("tset") ? server.arg("tset").toFloat() : 45.0f;
  uint32_t wd = server.hasArg("wd")   ? (uint32_t)server.arg("wd").toInt() : 300;
  mitm.setRemoteCommand(chOn, tset, wd, millis());
  onStatus();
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
  if (up.status == UPLOAD_FILE_START)      { otaSuccess = false; Update.begin(UPDATE_SIZE_UNKNOWN); }
  else if (up.status == UPLOAD_FILE_WRITE) { Update.write(up.buf, up.currentSize); }
  else if (up.status == UPLOAD_FILE_END)   { otaSuccess = Update.end(true); }
}

static void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(DEVICE_HOST);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000UL) delay(250);
  if (WiFi.status() == WL_CONNECTED) MDNS.begin(DEVICE_HOST);
}

void setup() {
  Serial.begin(115200);
  esp_ota_mark_app_valid_cancel_rollback();

  setupPins();
  connectWiFi();

  server.on("/", HTTP_GET, onHomePage);
  server.on("/status", HTTP_GET, onStatus);
  server.on("/mode", HTTP_POST, onMode);
  server.on("/ot", HTTP_GET, onOtCommand);
  server.on("/reboot", HTTP_POST, onReboot);
  server.on("/ota/github", HTTP_POST, onOtaGitHub);
  server.on("/ota", HTTP_POST, onOtaFinish, onOtaUpload);
  server.begin();
}

void loop() {
  mitm.loop(millis());
  server.handleClient();
}
