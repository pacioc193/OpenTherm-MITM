#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <Update.h>
#include <ESPmDNS.h>
#include <esp_ota_ops.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEScan.h>
#include <BLEAdvertising.h>
#include <BLE2902.h>

#include "pins.h"
#include "opentherm_mitm.h"
#include "bthome_v2.h"
#include "ble_gatt_proto.h"
#include "ble_cmd_beacon.h"
#include "secrets.h" // Copy include/secrets.h.example to include/secrets.h

#ifndef BOARD_NAME
  #define BOARD_NAME "esp32dev"
#endif

static const char* FW_VERSION = "0.5.0-usb";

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
static String serialLine;

// BTHome v2 BLE Advertising + portable GATT server + Shelly BLE Command Beacon receiver
static BLEServer*         bleServer  = nullptr;
static BLECharacteristic* otStatChar = nullptr;
static BLEAdvertising*    bleAdv     = nullptr;
static BLEScan*           bleScan    = nullptr;
static bool     bleConnected    = false;
static bool     bleScanRunning  = false;
static uint8_t  bthomePacketId  = 0;
static uint8_t  lastBeaconSeq   = 0;
static uint32_t lastBthomeMs    = 0;
static uint32_t lastBleScanMs   = 0;
static char     bthomeMac[20]   = "--";
static char     bthomeHex[64]   = "";
static uint8_t  bthomeSlot      = 0;

// BLE callbacks run in the Bluetooth task: queue their payloads and apply them in loop()
static portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t          pendingBeacon[31];
static volatile uint8_t pendingBeaconLen = 0;
static uint8_t          pendingGatt[64];
static volatile uint8_t pendingGattLen   = 0;

class OtBeaconScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    if (!dev.haveManufacturerData()) return;
    std::string mfg = dev.getManufacturerData();
    size_t n = mfg.size();
    if (n < 12 || n > sizeof(pendingBeacon)) return;
    const uint8_t* d = (const uint8_t*)mfg.data();
    if (d[0] != 0xFF || d[1] != 0xFF || d[2] != 'O' || d[3] != 'T') return;
    portENTER_CRITICAL(&bleMux);
    memcpy(pendingBeacon, d, n);
    pendingBeaconLen = (uint8_t)n;
    portEXIT_CRITICAL(&bleMux);
  }
};

static void onBleScanComplete(BLEScanResults res) {
  (void)res;
  if (bleScan) bleScan->clearResults();
  bleScanRunning = false;
}

class OtServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* s) override { (void)s; bleConnected = true; }
  void onDisconnect(BLEServer* s) override {
    bleConnected = false;
    s->getAdvertising()->start();
  }
};

static void bleNotifyLine(const char* line) {
  if (!bleConnected || !otStatChar || !line) return;
  size_t len = strlen(line);
  // Send in 20-byte BLE-safe chunks terminated by '\n'
  for (size_t off = 0; off < len; off += 20) {
    size_t chunk = (len - off > 20) ? 20 : (len - off);
    otStatChar->setValue((uint8_t*)(line + off), chunk);
    otStatChar->notify();
  }
  uint8_t nl = '\n';
  otStatChar->setValue(&nl, 1);
  otStatChar->notify();
}

class OtCmdCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* chr) override {
    std::string v = chr->getValue();
    size_t n = v.size() > sizeof(pendingGatt) ? sizeof(pendingGatt) : v.size();
    if (n == 0) return;
    portENTER_CRITICAL(&bleMux);
    memcpy(pendingGatt, v.data(), n);
    pendingGattLen = (uint8_t)n;
    portEXIT_CRITICAL(&bleMux);
  }
};

static void updateBTHomeAdvertising() {
  if (!bleAdv) return;
  uint8_t payload[26];
  uint32_t nowMs = millis();
  size_t n = 0;
  for (uint8_t tries = 0; tries < 4 && n == 0; tries++) {
    uint8_t slot = bthomeSlot;
    bthomeSlot = (bthomeSlot + 1U) % 4U;
    if (!bthomeSlotReady(slot, mitm.cache, nowMs)) continue;
    uint8_t pid = (uint8_t)(bthomePacketId + 1U);
    if (slot == 0)      n = buildBTHomeTemps(payload, sizeof(payload), pid, mitm.cache);
    else if (slot == 1) n = buildBTHomeBoiler(payload, sizeof(payload), pid, 100 /* USB powered */, mitm.cache);
    else if (slot == 2) n = buildBTHomeCounts(payload, sizeof(payload), pid, mitm.cache, mitm.cmd.active);
    else                n = buildBTHomeExtra(payload, sizeof(payload), pid, mitm.cache);
    if (n > 0) bthomePacketId = pid;
  }
  if (n == 0) return; // No OpenTherm data yet: never broadcast boot-time zeros

  // Format hex string (UUID 0xFCD2 little-endian + payload) for UI diagnostics
  snprintf(bthomeHex, sizeof(bthomeHex), "D2FC");
  size_t pos = 4;
  for (size_t i = 0; i < n && pos + 2 < sizeof(bthomeHex); i++) {
    snprintf(bthomeHex + pos, sizeof(bthomeHex) - pos, "%02X", payload[i]);
    pos += 2;
  }

  // Update GATT status characteristic too
  if (otStatChar) {
    char stat[48];
    size_t slen = otBuildGattStatus(stat, sizeof(stat), mitm);
    otStatChar->setValue((uint8_t*)stat, slen);
    if (bleConnected) otStatChar->notify();
  }

  if (bleConnected) return; // Keep active GATT connection undisturbed

  BLEAdvertisementData advData;
  advData.setFlags(0x06); // LE General Discoverable + BR/EDR Not Supported
  std::string svcStr((const char*)payload, n);
  advData.setServiceData(BLEUUID((uint16_t)0xFCD2), svcStr);

  BLEAdvertisementData scanResp;
  scanResp.setName("OT-MITM");

  bleAdv->stop();
  bleAdv->setAdvertisementData(advData);
  bleAdv->setScanResponseData(scanResp);
  bleAdv->setMinInterval(0x0320); // 500 ms
  bleAdv->setMaxInterval(0x0640); // 1000 ms
  bleAdv->start();
}

static void setupBTHome() {
  BLEDevice::init("OT-MITM");
  strncpy(bthomeMac, BLEDevice::getAddress().toString().c_str(), sizeof(bthomeMac) - 1);
  bthomeMac[sizeof(bthomeMac) - 1] = '\0';

  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new OtServerCallbacks());

  BLEService* svc = bleServer->createService(OT_GATT_SVC_UUID_STR);
  BLECharacteristic* cmdChr = svc->createCharacteristic(
      OT_GATT_CMD_UUID_STR,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  cmdChr->setCallbacks(new OtCmdCallbacks());

  otStatChar = svc->createCharacteristic(
      OT_GATT_STAT_UUID_STR,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  otStatChar->addDescriptor(new BLE2902());
  svc->start();

  bleAdv = BLEDevice::getAdvertising();
  bleScan = BLEDevice::getScan();
  bleScan->setAdvertisedDeviceCallbacks(new OtBeaconScanCallbacks(), true);
  bleScan->setActiveScan(false); // Passive scan = low power, receives Manufacturer Data
  bleScan->setInterval(100);
  bleScan->setWindow(80);
  updateBTHomeAdvertising();
}

static void onSerialScanResult(uint8_t id, uint16_t reqData, uint32_t rawRep, bool done) {
  (void)reqData;
  if (done) {
    Serial.println("SCAN:DONE");
    bleNotifyLine("SCAN:DONE");
    return;
  }
  if (rawRep == 0) {
    Serial.printf("SCAN:ID=%03u TYPE=NO_REPLY VAL=0x0000 RAW=0x00000000 NO\n", id);
    return;
  }
  OpenThermFrame f = otDecode(rawRep);
  Serial.printf("SCAN:ID=%03u TYPE=%s VAL=0x%04X RAW=0x%08lX %s\n",
                id, otMsgTypeName(f.type), f.value, (unsigned long)rawRep,
                f.parityOk ? "OK" : "BAD");
  if (bleConnected) {
    char line[64];
    snprintf(line, sizeof(line), "SCAN:%03u %s 0x%04X %s",
             id, otMsgTypeName(f.type), f.value, f.parityOk ? "OK" : "BAD");
    bleNotifyLine(line);
  }
}

void IRAM_ATTR handleThermostatPin() { mitm.onThermostatTxChange(); }
void IRAM_ATTR handleBoilerPin()     { mitm.onBoilerRxChange(); }

static const char* modeName(MitmMode m) {
  if (m == MODE_FAKE_BOILER) return "fake";
  if (m == MODE_MIRROR)      return "mirror";
  return "mitm";
}

static const char* dirName(uint8_t d) {
  if (d == DIR_THERM_TO_ESP)  return "T->E";
  if (d == DIR_ESP_TO_BOILER) return "E->B";
  if (d == DIR_BOILER_TO_ESP) return "B->E";
  return "E->T";
}

// Instant Serial + BLE UART log on every OpenTherm frame
static void onSerialLogFrame(const FrameLogEntry& e) {
  OpenThermFrame f = otDecode(e.raw);
  Serial.printf("[%8lu ms] %s %-9s ID=%03u (%-9s) val=0x%04X (%.2f) raw=0x%08lX %s%s\n",
    (unsigned long)e.timeMs,
    dirName(e.dir),
    otMsgTypeName(f.type),
    f.id, otIdName(f.id),
    f.value, otToFloat(f.value),
    (unsigned long)e.raw,
    f.parityOk ? "OK" : "BAD_PARITY",
    e.modified ? " *MOD*" : "");
  if (bleConnected) {
    char bLine[64];
    snprintf(bLine, sizeof(bLine), "%s %s %03u(%s) 0x%04X %.1f %s",
             dirName(e.dir), otMsgTypeName(f.type), f.id, otIdName(f.id),
             f.value, otToFloat(f.value), f.parityOk ? "OK" : "BAD");
    bleNotifyLine(bLine);
  }
}

static void setupPins() {
  pinMode(PIN_THERM_TX, INPUT);
  pinMode(PIN_BOILER_TX, OUTPUT);
  pinMode(PIN_BOILER_RX, INPUT_PULLUP);
  pinMode(PIN_THERM_RX, OUTPUT_OPEN_DRAIN);

  mitm.mode = MODE_FAKE_BOILER; // Step 1 default: bench emulator
  mitm.onLogFrame = onSerialLogFrame;
  mitm.onScanResult = onSerialScanResult;
  mitm.start();

  attachInterrupt(digitalPinToInterrupt(PIN_THERM_TX), handleThermostatPin, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_BOILER_RX), handleBoilerPin, CHANGE);
}

static String buildDebugJson() {
  const BoilerCache& c = mitm.cache;
  uint32_t nowMs = millis();
  String out;
  out.reserve(4096);

  char hdr[700];
  snprintf(hdr, sizeof(hdr),
    "{\"version\":\"%s\",\"mode\":\"%s\",\"uptime_s\":%lu,\"rssi\":%d,"
    "\"ch\":%s,\"dhw\":%s,\"flame\":%s,\"fault\":%s,\"fault_code\":%u,\"manual\":%s,"
    "\"tset\":%.1f,\"boiler_t\":%.1f,\"return_t\":%.1f,"
    "\"dhw_t\":%.1f,\"out_t\":%.1f,\"dhw_set\":%.1f,\"max_ch\":%.1f,"
    "\"room_t\":%.2f,\"room_set\":%.2f,\"mod\":%.0f,\"bar\":%.2f,"
    "\"bthome_pkt\":%u,\"bthome_mac\":\"%s\",\"bthome_hex\":\"%s\","
    "\"therm_frames\":%lu,\"boil_frames\":%lu,\"therm_edges\":%lu,\"boil_edges\":%lu,\"ids\":[",
    FW_VERSION, modeName(mitm.mode), (unsigned long)(nowMs / 1000UL),
    WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0,
    c.chActive ? "true" : "false", c.dhwActive ? "true" : "false", c.flameOn ? "true" : "false",
    c.fault ? "true" : "false", (unsigned)c.faultCode, c.manualOverride ? "true" : "false",
    c.tSet, c.boilerTemp, c.returnTemp,
    c.dhwTemp, c.outsideTemp, c.dhwSetpoint, c.maxChSetpoint,
    c.roomTemp, c.roomSetpoint, c.modulation, c.pressure,
    (unsigned)bthomePacketId, bthomeMac, bthomeHex,
    (unsigned long)mitm.thermRx.frameCount, (unsigned long)mitm.boilerRx.frameCount,
    (unsigned long)mitm.thermostatEdges, (unsigned long)mitm.boilerEdges);
  out += hdr;

  bool first = true;
  for (int i = 0; i < OpenThermMitm::MAX_IDS; i++) {
    const IdEntry& ent = mitm.idTable[i];
    if (!ent.used) continue;
    char row[140];
    snprintf(row, sizeof(row),
      "%s{\"id\":%u,\"name\":\"%s\",\"req\":\"0x%08lX\",\"rep\":\"0x%08lX\",\"cnt\":%lu,\"age_s\":%.1f}",
      first ? "" : ",", ent.id, otIdName(ent.id),
      (unsigned long)ent.reqRaw, (unsigned long)ent.repRaw,
      (unsigned long)ent.count, (nowMs - ent.lastMs) / 1000.0f);
    out += row;
    first = false;
  }

  out += "],\"log\":[";
  uint32_t total = mitm.logSeq;
  uint32_t count = total < OpenThermMitm::LOG_SIZE ? total : OpenThermMitm::LOG_SIZE;
  first = true;
  for (uint32_t k = 0; k < count; k++) {
    uint32_t seq = total - k;
    const FrameLogEntry& e = mitm.logBuf[(seq - 1) % OpenThermMitm::LOG_SIZE];
    OpenThermFrame f = otDecode(e.raw);
    char row[180];
    snprintf(row, sizeof(row),
      "%s{\"seq\":%lu,\"ms\":%lu,\"dir\":\"%s\",\"mod\":%s,\"type\":\"%s\",\"id\":%u,\"name\":\"%s\","
      "\"raw\":\"0x%08lX\",\"val\":\"0x%04X\",\"f88\":%.2f,\"ok\":%s}",
      first ? "" : ",",
      (unsigned long)e.seq, (unsigned long)e.timeMs, dirName(e.dir), e.modified ? "true" : "false",
      otMsgTypeName(f.type), f.id, otIdName(f.id),
      (unsigned long)e.raw, f.value, otToFloat(f.value), f.parityOk ? "true" : "false");
    out += row;
    first = false;
  }
  out += "]}";
  return out;
}

// USB Serial command handler (used by usb_proxy.py when no Wi-Fi is available)
static void handleSerialCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "DEBUG") {
    Serial.print("JSON:");
    Serial.println(buildDebugJson());
  } else if (cmd == "MODE fake") {
    mitm.setMode(MODE_FAKE_BOILER);
    Serial.println("OK:mode=fake");
  } else if (cmd == "MODE mirror") {
    mitm.setMode(MODE_MIRROR);
    Serial.println("OK:mode=mirror");
  } else if (cmd == "MODE mitm") {
    mitm.setMode(MODE_MITM);
    Serial.println("OK:mode=mitm");
  } else if (cmd.startsWith("OT ")) {
    int ch = 0, wd = 300;
    float tset = 45.0f;
    if (sscanf(cmd.c_str() + 3, "%d %f %d", &ch, &tset, &wd) >= 2) {
      mitm.setRemoteCommand(ch != 0, tset, (uint32_t)wd, millis());
      Serial.println("OK:ot_cmd");
    }
  } else if (cmd.startsWith("SET ")) {
    char key[24], valStr[24];
    if (sscanf(cmd.c_str() + 4, "%23s %23s", key, valStr) == 2) {
      if (otApplyKeyValue(mitm, key, valStr, millis())) {
        Serial.println("OK:set");
      }
    }
  } else if (cmd == "SCAN") {
    mitm.startBoilerScan();
    Serial.println("SCAN:START");
  } else if (cmd == "SCAN_STOP") {
    mitm.stopBoilerScan();
    Serial.println("SCAN:DONE");
  } else if (cmd == "REBOOT") {
    Serial.println("OK:reboot");
    delay(100);
    ESP.restart();
  }
}

static void pollSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      handleSerialCommand(serialLine);
      serialLine = "";
    } else if (c != '\r' && serialLine.length() < 96) {
      serialLine += c;
    }
  }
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
  http.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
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
  static const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>OpenTherm-MITM Debug</title>
<style>
body{background:#11151c;color:#e6edf3;font:13px/1.4 monospace;margin:14px}
h2{margin:0 0 8px;color:#58a6ff}
.bar{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-bottom:10px}
button{background:#21262d;color:#e6edf3;border:1px solid #30363d;padding:5px 10px;border-radius:4px;cursor:pointer;font:inherit}
button:hover{background:#30363d}
button.act{background:#1f6feb;border-color:#58a6ff}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:6px;margin-bottom:10px}
.card{background:#161b22;border:1px solid #30363d;padding:7px;border-radius:5px}
.k{color:#8b949e;font-size:11px}.v{font-size:15px;font-weight:bold}
table{width:100%;border-collapse:collapse;background:#161b22;margin-bottom:12px}
th,td{border:1px solid #262c36;padding:4px 6px;text-align:left}
th{background:#1f242d;color:#8b949e}
.d0{color:#f0c674}.d1{color:#ff7b72}.d2{color:#56d364}.d3{color:#79c0ff}.bad{color:#ff5555;font-weight:bold}
</style></head><body>
<h2>OpenTherm-MITM Live Debug</h2>
<div class="bar">
  <button id="bfake" onclick="setMode('fake')">Fake Boiler</button>
  <button id="bmirror" onclick="setMode('mirror')">Mirror</button>
  <button id="bmitm" onclick="setMode('mitm')">MITM</button>
  <button onclick="paused=!paused;this.textContent=paused?'Resume':'Pause'">Pause</button>
  <form style="display:inline" method="POST" action="/ota/github"><button>OTA GitHub</button></form>
  <form style="display:inline" method="POST" action="/ota" enctype="multipart/form-data">
    <input type="file" name="fw" accept=".bin" required style="width:160px"><button>Upload .bin</button>
  </form>
</div>
<div class="grid" id="cards"></div>
<h3>Data IDs Seen (Cache)</h3>
<table><thead><tr><th>ID</th><th>Name</th><th>Last Req</th><th>Last Reply</th><th>Count</th><th>Age</th></tr></thead><tbody id="ids"></tbody></table>
<h3>Live Packet Stream (last 32)</h3>
<table><thead><tr><th>#</th><th>Time</th><th>Dir</th><th>Type</th><th>ID</th><th>Name</th><th>Hex</th><th>Val (f8.8)</th><th>Parity</th></tr></thead><tbody id="log"></tbody></table>
<script>
let paused=false;
async function setMode(m){await fetch('/mode?set='+m,{method:'POST'});refresh();}
function dc(d){return d=='T->E'?'d0':d=='E->B'?'d1':d=='B->E'?'d2':'d3';}
async function refresh(){
  if(paused) return;
  try{
    const r=await fetch('/debug'); const j=await r.json();
    ['fake','mirror','mitm'].forEach(m=>document.getElementById('b'+m).className=(j.mode===m?'act':''));
    document.getElementById('cards').innerHTML=[
      ['Mode / Ver', j.mode+' ('+j.version+')'],
      ['Flame / CH / DHW', (j.flame?'ON':'off')+' / '+(j.ch?'1':'0')+' / '+(j.dhw?'1':'0')],
      ['TSet / Boiler', j.tset+' / '+j.boiler_t+' C'],
      ['Return / DHW', j.return_t+' / '+j.dhw_t+' C'],
      ['Mod / Press', j.mod+'% / '+j.bar+' bar'],
      ['Frames T / B', j.therm_frames+' / '+j.boil_frames],
      ['Edges T / B', j.therm_edges+' / '+j.boil_edges],
      ['RSSI / Up', j.rssi+' dBm / '+j.uptime_s+'s']
    ].map(x=>'<div class="card"><div class="k">'+x[0]+'</div><div class="v">'+x[1]+'</div></div>').join('');
    document.getElementById('ids').innerHTML=j.ids.map(x=>
      '<tr><td>'+x.id+'</td><td>'+x.name+'</td><td>'+x.req+'</td><td>'+x.rep+'</td><td>'+x.cnt+'</td><td>'+x.age_s+'s</td></tr>'
    ).join('');
    document.getElementById('log').innerHTML=j.log.map(x=>
      '<tr class="'+dc(x.dir)+'"><td>'+x.seq+'</td><td>'+x.ms+'</td><td>'+x.dir+(x.mod?'*':'')+'</td><td>'+x.type+'</td><td>'+x.id+'</td><td>'+x.name+'</td><td>'+x.raw+'</td><td>'+x.val+' ('+x.f88+')</td><td class="'+(x.ok?'':'bad')+'">'+(x.ok?'OK':'BAD')+'</td></tr>'
    ).join('');
  }catch(e){}
}
refresh(); setInterval(refresh,500);
</script></body></html>)HTML";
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
    "\"therm_edges\":%lu,\"boil_edges\":%lu,"
    "\"last_therm\":\"0x%08lX\",\"last_boil\":\"0x%08lX\"}",
    FW_VERSION, BOARD_NAME, modeName(mitm.mode),
    (unsigned long)(millis() / 1000UL), WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0,
    c.chActive ? "true" : "false", c.dhwActive ? "true" : "false", c.flameOn ? "true" : "false",
    c.tSet, c.boilerTemp, c.returnTemp, c.dhwTemp, c.modulation, c.pressure,
    mitm.cmd.active ? "true" : "false",
    (unsigned long)mitm.thermRx.frameCount, (unsigned long)mitm.boilerRx.frameCount,
    (unsigned long)mitm.thermostatEdges, (unsigned long)mitm.boilerEdges,
    (unsigned long)c.lastThermFrame, (unsigned long)c.lastBoilFrame);
  server.send(200, "application/json", json);
}

static void onDebug() {
  server.send(200, "application/json", buildDebugJson());
}

static void onMode() {
  String m = server.arg("set");
  if (m == "fake")        mitm.setMode(MODE_FAKE_BOILER);
  else if (m == "mirror") mitm.setMode(MODE_MIRROR);
  else if (m == "mitm")   mitm.setMode(MODE_MITM);
  else { server.send(400, "application/json", "{\"error\":\"use fake|mirror|mitm\"}"); return; }
  server.send(200, "application/json", String("{\"mode\":\"") + modeName(mitm.mode) + "\"}");
}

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

  // Short 3s wait so USB-only work mode boots immediately without Wi-Fi
  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 3000UL) delay(100);
  if (WiFi.status() == WL_CONNECTED) MDNS.begin(DEVICE_HOST);
}

void setup() {
  Serial.begin(921600);
  esp_ota_mark_app_valid_cancel_rollback();

  setupPins();
  setupBTHome();
  connectWiFi();

  server.on("/", HTTP_GET, onHomePage);
  server.on("/status", HTTP_GET, onStatus);
  server.on("/debug", HTTP_GET, onDebug);
  server.on("/mode", HTTP_POST, onMode);
  server.on("/ot", HTTP_GET, onOtCommand);
  server.on("/reboot", HTTP_POST, onReboot);
  server.on("/ota/github", HTTP_POST, onOtaGitHub);
  server.on("/ota", HTTP_POST, onOtaFinish, onOtaUpload);
  server.begin();
}

static void drainBleCommands(uint32_t now) {
  if (pendingBeaconLen > 0) {
    uint8_t buf[31];
    portENTER_CRITICAL(&bleMux);
    uint8_t n = pendingBeaconLen;
    memcpy(buf, pendingBeacon, n);
    pendingBeaconLen = 0;
    portEXIT_CRITICAL(&bleMux);
    if (otApplyBleBeacon(mitm, buf, n, lastBeaconSeq, now)) {
      Serial.printf("BEACON:RX seq=%u mode=%d ch=%d dhw=%d tset=%.1f max_mod=%.0f active=%d\n",
                    (unsigned)lastBeaconSeq, (int)mitm.mode,
                    mitm.cmd.chEnable ? 1 : 0, mitm.cmd.dhwEnable ? 1 : 0,
                    mitm.cmd.tSet, mitm.cmd.maxMod, mitm.cmd.active ? 1 : 0);
    }
  }
  if (pendingGattLen > 0) {
    uint8_t buf[64];
    portENTER_CRITICAL(&bleMux);
    uint8_t n = pendingGattLen;
    memcpy(buf, pendingGatt, n);
    pendingGattLen = 0;
    portEXIT_CRITICAL(&bleMux);
    if (otApplyGattCommand(mitm, buf, n, now)) {
      Serial.printf("GATT:CMD mode=%d ch=%d tset=%.1f active=%d\n",
                    (int)mitm.mode, mitm.cmd.chEnable ? 1 : 0,
                    mitm.cmd.tSet, mitm.cmd.active ? 1 : 0);
      char stat[64];
      snprintf(stat, sizeof(stat), "OK: ");
      otBuildGattStatus(stat + 4, sizeof(stat) - 4, mitm);
      bleNotifyLine(stat);
    }
  }
}

void loop() {
  uint32_t now = millis();
  pollSerial();
  drainBleCommands(now);
  mitm.loop(now);
  if (now - lastBthomeMs >= 1000UL) {
    lastBthomeMs = now;
    updateBTHomeAdvertising();
  }
  if (!bleConnected && !bleScanRunning && bleScan && now - lastBleScanMs >= 6000UL) {
    lastBleScanMs = now;
    bleScanRunning = bleScan->start(1, onBleScanComplete, false);
  }
  server.handleClient();
}
