# OpenTherm-MITM (ESP32 & XIAO nRF52840)

Gateway **OpenTherm Man-in-the-Middle** per scheda termostato **EMOS `2801-OT REV:5`** (caldaia **Immergas VICTRIX 24 TT ErP**, morsetti `41–44` senza `X40`), integrato con **Shelly BLU Gateway Gen3** e **Tab5 Thermostat**.

## Architettura (condivisa tra ESP32 e nRF52840)
- `lib/ot_core/` — codice C++ puro, zero dipendenze da ESP32/nRF:
  - `opentherm_frame.h`: codifica/decodifica frame OpenTherm 32-bit, parità pari, temperature `f8.8`
  - `opentherm_phy.h`: ricevitore/trasmettitore Manchester 1 kHz (verificato sul frame reale `0x00030000`)
  - `opentherm_mitm.h`: 3 modalità (`Fake Boiler`, `Mirror`, `MITM`), cache caldaia e watchdog
  - `bthome_v2.h`: generatore pacchetti BLE **BTHome v2** (`UUID 0xFCD2`) per Shelly BLU Gateway Gen3
- `src/main_esp32.cpp`: Wi-Fi, pagina web con cambio modalità live, endpoint `/ot` per Shelly, OTA 1-click da GitHub
- `src/main_nrf.cpp`: **XIAO nRF52840** con advertising **BTHome v2** + servizio **GATT custom** (`[mode, chOn, tSet*2, wd_min]`)
- `flash.ps1` / `flash.bat`: script Windows (anche **Windows on ARM**) per compilare e caricare in 1 comando

## Uso rapido da PC (Windows / Windows on ARM)

Prerequisito una tantum: `pip install platformio` (Python ARM64/x64 su Windows 11).

```bat
flash.bat esp32 usb          :: Compila e carica su ESP32 via USB
flash.bat esp32 ota          :: Compila e invia subito via OTA a opentherm-mitm.local
flash.bat esp32c3 usb        :: Per ESP32-C3 (o esp32s3)
flash.bat nrf usb            :: Compila e carica su Seeed XIAO nRF52840 via USB
flash.bat monitor            :: Monitor seriale 115200
usb_proxy.bat                :: Proxy USB senza Wi-Fi -> apri http://localhost:8080 (richiede: pip install pyserial)
```

## I 6 step già predisposti

1. **Emulatore caldaia sul banco (`MODE_FAKE_BOILER`, attivo di default al boot)**: l'ESP32/nRF risponde al termostato EMOS simulando una Victrix 24 TT (`ID 0, 1, 3, 5, 17, 18, 25, 26, 28, 48, 49, 56, 57`).
2. **Passaggio a XIAO nRF52840**: pronto con `flash.bat nrf usb` (pin `D0..D3` + `3V3` dalle 2×AA, mai `BAT+`, togliere le pile prima di collegare USB-C!).
3. **Caldaia reale in trasparente (`MODE_MIRROR`)**: `POST /mode?set=mirror` — inoltra tutto 1:1 e aggiorna la cache con le risposte vere della caldaia.
4. **MITM attivo con cache/override (`MODE_MITM`)**: `POST /mode?set=mitm` + comando da Shelly `GET /ot?ch=1&tset=48.5&wd=300`.
5. **Advertising BLE BTHome v2**: attivo su `main_nrf.cpp` ogni 5 s (`packet_id`, batteria, T mandata, T ritorno, T ACS, fiamma).
6. **GATT custom su nRF52840**: scrittura 4 byte `[mode, chOn, tSet*2, wd_min]` + lettura/notifica stato.

## Pinout (`include/pins.h`)

| Nome filo | Direzione | ESP32-WROOM | XIAO nRF52840 | Punto sulla scheda EMOS `2801-OT` |
|---|---|---|---|---|
| **MCU TX** | Termostato → ESP/nRF (`INPUT`) | **GPIO 18** | **D0** (pin 1) | Pad inferiore sotto resistenza `103` (10 kΩ) |
| **OT TX** | ESP/nRF → Bus caldaia (`OUTPUT`) | **GPIO 19** | **D1** (pin 2) | Lato sollevato resistenza `103` (10 kΩ verso `:L7`) |
| **MCU RX** | ESP/nRF → Termostato (`OPEN_DRAIN`) | **GPIO 21** | **D2** (pin 3) | Pad inferiore resistenza `392` (pull-up resta sul PCB) |
| **OT RX** | Bus caldaia → ESP/nRF (`INPUT_PULLUP`) | **GPIO 22** | **D3** (pin 4) | Pin 4 sollevato di `EL 357N` (con Kapton sotto) |
| **GND** | Massa comune | **GND** | **GND** (pin 13) | Pin 4 header RF sul retro (o pad `G`) |
| **VBAT+** | Alimentazione 2×AA *(solo nRF)* | — | **3V3** (pin 12) | Pin 3 header RF sul retro (**mai su `BAT+`**) |
