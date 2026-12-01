# OpenTherm-MITM

Firmware base compatto per il gateway **OpenTherm Man-in-the-Middle** sulla scheda termostato **EMOS `2801-OT REV:5`** (caldaia **Immergas VICTRIX 24 TT ErP**, morsetti `41–44` senza ponticello `X40`).

## Struttura (pensata per passare facilmente da ESP32 a nRF52)
- `lib/ot_core/opentherm_mitm.h`: logica OpenTherm pura, senza alcuna dipendenza da ESP32 o Arduino. Per passare in futuro a **nRF52** (alimentato dalle 2×AA) basta cambiare solo le 4 funzioni dei pin.
- `include/pins.h`: assegnazione dei 4 pin di segnale (ESP32, ESP32-C3, ESP32-S3).
- `src/main.cpp`: Wi-Fi, pagina minima per aggiornamento OTA via browser o `curl`, e inoltro trasparente (passthrough) dei segnali con conteggio degli impulsi su `/status`.

## Primo caricamento (via USB)

1. Copia il file Wi-Fi e inserisci i tuoi dati:
   ```bash
   cp include/secrets.h.example include/secrets.h
   ```
2. Compila e carica con PlatformIO (`esp32dev`, `esp32c3` oppure `esp32s3`):
   ```bash
   pio run -e esp32dev -t upload
   ```

## Aggiornamento OTA

- **Da browser**: apri `http://opentherm-mitm.local/` (o l'IP dell'ESP32) e seleziona il file `firmware.bin`.
- **Da terminale**:
  ```bash
  pio run -e esp32dev
  curl -F "fw=@.pio/build/esp32dev/firmware.bin" http://opentherm-mitm.local/ota
  ```

## Download rapido del `.bin` da GitHub Actions (senza compilare sul PC)

Ad ogni push su `main`, GitHub compila automaticamente i firmware pronti per l'OTA (`esp32dev`, `esp32c3`, `esp32s3`) e li pubblica come **Artifact** nella scheda **Actions → Build Firmware**:

1. Su GitHub vai in **Settings → Secrets and variables → Actions** e aggiungi `WIFI_SSID` e `WIFI_PASSWORD` *(così il `.bin` scaricato ha già le tue credenziali Wi-Fi)*.
2. Apri la scheda **Actions**, entra nell'ultimo run di **Build Firmware** e scarica l'artifact della tua scheda (es. `opentherm-mitm-esp32dev`).
3. Carica il `firmware.bin` estratto direttamente su `http://opentherm-mitm.local/`.

## Indirizzi HTTP

- `GET /` — mini pagina con caricamento OTA
- `GET /status` — JSON con versione, uptime, segnale Wi-Fi e impulsi letti da termostato e caldaia
- `POST /ota` — caricamento firmware `.bin` + riavvio automatico
- `POST /reboot` — riavvio remoto

## Collegamento dei 4 fili (`include/pins.h`)

| Segnale | ESP32 | ESP32-C3 / S3 | Punto sulla scheda `2801-OT` |
|---|---|---|---|
| `PIN_THERM_TX` (`A_MCU`) | GPIO 18 | GPIO 4 | Pad inferiore sotto la resistenza `103` (10 kΩ) |
| `PIN_BOILER_TX` (`A_BUS`) | GPIO 19 | GPIO 5 | Lato sollevato della `103` (10 kΩ verso `:L7`) |
| `PIN_THERM_RX` (`B_MCU`) | GPIO 21 | GPIO 6 | Pad inferiore della `392` (pull-up resta sul PCB) |
| `PIN_BOILER_RX` (`B_BUS`) | GPIO 22 | GPIO 7 | Pin 4 sollevato di `EL 357N` (con Kapton sotto) |
| `GND` | `GND` | `GND` | Pin 4 del connettore RF sul retro (o pad `G`) |
