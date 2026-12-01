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

- **1 click da GitHub (senza scaricare nulla sul PC)**:
  apri `http://opentherm-mitm.local/` e premi **Update from GitHub (latest)** (oppure `curl -X POST http://opentherm-mitm.local/ota/github`).
- **Manuale da file `.bin`**:
  carica `firmware.bin` dal form su `http://opentherm-mitm.local/` oppure:
  ```bash
  curl -F "fw=@.pio/build/esp32dev/firmware.bin" http://opentherm-mitm.local/ota
  ```

## Configurazione GitHub Actions (Release `latest` automatica)

Ad ogni push su `main`, GitHub compila automaticamente `firmware-esp32dev.bin`, `firmware-esp32c3.bin` e `firmware-esp32s3.bin` e li pubblica sia negli **Artifact** sia nella **Release `latest`**:

1. Su GitHub vai in **Settings → Secrets and variables → Actions** e aggiungi:
   - `WIFI_SSID` — nome della tua Wi-Fi
   - `WIFI_PASSWORD` — password della tua Wi-Fi
   - `OTA_GITHUB_TOKEN` — un GitHub Fine-Grained Token in sola lettura (`Contents: Read-only` sul solo repo `OpenTherm-MITM`, necessario perché il repo è privato).
2. Dopo il primo flash via USB (o scaricando il primo `.bin` dagli Artifact), per tutti gli aggiornamenti futuri ti basterà premere **Update from GitHub**!

## Indirizzi HTTP

- `GET /` — mini pagina con bottone **Update from GitHub** e upload `.bin`
- `GET /status` — JSON con versione, scheda, uptime, segnale Wi-Fi e impulsi letti
- `POST /ota/github` — scarica e installa l'ultimo firmware dalla Release `latest` di GitHub
- `POST /ota` — caricamento manuale `.bin` + riavvio automatico
- `POST /reboot` — riavvio remoto

## Collegamento dei 4 fili (`include/pins.h`)

| Segnale | ESP32 | ESP32-C3 / S3 | Punto sulla scheda `2801-OT` |
|---|---|---|---|
| `PIN_THERM_TX` (`A_MCU`) | GPIO 18 | GPIO 4 | Pad inferiore sotto la resistenza `103` (10 kΩ) |
| `PIN_BOILER_TX` (`A_BUS`) | GPIO 19 | GPIO 5 | Lato sollevato della `103` (10 kΩ verso `:L7`) |
| `PIN_THERM_RX` (`B_MCU`) | GPIO 21 | GPIO 6 | Pad inferiore della `392` (pull-up resta sul PCB) |
| `PIN_BOILER_RX` (`B_BUS`) | GPIO 22 | GPIO 7 | Pin 4 sollevato di `EL 357N` (con Kapton sotto) |
| `GND` | `GND` | `GND` | Pin 4 del connettore RF sul retro (o pad `G`) |
