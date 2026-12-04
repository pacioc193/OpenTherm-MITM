param(
    [Parameter(Position = 0)]
    [ValidateSet("esp32", "esp32c3", "esp32s3", "nrf", "monitor")]
    [string]$Target = "esp32",

    [Parameter(Position = 1)]
    [ValidateSet("usb", "ota", "build")]
    [string]$Action = "usb",

    [string]$HostIp = "opentherm-mitm.local"
)

$ErrorActionPreference = "Stop"

# Check PlatformIO CLI (works natively on Windows 11 ARM64 via Python)
if (-not (Get-Command pio -ErrorAction SilentlyContinue)) {
    Write-Host "PlatformIO (pio) non trovato." -ForegroundColor Yellow
    Write-Host "Installalo con:  pip install platformio" -ForegroundColor Cyan
    exit 1
}

if ($Target -eq "monitor") {
    pio device monitor -b 921600
    exit 0
}

$envMap = @{
    "esp32"   = "esp32dev"
    "esp32c3" = "esp32c3"
    "esp32s3" = "esp32s3"
    "nrf"     = "xiao_nrf52840"
}
$pioEnv = $envMap[$Target]

# Ensure Wi-Fi secrets exist for ESP32 builds
if ($Target -ne "nrf" -and -not (Test-Path "include\secrets.h")) {
    Copy-Item "include\secrets.h.example" "include\secrets.h"
    Write-Host "Creato include\secrets.h da secrets.h.example: inserisci Wi-Fi e rilancia!" -ForegroundColor Yellow
    exit 1
}

Write-Host "==> Compilo [$pioEnv]..." -ForegroundColor Cyan
pio run -e $pioEnv

if ($Action -eq "build") {
    Write-Host "==> Build completata." -ForegroundColor Green
    exit 0
}

if ($Action -eq "ota") {
    if ($Target -eq "nrf") {
        Write-Host "Per nRF52840 l'OTA avviene via Bluetooth (nRF Connect). Usa 'usb' da PC." -ForegroundColor Yellow
        exit 1
    }
    $bin = ".pio\build\$pioEnv\firmware.bin"
    Write-Host "==> Invio OTA a http://$HostIp/ota ..." -ForegroundColor Cyan
    & curl.exe -f -F "fw=@$bin" "http://$HostIp/ota"
    Write-Host "`n==> OTA completato!" -ForegroundColor Green
    exit 0
}

Write-Host "==> Carico via USB su [$pioEnv]..." -ForegroundColor Cyan
pio run -e $pioEnv -t upload
Write-Host "==> Fatto!" -ForegroundColor Green
