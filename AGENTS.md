# WinProx camera in de doos — ESP-IDF firmware

XIAO ESP32-S3 Sense (OV3660) in de doos van het klokscherm (D1S). De camera
kijkt naar voorbijgangers, maakt bij een mens een korte fotoreeks, versleutelt
elke foto en stuurt ze naar WinProx (`/api/v1/cameras/box-photos`). Wifi en
inschrijving komen via Bluetooth van de D1S (eerst wifi, dan ticket).

## Alleen OTA (hard, beslist 14 december 2026)

Elk toestel bij een klant, ook de camera, is op afstand bij te werken: ondertekend,
met rollback, goedkeuring door de superuser (zoals de D1S, `docs/ota.md` in
winprox-clock, §17 van WINPROX_RULES.md). Firmware zonder OTA gaat niet meer naar
een klant. De camera krijgt OTA in december 2026; tot dan gaat er geen nieuwe
camerafirmware naar klanten, behalve de eerste versie met OTA. USB alleen voor de
eerste installatie, de overstap naar een OTA-indeling en herstel.

## OTA (sinds 14 december 2026)

`src/ota.cpp`, zelfde pad als de D1S (`docs/ota.md` in winprox-clock, sectie Camera).
Partities: ota_0 en ota_1 van 0x300000, de modellen in eigen partities
(`human_face_feat`, `pedestrian_det`, `human_face_det`, `*_MODEL_IN_FLASH_PARTITION`).
De app vult ongeveer 95 % van een plaats (2,98 MB van 3,0 MB): let op bij nieuwe
onderdelen. Versie = korte commit (`PROJECT_VER`, `-dirty` bij niet-gecommitte
wijzigingen; `WPX_FW_VERSION` zet ze bij een build zonder git).
Een flashmap met OTA heeft een `flash.json` en ook `boot_app0.bin` (=
`ota_data_initial.bin`) en de drie modelbestanden (`espdl_models/*.espdl`):

```json
{"bootloader": "0x0", "partitions": "0x8000", "boot_app0": "0x10000", "firmware": "0x20000",
 "human_face_feat": "0x620000", "pedestrian_det": "0x766000", "human_face_det": "0x7D1000"}
```

Ondertekenen: `python scripts\sign_release.py camera --upload` in winprox-clock.
Toesteltest: seriële opdracht `OTA PAUZE`.

## Build & flash

Bouwen: `python -m platformio run -e xiao` (Python 3.13 op het vaste pad,
zie de klokrepo). Geen secrets in deze repo. `sdkconfig.xiao` is de echte
configuratie; zet nieuwe opties ook in `sdkconfig.defaults`.

**Harde regel: geen flash zonder back-up in `flash/camera/`.** Wat op een
camera gaat (bootloader, partities, app), staat eerst in
`flash/camera/<JJJJ-MM-DD>-<korte commit>/` met een `LEESMIJ.txt` (wat werkt,
wat niet), gecommit en gepusht.

**Harde regel: `flash/camera/laatst-goed/` wijzigt alleen na een groene
toesteltest** (`scripts\toesteltest.py` in winprox-clock, camera aan de laptop:
`statuscheck 200`) én een log van minstens 30 minuten met `stand b`, meer dan 0
beelden/min en geen herstart. Het bewijs staat in de commitboodschap.
**Klanttoestellen alleen vanuit `laatst-goed`**: de Ops-flash
(`config/ops.php` in WinProx) wijst daarheen, niet naar `.pio/build`.

Flashen (VID `303A`, COM-nummer wisselt):

```cmd
python C:\Users\domin\.platformio\packages\tool-esptoolpy\esptool.py --chip esp32s3 --port COMx --baud 460800 write_flash 0x0 bootloader.bin 0x8000 partitions.bin 0x10000 firmware.bin
```

Herstarten zonder flash: `esptool.py --chip esp32s3 --port COMx chip_id`
(RTS via pyserial reset de USB-JTAG-poort niet). Wifi en inschrijving (NVS)
blijven bij flashen en herstarten staan. `RESET` over serieel wist ze.

## Geheugen (hard)

- Het intern RAM is krap naast het gezichts- en personenmodel. De
  **cameratask start als eerste** in `app_main` (32 KB stack); elke task die
  niet start = herstart. Op 4 december bleef de camera na een installatie via
  Bluetooth 40 minuten online zonder te kijken, omdat Bluetooth eerst het
  geheugen nam en de task stil niet startte.
- `card_task` bewaakt de cameratask (`run_beat`): na 90 s niet gestart of
  3 minuten stil = herstart.
- NimBLE-buffers in **PSRAM** (`CONFIG_BT_NIMBLE_MEM_ALLOC_MODE_EXTERNAL`).
- Fotoversleuteling in software (hardware-AES vond geen intern geheugen).
- In de doos-stand niet terugschakelen naar het kleine beeld (RGB565): dat
  vond na een foto geen intern blok meer en herstartte de camera. De
  Cameratest-foto neemt daarom het grote JPEG-beeld (`s0001.jpg`), zonder
  SD-kaart.
- De statuscheck (elke minuut) logt `stand`, beelden/min en `intern … blok …`.

## Seriële opdrachten (USB)

`LOOK`, `SNAP`, `SDTEST`, `SCAN`, `ARM`, `WSET <b64 ssid> <b64 wachtwoord>`,
`PAIR <code>`, `RESET` (wist wifi en inschrijving: alleen met akkoord).
