# WLED Volumetric 2 (based on WLED 17.0.0-devV5)

Volumetric effects for WLED: walk once around your LED tree (or any free-form LED object) with a smartphone, and WLED learns where every LED is in 3D. The "3D …" effects then work in real space. There's no app and no server; the phone uses its browser.

This is a fork of [WLED](https://github.com/wled/WLED), synced with WLED `main` at 8122976. It is not proposed for WLED upstream.

## What's new since Volumetric 1

* The "3D scan" and "3D map" rows are gone from WLED's Info page. The scan now opens from **Config → Usermods → Open 3D scan** (or `/vol`).
* New **Enabled** setting for Volumetric (on by default). Turn it off and reboot to take the "3D …" effects out of the effect list.
* 15 newer commits from WLED `main`, including fixes for the "Apply at boot" preset checkbox and for sunrise/sunset times.

## Install

1. Flash the `.bin` for your board, the same way as an official WLED release: OTA update, or WLED's web installer / esptool for a new board.
2. In WLED open **Config → Usermods** and press **Open 3D scan**. The first time, press **Download the engine**; the phone needs internet once. Offline, choose `WLED_volumetric_engine.wasm.gz` from this release instead.
3. Walk once around the tree, save the map, and pick a "3D …" effect.

The details are in `docs/volumetric/README.md`.

## Files

The release has the same ESP32 builds as WLED's releases, each with the `volumetric` usermod added to WLED's own usermods:
* `ESP32`
* `ESP32_Ethernet`
* `ESP32_WROVER`
* `ESP32-S2`
* `ESP32-C3`
* `ESP32-S3_WROOM-2`
* `ESP32-S3_16MB_opi`
* `ESP32-S3_8MB_opi`
* `ESP32-S3_8MB_none`
* `ESP32-S3_4M_qspi`
* `ESP32_HUB75`
* `ESP32-S3_Adafruit_Matrixportal`
* `ESP32-S3_16MB_opi_HUB75`
* `ESP32-S3_HD-WF2`
* `ESP32-S3_Waveshare_HUB75`

`SHA256SUMS.txt` has the checksums.

There are no ESP8266 builds. The volumetric usermod needs an ESP32, so those files would just be plain WLED; use an official WLED release for ESP8266.

## Testing

* All builds compile, but none of this release's files have been tried on a device yet.
* Volumetric 1 was tested on real hardware: ESP32 (no PSRAM) with 600 LEDs.
* 3D effects run on 1D segments, so on HUB75 matrices they are of limited use.
