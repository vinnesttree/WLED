# Volumetric: 3D effects from a smartphone scan

Volumetric effects for WLED: walk once around your LED tree (or any free-form LED object) with a
smartphone, and WLED learns where every LED is in 3D. Effects can then work in real space: stripes
that wind round the tree, waves that rise through it, shapes that sweep across it.

No app and no server are needed. The phone uses its browser, and the ESP32 serves everything,
including the scan engine. The scan and the effects are a port of
[TreeLights](https://github.com/vinnesttree/treelights).

ESP32 only (classic, S2, S3, C3, …).

## How it works

1. **Start the scan.** In WLED's UI open **Config → Usermods** and press **Open 3D scan**. The first
   time, the page installs the scan engine onto WLED with **Download the engine** (or from a file,
   offline).
2. **Walk around the tree.** WLED blinks a coded pattern on the LEDs, so every LED gives away its
   number. The phone films the tree while you walk once around it. A ring on screen shows which sides
   are done and how many LEDs have been found.
3. **Build the map.** When you stop, the phone works out where the camera was for each view and where
   every LED is in 3D. It uses the phone's motion sensor to know which way is up.
4. **Save it to WLED.** The map is stored on the ESP32. You can view it in 3D, turn it upright by
   hand, or upload a TreeLights `map.json` instead.
5. **Pick a "3D …" effect.** The ESP32 renders the effect once as a seamless loop (one exact cycle
   at 50 frames/s for repeating effects) and plays it back. WLED's **Peek** shows the tree in 3D with the live
   colours.

## Enable

In `platformio_override.ini`:

```ini
[env:esp32dev_volumetric]
extends = env:esp32dev
custom_usermods = audioreactive_v1 volumetric
```

## Documentation

All the detail is in [docs/volumetric/README.md](../../docs/volumetric/README.md):

* building, and why the engine must be committed and pushed before the firmware;
* the scan step by step, and how the up direction is chosen;
* the loop cache (RAM, PSRAM or LittleFS) and its limits;
* the HTTPS server the camera needs;
* settings, the HTTP API, the scan engine and the tests.
