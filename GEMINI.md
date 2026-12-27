# MagLoopControl — Project Context

## Overview
- **Author / Callsign:** G2DJM
- **Current Firmware:** `v1.1.4` (`MagLoopControl/MagLoopControl.ino`)
- **Hardware:**
  - ESP32-2432S028 (2-USB CYD, ST7789 240x320 + XPT2046 touch)
  - 74HCT32 buffer + Leadshine DM422C stepper driver
  - Pins: `PUL=26`, `DIR=22`, `ENA=27`
  - NanoVNA V2.2 via browser Web Serial (115200 baud)

## Key Conventions
- **Motor coordinate system:** Negative travel (`-48000` to `0` on author's build). `invertFreqDir` (`invDir` in NVS, default `true`) controls whether `-` nudge buttons send positive step deltas (`Freq-`) in Antenna Mode.
- **Nudge defaults:** `50` (`nd_A2`) and `200` (`nd_B2`) steps. Long-press/right-click edits both `-` and `+` in a pair together.
- **Wi-Fi security:** `/status` returns `wssids` (SSIDs only). Passwords are never exposed to the web UI; leaving a password blank preserves the stored password.
- **NanoVNA Auto-Scan:** `updateScanRange()` immediately updates `Start Step` / `End Step` to `center +/- 500` (clamped to soft limits) when switching bands. `startAutoScan()` handles descending ranges and renders the live SVG SWR plot (`#scanSvg`).
- **Destructive actions:** Both **Zero Home** (Web & CYD) and **Reset Bands** (Web) require confirmation.
- **Keep `struct Rect` at the top** of the `.ino` so Arduino's auto-prototype generator sees it before function declarations.
- **Build tool:** `build_upload.ps1` using `arduino-cli` with FQBN `esp32:esp32:esp32`.
