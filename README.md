# MagLoopControl

Automated magnetic loop antenna capacitor controller built for an **ESP32-2432S028 (2-USB "CYD" ST7789 + XPT2046)**, **74HCT32** level-shifter/buffer, and **Leadshine DM422C** stepper driver, with integrated **NanoVNA V2.2** Web Serial auto-tuning and a responsive web console.

**Copyright (c) 2026 G2DJM**  
Current Firmware: **`v1.1.4`**

**Live Interactive Demo:** [Try the MagLoopControl Web Console](https://g2djm-neil.github.io/MagLoopControl/)
---

## Features
- **Local Touchscreen UI (240x320 Portrait):**
  - 2-page interface: **TUNE / BANDS** (8 editable presets, hold-to-jog, micro-nudge, confirm-to-save overlay) and **MOTOR / CAL** (continuous run, angle move, jog speed, shaft release, protected **Zero Home**).
  - Boot splash displaying firmware version (`v1.1.4`) and `(c) 2026 G2DJM`.
- **Responsive Web Console (`http://motorcontrol.local`):**
  - Toggleable **440px / WIDE** layout.
  - **Jog & Micro-Nudge** with editable step pairs (defaults: **`50`** and **`200`** steps; long-press or right-click to edit both `-` and `+` together).
  - **8 Editable Band Presets** with custom names, frequencies, and step positions.
  - **Calibration Curve & Predictor:** Polynomial (`deg 2-3`) or physics-based (`step vs 1/f^2`) fit with `R^2` readout, residuals, and one-click `GO` prediction.
  - **Collapsible Tool Accordions:**
    - **Continuous Run**
    - **Angle Move & Shaft Lock**
    - **NanoVNA Auto-Tune (Web Serial):** 8-band CW SOL calibration (stored in browser `localStorage`), auto-centered dual-pass (coarse + fine) SWR scan clamped to soft limits, and a **real-time SVG SWR graph**.
    - **Tuning, Soft Limits, Mode & Home:** Steps/rev, anti-backlash overshoot, soft limits, **Invert Freq Direction (`-steps = Freq+`)** toggle, Antenna Mode (auto motor power-off when stopped), protected **Zero Home**, and protected **Reset Bands**.
    - **Wi-Fi Settings:** 3 STA credential slots (passwords never exposed; leaving blank preserves existing password) with automatic AP fallback (`MagLoop-AP` / `magloop123`).
    - **Backup / Restore (JSON)**
    - **Firmware Update (OTA)**
- **Anti-Backlash Positioning:** Overshoots negative moves and approaches the final target consistently from the same direction.

---

## Hardware Wiring (2-USB CYD -> 74HCT32 -> DM422C)

| Signal | ESP32-2432S028 Pin | Notes |
| :--- | :--- | :--- |
| **PUL (Step)** | `GPIO 26` | P3 Pin 3 (isolated IO22 pad bridged to GPIO 26) |
| **DIR** | `GPIO 22` | CN1 IO22 |
| **ENA** | `GPIO 27` | CN1 IO27 (`HIGH` = locked with +5V OPTO) |
| **TFT SCLK / MOSI / MISO / DC / CS** | `14 / 13 / 12 / 2 / 15` | HSPI ST7789 |
| **TFT Backlight** | `GPIO 21` | PWM |
| **Touch SCLK / MOSI / MISO / CS / INT** | `25 / 32 / 39 / 33 / 36` | VSPI XPT2046 |

---

## Enabling Web Serial over HTTP (Chrome / Edge)
Because the CYD serves the Web Console over plain `http://`, Chromium browsers hide `navigator.serial` unless the origin is whitelisted:

1. Open `chrome://flags/#unsafely-treat-insecure-origin-as-secure` (or `edge://flags/...`).
2. Enter:
   ```text
   http://motorcontrol.local
   ```
   *(If you also access by IP, separate with a comma and no trailing slash, e.g. `http://motorcontrol.local,http://192.168.1.45`.)*
3. Set the dropdown to **Enabled** and click **Relaunch**.

---

## Quick Start & Calibration Workflow
1. Flash `MagLoopControl/MagLoopControl.ino` (see `build_upload.ps1` or Arduino IDE with **LovyanGFX** installed).
2. Connect to `MagLoop-AP` (password `magloop123`) or configure your home Wi-Fi under **Wi-Fi Settings**.
3. Open **Tuning, Soft Limits, Mode & Home**:
   - Set **Steps per Revolution**, **Anti-Backlash**, and **Soft Limits** (e.g., `-48000` to `0`).
   - Confirm **Invert Freq Direction (`-steps = Freq+`)** matches your capacitor/leadscrew orientation.
   - Switch to **Antenna Mode** if you want the stepper coil to power down automatically when idle.
4. Manually tune 2 wide-apart bands (e.g., `40m` and `15m`) using **Jog / Nudge** and save them with **SET -> SAVE**.
5. Expand **NanoVNA Auto-Tune (Web Serial)**, click **CONNECT VNA**, optionally run **Cal OPEN / SHORT / LOAD**, select a band slot, and click **AUTO-SCAN** to sweep around the saved or predicted position with the live SWR plot.

---

## HTTP API Summary
| Endpoint | Purpose |
| :--- | :--- |
| `GET /status` | JSON telemetry (`fw`, `author`, `mode`, `pos`, `en`, `ant`, `inv`, `ap`, `spr`, `bl`, `le`, `lmin`, `lmax`, `ndA`, `ndB`, `names`, `bands`, `freqs`, `wssids`) |
| `GET /fwd`, `/bwd`, `/stop`, `/zero` | Continuous move, stop, zero home |
| `GET /jog?d=0\|1` | Hold-to-jog |
| `GET /nudge?d=<steps>` | Relative step nudge |
| `GET /set_nudge?p=1\|2&v=<steps>` | Persist micro-nudge pair magnitude |
| `GET /goto?step=<pos>` | Absolute move with soft limits and anti-backlash |
| `GET /band_go?i=<0-7>` | Recall band preset |
| `GET /band_save?i=<0-7>&f=<MHz>&n=<name>` | Save current position to band slot |
| `GET /clear_bands?all=1` or `?i=<0-7>` | Clear all or single band slot |
| `GET /save_tuning?spr=&bl=&le=&min=&max=&inv=` | Persist tuning & direction config |
| `GET /export`, `POST /import` | JSON backup and restore |
| `POST /update` | OTA `.bin` firmware upload |

---

## License
Copyright (c) 2026 G2DJM.
