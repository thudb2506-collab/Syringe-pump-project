<p align="center">
  <!-- Replace with your own banner/photo inside docs/ -->
  <img src="docs/images/pump_demo.jpg" alt="Syringe Pump Pro Hardware" width="720">
</p>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-blue.svg" alt="License: MIT"></a>
  <img src="https://img.shields.io/badge/MCU-ESP32--S3-E7352C.svg" alt="ESP32-S3">
  <img src="https://img.shields.io/badge/Driver-TMC2209%201%2F16-orange.svg" alt="TMC2209">
  <img src="https://img.shields.io/badge/Open--Source-Bioinstrumentation-brightgreen.svg" alt="Open Source Hardware">
</p>

# Syringe Pump Pro: Open-Source ESP32-S3 Bioinstrumentation

An easy-to-use, customizable, and closed-loop open-source automated syringe pump designed for laboratory fluid handling, microfluidic prototyping, and biomedical engineering education.

## The tl;dr

**Syringe Pump Pro** is a low-cost, standalone open-source alternative to commercial laboratory syringe pumps. Built around a dual-core **ESP32-S3** microcontroller, a silent **TMC2209** stepper driver, a **12-bit AS5600 magnetic rotary encoder**, custom two-layer PCBs, and 3D-printed mechanical parts, the system delivers precise infusion and withdrawal without requiring a tethered computer or Raspberry Pi.

Users can operate the pump directly via the built-in **1.3" SH1106 OLED display + single tactile push-button**, remotely from any smartphone or laptop over the pump's **Wi-Fi Web UI (`192.168.4.1`)**, or programmatically over **USB Serial**. Pre-calibrated syringe profiles (5 mL, 10 mL, and 20 mL) support one-tap plunger auto-loading, end-position travel, and real-time occlusion/slip monitoring.

---

## What is included?

* **Firmware (`firmware/syringe_pump_full/`):** Complete dual-core ESP32-S3 Arduino sketch featuring a 40 kHz DDS step pulse generator, trapezoidal acceleration/deceleration, AS5600 closed-loop slip detection and 3-phase auto-homing, SH1106 OLED interface, USB Serial CLI, and embedded responsive Web UI.
* **PCB Manufacturing Files (`hardware/pcb/`):** Ready-to-order 2-layer Gerber archives for both the Main Controller Board (`Gerber_PCB_Main_Board_2026-09-11.zip`) and the Tactile Button Board (`Gerber_PCB_Button_Board_2026-09-11.zip`).
* **Calibration Data (`calibration/`):** Gravimetric validation datasets and flow-rate accuracy tests for calibrated syringe sizes.
* **Documentation & Media (`docs/`):** System photos, wiring notes, and UI screenshots.

```text
Syringe-pump-project/
├── firmware/
│   └── syringe_pump_full/
│       └── syringe_pump_full.ino
├── hardware/
│   └── pcb/
│       ├── Gerber_PCB_Main_Board_2026-09-11.zip
│       └── Gerber_PCB_Button_Board_2026-09-11.zip
├── calibration/
└── docs/
```

---

## Getting Started

### Hardware, PCB Fabrication & Mechanical Components

The custom controller and button PCBs can be ordered directly by uploading the `.zip` Gerber archives in `hardware/pcb/` to any standard PCB manufacturer (e.g., JLCPCB, PCBWay). Core off-the-shelf hardware components include:

* **Microcontroller:** ESP32-S3 development module
* **Stepper Motor & Motion:** NEMA17 stepper motor (`1.8°`, 200 full steps/rev) + T8x8 lead screw (`8.0 mm/rev`) + linear rails/bearings
* **Motor Driver:** TMC2209 in standalone STEP/DIR mode (`1/16` microstepping → 3,200 steps/rev, 400 steps/mm)
* **Position & Slip Feedback:** AS5600 12-bit magnetic rotary encoder (`I2C: 0x36`) with diametric magnet mounted on the motor/lead-screw shaft
* **Local Interface:** 1.3" SH1106 OLED display (`I2C: 0x3C`, `128×64`) + tactile push-button

#### GPIO Pinout

| Peripheral | Signal | ESP32-S3 GPIO | Notes |
| :--- | :--- | :---: | :--- |
| **TMC2209 Driver** | `STEP` | `GPIO 18` | Driven by 40 kHz DDS timer on Core 1 |
| **TMC2209 Driver** | `DIR` | `GPIO 17` | Infusion/withdrawal direction control |
| **TMC2209 Driver** | `MS1` / `MS2` | `GPIO 42` / `GPIO 41` | Both pulled `HIGH` for 1/16 microstepping |
| **OLED + AS5600** | `SDA` / `SCL` | `GPIO 2` / `GPIO 1` | Shared I2C bus (`0x3C` OLED, `0x36` AS5600) |
| **User Control** | `BTN_MAIN` | `GPIO 10` | Active LOW (`INPUT_PULLUP`, short/long press) |

---

### Setting up the ESP32-S3 Firmware

1. Install **Arduino IDE** (v2.x recommended) and add the **esp32** board package by Espressif Systems (`version >= 3.0.0`) via **Boards Manager**.
2. Install the required library via **Library Manager**:
   * `U8g2` by olikraus (for SH1106 / SSD1306 OLED rendering)
3. Open `firmware/syringe_pump_full/syringe_pump_full.ino` in Arduino IDE.
4. Configure the board settings under **Tools**:
   * **Board:** `ESP32S3 Dev Module`
   * **USB CDC On Boot:** `Enabled` *(required by compile-time check)*
5. Upload the sketch to the ESP32-S3 and open **Serial Monitor** at `115200 baud` to verify startup diagnostics.

---

### Startup Checklist

Before starting an infusion or withdrawal run, make sure:

* The firmware is uploaded and the ESP32-S3 boots cleanly (OLED welcome screen appears).
* The stepper motor power supply (`12 V`) is connected and the TMC2209 `Vref` current limit is properly tuned.
* The diametric magnet is securely centered over the AS5600 sensor (`STATUS` reports `AS5600: OK`).
* The carriage is homed or origin-zeroed (`Set Origin` / `Auto Home`) before invoking auto-load presets (`5 mL`, `10 mL`, `20 mL`).
* The syringe barrel is firmly clamped and primed to remove air bubbles.

---

### Running the Pump

There are three ways to control **Syringe Pump Pro**:

1. **Wi-Fi Web Interface (Recommended):**
   * Connect your phone or laptop to the pump's Wi-Fi access point (default SSID/password defined in Section 1 of the `.ino` file).
   * Open **`http://192.168.4.1`** in any web browser.
   * Use the dashboard to auto-load `5 mL / 10 mL / 20 mL` syringes, jog `±5 mm`, set flow rate (`mL/h`) and target volume (`mL`), start/pause/stop runs, and monitor AS5600 slip in real time.
2. **Local OLED + Single Button (`GPIO 10`):**
   * **Short press:** Move menu cursor (`IDLE`), pause (`RUN`), or resume (`PAUSED`).
   * **Long press (≥ 0.5 s):** Select/execute item, hold to adjust rate/volume, or stop an active run.
3. **USB Serial CLI (`115200 baud`):**
   * Useful for automated scripting and calibration: `STATUS`, `LOAD5`, `LOAD10`, `LOAD20`, `ENDPOS`, `PARK`, `SETORG`, `INF <rate> <vol>`, `WDR <rate> <vol>`, `JOG <mm>`, `CAL <factor>`, `ENCGUARD`, `STOP`.

#### Calibrated Syringe Presets

| Syringe Size | Calibrated Inner Diameter (ID) | Auto-Load Position (`OFF`) | End Position (`END`) |
| :--- | :---: | :---: | :---: |
| **5 mL** | `11.81 mm` *(or `11.53 mm` post-gravimetric)* | `33.65 mm` *(or `24.08 mm` w/ nut offset)* | `79.03 mm` *(or `69.46 mm` w/ nut offset)* |
| **10 mL** | `16.04 mm` *(or `15.84 mm` post-gravimetric)* | `17.02 mm` | `77.32 mm` *(or `67.75 mm` w/ nut offset)* |
| **20 mL** | `20.10 mm` | `5.49 mm` | Disabled — high stall risk ([see Known Limitations](#known-limitations--future-improvements)) |

> *Fine-tuning:* Run gravimetric tests by weighing dispensed water (`1 g ≈ 1 mL` at room temperature) and adjust the volumetric correction factor via `CAL <factor>` in Serial Monitor, or update the `SYR[]` inner diameter directly in firmware.

---

## Tips / Hints

* **Preventing I2C Noise / OLED Freezing During Motor Runs:** Keep the `SDA (GPIO 2)` and `SCL (GPIO 1)` wires physically separated from the 4 NEMA17 stepper phase wires. Running the shared I2C bus at **`100 kHz`** (with automatic I2C bus recovery) significantly improves OLED display stability under stepper EMI.
* **TMC2209 Current & Stall Torque:** Adjust the TMC2209 potentiometer (`Vref`) to balance holding torque against motor heat. Higher current increases maximum back-pressure tolerance for viscous fluids or small-gauge needles, while keeping `START_SPS = 150` and `ACCEL_SPS2 = 1000` prevents missed steps on direction reversals.
* **AS5600 Occlusion Guard:** Enable `Occlusion Guard` (`ENCGUARD`) once the diametric magnet reads `OK`. If a clogged needle or mechanical jam causes actual shaft rotation to lag behind commanded steps beyond the configurable threshold (`10°–60°`, default `20°`), the pump executes an immediate hard stop and raises an alert on both OLED and Web UI.
* **Changing Wi-Fi Credentials:** Update `WIFI_SSID` and `WIFI_PASS` in Section 1 of `syringe_pump_full.ino` before deploying in a shared laboratory.

---

## How does it work, and how to modify it

**Syringe Pump Pro** splits real-time motion control and user-interface tasks across the two cores of the ESP32-S3:

* **Core 1 (Real-Time Motion & Control):** Runs a 40 kHz Direct Digital Synthesis (DDS) hardware timer interrupt (`Stp::onTick`) paired with a FreeRTOS trapezoidal ramp task (`motion_c1`), alongside hardware button debouncing, Serial CLI, and the HTTP Web Server.
* **Core 0 (Sensing & Display):** Runs an isolated FreeRTOS task (`oled_as5600_c0`) that polls the AS5600 angular position, computes cumulative turns and slip error, and refreshes the SH1106 OLED display without blocking step generation.

### Customizing the System

* **Adding Custom Syringes:** Edit the `SYR[]` lookup table and `off*Mm` / `end*Mm` offsets in Section 3 of `syringe_pump_full.ino`, then increment `MAGIC` so the ESP32-S3 refreshes its saved `Preferences` (NVS) defaults on next boot.
* **Modifying the Web UI:** The entire mobile-friendly HTML/CSS/JS dashboard is embedded in `INDEX_HTML` (Section 9) and includes a local browser preview mode—you can copy the HTML block into a standalone `.html` file to tweak styling before pasting it back into firmware.
* **Modifying Hardware / PCBs:** Inspect or regenerate fabrication outputs from the Gerber packages in `hardware/pcb/`.

---
## Known Limitations & Future Improvements

During hardware prototyping and benchtop validation, two mechanical/electromechanical limitations were identified:

### 1. Positioning Offset During Syringe Loading & Direction Reversal
* **Observation:** When parking the carriage to mount a syringe or jogging back and forth to engage the plunger (`LOAD5` / `LOAD10` / `LOAD20`), the pusher block occasionally stops slightly short of or past the exact plunger contact position.
* **Root Cause:** Mechanical backlash in the T8x8 lead-screw nut, slight flex in the 3D-printed carriage brackets, dimensional tolerances between syringe batches, and open-loop step positioning prior to mechanical zeroing.
* **Current Workaround:** Fine-tune plunger contact manually using the **`JOG ±5 mm`** controls (or Serial `JOG <mm>`) before starting an infusion, and recalibrate stored offsets on the fly with `SETORG` / `SETOFF5` / `SETOFF10`.
* **Planned Fix:** Integrate a dedicated physical endstop switch for deterministic homing, replace the standard brass nut with an anti-backlash POM/spring-loaded nut, and implement closed-loop position correction using the AS5600 magnetic encoder.

### 2. Stalling / Jamming Under Load with 20 mL Syringes
* **Observation:** While 5 mL and 10 mL syringes operate reliably, infusing with a **20 mL syringe** generates excessive axial resistance, causing the stepper motor to stall or jam.
* **Root Cause:** For a given fluid back-pressure $P$, required linear thrust scales with the plunger cross-sectional area ($F = P \cdot \pi d^2 / 4$). A 20 mL syringe (`ID = 20.10 mm`) has nearly **2.9× the cross-sectional area** of a 5 mL syringe (`ID = 11.81 mm`) plus higher rubber-stopper static friction. Combined with a high-lead **T8x8 lead screw (`8.0 mm/rev`)**—which favors linear speed over mechanical advantage—the required torque exceeds the current NEMA17 + TMC2209 torque ceiling.
* **Current Workaround:** Limit routine automated operation to **5 mL and 10 mL syringes** (automated `ENDPOS` travel is intentionally disabled for 20 mL in firmware).
* **Planned Fix:** Upgrade to a finer-pitch lead screw (e.g., **T8x2**, `2.0 mm/rev`, providing **4× higher axial thrust** at the same motor torque), use a higher-torque or planetary-geared NEMA17 motor, and optimize TMC2209 `Vref` current tuning with active driver cooling.
## Safety Considerations

Please review the [MIT License](LICENSE) before building, modifying, or deploying this system.

* **Research & Educational Use Only:** This device is an open-source laboratory prototype and is **not** certified as a clinical or medical device. Do **not** use it for human or veterinary infusion.
* **Mechanical & Pressure Limits:** Standard 3D-printed PLA brackets can deform under high back-pressure or degrade upon contact with certain organic solvents. Always verify mechanical rigidity and chemical compatibility in a dry-lab test before introducing biological or hazardous reagents.
* **Occlusion Protection:** While the AS5600 encoder provides software slip/stall detection, always test stall behavior and verify end-stop travel limits (`END5`, `END10`, `HOME_MAX_MM`) with an empty syringe before running unattended experiments.

---

## Authors

Developed at the **Department of Biomedical Engineering, International University – Vietnam National University Ho Chi Minh City (VNU-HCM)** by:

* **Đặng Bảo Thư** ([@thudb2506-collab](https://github.com/thudb2506-collab))
* **Lê Trần Bảo Anh** ([@AnnaLe-git](https://github.com/AnnaLe-git))
* **Nguyễn Võ Tâm Bình** ([@tbinh1806](https://github.com/tbinh1806))
---

## Prior Work and References

This project builds upon design principles and inspiration from the open-source bioinstrumentation community:

1. **Open-Source Syringe Pump Library:** Bas Wijnen, Emily J. Hunt, Gerald C. Anzalone, and Joshua M. Pearce, *"Open-Source Syringe Pump Library,"* PLOS ONE, 9(9): e107216 (2014). https://doi.org/10.1371/journal.pone.0107216
2. **Poseidon Open-Source Bioinstrumentation System:** A. Sina Booeshaghi, Eduardo da Veiga Beltrame, Dylan Bannon, Jase Gehring, and Lior Pachter, *"Principles of open source bioinstrumentation applied to the poseidon syringe pump system,"* Scientific Reports, 9: 12385 (2019). https://doi.org/10.1038/s41598-019-48815-9
