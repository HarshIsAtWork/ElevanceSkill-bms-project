# Real-Time EV Battery Management System (BMS)

Modular ESP32-based Battery Management System developed for the ElevanceSkills embedded internship and simulated in Wokwi.

**Live Wokwi Project:** https://wokwi.com/projects/478681438539766785

## Task Status

| # | Task | Status | Location |
|---|------|--------|----------|
| 1 | Modular Battery Management Engine | Implemented | `firmware/bms_engine.h/.cpp` |
| 2 | Non-Blocking Protection Relay & Safety System | Implemented | `firmware/safety_relay.h/.cpp` |
| 3 | Flicker-Free LCD Display Engine | Implemented | `firmware/lcd_display.h/.cpp` |
| 4 | Fault State Machine with Structured Recovery | Implemented | `firmware/fault_state_machine.h/.cpp` |
| 5 | Event-Driven Telemetry & Live Blynk Dashboard | Prototype only | `main_sketch.ino` (`ENABLE_BLYNK 0`) |
| 6 | Enterprise Blynk Analytics & Decision Dashboard | Prototype only | `main_sketch.ino` (`ENABLE_BLYNK 0`) |

## Architecture

The modular firmware in `firmware/` runs a non-blocking `millis()` loop at 100 ms sample/display cadence:

```text
ADC1 Potentiometers (GPIO 32–35)
        │
        ▼
   bms_engine          → BmsSnapshot (cell mV, min/max, imbalance, SoC, threshold, trend)
        │
        ▼
  safety_relay         → RelayStatus (hysteresis, debounce, anomaly checks, recovery)
        │
        ▼
fault_state_machine    → FsmStatus   (NORMAL / DEGRADED / FAILSAFE / SHUTDOWN + log)
        │
        ├──► lcd_display       → 16×2 I2C LCD (3 rotating pages + fault override)
        └──► GPIO 27 LED       → Protection indicator (relay_energized || relay_override)
```

- **BMS Engine (T1):** Single `NUM_CELLS` compile-time constant (default `4`, scalable to `16`), integer millivolts (`uint16_t`), piecewise-linear SoC LUT, SoC-adaptive imbalance limits (50 / 100 / 150 mV), and EMA trend detection.
- **Safety Relay (T2):** Non-blocking 5-state relay controller (`NORMAL → DEBOUNCE_ON → PROTECTED → COOLDOWN → OBSERVE`) with ±30 mV hysteresis, debounce ticks, anomaly detection (frozen, jump vs. genuine slew, out-of-range), and a 32-entry event ring buffer.
- **LCD Engine (T3):** Direct PCF8574 I2C driver (`Wire`, `0x27`) with row-level diff caching to avoid clearing/flicker, 5 s auto-rotation across Battery, System, and Telemetry pages, and immediate fault screen override.
- **Fault FSM (T4):** 4-state FSM with bitmask source isolation (`CELL`, `RELAY`, `COMM`, `ADC`), verification timers (`1.5 s` / `2.0 s`), operator-only reset from `SHUTDOWN`, and a 32-entry structured transition log.

## Hardware & Wokwi Pinout

| Component | ESP32 Pin | Notes |
|-----------|-----------|-------|
| Cell 1–4 potentiometers | GPIO 32, 33, 34, 35 | ADC1 (Wi-Fi safe), mapped to 3000–4200 mV |
| 16×2 I2C LCD (`0x27`) | SDA: GPIO 21, SCL: GPIO 22 | Powered from 5V / GND |
| Fault-test pushbutton | GPIO 26 → GND | Internal pull-up; injects 3 s ADC fault |
| Protection LED (220 Ω) | GPIO 27 | Driven by `relay_energized \|\| relay_override` |
| Relay coil pin (code) | GPIO 25 | Configured by `PROTECT_RELAY_PIN` in `safety_relay.h` |

## Repository Structure

```text
.
├── firmware/                  # Modular ESP32 firmware built for Wokwi
│   ├── firmware.ino           # Entry point, loop scheduler, fault-test harness
│   ├── bms_engine.h/.cpp      # Task 1: scalable cell analysis engine
│   ├── safety_relay.h/.cpp    # Task 2: non-blocking relay & anomaly detection
│   ├── lcd_display.h/.cpp     # Task 3: flicker-free I2C LCD engine
│   ├── fault_state_machine.h/.cpp # Task 4: deterministic fault FSM & recovery
│   └── secrets.example.h      # Wi-Fi/Blynk credential template (copy to secrets.h)
├── wokwi/
│   ├── diagram.json           # Wokwi circuit schematic
│   └── wokwi.toml             # Points to build/firmware.ino.{bin,elf}
├── docs/
│   ├── README.md              # Step-by-step VS Code + Wokwi guide
│   ├── lcd_display.md         # LCD display engine details
│   └── screenshots/           # Wokwi simulation & Serial Monitor captures
├── report/
│   └── REPORT.md              # Technical report
├── main_sketch.ino            # Standalone all-in-one sketch (Tasks 1–6)
├── ASSUMPTIONS.md             # Design decisions and assumptions
├── BUG_LOG.md                 # Issue log
├── SELF_ATTESTATION.md        # Originality attestation
├── Tasks.md                   # Internship task descriptions
└── Instructions.md            # Submission guidelines
```

## Build & Run

### Wokwi (VS Code)
1. Install the **Arduino** and **Wokwi Simulator** extensions and the ESP32 board package (`esp32:esp32:esp32`).
2. Open `firmware/firmware.ino` and run **Arduino: Verify** (outputs to `build/`).
3. Run **Wokwi: Select Config File** → `wokwi/wokwi.toml`, then **Wokwi: Start Simulator**.
4. Open the Serial Monitor at **115200 baud**, turn the four potentiometers to vary cell voltages, or press the blue **ADC FAULT TEST** button to trigger a 3 s fault/reset cycle.

### Physical ESP32 (Arduino IDE)
1. Install the Espressif ESP32 board package.
2. Copy `firmware/secrets.example.h` to `firmware/secrets.h` and fill in your credentials (only needed once Wi-Fi/Blynk are integrated into `firmware/`).
3. Open `firmware/firmware.ino`, select your ESP32 board and COM port, and click **Upload**.

## Screenshots

Captured from the [live Wokwi simulation](https://wokwi.com/projects/478681438539766785) (running the standalone all-in-one Tasks 1–6 sketch):

| Capture | Highlights |
|---------|------------|
| [01_boot_to_failsafe.png](docs/screenshots/01_boot_to_failsafe.png) | Boot → `NORMAL` → `FAILSAFE` on `F01 CELL_UV (C4)`, emergency relay open, LCD fault override (`!FAULT 1/2 CELL / C4 UNDERVOLT`) |
| [02_telemetry_and_latched_faults.png](docs/screenshots/02_telemetry_and_latched_faults.png) | Wi-Fi RSSI monitoring (`-77 dBm`, `FAIR`), `TLM>` event logs (`PARAM`, `FLT+`), latched `IMB_CRIT`/`CELL_UV`/`IMB_WARN`/`ADC_RANGE` |
| [03_step_accepted_and_shutdown.png](docs/screenshots/03_step_accepted_and_shutdown.png) | Accepted genuine load step (`C4: 3945→4484 mV`), `FAILSAFE → SHUTDOWN` on `F03 CELL_CRIT`, LCD rotating latched faults (`!FAULT 1/7 CELL`) |

## Documentation

- [Technical Report](report/REPORT.md)
- [Wokwi Setup Guide](docs/README.md)
- [LCD Display Engine](docs/lcd_display.md)
- [Assumptions & Design Decisions](ASSUMPTIONS.md)
- [Bug Log](BUG_LOG.md)
- [Self-Attestation](SELF_ATTESTATION.md)
- [Tasks](Tasks.md) | [Submission Instructions](Instructions.md)
