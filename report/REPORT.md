# Real-Time EV Battery Management System — Technical Report

## 1. Project Overview

A non-blocking ESP32 Battery Management System (BMS) built for the ElevanceSkills embedded internship and simulated in Wokwi. The modular firmware (`firmware/`) implements Tasks 1–4 using integer millivolt math, `millis()` scheduling, and snapshot-based module interfaces. Tasks 5–6 (telemetry and Blynk analytics) are prototyped in `main_sketch.ino` (`ENABLE_BLYNK 0`).

## 2. Architecture

Modules share read-only snapshot structs (`BmsSnapshot`, `RelayStatus`, `FsmStatus`) so analysis, safety logic, fault handling, and UI stay decoupled.

```mermaid
flowchart LR
    ADC["ADC1 Pots (32-35)"] --> BMS["bms_engine"]
    BMS --> RELAY["safety_relay"]
    BMS --> FSM["fault_state_machine"]
    RELAY --> FSM
    BMS --> LCD["lcd_display"]
    RELAY --> LCD
    FSM --> LCD
    RELAY --> LED["Protect LED (27)"]
    FSM --> LED
```

| Module | Files | Role |
|--------|-------|------|
| BMS Engine (T1) | `firmware/bms_engine.h/.cpp` | Cell sampling, imbalance, SoC LUT, adaptive limits, EMA trend |
| Safety Relay (T2) | `firmware/safety_relay.h/.cpp` | Anti-chatter relay control, anomaly checks, timed recovery, event log |
| LCD Display (T3) | `firmware/lcd_display.h/.cpp` | PCF8574 I2C driver, row-diff cache, page rotation, fault override |
| Fault FSM (T4) | `firmware/fault_state_machine.h/.cpp` | 4-state FSM, fault-source isolation, verification, transition log |
| App Entry | `firmware/firmware.ino` | 100 ms loop, GPIO 26 fault-test button, serial log, benchmark hook |

## 3. Design Summary

| Task | Key Parameters & Behavior |
|------|---------------------------|
| **T1 — BMS Engine** | `NUM_CELLS = 4` (scalable to 16 via single constant; extra cells simulated deterministically). `uint16_t` mV (`3000–4200 mV`), 10-point SoC LUT, adaptive limits (`50 / 100 / 150 mV`), EMA trend (`alpha = 1/4`, `1 s` cadence, `5 mV` deadband). `O(N)` RAM and runtime. |
| **T2 — Safety Relay** | 5-state non-blocking flow: `NORMAL → DEBOUNCE_ON → PROTECTED → COOLDOWN (2 s) → OBSERVE (3 s)`. `±30 mV` hysteresis, `3 / 5` tick debounce, anomaly checks (out-of-range `<2500 / >4500 mV`, frozen, jump vs. sustained load slew), 32-entry event log. |
| **T3 — LCD Engine** | Direct `Wire` I2C driver (`0x27`, SDA 21, SCL 22, 100 kHz). Row-diff caching avoids screen clears/flicker. Refreshes every `100 ms`, rotates 3 pages (Battery, System, Telemetry) every `5 s`, overrides immediately on any fault. See [lcd_display.md](../docs/lcd_display.md). |
| **T4 — Fault FSM** | Bitmask source isolation (`CELL`, `RELAY`, `COMM`, `ADC`), verification timers (`1.5 s` / `2.0 s`), operator-only reset from `SHUTDOWN`, 32-entry structured transition log. |

```mermaid
stateDiagram-v2
    [*] --> NORMAL
    NORMAL --> DEGRADED: Cell / Comm fault
    NORMAL --> FAILSAFE: Relay mismatch
    NORMAL --> SHUTDOWN: ADC failure
    DEGRADED --> NORMAL: Clear 1.5 s
    DEGRADED --> FAILSAFE: Relay mismatch
    DEGRADED --> SHUTDOWN: ADC failure
    FAILSAFE --> DEGRADED: Verified 2.0 s
    FAILSAFE --> SHUTDOWN: ADC failure
    SHUTDOWN --> NORMAL: Operator reset
```

## 4. Verification

- **Build:** `esp32:esp32:esp32` via Arduino extension (`build/firmware.ino.{bin,elf}`).
- **Simulation:** Wokwi potentiometer sweeps, LCD rotation, fault injection, and Serial Monitor logs.
- **Benchmark:** Run `RUN_BENCHMARK 1` in `firmware/firmware.ino` for `NUM_CELLS = 4, 8, 12, 16`.

## 5. Simulation Results

### Wokwi Captures

**1. Boot → `FAILSAFE` & Fault Override** — `F01 CELL_UV (C4)` triggers emergency relay open and LCD override (`!FAULT 1/2 CELL`).
![Boot to FAILSAFE](../docs/screenshots/01_boot_to_failsafe.png)

**2. RSSI, Telemetry & Latched Faults** — Logs Wi-Fi RSSI (`-77 dBm`), `TLM>` events, and latched faults (`F07 ADC_RANGE` cleared live, held latched).
![Telemetry and latched faults](../docs/screenshots/02_telemetry_and_latched_faults.png)

**3. Load Step & `SHUTDOWN` Escalation** — Accepts genuine slew on `C4` (`3945→4484 mV`), escalates to `SHUTDOWN` on `F03 CELL_CRIT` (`!FAULT 1/7 CELL`).
![Load step and shutdown](../docs/screenshots/03_step_accepted_and_shutdown.png)

### Scaling Benchmark (Task 1)

| `NUM_CELLS` | `sizeof(BmsSnapshot)` (B) | Free Heap (B) | `sample_cells` (µs) | `analyze` (µs) |
|-------------|---------------------------|---------------|---------------------|----------------|
| 4 | TBD | TBD | TBD | TBD |
| 8 | TBD | TBD | TBD | TBD |
| 12 | TBD | TBD | TBD | TBD |
| 16 | TBD | TBD | TBD | TBD |

## 6. Challenges & Bugs

See [BUG_LOG.md](../BUG_LOG.md) _(TBD — add entries as resolved)_.

## 7. Assumptions

See [ASSUMPTIONS.md](../ASSUMPTIONS.md) for cell model, ADC1 pinout, thresholds, and timing choices.

## 8. Conclusion

Tasks 1–4 are implemented as decoupled, non-blocking modules in `firmware/`, with Tasks 5–6 prototyped in `main_sketch.ino`. Remaining items before final submission: unify Tasks 5–6, record benchmark numbers, capture healthy-state/Blynk screenshots, update `BUG_LOG.md` and `SELF_ATTESTATION.md`, and record the demo video.
