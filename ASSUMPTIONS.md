# Assumptions & Design Decisions

Key engineering choices and rationale across each task. Items marked **TBD** should be finalized before submission.

## Task 1 — Modular Battery Management Engine

- **Cell chemistry:** Modeled as Li-ion NMC (3.0–4.2 V per cell). **TBD:** cite a specific cell datasheet if claiming a production OCV curve.
- **Physical inputs:** 4 potentiometers wired to ESP32 **ADC1** pins (GPIO 32, 33, 34, 35) with 12-bit resolution and `ADC_11db` attenuation. ADC1 is chosen because ADC2 cannot be used concurrently with Wi-Fi (required for Tasks 5–6).
- **Scaling beyond 4 cells:** `NUM_CELLS` is a single compile-time constant (default `4`). Cells beyond the 4 physical ADC pins are deterministically simulated as `mean(real_cells) + ((i * 37) % 61) - 30` mV, clamped to `[3000, 4200]` mV, so scaling tests (4/8/12/16 cells) remain repeatable without extra ADC hardware.
- **Voltage representation:** `uint16_t` millivolts throughout the core path (no floating-point math) to keep memory footprint predictable and execution fast.
- **SoC estimation:** Piecewise-linear interpolation over a 10-point voltage-to-SoC lookup table (`SOC_TABLE` in `firmware/bms_engine.cpp`). This is an illustrative NMC curve, not a calibrated coulomb counter.
- **Adaptive imbalance threshold:** Tightens near SoC extremes where an outlier cell risks over-charge/over-discharge:
  - `SoC <= 15%` or `SoC >= 90%` → **50 mV**
  - `SoC <= 30%` or `SoC >= 80%` → **100 mV**
  - `31% <= SoC <= 79%` → **150 mV**
- **Trend detection:** Imbalance is smoothed with an integer EMA (`alpha = 1/4`) and evaluated every `1000 ms` against a `5 mV` deadband to suppress ADC-noise chatter between `INCREASING`, `STEADY`, and `DECREASING`.

## Task 2 — Non-Blocking Protection Relay & Safety System

- **Timing:** All timers use `millis()` elapsed-time checks (no `delay()` calls). Analysis runs on each 100 ms BMS snapshot tick.
- **Anti-chatter:**
  - Hysteresis: protect above `threshold + 30 mV`, release below `threshold - 30 mV`.
  - Debounce: `3` consecutive ticks (300 ms) to latch protection, `5` consecutive ticks (500 ms) to begin release.
- **Plausible cell range:** `[2500, 4500]` mV. Values outside this band are treated as sensor/wiring faults rather than valid NMC cell voltages.
- **Anomaly detection:**
  - **Frozen:** identical reading across the sliding window (`FROZEN_WINDOW_TICKS = 15`, `JUMP_WINDOW_TICKS = 8`).
  - **Jump vs. genuine load slew:** single-tick delta exceeding `300 mV` is checked against the sliding window; sustained monotone steps (`>= 60 mV/tick` across `>= 3` samples) are logged as `GENUINE_LOAD`, while isolated spikes latch `ANOMALY_JUMP`.
  - **Out-of-range:** values outside `[2500, 4500]` mV latch immediately and skip secondary checks for that sample.
- **Recovery sequence:** After faults clear and release debounce completes, the relay stays energized through a `2000 ms` `COOLDOWN` and `3000 ms` `OBSERVE` stage before returning to `NORMAL`.
- **Event logging:** Fixed 32-entry ring buffer (`EVENT_LOG_SIZE = 32`) keeps RAM usage constant.
- **Pin mapping in Wokwi:** `safety_relay.h` drives `PROTECT_RELAY_PIN` (GPIO 25); the Wokwi circuit indicator LED is wired to GPIO 27 (`PROTECT_INDICATOR_PIN`) and reflects `relay_energized || fsm.relay_override`.

## Task 3 — Flicker-Free LCD Display Engine

- **Interface:** Direct `Wire` I2C driver targeting a PCF8574 backpack at address `0x27` (SDA=GPIO 21, SCL=GPIO 22, 100 kHz). No external LCD library is required in `firmware/`.
- **Flicker elimination:** Each 16-character row is padded and compared against a cached copy (`lastLines[0][row]`). Only changed rows are transmitted over I2C; `lcd.clear()` is called only once during `begin()`.
- **Refresh & rotation:** `firmware.ino` invokes `lcdEngine.update()` every `100 ms`; normal pages (`Battery`, `System`, `Telemetry`) auto-rotate every `5000 ms`.
- **Fault override:** Active when `status.active_faults > 0 || status.state != RELAY_NORMAL || fsm.state != FSTATE_NORMAL`, replacing normal pages immediately until cleared.

## Task 4 — Fault State Machine with Structured Recovery

- **States:** `FSTATE_NORMAL`, `FSTATE_DEGRADED`, `FSTATE_FAILSAFE`, `FSTATE_SHUTDOWN`.
- **Source isolation:** Latched bitmask tracks `FAULT_CELL`, `FAULT_RELAY`, `FAULT_COMMUNICATION`, and `FAULT_ADC` independently.
- **Steady voltages vs. frozen ADC:** Valid steady cell readings do not trigger ADC failure; `FAULT_ADC` is raised explicitly by `fsm_set_adc_fault()` or when pack average voltage is `0 mV`.
- **Verification windows:** `DEGRADED -> NORMAL` requires `1500 ms` fault-free (`DEGRADED_VERIFY_MS`); `FAILSAFE -> DEGRADED` requires `2000 ms` with relay mismatch and ADC fault clear (`FAILSAFE_VERIFY_MS`).
- **Operator reset:** `fsm_operator_reset()` clears latched sources and transitions `SHUTDOWN -> NORMAL`; it is rejected from any other state.
- **Fault-test button (Wokwi):** Pushbutton on GPIO 26 (`INPUT_PULLUP`) injects a `3000 ms` ADC fault, transitions the FSM to `SHUTDOWN`, then clears the fault and executes `fsm_operator_reset()`.
- **Transition log:** Fixed 32-entry ring buffer (`FSM_LOG_SIZE = 32`) records timestamp, previous state, new state, source, fault ID, and detail value.

## Tasks 5 & 6 — Telemetry & Analytics

Not yet modularized into `firmware/`. Currently prototyped in standalone `main_sketch.ino` with `ENABLE_BLYNK 0` (Wi-Fi state machine, 32-entry offline queue, risk score, recommendations, and Blynk virtual pins `V0–V41`). **TBD:** document final design choices once integrated into `firmware/`.
