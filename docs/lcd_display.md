# Flicker-Free LCD Display Engine

Implemented in [`firmware/lcd_display.h`](../firmware/lcd_display.h) and [`firmware/lcd_display.cpp`](../firmware/lcd_display.cpp) for Task 3.

## Features

- **Row-diff rendering:** Pads each 16-character line and compares it against the cached contents in `lastLines[0][row]`. Only changed rows are transmitted over I2C; `clear` is sent once during `begin()`.
- **Auto-rotating pages:** Cycles through 3 pages every `5000 ms` using a non-blocking `millis()` timer:
  - **Page 0 — Battery:** `SOC` %, imbalance (mV), weakest cell index and voltage
  - **Page 1 — System:** FSM state, relay state (`ON`/`OFF`), active fault count
  - **Page 2 — Telemetry:** average cell voltage (mV), adaptive limit (mV), trend (`+` / `-` / `=`)
- **Immediate fault override:** When `status.active_faults > 0`, `status.state != RELAY_NORMAL`, or `fsm.state != FSTATE_NORMAL`, the display immediately switches to the fault screen showing FSM state, relay status (`TRIP`/`OK`), and active fault-source bitmask (`SRC:%02X`).
- **No external LCD library:** Uses ESP32 `Wire` directly to drive the PCF8574 I2C backpack (`0x27`, 100 kHz) in 4-bit HD44780 mode.

## Wiring (Wokwi)

| LCD Pin | ESP32 Pin |
|---------|-----------|
| VCC | 5V |
| GND | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |

## Usage

```cpp
#include "lcd_display.h"

LCDDisplayEngine lcdEngine;

void setup() {
  lcdEngine.begin();
}

void loop() {
  static uint32_t lastUpdate = 0;
  if (millis() - lastUpdate >= 100) {
    lastUpdate = millis();
    lcdEngine.update(bms_get_snapshot(), safety_get_status(), fsm_get_status());
  }
}
```
