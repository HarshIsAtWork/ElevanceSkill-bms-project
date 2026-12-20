# Running the BMS Simulation in VS Code

Open the repository root as the VS Code workspace. The Arduino extension builds `firmware/firmware.ino`, and the Wokwi configuration lives in `wokwi/`.

## Setup & Run

1. Install the **Arduino** and **Wokwi Simulator** VS Code extensions.
2. Install the Espressif ESP32 board package and select `esp32:esp32:esp32` (ESP32 Dev Module).
3. Open `firmware/firmware.ino` and run **Arduino: Verify**. Output is written to `build/`.
4. Run **Wokwi: Select Config File** and choose `wokwi/wokwi.toml`, then run **Wokwi: Start Simulator** (loads `build/firmware.ino.bin` and `build/firmware.ino.elf`).
5. Open the Wokwi Serial Monitor at **115200 baud**.

## Circuit & Controls

| Part | ESP32 Pin | Function |
|------|-----------|----------|
| Cell 1–4 potentiometers | GPIO 32, 33, 34, 35 | Adjust simulated cell voltages (3000–4200 mV) |
| 16×2 I2C LCD (`0x27`) | SDA: GPIO 21, SCL: GPIO 22 | VCC = 5V, GND = GND |
| Red protection LED (+220 Ω) | GPIO 27 | Lit when protection relay or FSM override is active |
| Blue fault-test button | GPIO 26 (`INPUT_PULLUP`) | Injects a 3 s ADC fault → FSM `SHUTDOWN` → auto reset |

## Expected Behavior

- **Normal operation:** The LCD rotates every 5 seconds through **Battery**, **System**, and **Telemetry** pages.
- **Imbalance test:** Turn any potentiometer to widen the voltage spread beyond the adaptive SoC limit (`50 / 100 / 150 mV`) plus hysteresis (`30 mV`).
- **ADC fault test:** Press the blue button on GPIO 26. The firmware injects an ADC fault for 3 seconds, transitions the FSM to `SHUTDOWN`, lights the red LED on GPIO 27, overrides the LCD with the fault screen, then clears the fault and resets the FSM.

## Troubleshooting

- **Missing firmware file:** Re-run **Arduino: Verify** and confirm both `build/firmware.ino.bin` and `build/firmware.ino.elf` exist before starting Wokwi.

## Task 1 Screenshots

### Serial Monitor
![Task 1 Serial Monitor](https://github.com/user-attachments/assets/c2784d98-9984-490b-b95c-8f1d4553cfec)

### Circuit Diagram
![Task 1 Circuit Diagram](https://github.com/user-attachments/assets/f701c470-01db-491b-860a-3572d1d25848)
