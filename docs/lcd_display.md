## Flicker-Free LCD Display Engine

The Flicker-Free LCD Display Engine is designed to provide a smooth and efficient display for the Battery Management System (BMS). This engine updates only the portions of the display that have changed, eliminating unnecessary screen clearing and visible flickering. The display automatically rotates among three information pages: battery status, system state, and telemetry information. In the event of a critical fault, the LCD immediately overrides the normal display to show a dedicated fault screen until the fault is cleared.

### Features
- **Efficient Display Updates**: Only the changed portions of the display are updated, reducing flickering and improving readability.
- **Automatic Page Rotation**: The display rotates among three pages every 5 seconds, providing comprehensive information without user intervention.
- **Fault Override**: In case of a critical fault, the display immediately shows a fault screen, ensuring that critical information is always visible.
- **Non-Blocking Operation**: The display updates are handled in a non-blocking manner, ensuring that the system remains responsive.

### Implementation Details
- **LCDDisplayEngine Class**: This class manages the LCD display, handling page rotation, fault overrides, and efficient updates.
- **LiquidCrystal Library**: The engine uses the LiquidCrystal library to interface with the LCD.
- **BmsSnapshot and RelayStatus**: The engine uses these structures to get the current state of the BMS and relay, ensuring that the display always shows the most up-to-date information.

### Usage
To use the Flicker-Free LCD Display Engine, include the `lcd_display.h` header file in your project and create an instance of the `LCDDisplayEngine` class. Call the `begin()` method in the `setup()` function and the `update()` method in the `loop()` function to keep the display updated.

### Example Code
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
        lcdEngine.update(bms_get_snapshot(), safety_get_status());
    }
}
```