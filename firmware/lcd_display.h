#pragma once
#include <Arduino.h>
#include <LiquidCrystal.h>
#include "bms_engine.h"
#include "safety_relay.h"

// Flicker‑free LCD engine that rotates pages and shows fault screen.
class LCDDisplayEngine {
public:
    LCDDisplayEngine();
    void begin();
    void update(const BmsSnapshot& snap, const RelayStatus& status);
private:
    LiquidCrystal lcd;
    uint32_t lastPageChange = 0;
    uint8_t currentPage = 0;
    static constexpr uint32_t pageIntervalMs = 5000; // 5 s per page
    bool faultOverride = false;
    // Store last drawn strings to avoid unnecessary writes
    char lastLines[3][2][17]; // 3 pages, 2 lines each, null‑terminated
    void clearLine(uint8_t line);
    void drawBatteryPage(const BmsSnapshot& snap);
    void drawSystemPage(const RelayStatus& status);
    void drawTelemetryPage(const BmsSnapshot& snap);
    void drawFaultPage(const RelayStatus& status);
};
