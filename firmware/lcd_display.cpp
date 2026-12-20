#include "lcd_display.h"
#include <Arduino.h>
#include <Wire.h>
#include <stdio.h>
#include <string.h>

namespace {
// The Wokwi reference circuit uses a PCF8574 I2C backpack on LCD address 0x27.
const uint8_t LCD_I2C_ADDRESS = 0x27;
const uint8_t LCD_BACKLIGHT = 0x08;
const uint8_t LCD_ENABLE = 0x04;
const uint8_t LCD_RS = 0x01;

void expanderWrite(uint8_t value) {
    Wire.beginTransmission(LCD_I2C_ADDRESS);
    Wire.write(value | LCD_BACKLIGHT);
    Wire.endTransmission();
}

void pulseEnable(uint8_t value) {
    expanderWrite(value | LCD_ENABLE);
    delayMicroseconds(1);
    expanderWrite(value & static_cast<uint8_t>(~LCD_ENABLE));
    delayMicroseconds(50);
}

void writeNibble(uint8_t nibble) {
    const uint8_t value = (nibble & 0xF0) | (nibble & LCD_RS);
    expanderWrite(value);
    pulseEnable(value);
}

void sendLcdByte(uint8_t value, bool isData) {
    const uint8_t mode = isData ? LCD_RS : 0;
    writeNibble((value & 0xF0) | mode);
    writeNibble(((value << 4) & 0xF0) | mode);
}

void lcdCommand(uint8_t command) {
    sendLcdByte(command, false);
}

void lcdSetCursor(uint8_t col, uint8_t row) {
    static const uint8_t rowOffsets[] = {0x00, 0x40};
    lcdCommand(0x80 | (col + rowOffsets[row & 1]));
}

void lcdPrintLine(const char* text) {
    for (uint8_t col = 0; col < 16; ++col) {
        sendLcdByte(static_cast<uint8_t>(text[col]), true);
    }
}

void lcdPrint(const char* text) {
    while (*text) sendLcdByte(static_cast<uint8_t>(*text++), true);
}
}

LCDDisplayEngine::LCDDisplayEngine() {}

void LCDDisplayEngine::begin() {
    Wire.begin(21, 22); // SDA, SCL on the ESP32 DevKit V4
    Wire.setClock(100000);
    delayMicroseconds(50000);
    expanderWrite(0x00);

    // HD44780 startup sequence, switching the controller to 4-bit mode.
    writeNibble(0x30);
    delayMicroseconds(4500);
    writeNibble(0x30);
    delayMicroseconds(4500);
    writeNibble(0x30);
    delayMicroseconds(150);
    writeNibble(0x20);
    lcdCommand(0x28); // 4-bit, 2-line, 5x8 font
    lcdCommand(0x0C); // display on, cursor off
    lcdCommand(0x06); // increment cursor
    lcdCommand(0x01); // clear display
    delayMicroseconds(2000);

    lastPageChange = millis();
    currentPage = 0;
    faultOverride = false;
    memset(lastLines, 0, sizeof(lastLines));
    lcdSetCursor(0, 0);
    lcdPrint("BMS Starting...");
    lcdSetCursor(0, 1);
    lcdPrint("LCD ready");
    memcpy(lastLines[0][0], "BMS Starting...", 16);
    memcpy(lastLines[0][1], "LCD ready        ", 17);
}

void LCDDisplayEngine::update(const BmsSnapshot& snap, const RelayStatus& status, const FsmStatus& fsm) {
    const bool faultActive = status.active_faults > 0 || status.state != RELAY_NORMAL || fsm.state != FSTATE_NORMAL;
    if (faultActive) {
        faultOverride = true;
    } else if (faultOverride) {
        faultOverride = false;
        memset(lastLines, 0, sizeof(lastLines));
    }

    if (faultOverride) {
        drawFaultPage(status, fsm);
        return;
    }

    const uint32_t now = millis();
    if (now - lastPageChange >= pageIntervalMs) {
        const uint32_t pagesElapsed = (now - lastPageChange) / pageIntervalMs;
        currentPage = static_cast<uint8_t>((currentPage + pagesElapsed) % 3);
        lastPageChange += pagesElapsed * pageIntervalMs;
    }

    switch (currentPage) {
        case 0: drawBatteryPage(snap); break;
        case 1: drawSystemPage(status, fsm); break;
        default: drawTelemetryPage(snap); break;
    }
}

void LCDDisplayEngine::drawBatteryPage(const BmsSnapshot& snap) {
    char line0[17], line1[17];
    snprintf(line0, sizeof(line0), "SOC:%3u%% Imb:%4u", snap.soc_pct, snap.imbalance_mv);
    snprintf(line1, sizeof(line1), "Weak C%u %4umV", snap.weakest_idx + 1, snap.weakest_mv);
    drawLines(line0, line1);
}

void LCDDisplayEngine::drawSystemPage(const RelayStatus& status, const FsmStatus& fsm) {
    char line0[17], line1[17];
    snprintf(line0, sizeof(line0), "FSM: %-11s", faultStateName(fsm.state));
    snprintf(line1, sizeof(line1), "Relay: %s Faults:%u",
             status.relay_energized ? "ON" : "OFF", status.active_faults);
    drawLines(line0, line1);
}

void LCDDisplayEngine::drawTelemetryPage(const BmsSnapshot& snap) {
    char line0[17], line1[17];
    snprintf(line0, sizeof(line0), "Avg cell: %4umV", snap.avg_mv);
    snprintf(line1, sizeof(line1), "Limit:%3umV Trend:%c", snap.threshold_mv,
             snap.trend == TREND_INCREASING ? '+' :
             snap.trend == TREND_DECREASING ? '-' : '=');
    drawLines(line0, line1);
}

void LCDDisplayEngine::drawFaultPage(const RelayStatus& status, const FsmStatus& fsm) {
    char line0[17], line1[17];
    snprintf(line0, sizeof(line0), "FAULT: %-9s", faultStateName(fsm.state));
    snprintf(line1, sizeof(line1), "R:%s SRC:%02X",
             (status.relay_energized || fsm.relay_override) ? "TRIP" : "OK",
             fsm.active_sources);
    drawLines(line0, line1);
}

void LCDDisplayEngine::drawLines(const char* line0, const char* line1) {
    const char* lines[2] = {line0, line1};
    for (uint8_t row = 0; row < 2; ++row) {
        char padded[17];
        memset(padded, ' ', 16);
        padded[16] = '\0';
        const size_t length = strnlen(lines[row], 16);
        memcpy(padded, lines[row], length);
        if (strncmp(padded, lastLines[0][row], 17) != 0) {
            lcdSetCursor(0, row);
            lcdPrintLine(padded);
            memcpy(lastLines[0][row], padded, sizeof(padded));
        }
    }
}
