#include "lcd_display.h"
#include <Arduino.h>

LCDDisplayEngine::LCDDisplayEngine() : lcd(12,11,5,4,3,2) {}

void LCDDisplayEngine::begin() {
    lcd.begin(16,2);
    memset(lastLines, 0, sizeof(lastLines));
    lcd.clear();
}

void LCDDisplayEngine::update(const BmsSnapshot& snap, const RelayStatus& status) {
    // Check for fault override
    if (status.active_faults > 0) {
        faultOverride = true;
    }
    if (faultOverride) {
        drawFaultPage(status);
        return;
    }

    // Rotate page if interval elapsed
    uint32_t now = millis();
    if (now - lastPageChange >= pageIntervalMs) {
        lastPageChange = now;
        currentPage = (currentPage + 1) % 3;
    }

    switch (currentPage) {
        case 0: drawBatteryPage(snap); break;
        case 1: drawSystemPage(status); break;
        case 2: drawTelemetryPage(snap); break;
    }
}

void LCDDisplayEngine::clearLine(uint8_t line) {
    lcd.setCursor(0,line);
    lcd.print("                "); // 16 spaces
    lcd.setCursor(0,line);
}

void LCDDisplayEngine::drawBatteryPage(const BmsSnapshot& snap) {
    // Line 0: SoC and imbalance
    char buf[17];
    snprintf(buf, sizeof(buf), "S:%3u%% I:%4umV", snap.soc_pct, snap.imbalance_mv);
    if (strcmp(buf, lastLines[0][0]) != 0) {
        lcd.setCursor(0,0); lcd.print(buf);
        strncpy(lastLines[0][0], buf, 17);
    }
    // Line 1: weakest cell
    snprintf(buf, sizeof(buf), "W:%uC V:%4umV", snap.weakest_idx+1, snap.weakest_mv);
    if (strcmp(buf, lastLines[0][1]) != 0) {
        lcd.setCursor(0,1); lcd.print(buf);
        strncpy(lastLines[0][1], buf, 17);
    }
}

void LCDDisplayEngine::drawSystemPage(const RelayStatus& status) {
    char buf[17];
    snprintf(buf, sizeof(buf), "St:%s", relayStateName(status.state));
    if (strcmp(buf, lastLines[1][0]) != 0) {
        lcd.setCursor(0,0); lcd.print(buf);
        strncpy(lastLines[1][0], buf, 17);
    }
    snprintf(buf, sizeof(buf), "RL:%s", status.relay_energized?"ON":"OFF");
    if (strcmp(buf, lastLines[1][1]) != 0) {
        lcd.setCursor(0,1); lcd.print(buf);
        strncpy(lastLines[1][1], buf, 17);
    }
}

void LCDDisplayEngine::drawTelemetryPage(const BmsSnapshot& snap) {
    char buf[17];
    snprintf(buf, sizeof(buf), "Avg:%4umV", snap.avg_mv);
    if (strcmp(buf, lastLines[2][0]) != 0) {
        lcd.setCursor(0,0); lcd.print(buf);
        strncpy(lastLines[2][0], buf, 17);
    }
    snprintf(buf, sizeof(buf), "Imb:%4umV", snap.imbalance_mv);
    if (strcmp(buf, lastLines[2][1]) != 0) {
        lcd.setCursor(0,1); lcd.print(buf);
        strncpy(lastLines[2][1], buf, 17);
    }
}

void LCDDisplayEngine::drawFaultPage(const RelayStatus& status) {
    // Fault code is number of active faults
    char buf[17];
    snprintf(buf, sizeof(buf), "FAULT! %u", status.active_faults);
    if (strcmp(buf, lastLines[0][0]) != 0) {
        lcd.setCursor(0,0); lcd.print(buf);
        strncpy(lastLines[0][0], buf, 17);
    }
    // Clear second line
    if (strcmp("", lastLines[0][1]) != 0) {
        lcd.setCursor(0,1); lcd.print("                ");
        lastLines[0][1][0] = '\0';
    }
}
