// ElevanceSkill_EV_BMS_project.ino
// Root-level Wokwi sketch. Includes the modular firmware/ modules and
// drives the protection relay + status LEDs so the simulation shows a
// real BMS reacting to cell imbalance.
#include "firmware/bms_engine.h"
#include "lcd_display.h"

LCDDisplayEngine lcdEngine;

void setup() {
    lcdEngine.begin();
    pinMode(27, OUTPUT);     // green = normal/healthy indicator
    digitalWrite(27, LOW);
    bms_init();
    safety_init();
#if RUN_BENCHMARK
    runBenchmark();
#endif
}

void loop() {
    static uint32_t lastUpdate = 0;
    if (millis() - lastUpdate >= 100) {
        lastUpdate = millis();
        lcdEngine.update(bms_get_snapshot(), safety_get_status());
    }
    static uint32_t lastPrint = 0;
    bool fresh = bms_update();
    if (fresh) safety_update();
    const RelayStatus& r = safety_get_status();
    digitalWrite(27, !r.relay_energized);
    if (fresh && millis() - lastPrint >= 500) {
        lastPrint = millis();
        printSnapshot(bms_get_snapshot(), r);
    }
}
// Arduino CLI compiles only the .ino + headers; pull in the .cpp modules
// directly so the modular firmware links into the Wokwi build.
#include "firmware/bms_engine.cpp"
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

#define RUN_BENCHMARK 0   // set to 1, run once per NUM_CELLS value, record results

static const char* trendName(TrendState t) {
  switch (t) {
    case TREND_INCREASING: return "INCREASING";
    case TREND_DECREASING: return "DECREASING";
    default:               return "STEADY";
  }
}

static void printSnapshot(const BmsSnapshot& s, const RelayStatus& r) {
  Serial.print("Cells(mV):");
  for (uint8_t i = 0; i < NUM_CELLS; i++) { Serial.print(' '); Serial.print(s.cell_mv[i]); }
  Serial.println();
  Serial.printf("Weakest: C%u %umV | Strongest: C%u %umV | Imbalance: %umV | Limit: %umV | %s\n",
                s.weakest_idx + 1, s.weakest_mv, s.strongest_idx + 1, s.strongest_mv,
                s.imbalance_mv, s.threshold_mv, s.breach ? "BREACH" : "OK");
  Serial.printf("Avg: %umV | SoC: %u%% | Trend: %s\n", s.avg_mv, s.soc_pct, trendName(s.trend));
  Serial.printf("Relay: %-10s | energized=%d | faults=%d | frozen=0x%02X | xitions=%lu | events=%lu\n",
                relayStateName(r.state), r.relay_energized, r.active_faults,
                r.frozen_cells, (unsigned long)r.transitions, (unsigned long)r.events);
  Serial.println();
}

#if RUN_BENCHMARK
static void runBenchmark() {
  const uint32_t N = 1000;
  Serial.printf("=== Benchmark: NUM_CELLS=%d ===\n", NUM_CELLS);
  Serial.printf("sizeof(BmsSnapshot)=%u bytes\n", (unsigned)sizeof(BmsSnapshot));
  Serial.printf("Free heap: %u bytes\n", (unsigned)ESP.getFreeHeap());

  uint32_t t0 = micros();
  for (uint32_t i = 0; i < N; i++) bms_sample_cells();
  uint32_t t1 = micros();
  for (uint32_t i = 0; i < N; i++) bms_analyze();
  uint32_t t2 = micros();

  Serial.printf("sample_cells: %.2f us/call\n", (t1 - t0) / (float)N);
  Serial.printf("analyze:      %.2f us/call\n", (t2 - t1) / (float)N);
}
#endif

void setup() {
  Serial.begin(115200);
  pinMode(27, OUTPUT);     // green = normal/healthy indicator
  digitalWrite(27, LOW);
  bms_init();
  safety_init();
#if RUN_BENCHMARK
  runBenchmark();
#endif
}

void loop() {
  static uint32_t lastPrint = 0;
  bool fresh = bms_update();
  if (fresh) safety_update();
  const RelayStatus& r = safety_get_status();

  // Status LEDs mirror the relay coil: red on when protected, green when normal.
  digitalWrite(27, !r.relay_energized);

  if (fresh && millis() - lastPrint >= 500) {
    lastPrint = millis();
    printSnapshot(bms_get_snapshot(), r);
  }
}