// sketch.ino - Task 1 demo / test harness
#include "bms_engine.h"
#include "safety_relay.h"
#include "fault_state_machine.h"
#include "lcd_display.h"

LCDDisplayEngine lcdEngine;

#define RUN_BENCHMARK 0   // set to 1, run once per NUM_CELLS value, record results
static const uint8_t FAULT_TEST_BUTTON_PIN = 26;
static const uint8_t PROTECT_INDICATOR_PIN = 27;
static const uint32_t ADC_FAULT_TEST_MS = 3000;
static bool adcFaultTestActive = false;
static uint32_t adcFaultTestStarted = 0;
static bool faultButtonWasPressed = false;

static void updateFaultTestButton() {
  const bool pressed = digitalRead(FAULT_TEST_BUTTON_PIN) == LOW;
  const uint32_t now = millis();

  if (pressed && !faultButtonWasPressed && !adcFaultTestActive) {
    fsm_set_adc_fault(true);
    adcFaultTestActive = true;
    adcFaultTestStarted = now;
    Serial.println("TEST: ADC fault injected for 3 seconds");
  }
  faultButtonWasPressed = pressed;

  if (adcFaultTestActive && now - adcFaultTestStarted >= ADC_FAULT_TEST_MS) {
    fsm_set_adc_fault(false);
    adcFaultTestActive = false;
    if (fsm_get_status().state != FSTATE_SHUTDOWN || !fsm_operator_reset()) {
      Serial.println("ERROR: ADC test ended without an FSM shutdown reset");
    } else {
      Serial.println("TEST: ADC fault cleared; FSM reset");
    }
  }
}

static const char* trendName(TrendState t) {
  switch (t) {
    case TREND_INCREASING: return "INCREASING";
    case TREND_DECREASING: return "DECREASING";
    default:               return "STEADY";
  }
}

static void printSnapshot(const BmsSnapshot& s) {
  Serial.print("Cells(mV):");
  for (uint8_t i = 0; i < NUM_CELLS; i++) { Serial.print(' '); Serial.print(s.cell_mv[i]); }
  Serial.println();
  Serial.printf("Weakest: C%u %umV | Strongest: C%u %umV | Imbalance: %umV | Limit: %umV | %s\n",
                s.weakest_idx + 1, s.weakest_mv, s.strongest_idx + 1, s.strongest_mv,
                s.imbalance_mv, s.threshold_mv, s.breach ? "BREACH" : "OK");
  Serial.printf("Avg: %umV | SoC: %u%% | Trend: %s\n\n", s.avg_mv, s.soc_pct, trendName(s.trend));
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
  lcdEngine.begin();
  pinMode(FAULT_TEST_BUTTON_PIN, INPUT_PULLUP);
  pinMode(PROTECT_INDICATOR_PIN, OUTPUT);
  digitalWrite(PROTECT_INDICATOR_PIN, LOW);
  bms_init();
  safety_init();
  fsm_init();
#if RUN_BENCHMARK
  runBenchmark();
#endif
}

void loop() {
  updateFaultTestButton();

  static uint32_t lastUpdate = 0;
  if (millis() - lastUpdate >= 100) {
    lastUpdate = millis();
    lcdEngine.update(bms_get_snapshot(), safety_get_status(), fsm_get_status());
  }
  static uint32_t lastPrint = 0;
  bool fresh = bms_update();
  if (fresh) {
    safety_update();
    fsm_update();
  }
  const RelayStatus& r = safety_get_status();
  // Let FSM override relay command if needed
  const FsmStatus& fsm = fsm_get_status();
  digitalWrite(PROTECT_INDICATOR_PIN, (r.relay_energized || fsm.relay_override) ? HIGH : LOW);
  if (fresh && millis() - lastPrint >= 500) {
    lastPrint = millis();
    printSnapshot(bms_get_snapshot());
    Serial.printf("FSM: %s | src=0x%02X cell_faults=0x%02X\n",
      faultStateName(fsm.state), fsm.active_sources, fsm.cell_faults);
  }
}
