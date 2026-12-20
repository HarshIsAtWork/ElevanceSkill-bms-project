/*****************************************************************************
 *  Target : ESP32 DevKit-C v4 on Wokwi  |  16x2 I2C LCD  |  Blynk IoT dashboard
 *
 *  ONE cohesive architecture, ONE shared data model:
 *
 *   ADC sampling -> sensor validation -> BMS ENGINE (T1) -> protection/faults (T2,T4)
 *        -> STATE MACHINE (T4) -> RELAY CONTROLLER (T2)
 *        -> TELEMETRY QUEUE (T5) -> BLYNK PUBLISHER (T5/T6)
 *        -> LCD ENGINE (T3)         -> ANALYTICS / RISK (T6)
 *
 *  Sections:
 *   1 Config   2 Types   3 Globals   4 Logger   5 BMS engine (T1)
 *   6 Sensors + validation (T2)   7 Faults + state machine (T4)
 *   8 Relay controller (T2)       9 Telemetry queue (T5)
 *   10 Wi-Fi/Blynk comms (T5)     11 Analytics (T6)
 *   12 LCD engine (T3)            13 Input + serial commands   14 setup/loop
 *
 *  Nothing in this file calls delay(). Everything is millis()-based.
 *  Type "help" in the Serial Monitor for fault-injection commands.
 ******************************************************************************/
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <LiquidCrystal_I2C.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <ctype.h>

#define ENABLE_BLYNK 0     // 0 = run without Blynk (telemetry goes to Serial only)

#if ENABLE_BLYNK
  #define BLYNK_TEMPLATE_ID   "TMPL_REPLACE_ME"          // <- from your Blynk template
  #define BLYNK_TEMPLATE_NAME "EV BMS"
  #define BLYNK_AUTH_TOKEN    "REPLACE_WITH_YOUR_TOKEN"  // <- from your Blynk device

#endif

// ============================================================================
// 1. CONFIGURATION
// ============================================================================
constexpr uint8_t  NUM_CELLS = 4;               // <<< THE scalability constant (2..16)
static_assert(NUM_CELLS >= 2 && NUM_CELLS <= 16, "NUM_CELLS must be 2..16");

// --- hardware (matches diagram.json) ---
constexpr uint8_t  NUM_PHYSICAL_CELLS = 4;      // pots on GPIO 32,33,34,35
constexpr uint8_t  CELL_PINS[NUM_PHYSICAL_CELLS] = {32, 33, 34, 35};
constexpr uint8_t  PIN_RELAY  = 25;             // LED stands in for the relay coil
constexpr uint8_t  PIN_BUTTON = 26;             // to GND, INPUT_PULLUP
constexpr uint8_t  LCD_ADDR = 0x27, LCD_COLS = 16, LCD_ROWS = 2;

// --- simulation helpers ---
constexpr bool     SIM_ADC_DITHER = true;       // +-2 LSB noise so "frozen" detection means something in Wokwi
constexpr int      SIM_EXTRA_CELL_STEP = 45;    // cells 5..16 are synthetic copies of the 4 pots, offset in raw LSB

// --- scheduling ---
constexpr uint32_t SAMPLE_MS = 50, ANALYSIS_MS = 100, ANALYTICS_MS = 1000;
constexpr uint8_t  ADC_OVERSAMPLE = 4;

// --- voltage scaling: pot 0..3.3V -> pretend cell 2.50..4.50 V ---
constexpr int32_t  V_AT_ZERO_MV = 2500, V_SPAN_MV = 2000;

// --- sensor validation ---
constexpr uint16_t RAW_MIN_VALID = 30, RAW_MAX_VALID = 4065;   // outside => wiring open/short
constexpr uint16_t JUMP_RAW = 250;              // step bigger than this is a "candidate" jump (~122 mV)
constexpr uint16_t JUMP_TOL = 100;              // follow-up samples must stay within this of the candidate
constexpr uint8_t  JUMP_CONFIRM = 3;            // consistent samples => genuine load step, not noise
constexpr uint8_t  SPIKE_LIMIT = 5;             // rejected spikes ...
constexpr uint32_t SPIKE_WINDOW_MS = 3000;      // ... inside this window => ADC_SPIKE fault
constexpr uint16_t FROZEN_SAMPLES = 60;         // identical raw reads in a row (60 x 50 ms = 3 s)
constexpr uint8_t  OOR_SAMPLES = 3;

// --- protection thresholds (hysteresis = trip level vs clear level) ---
constexpr uint16_t UV_TRIP_MV = 3000, UV_CLEAR_MV = 3150;
constexpr uint16_t OV_TRIP_MV = 4250, OV_CLEAR_MV = 4150;
constexpr uint16_t CRIT_LOW_MV = 2700, CRIT_HIGH_MV = 4400, CRIT_HYST_MV = 100;
constexpr uint16_t IMB_WARN_HYST_MV = 20, IMB_CRIT_HYST_MV = 30;
constexpr uint32_t TRIP_MS = 500, CLEAR_MS = 1500;               // debounce for UV/OV
constexpr uint32_t CRIT_TRIP_MS = 300, CRIT_CLEAR_MS = 2000;
constexpr uint32_t IMB_WARN_TRIP_MS = 1000, IMB_CRIT_TRIP_MS = 800, IMB_CLEAR_MS = 2000;
constexpr uint32_t RELAY_MISMATCH_TRIP_MS = 600, RELAY_MISMATCH_CLEAR_MS = 1500;

// --- relay / state machine timing ---
constexpr uint32_t RELAY_COOLDOWN_MS = 2000, RELAY_PRECHECK_MS = 1500, RELAY_SETTLE_MS = 200;
constexpr uint32_t VERIFY_MS = 4000;             // FAILSAFE -> DEGRADED verification window
constexpr uint32_t DEGRADED_RECOVER_MS = 5000;   // DEGRADED -> NORMAL clean period
constexpr uint32_t RELAY_WELD_SHUTDOWN_MS = 8000;
constexpr uint8_t  FAILSAFE_REPEAT_COUNT = 3;    // 3 FAILSAFE entries ...
constexpr uint32_t FAILSAFE_REPEAT_WINDOW_MS = 90000;  // ... in 90 s => SHUTDOWN latch
constexpr uint8_t  MAX_BAD_CELLS_DEGRADED = (NUM_CELLS / 8 > 1) ? (NUM_CELLS / 8) : 1;

// --- BMS engine ---
constexpr uint8_t  TREND_SAMPLES = 8;            // imbalance history (scalar => O(1) in NUM_CELLS)
constexpr uint32_t TREND_PERIOD_MS = 500;
constexpr int      TREND_DEADBAND_MV = 6;
constexpr uint32_t RATE_WINDOW_MS = 2000;
constexpr float    DISCH_REF_MV_PER_S = 10.0f;   // discharge rate that earns the full threshold bonus
constexpr uint16_t DISCH_BONUS_MV = 30;
// adaptive imbalance thresholds vs SoC (tight at both ends of the SoC range, relaxed mid-range)
const uint8_t  TH_SOC[5]  = {0, 20, 50, 80, 100};
const uint16_t TH_WARN[5] = {80, 100, 150, 100, 80};
const uint16_t TH_CRIT[5] = {200, 250, 300, 250, 200};

// --- telemetry ---
constexpr uint8_t  Q_CAP = 32;
constexpr uint32_t PARAM_EVENT_MIN_GAP_MS = 500, HEARTBEAT_MS = 10000;
constexpr uint16_t VOLT_REPORT_DELTA_MV = 25, IMB_REPORT_DELTA_MV = 30;
constexpr uint8_t  SOC_REPORT_DELTA = 3;
constexpr uint32_t LIVE_AGE_MS = 2000;           // older than this when sent => tagged [Q]ueued
constexpr uint32_t PUBLISH_GAP_MS = 120;         // Blynk rate limiter (<= ~8 msg/s)
constexpr bool     TLM_ECHO_SERIAL = true;

// --- comms ---
const char*        CFG_WIFI_SSID = "Wokwi-GUEST";
const char*        CFG_WIFI_PASS = "";
constexpr int      CFG_WIFI_CHANNEL = 6;
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 10000, BACKOFF_MIN_MS = 1000, BACKOFF_MAX_MS = 16000;
constexpr uint32_t BLYNK_RETRY_MS = 5000, BLYNK_CONNECT_TIMEOUT_MS = 800;
constexpr uint32_t COMM_FAULT_MS = 10000, COMM_CLEAR_MS = 3000, RSSI_POLL_MS = 1000;
constexpr int      RSSI_GOOD = -67, RSSI_FAIR = -80;

// --- LCD / input ---
constexpr uint32_t LCD_REFRESH_MS = 250, LCD_PAGE_MS = 3000, LCD_FAULT_ROTATE_MS = 1500;
constexpr uint32_t BTN_DEBOUNCE_MS = 30, BTN_LONG_MS = 2500;

// --- Blynk virtual pins (create these datastreams in your template) ---
enum : uint8_t {
  VP_WEAKEST = 0, VP_STRONGEST = 1, VP_IMBALANCE = 2, VP_SOC = 3, VP_RELAY = 4,
  VP_STATE = 5, VP_RSSI = 6, VP_QDEPTH = 7, VP_LINKMODE = 8, VP_FAULTTXT = 9,
  VP_PACKV = 10, VP_TREND = 11, VP_THRESH = 12, VP_RISK = 13, VP_RECO = 14,
  VP_SUMMARY = 15, VP_FAULTCNT = 16, VP_UPTIME = 17, VP_EVENTLOG = 18, VP_HEALTH = 19,
  VP_CELL_BASE = 20       // V20 .. V(20+NUM_CELLS-1) = cell voltages
};                        // V40 = button "clear fault", V41 = button "operator reset"

// ============================================================================
// 2. TYPES
// ============================================================================
enum SystemState : uint8_t { ST_NORMAL = 0, ST_DEGRADED, ST_FAILSAFE, ST_SHUTDOWN, ST_COUNT };
enum Severity    : uint8_t { SEV_NONE = 0, SEV_DEGRADED, SEV_FAILSAFE, SEV_SHUTDOWN };
enum FaultSource : uint8_t { SRC_CELL = 0, SRC_ADC, SRC_RELAY, SRC_COMM, SRC_COUNT };
enum FaultId : uint8_t {
  FLT_NONE = 0, FLT_CELL_UV, FLT_CELL_OV, FLT_CELL_CRIT, FLT_IMB_WARN, FLT_IMB_CRIT,
  FLT_ADC_FROZEN, FLT_ADC_RANGE, FLT_ADC_SPIKE, FLT_RELAY_MISMATCH, FLT_COMM_LINK, FLT_COUNT
};
enum RelayState : uint8_t { RLY_OPEN_FORCED = 0, RLY_COOLDOWN, RLY_PRECHECK, RLY_CLOSING, RLY_CLOSED };
enum WifiState  : uint8_t { WS_IDLE = 0, WS_CONNECTING, WS_CONNECTED, WS_BACKOFF, WS_OUTAGE_SIM };
enum EventType  : uint8_t { EV_BOOT = 0, EV_STATE, EV_FAULT_RAISED, EV_FAULT_CLEARED, EV_RELAY, EV_PARAM, EV_COMM, EV_HEARTBEAT };
enum InjMode    : uint8_t { INJ_NONE = 0, INJ_FREEZE, INJ_SPIKE, INJ_OPEN, INJ_FORCE };
enum Trend      : int8_t  { TREND_FALLING = -1, TREND_STABLE = 0, TREND_RISING = 1 };

struct FaultMeta { const char* name; const char* lcd; FaultSource src; Severity sev; bool perCell; };
const FaultMeta FMETA[FLT_COUNT] = {
  {"NONE",           "",               SRC_CELL,  SEV_NONE,     false},
  {"CELL_UV",        "UNDERVOLT",      SRC_CELL,  SEV_FAILSAFE, true },
  {"CELL_OV",        "OVERVOLT",       SRC_CELL,  SEV_FAILSAFE, true },
  {"CELL_CRIT",      "CRIT VOLTAGE",   SRC_CELL,  SEV_SHUTDOWN, true },
  {"IMB_WARN",       "IMBALANCE WARN", SRC_CELL,  SEV_DEGRADED, false},
  {"IMB_CRIT",       "IMBALANCE CRIT", SRC_CELL,  SEV_FAILSAFE, false},
  {"ADC_FROZEN",     "ADC FROZEN",     SRC_ADC,   SEV_DEGRADED, true },
  {"ADC_RANGE",      "ADC RANGE",      SRC_ADC,   SEV_DEGRADED, true },
  {"ADC_SPIKE",      "ADC SPIKES",     SRC_ADC,   SEV_DEGRADED, true },
  {"RELAY_MISMATCH", "RELAY MISMATCH", SRC_RELAY, SEV_FAILSAFE, false},
  {"COMM_LINK",      "LINK LOST",      SRC_COMM,  SEV_DEGRADED, false},
};
const char* const STATE_NAMES[ST_COUNT]  = {"NORMAL", "DEGRADED", "FAILSAFE", "SHUTDOWN"};
const char* const STATE_TAGS[ST_COUNT]   = {"[OK] NORMAL", "[!] DEGRADED", "[!!] FAILSAFE", "[XX] SHUTDOWN"};
const char* const STATE_COLORS[ST_COUNT] = {"#23C48E", "#ED9D00", "#D3435C", "#6B0F1A"};
const char* const SRC_NAMES[SRC_COUNT]   = {"CELL", "ADC", "RELAY", "COMM"};
const char* const RLY_NAMES[]            = {"OPEN_FORCED", "COOLDOWN", "PRECHECK", "CLOSING", "CLOSED"};
const char* const EVT_NAMES[]            = {"BOOT", "STATE", "FLT+", "FLT-", "RELAY", "PARAM", "COMM", "HB"};

// Deterministic transition table: TRANSITION_OK[from][to]
// FAILSAFE can never jump straight to NORMAL; SHUTDOWN only exits via operator reset -> FAILSAFE -> verification.
const bool TRANSITION_OK[ST_COUNT][ST_COUNT] = {
  /* to:          NORMAL DEGRADED FAILSAFE SHUTDOWN */
  /* NORMAL   */ { false, true,    true,    true  },
  /* DEGRADED */ { true,  false,   true,    true  },
  /* FAILSAFE */ { false, true,    false,   true  },
  /* SHUTDOWN */ { false, false,   true,    false },
};

struct Debounce {   // generic anti-chatter element: separate trip/clear conditions + minimum durations
  bool state = false, pending = false;
  uint32_t since = 0;
  bool update(bool trip, bool clr, uint32_t now, uint32_t tripMs, uint32_t clrMs) {
    if (!state) {
      if (trip) {
        if (!pending) { pending = true; since = now; }
        if (now - since >= tripMs) { state = true; pending = false; }
      } else pending = false;
    } else {
      if (clr) {
        if (!pending) { pending = true; since = now; }
        if (now - since >= clrMs) { state = false; pending = false; }
      } else pending = false;
    }
    return state;
  }
};

struct Periodic {
  uint32_t period, next;
  bool due(uint32_t now) {
    if ((int32_t)(now - next) < 0) return false;
    next += period;
    if ((int32_t)(now - next) >= 0) next = now + period;
    return true;
  }
};

// ---- BMS engine data (T1): the ONE struct every other module reads ----
struct BmsAnalysis {
  uint16_t mv[NUM_CELLS];
  bool     valid[NUM_CELLS];
  uint8_t  validCount;
  int8_t   weakest, strongest;          // index or -1
  uint16_t minMv, maxMv, avgMv;
  uint32_t packMv;
  uint16_t imbalanceMv;
  Trend    trend;
  uint8_t  socPct;
  float    dischargeMvPerS;             // negative = discharging
  uint16_t warnMv, critMv;              // adaptive thresholds
};

struct TelemetryEvent {
  uint32_t ms;
  uint8_t  type, state, relayClosed, weakest, strongest, soc, faultId, trend;  // weakest/strongest are idx+1 (0 = none)
  uint16_t imbalance, activeMask;
  uint16_t cellMv[NUM_CELLS];
};

struct FaultSlot { bool active, latched; uint16_t cellMask; uint16_t count; uint32_t raisedMs; };
struct Inj { InjMode mode; uint16_t raw; };

// ============================================================================
// 3. GLOBALS + FORWARD DECLARATIONS
// ============================================================================
LiquidCrystal_I2C lcd(LCD_ADDR, LCD_COLS, LCD_ROWS);

void telemetryPush(uint8_t type, uint8_t faultId);
void markDirty(uint64_t m);

SystemState sysState = ST_NORMAL;
uint32_t    stateSinceMs = 0;
uint32_t    totalFaults = 0;
bool        cmdClearReq = false, cmdResetReq = false;
uint64_t    dirtyMask = 0;
bool        resyncPending = false;

// perf counters (for the report: measure execution time at 4 vs 16 cells)
uint32_t perfLoopMaxUs = 0, perfSampleMaxUs = 0, perfAnalysisMaxUs = 0, perfLcdMaxUs = 0;

static inline int32_t clampi(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline uint16_t rawToMv(uint16_t r) { return (uint16_t)(V_AT_ZERO_MV + ((int32_t)r * V_SPAN_MV) / 4095); }
static inline uint16_t mvToRaw(int32_t mv) { return (uint16_t)clampi(((mv - V_AT_ZERO_MV) * 4095) / V_SPAN_MV, 0, 4095); }

// ============================================================================
// 4. STRUCTURED LOGGER
//    Every line: TAG,seq,t_ms,<fields>
//      STATE,seq,t,prev,new,fault_id,fault_name,source,cell,reason
//      FAULT,seq,t,RAISED|CLEARED|LATCH_CLEARED,fault_id,fault_name,source,cell,detail
//      RELAY,seq,t,prev,new,reason       COMM,seq,t,detail     VERIFY,seq,t,detail
// ============================================================================
uint32_t logSeq = 0;

void fmtTime(char* out, size_t n, uint32_t ms) {
  uint32_t s = ms / 1000;
  snprintf(out, n, "%02lu:%02lu:%02lu", (unsigned long)(s / 3600), (unsigned long)((s / 60) % 60), (unsigned long)(s % 60));
}

void logLine(const char* tag, const char* fmt, ...) {
  char body[150];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(body, sizeof(body), fmt, ap);
  va_end(ap);
  Serial.printf("%s,%lu,%lu,%s\n", tag, (unsigned long)(++logSeq), (unsigned long)millis(), body);
}

void cellListStr(uint16_t mask, char* out, size_t n) {
  if (n == 0) return;
  out[0] = 0;
  if (!mask) { snprintf(out, n, "-"); return; }
  size_t len = 0;
  bool first = true;
  for (uint8_t i = 0; i < NUM_CELLS && len + 1 < n; i++) {
    if (mask & (1u << i)) {
      len += snprintf(out + len, n - len, "%sC%u", first ? "" : "+", (unsigned)(i + 1));
      first = false;
    }
  }
}

// ============================================================================
// 5. BMS ENGINE (TASK 1)  -  pure analysis, no hardware, no side effects.
//    Other modules only ever call bms.get(). Cost: O(NUM_CELLS) time, O(NUM_CELLS) RAM.
// ============================================================================
static uint8_t socFromMv(uint16_t mv) {
  static const uint16_t V[10] = {3000, 3300, 3500, 3600, 3700, 3800, 3900, 4000, 4100, 4200};
  static const uint8_t  S[10] = {0, 5, 15, 30, 50, 65, 78, 88, 95, 100};
  if (mv <= V[0]) return 0;
  if (mv >= V[9]) return 100;
  for (uint8_t i = 1; i < 10; i++)
    if (mv <= V[i]) return (uint8_t)(S[i - 1] + ((int32_t)(S[i] - S[i - 1]) * (mv - V[i - 1])) / (V[i] - V[i - 1]));
  return 100;
}

static uint16_t lerpTable(uint8_t soc, const uint16_t* ys) {
  if (soc <= TH_SOC[0]) return ys[0];
  for (uint8_t i = 1; i < 5; i++) {
    if (soc <= TH_SOC[i]) {
      int32_t x0 = TH_SOC[i - 1], x1 = TH_SOC[i], y0 = ys[i - 1], y1 = ys[i];
      return (uint16_t)(y0 + ((y1 - y0) * (soc - x0)) / (x1 - x0));
    }
  }
  return ys[4];
}

struct BmsEngine {
  BmsAnalysis a;
  uint16_t hist[TREND_SAMPLES];
  uint8_t  histN = 0, histHead = 0;
  uint32_t lastTrendMs = 0, prevAvgMs = 0;
  uint16_t prevAvg = 0;
  bool     rateInit = false;
  float    rate = 0;

  BmsEngine() { memset(&a, 0, sizeof(a)); a.weakest = a.strongest = -1; memset(hist, 0, sizeof(hist)); }
  const BmsAnalysis& get() const { return a; }

  void update(const uint16_t* mv, const bool* ok, uint32_t now) {
    uint32_t sum = 0, pack = 0;
    uint16_t mn = 0xFFFF, mx = 0;
    int8_t w = -1, s = -1;
    uint8_t n = 0;
    for (uint8_t i = 0; i < NUM_CELLS; i++) {
      a.mv[i] = mv[i]; a.valid[i] = ok[i]; pack += mv[i];
      if (!ok[i]) continue;                       // cells with a bad sensor are excluded from analysis
      n++; sum += mv[i];
      if (mv[i] < mn) { mn = mv[i]; w = i; }
      if (mv[i] > mx) { mx = mv[i]; s = i; }
    }
    a.validCount = n; a.weakest = w; a.strongest = s; a.packMv = pack;
    if (n) { a.minMv = mn; a.maxMv = mx; a.avgMv = (uint16_t)(sum / n); }
    else   { a.minMv = a.maxMv = a.avgMv = 0; }
    a.imbalanceMv = (n >= 2) ? (uint16_t)(mx - mn) : 0;
    a.socPct = n ? socFromMv(a.avgMv) : 0;

    // discharge rate: slope of average cell voltage, EMA-smoothed
    if (n) {
      if (!rateInit) { prevAvg = a.avgMv; prevAvgMs = now; rateInit = true; }
      else if (now - prevAvgMs >= RATE_WINDOW_MS) {
        float inst = ((float)a.avgMv - (float)prevAvg) * 1000.0f / (float)(now - prevAvgMs);
        rate = 0.5f * rate + 0.5f * inst;
        prevAvg = a.avgMv; prevAvgMs = now;
      }
    }
    a.dischargeMvPerS = rate;

    // ADAPTIVE thresholds: SoC-dependent table (interpolated) + bonus while discharging hard
    float load = -rate / DISCH_REF_MV_PER_S;
    load = load < 0 ? 0 : (load > 1 ? 1 : load);
    uint16_t bonus = (uint16_t)(load * DISCH_BONUS_MV);
    a.warnMv = lerpTable(a.socPct, TH_WARN) + bonus;
    a.critMv = lerpTable(a.socPct, TH_CRIT) + bonus;

    // imbalance trend: compare newer half of history against older half
    if (now - lastTrendMs >= TREND_PERIOD_MS) {
      lastTrendMs = now;
      hist[histHead] = a.imbalanceMv;
      histHead = (histHead + 1) % TREND_SAMPLES;
      if (histN < TREND_SAMPLES) histN++;
      if (histN == TREND_SAMPLES) {
        int32_t older = 0, newer = 0;
        for (uint8_t k = 0; k < TREND_SAMPLES; k++) {
          uint16_t v = hist[(histHead + k) % TREND_SAMPLES];   // histHead = oldest once full
          if (k < TREND_SAMPLES / 2) older += v; else newer += v;
        }
        int32_t diff = (newer - older) / (TREND_SAMPLES / 2);
        a.trend = diff >= TREND_DEADBAND_MV ? TREND_RISING : (diff <= -TREND_DEADBAND_MV ? TREND_FALLING : TREND_STABLE);
      }
    }
  }
};
BmsEngine bms;

// ============================================================================
// 6. SENSOR ACQUISITION + VALIDATION (TASK 2)
//    frozen  : N identical raw reads in a row
//    range   : raw at the rails (open/shorted input)
//    jump    : a large step is held back; if the next samples agree with it, it is a GENUINE load
//              change and is accepted; if they don't, it was noise -> counted as a spike.
//              Too many spikes inside a window => ADC_SPIKE fault.
// ============================================================================
Inj inj[NUM_CELLS];
uint32_t genuineSteps = 0;

struct Cell {
  uint16_t raw = 0, accepted = 0, mv = 0;
  bool     init = false;
  uint16_t pendRef = 0;  uint8_t pendCnt = 0;
  uint16_t sameCnt = 0;  uint8_t oorCnt = 0;
  uint32_t spikeT[SPIKE_LIMIT] = {0};  uint8_t spikeIdx = 0, spikeN = 0;
  Debounce dbFrozen, dbRange, dbSpike, dbUv, dbOv, dbCrit;
  bool     sensorOk = true;

  void recordSpike(uint32_t now) {
    spikeT[spikeIdx] = now;
    spikeIdx = (spikeIdx + 1) % SPIKE_LIMIT;
    if (spikeN < SPIKE_LIMIT) spikeN++;
  }
  bool spikeActive(uint32_t now) const {
    return spikeN == SPIKE_LIMIT && (now - spikeT[spikeIdx]) <= SPIKE_WINDOW_MS;   // spikeT[spikeIdx] = oldest
  }
  void onSample(uint8_t idx, uint16_t r, uint32_t now) {
    if (init && r == raw) { if (sameCnt < 65535) sameCnt++; } else sameCnt = 0;
    raw = r;
    if (r < RAW_MIN_VALID || r > RAW_MAX_VALID) { if (oorCnt < 255) oorCnt++; } else oorCnt = 0;
    if (!init) { accepted = r; init = true; mv = rawToMv(accepted); return; }
    if (oorCnt == 0) {
      int d = abs((int)r - (int)accepted);
      if (pendCnt == 0) {
        if (d <= (int)JUMP_RAW) accepted = (uint16_t)((3u * accepted + r + 2u) / 4u);   // light IIR noise filter
        else { pendCnt = 1; pendRef = r; }
      } else {
        if (abs((int)r - (int)pendRef) <= (int)JUMP_TOL) {
          if (++pendCnt >= JUMP_CONFIRM) {
            logLine("SENSOR", "STEP_ACCEPTED,C%u,%u->%u mV,genuine load change (held %u samples)",
                    (unsigned)(idx + 1), rawToMv(accepted), rawToMv(r), (unsigned)JUMP_CONFIRM);
            accepted = r; pendCnt = 0; genuineSteps++;
          }
        } else {
          recordSpike(now);                       // the candidate did not persist -> it was noise
          if (d > (int)JUMP_RAW) { pendCnt = 1; pendRef = r; }
          else { pendCnt = 0; accepted = (uint16_t)((3u * accepted + r + 2u) / 4u); }
        }
      }
    }
    mv = rawToMv(accepted);
  }
};
Cell cells[NUM_CELLS];

uint16_t readCellRaw(uint8_t i) {
  int32_t r = 0;
  switch (inj[i].mode) {
    case INJ_FREEZE: return cells[i].raw;                    // output stuck at last value
    case INJ_SPIKE:  return (uint16_t)random(200, 3900);     // wild readings
    case INJ_OPEN:   r = 0; break;                           // wire off -> rail
    case INJ_FORCE:  r = inj[i].raw; break;
    default: {
      uint8_t src = i % NUM_PHYSICAL_CELLS;
      uint32_t s = 0;
      for (uint8_t k = 0; k < ADC_OVERSAMPLE; k++) s += analogRead(CELL_PINS[src]);
      r = (int32_t)(s / ADC_OVERSAMPLE);
      if (i >= NUM_PHYSICAL_CELLS)   // synthetic cell for NUM_CELLS > 4 (real hardware: use a mux / ADS1115 here)
        r -= (int32_t)(i / NUM_PHYSICAL_CELLS) * SIM_EXTRA_CELL_STEP + (int32_t)(i % NUM_PHYSICAL_CELLS) * 7;
    }
  }
  if (SIM_ADC_DITHER) r += random(-2, 3);
  return (uint16_t)clampi(r, 0, 4095);
}

void samplingTick(uint32_t now) {
  uint32_t t0 = micros();
  for (uint8_t i = 0; i < NUM_CELLS; i++) cells[i].onSample(i, readCellRaw(i), now);
  uint32_t dt = micros() - t0;
  if (dt > perfSampleMaxUs) perfSampleMaxUs = dt;
}

// ============================================================================
// 7. FAULT MANAGER + STATE MACHINE (TASK 4)
// ============================================================================
FaultSlot fslot[FLT_COUNT];
uint16_t  srcCount[SRC_COUNT];
constexpr uint8_t RAISE_HIST = 16;
uint32_t  raiseTimes[RAISE_HIST];
uint8_t   raiseIdx = 0, raiseN = 0;
uint32_t  foTimes[FAILSAFE_REPEAT_COUNT];
uint8_t   foIdx = 0, foN = 0;
bool      verifying = false, cleanTimerOn = false;
uint32_t  verifySince = 0, cleanSince = 0;

// relay state lives in section 8 but the fault logic reads it
RelayState rlyState = RLY_OPEN_FORCED;
uint32_t   rlyStateMs = 0;
bool       rlyPinLevel = false, rlyStuck = false, rlyStuckLevel = false, rlyWelded = false;
bool       relayFeedback() { return rlyStuck ? rlyStuckLevel : rlyPinLevel; }

uint16_t maskActive()  { uint16_t m = 0; for (uint8_t i = 1; i < FLT_COUNT; i++) if (fslot[i].active)  m |= (1u << i); return m; }
uint16_t maskLatched() { uint16_t m = 0; for (uint8_t i = 1; i < FLT_COUNT; i++) if (fslot[i].latched) m |= (1u << i); return m; }

void faultFields(FaultId id, char* out, size_t n) {
  if (id == FLT_NONE) { snprintf(out, n, "F00,NONE,-,-"); return; }
  char cl[32];
  if (FMETA[id].perCell) cellListStr(fslot[id].cellMask, cl, sizeof(cl)); else snprintf(cl, sizeof(cl), "-");
  snprintf(out, n, "F%02u,%s,%s,%s", (unsigned)id, FMETA[id].name, SRC_NAMES[FMETA[id].src], cl);
}

uint8_t faultsInWindow(uint32_t now, uint32_t windowMs) {
  uint8_t c = 0;
  for (uint8_t i = 0; i < raiseN; i++) if (now - raiseTimes[i] <= windowMs) c++;
  return c;
}

void faultUpdate(FaultId id, bool active, uint16_t cellMask, uint32_t now) {
  FaultSlot& s = fslot[id];
  char f[64];
  if (active) {
    if (!s.active) {
      s.active = true; s.count++; s.raisedMs = now; s.cellMask = cellMask;
      srcCount[FMETA[id].src]++; totalFaults++;
      raiseTimes[raiseIdx] = now; raiseIdx = (raiseIdx + 1) % RAISE_HIST; if (raiseN < RAISE_HIST) raiseN++;
      if (FMETA[id].sev >= SEV_FAILSAFE || sysState >= ST_FAILSAFE) s.latched = true;
      faultFields(id, f, sizeof(f));
      logLine("FAULT", "RAISED,%s,%s,count=%u%s", f, FMETA[id].lcd, (unsigned)s.count, s.latched ? ",LATCHED" : "");
      telemetryPush(EV_FAULT_RAISED, id);
    } else {
      s.cellMask = cellMask;
      if (sysState >= ST_FAILSAFE) s.latched = true;
    }
  } else if (s.active) {
    s.active = false;
    faultFields(id, f, sizeof(f));
    logLine("FAULT", "CLEARED,%s,condition gone%s", f, s.latched ? " (still latched until operator clear)" : "");
    telemetryPush(EV_FAULT_CLEARED, id);
  }
}

Severity requiredSeverity() {
  Severity r = SEV_NONE;
  for (uint8_t i = 1; i < FLT_COUNT; i++) if (fslot[i].active && FMETA[i].sev > r) r = FMETA[i].sev;
  uint8_t bad = 0;
  for (uint8_t i = 0; i < NUM_CELLS; i++) if (!cells[i].sensorOk) bad++;
  if (bad > MAX_BAD_CELLS_DEGRADED && r < SEV_FAILSAFE) r = SEV_FAILSAFE;   // too many blind cells = unsafe
  return r;
}

FaultId primaryFault() {                 // highest-severity ACTIVE fault
  FaultId best = FLT_NONE; Severity bs = SEV_NONE;
  for (uint8_t i = 1; i < FLT_COUNT; i++) if (fslot[i].active && FMETA[i].sev > bs) { bs = FMETA[i].sev; best = (FaultId)i; }
  if (best == FLT_NONE) for (uint8_t i = 1; i < FLT_COUNT; i++) if (fslot[i].active) return (FaultId)i;
  return best;
}
FaultId displayFault() {                 // highest-severity active-or-latched fault (for UI text)
  FaultId best = FLT_NONE; int bs = -1;
  for (uint8_t i = 1; i < FLT_COUNT; i++)
    if ((fslot[i].active || fslot[i].latched) && (int)FMETA[i].sev > bs) { bs = FMETA[i].sev; best = (FaultId)i; }
  return best;
}

uint8_t faultClearLatched(uint32_t now) {
  uint8_t cleared = 0; char f[64];
  (void)now;
  for (uint8_t i = 1; i < FLT_COUNT; i++) {
    if (!fslot[i].latched) continue;
    faultFields((FaultId)i, f, sizeof(f));
    if (fslot[i].active) logLine("FAULT", "CLEAR_REJECTED,%s,condition still active", f);
    else { fslot[i].latched = false; cleared++; logLine("FAULT", "LATCH_CLEARED,%s,operator acknowledged", f); }
  }
  if (!cleared && !maskLatched()) logLine("INFO", "clear request: nothing latched");
  return cleared;
}

void noteFailsafeEntry(uint32_t now) {
  foTimes[foIdx] = now; foIdx = (foIdx + 1) % FAILSAFE_REPEAT_COUNT;
  if (foN < FAILSAFE_REPEAT_COUNT) foN++;
}
bool repeatedFailsafe(uint32_t now) { return foN == FAILSAFE_REPEAT_COUNT && (now - foTimes[foIdx]) <= FAILSAFE_REPEAT_WINDOW_MS; }

void transitionTo(SystemState next, FaultId fid, const char* reason, uint32_t now) {
  if (next == sysState) return;
  char f[64]; faultFields(fid, f, sizeof(f));
  if (!TRANSITION_OK[sysState][next]) {
    logLine("STATE", "REJECTED,%s,%s,%s,illegal transition (%s)", STATE_NAMES[sysState], STATE_NAMES[next], f, reason);
    return;
  }
  logLine("STATE", "%s,%s,%s,%s", STATE_NAMES[sysState], STATE_NAMES[next], f, reason);
  sysState = next; stateSinceMs = now;
  verifying = false; cleanTimerOn = false;
  if (next >= ST_FAILSAFE) {
    for (uint8_t i = 1; i < FLT_COUNT; i++) if (fslot[i].active) fslot[i].latched = true;   // everything wrong now needs an ack
    if (next == ST_FAILSAFE) noteFailsafeEntry(now);
  }
  telemetryPush(EV_STATE, fid);
}

const char* verifyBlocker() {
  if (maskLatched()) return "latched faults not cleared by operator";
  if (requiredSeverity() > SEV_DEGRADED) return "protection fault still active";
  for (uint8_t i = 0; i < NUM_CELLS; i++) if (!cells[i].sensorOk) return "a cell sensor is not healthy";
  if (fslot[FLT_RELAY_MISMATCH].active) return "relay mismatch";
  if (relayFeedback()) return "relay feedback shows closed while commanded open";
  return nullptr;
}

void stateMachineTick(uint32_t now) {
  if (cmdClearReq) { cmdClearReq = false; faultClearLatched(now); }
  if (cmdResetReq) {
    cmdResetReq = false;
    if (sysState == ST_SHUTDOWN) {
      faultClearLatched(now);
      foN = 0; foIdx = 0;                                   // forgive history so reset does not instantly re-latch
      transitionTo(ST_FAILSAFE, FLT_NONE, "operator reset from SHUTDOWN -> verification required", now);
    } else logLine("INFO", "reset ignored: only valid in SHUTDOWN");
  }

  Severity req = requiredSeverity();
  switch (sysState) {
    case ST_NORMAL:
    case ST_DEGRADED:
      if (req >= SEV_SHUTDOWN)      transitionTo(ST_SHUTDOWN, primaryFault(), "critical fault", now);
      else if (req >= SEV_FAILSAFE) transitionTo(ST_FAILSAFE, primaryFault(), "protection fault", now);
      else if (sysState == ST_NORMAL && req == SEV_DEGRADED) transitionTo(ST_DEGRADED, primaryFault(), "degraded-class fault", now);
      else if (sysState == ST_DEGRADED) {
        if (req == SEV_NONE) {
          if (!cleanTimerOn) { cleanTimerOn = true; cleanSince = now; }
          if (now - cleanSince >= DEGRADED_RECOVER_MS) transitionTo(ST_NORMAL, FLT_NONE, "stable and fault-free", now);
        } else cleanTimerOn = false;
      }
      break;

    case ST_FAILSAFE: {
      if (req >= SEV_SHUTDOWN) { transitionTo(ST_SHUTDOWN, primaryFault(), "critical fault while in FAILSAFE", now); break; }
      if (repeatedFailsafe(now)) { transitionTo(ST_SHUTDOWN, primaryFault(), "repeated FAILSAFE entries", now); break; }
      if (rlyWelded && fslot[FLT_RELAY_MISMATCH].active && now - fslot[FLT_RELAY_MISMATCH].raisedMs >= RELAY_WELD_SHUTDOWN_MS) {
        transitionTo(ST_SHUTDOWN, FLT_RELAY_MISMATCH, "relay will not open (welded)", now); break;
      }
      const char* why = verifyBlocker();                    // recovery = VERIFY, never a direct jump to NORMAL
      if (why) {
        if (verifying) { verifying = false; logLine("VERIFY", "BROKEN,%s", why); }
      } else if (!verifying) {
        verifying = true; verifySince = now; logLine("VERIFY", "START,all checks pass, hold %lu ms", (unsigned long)VERIFY_MS);
      } else if (now - verifySince >= VERIFY_MS) {
        verifying = false; logLine("VERIFY", "PASS,stable for %lu ms", (unsigned long)VERIFY_MS);
        transitionTo(ST_DEGRADED, FLT_NONE, "FAILSAFE verification passed", now);
      }
      break;
    }
    case ST_SHUTDOWN:      // terminal until operator reset (handled above) -> never deadlocked
    default: break;
  }
}

// ============================================================================
// 8. RELAY CONTROLLER (TASK 2) - non-blocking state machine, emergency open is immediate,
//    closing always goes COOLDOWN -> PRECHECK -> CLOSING -> CLOSED (anti-chatter by construction).
// ============================================================================
Debounce dbRelay, dbImbWarn, dbImbCrit, dbComm;

void relayWritePin(bool level, uint32_t now) {
  if (level == rlyPinLevel) return;
  digitalWrite(PIN_RELAY, level ? HIGH : LOW);
  rlyPinLevel = level;
  (void)now;
  telemetryPush(EV_RELAY, FLT_NONE);
}
void relayChange(RelayState n, const char* why, uint32_t now) {
  logLine("RELAY", "%s,%s,%s", RLY_NAMES[rlyState], RLY_NAMES[n], why);
  rlyState = n; rlyStateMs = now;
}
void relayTick(uint32_t now) {
  bool allow = (sysState == ST_NORMAL || sysState == ST_DEGRADED);
  if (!allow) {
    if (rlyState != RLY_OPEN_FORCED) { relayWritePin(false, now); relayChange(RLY_OPEN_FORCED, "state forbids closure: emergency open", now); }
    return;
  }
  switch (rlyState) {
    case RLY_OPEN_FORCED: relayChange(RLY_COOLDOWN, "state allows relay; recovery cooldown", now); break;
    case RLY_COOLDOWN:    if (now - rlyStateMs >= RELAY_COOLDOWN_MS) relayChange(RLY_PRECHECK, "cooldown elapsed", now); break;
    case RLY_PRECHECK:
      if (requiredSeverity() >= SEV_FAILSAFE || fslot[FLT_RELAY_MISMATCH].active) relayChange(RLY_COOLDOWN, "precheck failed", now);
      else if (now - rlyStateMs >= RELAY_PRECHECK_MS) { relayWritePin(true, now); relayChange(RLY_CLOSING, "precheck ok: closing contact", now); }
      break;
    case RLY_CLOSING:     if (now - rlyStateMs >= RELAY_SETTLE_MS) relayChange(RLY_CLOSED, "contact settled", now); break;
    case RLY_CLOSED:      break;
  }
}

// ----------------------------------------------------------------------------
// Analysis tick: validate sensors -> BMS engine -> protections -> faults -> state machine
// ----------------------------------------------------------------------------
bool     linkUp = false, linkEverUp = false;

void analysisTick(uint32_t now) {
  uint32_t t0 = micros();
  uint16_t mv[NUM_CELLS]; bool ok[NUM_CELLS];
  uint16_t frM = 0, rgM = 0, spM = 0, uvM = 0, ovM = 0, crM = 0;

  for (uint8_t i = 0; i < NUM_CELLS; i++) {                       // sensor health first
    Cell& c = cells[i];
    bool fro = c.sameCnt >= FROZEN_SAMPLES, oor = c.oorCnt >= OOR_SAMPLES, spk = c.spikeActive(now);
    c.dbFrozen.update(fro, !fro, now, 0, 500);
    c.dbRange.update(oor, !oor, now, 0, 1000);
    c.dbSpike.update(spk, !spk, now, 0, 1500);
    c.sensorOk = !(c.dbFrozen.state || c.dbRange.state || c.dbSpike.state);
    if (c.dbFrozen.state) frM |= (1u << i);
    if (c.dbRange.state)  rgM |= (1u << i);
    if (c.dbSpike.state)  spM |= (1u << i);
    mv[i] = c.mv; ok[i] = c.sensorOk;
  }
  bms.update(mv, ok, now);                                        // TASK 1 engine
  const BmsAnalysis& a = bms.get();

  for (uint8_t i = 0; i < NUM_CELLS; i++) {                       // voltage protections with hysteresis + debounce
    Cell& c = cells[i];
    bool good = c.sensorOk;
    c.dbUv.update(good && c.mv < UV_TRIP_MV, !good || c.mv > UV_CLEAR_MV, now, TRIP_MS, CLEAR_MS);
    c.dbOv.update(good && c.mv > OV_TRIP_MV, !good || c.mv < OV_CLEAR_MV, now, TRIP_MS, CLEAR_MS);
    c.dbCrit.update(good && (c.mv < CRIT_LOW_MV || c.mv > CRIT_HIGH_MV),
                    !good || (c.mv > CRIT_LOW_MV + CRIT_HYST_MV && c.mv < CRIT_HIGH_MV - CRIT_HYST_MV), now, CRIT_TRIP_MS, CRIT_CLEAR_MS);
    if (c.dbUv.state)   uvM |= (1u << i);
    if (c.dbOv.state)   ovM |= (1u << i);
    if (c.dbCrit.state) crM |= (1u << i);
  }

  bool haveImb = a.validCount >= 2;                               // adaptive imbalance limits
  dbImbWarn.update(haveImb && a.imbalanceMv > a.warnMv, !haveImb || (a.imbalanceMv + IMB_WARN_HYST_MV) < a.warnMv, now, IMB_WARN_TRIP_MS, IMB_CLEAR_MS);
  dbImbCrit.update(haveImb && a.imbalanceMv > a.critMv, !haveImb || (a.imbalanceMv + IMB_CRIT_HYST_MV) < a.critMv, now, IMB_CRIT_TRIP_MS, IMB_CLEAR_MS);

  bool expClosed = (rlyState == RLY_CLOSED);                      // relay command vs feedback
  bool expOpen = (rlyState == RLY_OPEN_FORCED || rlyState == RLY_COOLDOWN || rlyState == RLY_PRECHECK);
  bool fb = relayFeedback();
  bool mism = (expClosed && !fb) || (expOpen && fb);
  rlyWelded = expOpen && fb;
  dbRelay.update(mism, !mism, now, RELAY_MISMATCH_TRIP_MS, RELAY_MISMATCH_CLEAR_MS);

  bool commBad = linkEverUp && !linkUp;                           // comm loss only counts after first successful link
  dbComm.update(commBad, !commBad, now, COMM_FAULT_MS, COMM_CLEAR_MS);

  faultUpdate(FLT_CELL_UV,   uvM != 0, uvM, now);
  faultUpdate(FLT_CELL_OV,   ovM != 0, ovM, now);
  faultUpdate(FLT_CELL_CRIT, crM != 0, crM, now);
  faultUpdate(FLT_IMB_WARN,  dbImbWarn.state, 0, now);
  faultUpdate(FLT_IMB_CRIT,  dbImbCrit.state, 0, now);
  faultUpdate(FLT_ADC_FROZEN, frM != 0, frM, now);
  faultUpdate(FLT_ADC_RANGE,  rgM != 0, rgM, now);
  faultUpdate(FLT_ADC_SPIKE,  spM != 0, spM, now);
  faultUpdate(FLT_RELAY_MISMATCH, dbRelay.state, 0, now);
  faultUpdate(FLT_COMM_LINK, dbComm.state, 0, now);

  stateMachineTick(now);

  uint32_t dt = micros() - t0;
  if (dt > perfAnalysisMaxUs) perfAnalysisMaxUs = dt;
}

// ============================================================================
// 9. EVENT-DRIVEN TELEMETRY QUEUE (TASK 5)
//    Every event goes into ONE fixed-size ordered queue. When the link is up it drains within a
//    few hundred ms (=LIVE); when down it simply accumulates and is replayed IN ORDER later (=[Q]).
// ============================================================================
TelemetryEvent evq[Q_CAP];
uint8_t  evCount = 0;
uint16_t evDropped = 0;
uint32_t evSent = 0, lastParamEvMs = 0, lastHbMs = 0;
uint16_t lastRepMv[NUM_CELLS];
uint16_t lastRepImb = 0;
uint8_t  lastRepSoc = 255;

void qMakeRoom() {
  if (evCount < Q_CAP) return;
  for (uint8_t i = 0; i < evCount; i++) {          // drop low-value events first (PARAM / HB)
    if (evq[i].type == EV_PARAM || evq[i].type == EV_HEARTBEAT) {
      memmove(&evq[i], &evq[i + 1], (size_t)(evCount - i - 1) * sizeof(TelemetryEvent));
      evCount--; evDropped++; return;
    }
  }
  memmove(&evq[0], &evq[1], (size_t)(evCount - 1) * sizeof(TelemetryEvent));
  evCount--; evDropped++;
  logLine("TLM", "QUEUE_FULL,dropped oldest critical event (total dropped=%u)", (unsigned)evDropped);
}

void telemetryPush(uint8_t type, uint8_t faultId) {
  qMakeRoom();
  TelemetryEvent& e = evq[evCount++];
  const BmsAnalysis& a = bms.get();
  e.ms = millis(); e.type = type; e.state = sysState; e.relayClosed = (rlyState == RLY_CLOSED || rlyState == RLY_CLOSING) ? 1 : 0;
  e.weakest = (uint8_t)(a.weakest + 1); e.strongest = (uint8_t)(a.strongest + 1);
  e.soc = a.socPct; e.faultId = faultId; e.trend = (uint8_t)(a.trend + 1);
  e.imbalance = a.imbalanceMv; e.activeMask = maskActive();
  for (uint8_t i = 0; i < NUM_CELLS; i++) e.cellMv[i] = a.mv[i];
}

void paramEventTick(uint32_t now) {                 // "significant change" detector
  const BmsAnalysis& a = bms.get();
  bool changed = (lastRepSoc == 255);
  for (uint8_t i = 0; i < NUM_CELLS && !changed; i++) if (abs((int)a.mv[i] - (int)lastRepMv[i]) >= (int)VOLT_REPORT_DELTA_MV) changed = true;
  if (!changed && abs((int)a.imbalanceMv - (int)lastRepImb) >= (int)IMB_REPORT_DELTA_MV) changed = true;
  if (!changed && abs((int)a.socPct - (int)lastRepSoc) >= (int)SOC_REPORT_DELTA) changed = true;
  if (changed && now - lastParamEvMs >= PARAM_EVENT_MIN_GAP_MS) {
    lastParamEvMs = now;
    for (uint8_t i = 0; i < NUM_CELLS; i++) lastRepMv[i] = a.mv[i];
    lastRepImb = a.imbalanceMv; lastRepSoc = a.socPct;
    telemetryPush(EV_PARAM, FLT_NONE);
  }
  if (now - lastHbMs >= HEARTBEAT_MS) { lastHbMs = now; telemetryPush(EV_HEARTBEAT, FLT_NONE); }
}

// ============================================================================
// 10. Wi-Fi + BLYNK (TASK 5)   - non-blocking Wi-Fi state machine, RSSI monitor, paced publisher
// ============================================================================
WifiState wifiSt = WS_IDLE;
uint32_t  wifiStateMs = 0, backoffMs = BACKOFF_MIN_MS, outageUntil = 0, wifiAttempts = 0;
uint32_t  lastBlynkTry = 0, lastRssiMs = 0, lastPubMs = 0, linkDownSince = 0;
int       rssi = 0;
uint8_t   rssiQ = 0;           // 0 none, 1 poor, 2 fair, 3 good

constexpr uint64_t MB(uint8_t f) { return 1ULL << f; }
constexpr uint64_t MASK_CELLS = ((1ULL << NUM_CELLS) - 1ULL) << VP_CELL_BASE;
constexpr uint64_t MASK_ANALYSIS = MB(VP_WEAKEST) | MB(VP_STRONGEST) | MB(VP_IMBALANCE) | MB(VP_SOC) | MB(VP_PACKV) |
                                   MB(VP_TREND) | MB(VP_THRESH) | MB(VP_RISK) | MB(VP_HEALTH) | MB(VP_RECO) | MB(VP_SUMMARY);
constexpr uint64_t MASK_STATE = MB(VP_STATE) | MB(VP_FAULTTXT) | MB(VP_FAULTCNT) | MB(VP_RELAY) | MB(VP_RISK) | MB(VP_HEALTH) | MB(VP_RECO) | MB(VP_SUMMARY);
constexpr uint64_t MASK_COMM  = MB(VP_RSSI) | MB(VP_QDEPTH) | MB(VP_LINKMODE) | MB(VP_UPTIME) | MB(VP_SUMMARY);
constexpr uint64_t MASK_HB    = MASK_COMM | MB(VP_IMBALANCE) | MB(VP_RISK) | MB(VP_PACKV) | MB(VP_SOC) | MB(VP_HEALTH);
constexpr uint64_t MASK_ALL   = (((1ULL << VP_CELL_BASE) - 1ULL) & ~MB(VP_EVENTLOG)) | MASK_CELLS;

void markDirty(uint64_t m) { dirtyMask |= m; }

uint64_t maskForType(uint8_t t) {
  switch (t) {
    case EV_BOOT:          return MASK_ALL;
    case EV_STATE:         return MASK_STATE;
    case EV_FAULT_RAISED:
    case EV_FAULT_CLEARED: return MASK_STATE;
    case EV_RELAY:         return MB(VP_RELAY) | MB(VP_SUMMARY);
    case EV_PARAM:         return MASK_CELLS | MASK_ANALYSIS;
    case EV_COMM:          return MASK_COMM;
    case EV_HEARTBEAT:     return MASK_HB;
  }
  return 0;
}

// risk/analytics values (section 11) used by publisher
int  riskScore = 0;
char recoText[72] = "Starting up...";
char summaryText[72] = "";

void linkModeText(char* out, size_t n, uint32_t now) {
  if (!linkUp) snprintf(out, n, "OFFLINE (q=%u)", (unsigned)evCount);
  else if (evCount > 1 || (evCount == 1 && now - evq[0].ms > LIVE_AGE_MS)) snprintf(out, n, "REPLAY (q=%u)", (unsigned)evCount);
  else snprintf(out, n, "LIVE");
}

void describeFault(FaultId id, char* out, size_t n) {
  if (id == FLT_NONE) { snprintf(out, n, "NONE"); return; }
  char cl[32];
  if (FMETA[id].perCell) cellListStr(fslot[id].cellMask, cl, sizeof(cl)); else cl[0] = 0;
  snprintf(out, n, "F%u %s %s", (unsigned)id, FMETA[id].name, cl);
}

void eventToString(const TelemetryEvent& e, bool queued, uint32_t now, char* out, size_t n) {
  char t[12], q[14] = "";
  fmtTime(t, sizeof(t), e.ms);
  if (queued) snprintf(q, sizeof(q), "[Q+%lus] ", (unsigned long)((now - e.ms) / 1000));
  snprintf(out, n, "%s%s %s %s ST=%s RLY=%u IMB=%umV SoC=%u%%\n", q, t, EVT_NAMES[e.type],
           e.faultId ? FMETA[e.faultId].name : "-", STATE_NAMES[e.state], (unsigned)e.relayClosed,
           (unsigned)e.imbalance, (unsigned)e.soc);
}

bool commLinkUp() {
#if ENABLE_BLYNK
  return wifiSt == WS_CONNECTED && Blynk.connected();
#else
  return wifiSt == WS_CONNECTED;
#endif
}

void publishField(uint8_t f, uint32_t now) {
#if ENABLE_BLYNK
  const BmsAnalysis& a = bms.get();
  char buf[96];
  if (f >= VP_CELL_BASE) {
    uint8_t ci = f - VP_CELL_BASE;
    if (ci < NUM_CELLS) Blynk.virtualWrite(f, a.mv[ci] / 1000.0f);
    return;
  }
  switch (f) {
    case VP_WEAKEST:   Blynk.virtualWrite(f, a.weakest + 1); break;
    case VP_STRONGEST: Blynk.virtualWrite(f, a.strongest + 1); break;
    case VP_IMBALANCE: Blynk.virtualWrite(f, (int)a.imbalanceMv); break;
    case VP_SOC:       Blynk.virtualWrite(f, (int)a.socPct); break;
    case VP_RELAY:     Blynk.virtualWrite(f, rlyState == RLY_CLOSED ? 255 : 0); break;
    case VP_STATE:     Blynk.virtualWrite(f, STATE_TAGS[sysState]); Blynk.setProperty(f, "color", STATE_COLORS[sysState]); break;
    case VP_RSSI:      Blynk.virtualWrite(f, rssi); break;
    case VP_QDEPTH:    Blynk.virtualWrite(f, (int)evCount); break;
    case VP_LINKMODE:  linkModeText(buf, sizeof(buf), now); Blynk.virtualWrite(f, buf); break;
    case VP_FAULTTXT: {
      FaultId id = displayFault(); describeFault(id, buf, sizeof(buf));
      Blynk.virtualWrite(f, buf); break;
    }
    case VP_PACKV:     Blynk.virtualWrite(f, a.packMv / 1000.0f); break;
    case VP_TREND:     Blynk.virtualWrite(f, (int)a.trend); break;
    case VP_THRESH:    Blynk.virtualWrite(f, (int)a.warnMv); break;
    case VP_RISK:      Blynk.virtualWrite(f, riskScore); break;
    case VP_HEALTH:    Blynk.virtualWrite(f, 100 - riskScore); break;
    case VP_RECO:      Blynk.virtualWrite(f, recoText); break;
    case VP_SUMMARY:   Blynk.virtualWrite(f, summaryText); break;
    case VP_FAULTCNT:  Blynk.virtualWrite(f, (int)totalFaults); break;
    case VP_UPTIME:    Blynk.virtualWrite(f, now / 60000.0f); break;
    default: break;
  }
#else
  (void)f; (void)now;
#endif
}

void publishOldestEvent(uint32_t now) {
  TelemetryEvent e = evq[0];
  bool queued = (now - e.ms) > LIVE_AGE_MS;
  char line[120];
  eventToString(e, queued, now, line, sizeof(line));
  if (TLM_ECHO_SERIAL) { Serial.print("TLM> "); Serial.print(line); }
#if ENABLE_BLYNK
  Blynk.virtualWrite(VP_EVENTLOG, line);
#endif
  memmove(&evq[0], &evq[1], (size_t)(evCount - 1) * sizeof(TelemetryEvent));
  evCount--; evSent++;
  markDirty(MB(VP_QDEPTH) | MB(VP_LINKMODE));
  if (queued) resyncPending = true;                 // replayed history must not overwrite gauges; resync after drain
  else markDirty(maskForType(e.type));
}

void commsPump(uint32_t now) {
  if (!linkUp || now - lastPubMs < PUBLISH_GAP_MS) return;
  static bool preferEvent = true;
  if (evCount && preferEvent) { lastPubMs = now; publishOldestEvent(now); preferEvent = false; return; }
  if (dirtyMask) {
    uint8_t f = (uint8_t)__builtin_ctzll(dirtyMask);
    dirtyMask &= ~(1ULL << f);
    lastPubMs = now; publishField(f, now); preferEvent = true; return;
  }
  if (evCount) { lastPubMs = now; publishOldestEvent(now); return; }
  if (resyncPending) { resyncPending = false; markDirty(MASK_ALL); }
  preferEvent = true;
}

void startOutage(uint32_t ms, uint32_t now) {
  outageUntil = now + ms;
  WiFi.disconnect();
#if ENABLE_BLYNK
  Blynk.disconnect();
#endif
  wifiSt = WS_OUTAGE_SIM; wifiStateMs = now;
  logLine("COMM", "WIFI,OUTAGE_START,simulated %lu s", (unsigned long)(ms / 1000));
}

void commsTick(uint32_t now) {
  switch (wifiSt) {                                   // ---- non-blocking Wi-Fi reconnection state machine
    case WS_IDLE:
      WiFi.mode(WIFI_STA);
      WiFi.begin(CFG_WIFI_SSID, CFG_WIFI_PASS, CFG_WIFI_CHANNEL);
      wifiSt = WS_CONNECTING; wifiStateMs = now;
      logLine("COMM", "WIFI,CONNECTING,attempt=%lu", (unsigned long)(++wifiAttempts));
      break;
    case WS_CONNECTING:
      if (WiFi.status() == WL_CONNECTED) {
        wifiSt = WS_CONNECTED; backoffMs = BACKOFF_MIN_MS; lastBlynkTry = now - BLYNK_RETRY_MS;
        logLine("COMM", "WIFI,CONNECTED,rssi=%d dBm", (int)WiFi.RSSI());
      } else if (now - wifiStateMs >= WIFI_CONNECT_TIMEOUT_MS) {
        WiFi.disconnect(); wifiSt = WS_BACKOFF; wifiStateMs = now;
        logLine("COMM", "WIFI,TIMEOUT,retry in %lu ms", (unsigned long)backoffMs);
      }
      break;
    case WS_CONNECTED:
      if (WiFi.status() != WL_CONNECTED) {
#if ENABLE_BLYNK
        Blynk.disconnect();
#endif
        wifiSt = WS_BACKOFF; wifiStateMs = now; backoffMs = BACKOFF_MIN_MS;
        logLine("COMM", "WIFI,LOST,retry in %lu ms", (unsigned long)backoffMs);
      }
      break;
    case WS_BACKOFF:
      if (now - wifiStateMs >= backoffMs) {
        backoffMs = (backoffMs * 2 > BACKOFF_MAX_MS) ? BACKOFF_MAX_MS : backoffMs * 2;   // exponential backoff
        wifiSt = WS_IDLE;
      }
      break;
    case WS_OUTAGE_SIM:
      if ((int32_t)(now - outageUntil) >= 0) { wifiSt = WS_IDLE; logLine("COMM", "WIFI,OUTAGE_END,simulated outage over"); }
      break;
  }

#if ENABLE_BLYNK
  if (wifiSt == WS_CONNECTED) {                       // NOTE: Blynk.connect() can block up to its timeout
    if (Blynk.connected()) Blynk.run();
    else if (now - lastBlynkTry >= BLYNK_RETRY_MS) { lastBlynkTry = now; Blynk.connect(BLYNK_CONNECT_TIMEOUT_MS); }
  }
#endif

  if (now - lastRssiMs >= RSSI_POLL_MS) {             // RSSI -> link quality
    lastRssiMs = now;
    rssi = (wifiSt == WS_CONNECTED) ? WiFi.RSSI() : 0;
    uint8_t q = (wifiSt != WS_CONNECTED) ? 0 : (rssi > RSSI_GOOD ? 3 : (rssi > RSSI_FAIR ? 2 : 1));
    if (q != rssiQ) {
      rssiQ = q;
      logLine("COMM", "RSSI,quality=%s,%d dBm", q == 3 ? "GOOD" : (q == 2 ? "FAIR" : (q == 1 ? "POOR" : "NONE")), rssi);
      markDirty(MB(VP_RSSI));
    }
  }

  bool up = commLinkUp();
  if (up != linkUp) {
    linkUp = up;
    if (up) { linkEverUp = true; logLine("COMM", "LINK,UP,queued events=%u", (unsigned)evCount); resyncPending = true; }
    else    { linkDownSince = now; logLine("COMM", "LINK,DOWN,events will be queued"); }
    telemetryPush(EV_COMM, FLT_NONE);
  }
  commsPump(now);
}

#if ENABLE_BLYNK
BLYNK_WRITE(V40) { if (param.asInt()) cmdClearReq = true; }     // dashboard button: clear fault
BLYNK_WRITE(V41) { if (param.asInt()) cmdResetReq = true; }     // dashboard button: reset from SHUTDOWN
BLYNK_CONNECTED() { dirtyMask = MASK_ALL; }
#endif

// ============================================================================
// 11. ANALYTICS (TASK 6): composite risk score, recommendations, executive summary
// ============================================================================
char lastRecoSent[72] = "", lastSummarySent[72] = "";
int  lastRiskSent = -100;

int computeRisk(uint32_t now) {
  const BmsAnalysis& a = bms.get();
  if (sysState == ST_SHUTDOWN) return 100;
  int r = 0;
  if (a.validCount >= 2 && a.critMv) r += (int)clampi((int32_t)a.imbalanceMv * 35 / a.critMv, 0, 35);   // imbalance vs limit
  if (a.trend == TREND_RISING) r += (a.imbalanceMv > a.warnMv) ? 15 : 8;                                // trend
  r += (int)clampi((int32_t)faultsInWindow(now, 300000UL) * 8, 0, 25);                                  // fault frequency (5 min)
  if (a.socPct < 10) r += 15; else if (a.socPct < 20) r += 10; else if (a.socPct < 30) r += 5; else if (a.socPct > 95) r += 5;
  if (sysState == ST_DEGRADED) r += 10; else if (sysState == ST_FAILSAFE) r += 30;                      // state penalty
  return (int)clampi(r, 0, 100);
}

void buildReco(char* out, size_t n, uint32_t now) {
  const BmsAnalysis& a = bms.get();
  char fd[48], cl[32];
  FaultId df = displayFault();
  describeFault(df, fd, sizeof(fd));
  if (sysState == ST_SHUTDOWN) { snprintf(out, n, "SHUTDOWN (%s). Isolate pack, inspect, hold BTN 3s to reset.", fd); return; }
  if (sysState == ST_FAILSAFE) {
    if (maskLatched()) snprintf(out, n, "FAILSAFE (%s). Remove cause, then press BTN to clear.", fd);
    else snprintf(out, n, "FAILSAFE: verifying recovery. Keep conditions stable.");
    return;
  }
  uint16_t bad = 0; for (uint8_t i = 0; i < NUM_CELLS; i++) if (!cells[i].sensorOk) bad |= (1u << i);
  if (bad) { cellListStr(bad, cl, sizeof(cl)); snprintf(out, n, "Sensor fault on %s: check ADC wiring/connector.", cl); return; }
  if (a.validCount >= 2 && a.imbalanceMv > a.warnMv) {
    if (a.trend == TREND_RISING) snprintf(out, n, "Imbalance %umV and rising: cell C%d weak. Schedule balancing.", (unsigned)a.imbalanceMv, a.weakest + 1);
    else snprintf(out, n, "Imbalance %umV above %umV limit: monitor cell C%d.", (unsigned)a.imbalanceMv, (unsigned)a.warnMv, a.weakest + 1);
    return;
  }
  if (faultsInWindow(now, 300000UL) >= 3) { snprintf(out, n, "Repeated faults (%u in 5 min): schedule pack service.", (unsigned)faultsInWindow(now, 300000UL)); return; }
  if (!linkUp && linkEverUp) { snprintf(out, n, "Telemetry link down: check Wi-Fi/Blynk. %u events queued.", (unsigned)evCount); return; }
  if (a.socPct < 20) { snprintf(out, n, "Low SoC %u%%: recharge soon.", (unsigned)a.socPct); return; }
  snprintf(out, n, "Pack healthy. No action needed.");
}

void analyticsTick(uint32_t now) {
  riskScore = computeRisk(now);
  buildReco(recoText, sizeof(recoText), now);
  uint32_t m = now / 60000UL;
  snprintf(summaryText, sizeof(summaryText), "%s | Health %d%% | Up %luh%02lum | Faults %lu", STATE_NAMES[sysState], 100 - riskScore,
           (unsigned long)(m / 60), (unsigned long)(m % 60), (unsigned long)totalFaults);
  if (abs(riskScore - lastRiskSent) >= 3) { lastRiskSent = riskScore; markDirty(MB(VP_RISK) | MB(VP_HEALTH)); }
  if (strcmp(recoText, lastRecoSent)) { strcpy(lastRecoSent, recoText); markDirty(MB(VP_RECO)); }
  if (strcmp(summaryText, lastSummarySent)) { strcpy(lastSummarySent, summaryText); markDirty(MB(VP_SUMMARY)); }
}

// ============================================================================
// 12. FLICKER-FREE LCD ENGINE (TASK 3)
//     A shadow buffer holds what is physically on the glass. Each refresh we compose the NEXT frame
//     in RAM, diff it, and write only runs of changed characters. lcd.clear() is never used after init.
// ============================================================================
char lcdNext[2][17], lcdShown[2][17];
uint8_t  lcdPage = 0;
uint32_t lcdPageMs = 0, lcdRefreshMs = 0;
bool     lcdForce = true, lcdWasFault = false;

void putAt(uint8_t row, uint8_t col, const char* s) { while (*s && col < LCD_COLS) lcdNext[row][col++] = *s++; }
void lcdBlankNext() { for (uint8_t r = 0; r < 2; r++) { memset(lcdNext[r], ' ', 16); lcdNext[r][16] = 0; } }

void lcdFlush() {
  for (uint8_t r = 0; r < LCD_ROWS; r++) {
    uint8_t c = 0;
    while (c < LCD_COLS) {
      if (lcdNext[r][c] == lcdShown[r][c]) { c++; continue; }
      uint8_t start = c;
      while (c < LCD_COLS && lcdNext[r][c] != lcdShown[r][c]) c++;
      lcd.setCursor(start, r);
      for (uint8_t k = start; k < c; k++) { lcd.write((uint8_t)lcdNext[r][k]); lcdShown[r][k] = lcdNext[r][k]; }
    }
  }
}

bool lcdFaultOverride() { return maskLatched() != 0 || sysState == ST_SHUTDOWN; }

void lcdComposeFault(uint32_t now) {
  uint8_t items[FLT_COUNT]; uint8_t n = 0; bool stillActive = false;
  for (uint8_t i = 1; i < FLT_COUNT; i++) if (fslot[i].latched) { items[n++] = i; if (fslot[i].active) stillActive = true; }
  uint8_t total = n + 1, idx = (uint8_t)((now / LCD_FAULT_ROTATE_MS) % total);   // last slot = operator hint
  char t[24];
  snprintf(t, sizeof(t), "!FAULT %u/%u %-5s", (unsigned)(idx + 1 > 9 ? 9 : idx + 1), (unsigned)(total > 9 ? 9 : total),
           idx < n ? SRC_NAMES[FMETA[items[idx]].src] : "INFO");
  putAt(0, 0, t);
  if (idx < n) {
    const FaultMeta& m = FMETA[items[idx]];
    if (m.perCell && fslot[items[idx]].cellMask) {
      uint16_t mask = fslot[items[idx]].cellMask;
      uint8_t first = (uint8_t)__builtin_ctz(mask);
      snprintf(t, sizeof(t), "C%u%c %s", (unsigned)(first + 1), (mask & (mask - 1)) ? '+' : ' ', m.lcd);
    } else snprintf(t, sizeof(t), "%s", m.lcd);
  } else snprintf(t, sizeof(t), "%s", sysState == ST_SHUTDOWN ? "HOLD BTN:RESET" : (stillActive ? "CAUSE STILL ON" : "PRESS BTN:CLEAR"));
  putAt(1, 0, t);
}

void lcdComposeNormal(uint32_t now) {
  const BmsAnalysis& a = bms.get();
  char t[24], u[12];
  switch (lcdPage) {
    case 0:  // battery cells (cells 1-4; '*' marks a cell with a bad sensor)
      for (uint8_t k = 0; k < 4 && k < NUM_CELLS; k++) {
        snprintf(u, sizeof(u), "%u%c%u.%02u", (unsigned)(k + 1), cells[k].sensorOk ? ':' : '*', (unsigned)(a.mv[k] / 1000), (unsigned)((a.mv[k] % 1000) / 10));
        putAt(k / 2, (k % 2) * 8, u);
      }
      break;
    case 1:  // analysis
      snprintf(t, sizeof(t), "W:C%d S:C%d %3u%%", a.weakest + 1, a.strongest + 1, (unsigned)a.socPct);
      putAt(0, 0, t);
      snprintf(t, sizeof(t), "Imb:%3umV %c T%3u", (unsigned)a.imbalanceMv, a.trend == TREND_RISING ? '+' : (a.trend == TREND_FALLING ? '-' : '='), (unsigned)a.warnMv);
      putAt(1, 0, t);
      break;
    case 2: {  // system
      snprintf(t, sizeof(t), "%-8s Rly:%-3s", STATE_NAMES[sysState], rlyState == RLY_CLOSED ? "ON" : (rlyState == RLY_OPEN_FORCED ? "OFF" : "..."));
      putAt(0, 0, t);
      char w[8]; if (wifiSt == WS_CONNECTED) snprintf(w, sizeof(w), "%d", rssi); else snprintf(w, sizeof(w), "OFF");
      snprintf(t, sizeof(t), "Flt:%2u Q:%2u %4s", (unsigned)__builtin_popcount(maskActive() | maskLatched()), (unsigned)evCount, w);
      putAt(1, 0, t);
      break;
    }
    default: {  // telemetry
      uint32_t s = now / 1000;
      snprintf(t, sizeof(t), "Up%02lu:%02lu:%02lu Tx%03lu", (unsigned long)((s / 3600) % 100), (unsigned long)((s / 60) % 60), (unsigned long)(s % 60), (unsigned long)(evSent % 1000));
      putAt(0, 0, t);
      char lm[16]; linkModeText(lm, sizeof(lm), now); lm[6] = 0;
      for (char* p = lm; *p; p++) if (*p == ' ') { *p = 0; break; }
      snprintf(t, sizeof(t), "Risk:%3d %-7s", riskScore, lm);
      putAt(1, 0, t);
      break;
    }
  }
}

void lcdTick(uint32_t now) {
  bool fault = lcdFaultOverride();
  if (fault != lcdWasFault) { lcdWasFault = fault; lcdForce = true; }       // critical fault: override immediately
  if (!fault && now - lcdPageMs >= LCD_PAGE_MS) { lcdPage = (lcdPage + 1) % 4; lcdPageMs = now; lcdForce = true; }
  if (!lcdForce && now - lcdRefreshMs < LCD_REFRESH_MS) return;
  lcdForce = false; lcdRefreshMs = now;
  uint32_t t0 = micros();
  lcdBlankNext();
  if (fault) lcdComposeFault(now); else lcdComposeNormal(now);
  lcdFlush();
  uint32_t dt = micros() - t0;
  if (dt > perfLcdMaxUs) perfLcdMaxUs = dt;
}

// ============================================================================
// 13. INPUT: BUTTON + SERIAL FAULT-INJECTION CONSOLE
// ============================================================================
bool btnLast = false, btnStable = false, btnLongFired = false;
uint32_t btnChangeMs = 0, btnPressMs = 0;

void buttonTick(uint32_t now) {
  bool pressed = (digitalRead(PIN_BUTTON) == LOW);
  if (pressed != btnLast) { btnLast = pressed; btnChangeMs = now; }
  if (now - btnChangeMs >= BTN_DEBOUNCE_MS && pressed != btnStable) {
    btnStable = pressed;
    if (btnStable) { btnPressMs = now; btnLongFired = false; }
    else if (!btnLongFired) cmdClearReq = true;                   // short press = clear/acknowledge faults
  }
  if (btnStable && !btnLongFired && now - btnPressMs >= BTN_LONG_MS) { btnLongFired = true; cmdResetReq = true; }   // long press = reset from SHUTDOWN
}

uint32_t stormUntil = 0, stormNext = 0;
char cmdBuf[48]; uint8_t cmdLen = 0;

void injectCell(int n, InjMode m, uint16_t raw) {
  if (n < 1 || n > NUM_CELLS) { Serial.println("cell number out of range"); return; }
  inj[n - 1].mode = m; inj[n - 1].raw = raw;
  logLine("INJECT", "C%d,mode=%d", n, (int)m);
}

void printStatus(uint32_t now) {
  const BmsAnalysis& a = bms.get();
  char t[12]; fmtTime(t, sizeof(t), now);
  Serial.printf("==== STATUS t=%s state=%s relay=%s verifying=%d ====\n", t, STATE_NAMES[sysState], RLY_NAMES[rlyState], (int)verifying);
  Serial.printf("cells(mV):"); for (uint8_t i = 0; i < NUM_CELLS; i++) Serial.printf(" C%u=%u%s", (unsigned)(i + 1), (unsigned)a.mv[i], cells[i].sensorOk ? "" : "(BAD)");
  Serial.printf("\nweakest=C%d strongest=C%d imb=%umV warn=%u crit=%u trend=%d soc=%u%% rate=%.1fmV/s\n", a.weakest + 1, a.strongest + 1,
                (unsigned)a.imbalanceMv, (unsigned)a.warnMv, (unsigned)a.critMv, (int)a.trend, (unsigned)a.socPct, a.dischargeMvPerS);
  Serial.printf("active=0x%04X latched=0x%04X total_faults=%lu risk=%d  wifi=%d link=%d rssi=%d queue=%u dropped=%u sent=%lu\n",
                maskActive(), maskLatched(), (unsigned long)totalFaults, riskScore, (int)wifiSt, (int)linkUp, rssi, (unsigned)evCount, (unsigned)evDropped, (unsigned long)evSent);
  Serial.printf("PERF(us worst): loop=%lu sample=%lu analysis=%lu lcd=%lu | NUM_CELLS=%u\n", (unsigned long)perfLoopMaxUs, (unsigned long)perfSampleMaxUs,
                (unsigned long)perfAnalysisMaxUs, (unsigned long)perfLcdMaxUs, (unsigned)NUM_CELLS);
  Serial.printf("RAM: sizeof(Cell)=%u x%u, BmsEngine=%u, TelemetryEvent=%u x%u, free heap=%lu\n", (unsigned)sizeof(Cell), (unsigned)NUM_CELLS,
                (unsigned)sizeof(BmsEngine), (unsigned)sizeof(TelemetryEvent), (unsigned)Q_CAP, (unsigned long)ESP.getFreeHeap());
  perfLoopMaxUs = perfSampleMaxUs = perfAnalysisMaxUs = perfLcdMaxUs = 0;
}

void stormStep(uint32_t now) {                                   // random continuous fault injection
  int c = (int)random(1, NUM_CELLS + 1);
  switch (random(0, 7)) {
    case 0: injectCell(c, INJ_FREEZE, 0); break;
    case 1: injectCell(c, INJ_SPIKE, 0); break;
    case 2: injectCell(c, INJ_OPEN, 0); break;
    case 3: injectCell(c, INJ_FORCE, mvToRaw(2900)); break;
    case 4: injectCell(c, INJ_FORCE, mvToRaw(4350)); break;
    case 5: injectCell(c, INJ_NONE, 0); break;
    default: rlyStuck = !rlyStuck; rlyStuckLevel = rlyPinLevel; logLine("INJECT", "RELAY,stuck=%d", (int)rlyStuck); break;
  }
  stormNext = now + (uint32_t)random(400, 1000);
}

void handleCommand(char* line, uint32_t now) {
  for (char* p = line; *p; ++p) *p = (char)tolower((unsigned char)*p);
  char* cmd = strtok(line, " ");
  if (!cmd) return;
  char* a1 = strtok(nullptr, " "); char* a2 = strtok(nullptr, " ");
  int n = a1 ? atoi(a1) : 0;
  if (!strcmp(cmd, "help")) {
    Serial.println("commands: status | clear | reset | freeze N | spike N | open N | volt N V (e.g. volt 2 2.9) | unfix [N|all]");
    Serial.println("          relay (toggle stuck contact) | wifi [sec] (simulated outage) | storm [sec] (random continuous faults)");
  }
  else if (!strcmp(cmd, "status")) printStatus(now);
  else if (!strcmp(cmd, "clear")) cmdClearReq = true;
  else if (!strcmp(cmd, "reset")) cmdResetReq = true;
  else if (!strcmp(cmd, "freeze")) injectCell(n, INJ_FREEZE, 0);
  else if (!strcmp(cmd, "spike"))  injectCell(n, INJ_SPIKE, 0);
  else if (!strcmp(cmd, "open"))   injectCell(n, INJ_OPEN, 0);
  else if (!strcmp(cmd, "volt") && a2) injectCell(n, INJ_FORCE, mvToRaw((int32_t)(atof(a2) * 1000.0f)));
  else if (!strcmp(cmd, "unfix")) {
    if (!a1 || !strcmp(a1, "all")) { for (uint8_t i = 0; i < NUM_CELLS; i++) inj[i].mode = INJ_NONE; rlyStuck = false; logLine("INJECT", "ALL,cleared"); }
    else injectCell(n, INJ_NONE, 0);
  }
  else if (!strcmp(cmd, "relay")) { rlyStuck = !rlyStuck; rlyStuckLevel = rlyPinLevel; logLine("INJECT", "RELAY,stuck=%d at level=%d", (int)rlyStuck, (int)rlyStuckLevel); }
  else if (!strcmp(cmd, "wifi"))  startOutage((a1 ? (uint32_t)n : 20U) * 1000UL, now);
  else if (!strcmp(cmd, "storm")) { stormUntil = now + (a1 ? (uint32_t)n : 30U) * 1000UL; stormNext = now; logLine("INJECT", "STORM,start"); }
  else Serial.println("unknown command, type: help");
}

void serialTick(uint32_t now) {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r' || ch == '\n') { if (cmdLen) { cmdBuf[cmdLen] = 0; handleCommand(cmdBuf, now); cmdLen = 0; } }
    else if (cmdLen < sizeof(cmdBuf) - 1) cmdBuf[cmdLen++] = ch;
  }
  if (stormUntil) {
    if ((int32_t)(now - stormUntil) >= 0) {
      stormUntil = 0;
      for (uint8_t i = 0; i < NUM_CELLS; i++) inj[i].mode = INJ_NONE;
      rlyStuck = false; logLine("INJECT", "STORM,end,injections cleared");
    } else if ((int32_t)(now - stormNext) >= 0) stormStep(now);
  }
}

// ============================================================================
// 14. SETUP / LOOP
// ============================================================================
Periodic pSample{SAMPLE_MS, 0}, pAnalysis{ANALYSIS_MS, 0}, pAnalytics{ANALYTICS_MS, 0};

void setup() {
  Serial.begin(115200);
  pinMode(PIN_RELAY, OUTPUT);  digitalWrite(PIN_RELAY, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  randomSeed(esp_random());

  lcd.init(); lcd.backlight(); lcd.clear();                       // the ONLY clear(): once, at boot
  for (uint8_t r = 0; r < 2; r++) { memset(lcdShown[r], ' ', 16); lcdShown[r][16] = 0; }
  lcdBlankNext(); putAt(0, 0, "EV BMS booting"); putAt(1, 0, "Elevance BMS v1"); lcdFlush();

  Serial.println();
  Serial.println("#EV-BMS boot. Log format: TAG,seq,t_ms,fields...  (type 'help' for fault injection)");
  Serial.println("#STATE fields : prev,new,fault_id,fault_name,source,cell,reason");
  Serial.println("#FAULT fields : RAISED|CLEARED|LATCH_CLEARED,fault_id,fault_name,source,cell,detail");

#if ENABLE_BLYNK
  Blynk.config(BLYNK_AUTH_TOKEN);                                 // config only: connection handled by our own state machine
#endif
  uint32_t now = millis();
  lastHbMs = now; lcdPageMs = now; stateSinceMs = now;
  for (uint8_t i = 0; i < NUM_CELLS; i++) { cells[i].onSample(i, readCellRaw(i), now); lastRepMv[i] = cells[i].mv; }
  telemetryPush(EV_BOOT, FLT_NONE);
  logLine("STATE", "BOOT,NORMAL,F00,NONE,-,-,power-on (relay stays open until recovery sequence completes)");
  lastRepSoc = 255;
}

void loop() {
  uint32_t t0 = micros();
  uint32_t now = millis();
  serialTick(now);
  buttonTick(now);
  if (pSample.due(now))    samplingTick(now);
  if (pAnalysis.due(now)) { analysisTick(now); paramEventTick(now); }
  relayTick(now);
  if (pAnalytics.due(now)) analyticsTick(now);
  commsTick(now);
  lcdTick(now);
  uint32_t dt = micros() - t0;
  if (dt > perfLoopMaxUs) perfLoopMaxUs = dt;
}
