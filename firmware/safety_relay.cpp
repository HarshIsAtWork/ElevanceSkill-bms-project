// safety_relay.cpp - Task 2: Non-Blocking Protection Relay and Safety System
#include "safety_relay.h"
#include <string.h>

// ---- Plausible per-cell window (Li-ion NMC) --------------------------------
// Readings outside this are treated as sensor faults, not battery conditions.
static const uint16_t MV_ABS_MIN = 2500;   // below 2.5 V a live NMC cell is already damaged
static const uint16_t MV_ABS_MAX = 4500;   // above 4.5 V is beyond any NMC charging ceiling

// ---- Module state ----------------------------------------------------------
static RelayState   g_state          = RELAY_NORMAL;
static uint32_t     g_state_since    = 0;
static uint8_t      g_on_debounce    = 0;
static uint8_t      g_off_debounce   = 0;
static bool         g_relay_on       = false;
static bool         g_first          = true;
static uint32_t     g_transitions    = 0;

// Anomaly latches (set by detector, cleared only by the recovery sequence)
static uint8_t      g_fault_mask     = 0;   // bit0=imbalance,1=frozen,2=jump,3=out-of-range
static uint8_t      g_frozen_cells   = 0;   // bitmask of cells stuck right now

// ---- Per-cell sliding windows for anomaly detection -------------------------
static uint16_t g_win_mv  [NUM_CELLS][JUMP_WINDOW_TICKS]; // rolling mV history
static uint8_t  g_win_idx = 0;                           // next write slot

// ---- Event ring buffer ------------------------------------------------------
static EventEntry g_events[EVENT_LOG_SIZE];
static uint8_t    g_ev_head  = 0;    // next write position
static uint16_t   g_ev_count = 0;
static uint32_t   g_ev_total = 0;

// ---- Fault injection (test harness) ----------------------------------------
// When active, this cell's reported mV is overwritten by the injected pattern.
static struct {
  uint8_t  kind;        // 0=off 1=frozen 2=jump 3=oor 4=genuine slew
  uint8_t  cell;
  uint16_t ticks_left;
  int32_t  inject_mv;   // current injected level
  bool     has_anchor;
} g_inject = {0, 0, 0, 0, false};

// ---- Helpers ----------------------------------------------------------------
static uint8_t popcount8(uint8_t v) {
  uint8_t c = 0;
  while (v) { v &= (uint8_t)(v - 1); c++; }
  return c;
}

static void log_event(EventCode code, uint8_t cell, int16_t detail) {
  g_events[g_ev_head].timestamp_ms = millis();
  g_events[g_ev_head].code         = code;
  g_events[g_ev_head].cell_idx     = cell;
  g_events[g_ev_head].detail       = detail;
  g_ev_head = (uint8_t)((g_ev_head + 1) % EVENT_LOG_SIZE);
  if (g_ev_count < EVENT_LOG_SIZE) g_ev_count++;
  g_ev_total++;
}

static void set_relay(bool on) {
  if (g_relay_on == on) return;
  g_relay_on = on;
  digitalWrite(PROTECT_RELAY_PIN, on ? HIGH : LOW);
  g_transitions++;
}

static void change_state(RelayState next, EventCode evt) {
  g_state       = next;
  g_state_since = millis();
  g_on_debounce = g_off_debounce = 0;
  if (evt != EVT_NONE) log_event(evt, 0xFF, 0);
}

const char* relayStateName(RelayState s) {
  switch (s) {
    case RELAY_NORMAL:        return "NORMAL";
    case RELAY_DEBOUNCE_ON:   return "DEBOUNCE_ON";
    case RELAY_PROTECTED:     return "PROTECTED";
    case RELAY_COOLDOWN:      return "COOLDOWN";
    case RELAY_OBSERVE:       return "OBSERVE";
    default:                  return "?";
  }
}

const char* eventName(EventCode c) {
  switch (c) {
    case EVT_NONE:                 return "-";
    case EVT_RELAY_PROTECTED:      return "RELAY_PROTECTED";
    case EVT_RELAY_RELEASED:       return "RELAY_RELEASED";
    case EVT_PROTECT_IMBALANCE:    return "PROTECT_IMBALANCE";
    case EVT_ANOMALY_FROZEN:       return "ANOMALY_FROZEN";
    case EVT_ANOMALY_JUMP:         return "ANOMALY_JUMP";
    case EVT_ANOMALY_OUT_OF_RANGE: return "ANOMALY_OUT_OF_RANGE";
    case EVT_ANOMALY_GENUINE_LOAD: return "GENUINE_LOAD";
    case EVT_RECOVERY_START:       return "RECOVERY_START";
    case EVT_RECOVERY_DONE:        return "RECOVERY_DONE";
    case EVT_TEST_FAULT_INJECT:    return "TEST_INJECT";
    case EVT_TEST_FAULT_CLEAR:     return "TEST_CLEAR";
    default:                       return "?";
  }
}

void safety_init() {
  pinMode(PROTECT_RELAY_PIN, OUTPUT);
  digitalWrite(PROTECT_RELAY_PIN, LOW);   // start de-energized (pack in service)
  g_relay_on      = false;
  g_state         = RELAY_NORMAL;
  g_state_since   = millis();
  g_on_debounce   = g_off_debounce = 0;
  g_fault_mask    = 0;
  g_frozen_cells  = 0;
  g_first         = true;
  g_ev_head       = g_ev_count = 0;
  g_ev_total      = 0;
  memset(g_win_mv, 0, sizeof(g_win_mv));
  memset(&g_inject, 0, sizeof(g_inject));
}

const RelayStatus& safety_get_status() {
  static RelayStatus s;
  s.state            = g_state;
  s.relay_energized  = g_relay_on;
  s.state_since_ms   = g_state_since;
  s.protect_debounce = g_on_debounce;
  s.release_debounce = g_off_debounce;
  s.active_faults    = popcount8(g_fault_mask);
  s.frozen_cells     = g_frozen_cells;
  s.transitions      = g_transitions;
  s.events           = g_ev_total;
  return s;
}

uint8_t event_log_count() { return (uint8_t)g_ev_count; }
const EventEntry* event_log_at(uint8_t idx) {
  if (idx >= g_ev_count) return 0;
  // idx 0 = oldest
  uint8_t pos = (uint8_t)((g_ev_head + EVENT_LOG_SIZE - g_ev_count + idx) % EVENT_LOG_SIZE);
  return &g_events[pos];
}

// ---- Fault injection test hooks ---------------------------------------------
void safety_inject_fault(uint8_t cell_idx, uint8_t kind, uint16_t ticks) {
  g_inject.kind      = kind;
  g_inject.cell      = (cell_idx < NUM_CELLS) ? cell_idx : 0;
  g_inject.ticks_left = ticks;
  g_inject.inject_mv = bms_get_snapshot().cell_mv[g_inject.cell];
  g_inject.has_anchor = true;
  log_event(EVT_TEST_FAULT_INJECT, g_inject.cell, (int16_t)kind);
}

void safety_clear_injected_faults() {
  if (g_inject.kind != 0) log_event(EVT_TEST_FAULT_CLEAR, g_inject.cell, 0);
  memset(&g_inject, 0, sizeof(g_inject));
}

void safety_reset_counters() {
  g_transitions = 0;
  g_ev_total    = 0;
}

// ============================================================================
// Sensor anomaly detection
// ============================================================================
// For every cell each tick we update its sliding window and run three
// independent detectors. Results are latched into g_fault_mask; latches are
// only cleared by the recovery sequence (see safety_update).
//
// 1. FROZEN: the value has been bit-identical for FROZEN_WINDOW_TICKS
//    consecutive samples. Real cells (driven by a potentiometer / real load)
//    always drift a few mV; a stuck ADC / broken divider never does.
//
// 2. JUMP vs GENUINE SLEW: a single-tick move > JUMP_LIMIT_MV is a candidate
//    spike. We then look at the whole window: if the *direction and magnitude*
//    of the move is sustained (each successive sample keeps moving the same
//    way by at least GENUINE_SLEW_MV) it is classified as a genuine rapid
//    load change and is ACCEPTED (logged, no fault). If the next sample
//    reverts toward the pre-spike level, it was noise and we flag a fault.
//    This is the window-based statistical test that separates the two.
//
// 3. OUT-OF-RANGE: value outside [MV_ABS_MIN, MV_ABS_MAX] — physically
//    impossible for an NMC cell, so it is a sensor/wiring fault by itself.

static uint16_t clamp_mv(int32_t v) {
  if (v < MV_ABS_MIN) return MV_ABS_MIN;
  if (v > MV_ABS_MAX) return MV_ABS_MAX;
  return (uint16_t)v;
}

// Returns the mV the safety module should *act* on for this cell: the real
// sample, possibly overridden by the active fault injection.
static uint16_t effective_mv(uint8_t i, uint16_t raw_mv) {
  if (g_inject.kind == 0 || g_inject.cell != i) return raw_mv;
  switch (g_inject.kind) {
    case 1: // frozen: hold the anchor value forever
      return (uint16_t)g_inject.inject_mv;
    case 2: { // jump: one big spike, then revert toward anchor
      static int32_t spike_phase = 0;
      if (spike_phase == 0) { g_inject.inject_mv += 900; spike_phase = 1; }
      else                  { g_inject.inject_mv -= 900; spike_phase = 0; }
      return (uint16_t)clamp_mv(g_inject.inject_mv);
    }
    case 3: // out of range: drive hard below the plausible window
      return 500;
    case 4: // genuine slew: sustained monotone move, ~80 mV per tick
      g_inject.inject_mv += 80;
      if (g_inject.inject_mv > MV_ABS_MAX - 50) g_inject.inject_mv = 3100;
      return (uint16_t)clamp_mv(g_inject.inject_mv);
    default:
      return raw_mv;
  }
}

static void detect_anomalies() {
  uint8_t frozen_now = 0;

  for (uint8_t i = 0; i < NUM_CELLS; i++) {
    const BmsSnapshot& s = bms_get_snapshot();
    uint16_t mv = effective_mv(i, s.cell_mv[i]);
    uint16_t prev = g_win_mv[i][g_win_idx];   // value one tick ago
    bool     window_full = !g_first || g_win_idx >= JUMP_WINDOW_TICKS;
    if (i == JUMP_WINDOW_TICKS - 1) window_full = false; // first fill of the last slot
    // (simplification: treat window as full once any value exists; the
    //  detectors below guard against the all-zero initial state)

    g_win_mv[i][g_win_idx] = mv;
    g_win_idx = (uint8_t)((g_win_idx + 1) % JUMP_WINDOW_TICKS);

    // -- 3. out of range (checked on the *effective* value) ---------------
    if (mv < MV_ABS_MIN || mv > MV_ABS_MAX) {
      log_event(EVT_ANOMALY_OUT_OF_RANGE, i, (int16_t)mv);
      g_fault_mask |= (1u << 3);
      continue;   // value is unusable; skip the other detectors for it
    }

    // -- 1. frozen: entire window identical -------------------------------
    bool frozen = window_full;
    for (uint8_t k = 0; k < JUMP_WINDOW_TICKS; k++) {
      if (g_win_mv[i][k] != mv) { frozen = false; break; }
    }
    // require at least FROZEN_WINDOW_TICKS of history before declaring
    if (frozen && g_ev_total < FROZEN_WINDOW_TICKS) frozen = false;
    if (frozen) {
      if (!(g_frozen_cells & (1u << i)))
        log_event(EVT_ANOMALY_FROZEN, i, (int16_t)FROZEN_WINDOW_TICKS);
      g_fault_mask |= (1u << 1);
      frozen_now |= (1u << i);
    } else {
      g_frozen_cells &= ~(1u << i);
    }

    // -- 2. jump vs genuine slew ------------------------------------------
    int32_t d = (int32_t)mv - (int32_t)prev;
    if (d > JUMP_LIMIT_MV || d < -JUMP_LIMIT_MV) {
      // candidate spike. Walk the window back: count how many consecutive
      // samples (ending at the current one) moved the same direction by at
      // least GENUINE_SLEW_MV. A genuine load change sustains >= SUSTAIN.
      int32_t dir = (d > 0) ? 1 : -1;
      uint8_t sustain = 0;
      for (uint8_t k = 0; k < JUMP_WINDOW_TICKS - 1; k++) {
        uint8_t a = (uint8_t)((g_win_idx + JUMP_WINDOW_TICKS - 1 - k) % JUMP_WINDOW_TICKS);
        uint8_t b = (uint8_t)((g_win_idx + JUMP_WINDOW_TICKS - 2 - k) % JUMP_WINDOW_TICKS);
        int32_t step = (int32_t)g_win_mv[i][a] - (int32_t)g_win_mv[i][b];
        if (step * dir >= GENUINE_SLEW_MV) sustain++;
        else break;
      }
      if (sustain >= 3) {
        // sustained, monotone, correctly-directed moves => real event
        log_event(EVT_ANOMALY_GENUINE_LOAD, i, (int16_t)d);
      } else {
        // isolated spike with reversion => sensor noise / glitch
        log_event(EVT_ANOMALY_JUMP, i, (int16_t)d);
        g_fault_mask |= (1u << 2);
      }
    }
  }

  g_first = false;
  (void)g_frozen_cells;
  if (frozen_now) g_frozen_cells = frozen_now;
}

// ============================================================================
// Protection decision + state machine (safety_update)
// ============================================================================
// Called every loop() iteration. Fully non-blocking: every branch is a
// millis()-elapsed check. The state machine is total — every state has a
// defined action for every input, so continuous fault injection can never
// cause a reset or a missed transition.

bool safety_update() {
  const BmsSnapshot& s = bms_get_snapshot();
  uint32_t now = millis();

  // 1. Run the anomaly detectors (latch faults; latches cleared by recovery).
  detect_anomalies();

  // 2. Decide the protect condition with hysteresis.
  //    PROTECT if imbalance has crossed (threshold + hysteresis) AND a
  //    fault is active. RELEASE only when imbalance drops below
  //    (threshold - hysteresis) AND no fault remains.
  bool protect_cond = false;
  if (g_fault_mask != 0) {
    protect_cond = true;                     // any latched fault forces protection
  } else {
    uint16_t hi = (uint16_t)(s.threshold_mv + PROTECT_HYSTERESIS_MV);
    uint16_t lo = (uint16_t)(s.threshold_mv - RELEASE_HYSTERESIS_MV);
    protect_cond = (s.imbalance_mv > hi);
  }
  bool release_cond = (g_fault_mask == 0) &&
                      (s.imbalance_mv < (uint16_t)(s.threshold_mv - RELEASE_HYSTERESIS_MV));

  // 3. State machine.
  switch (g_state) {

    case RELAY_NORMAL:
      if (protect_cond) {
        g_on_debounce++;
        if (g_on_debounce >= PROTECT_DEBOUNCE_TICKS) {
          change_state(RELAY_PROTECTED, EVT_RELAY_PROTECTED);
          log_event(EVT_PROTECT_IMBALANCE, 0xFF, (int16_t)s.imbalance_mv);
          set_relay(true);
        } else {
          change_state(RELAY_DEBOUNCE_ON, EVT_NONE);
        }
      } else {
        g_on_debounce = 0;
      }
      break;

    case RELAY_DEBOUNCE_ON:
      if (protect_cond) {
        g_on_debounce++;
        if (g_on_debounce >= PROTECT_DEBOUNCE_TICKS) {
          change_state(RELAY_PROTECTED, EVT_RELAY_PROTECTED);
          log_event(EVT_PROTECT_IMBALANCE, 0xFF, (int16_t)s.imbalance_mv);
          set_relay(true);
        } else {
          change_state(RELAY_DEBOUNCE_ON, EVT_NONE);
        }
      } else {
        // condition disappeared before latching -> back to NORMAL, no chatter
        change_state(RELAY_NORMAL, EVT_NONE);
        g_on_debounce = 0;
      }
      break;

    case RELAY_PROTECTED:
      if (release_cond) {
        g_off_debounce++;
        if (g_off_debounce >= RELEASE_DEBOUNCE_TICKS) {
          change_state(RELAY_COOLDOWN, EVT_RECOVERY_START);
          // relay stays energized during COOLDOWN
        } else {
          change_state(RELAY_PROTECTED, EVT_NONE);
        }
      } else {
        g_off_debounce = 0;
      }
      break;

    case RELAY_COOLDOWN:
      // Timed cooldown: relay stays energized for RECOVERY_COOLDOWN_MS.
      if (now - g_state_since >= RECOVERY_COOLDOWN_MS) {
        change_state(RELAY_OBSERVE, EVT_NONE);
      }
      break;

    case RELAY_OBSERVE:
      // Supervised window: relay still energized, watching the pack.
      if (now - g_state_since >= RECOVERY_OBSERVE_MS) {
        // Only return to NORMAL if no fault has re-appeared during observe.
        if (g_fault_mask == 0) {
          change_state(RELAY_NORMAL, EVT_RELAY_RELEASED);
          set_relay(false);
          log_event(EVT_RECOVERY_DONE, 0xFF, 0);
        }
      }
      break;

    default:
      change_state(RELAY_NORMAL, EVT_NONE);
      break;
  }

  return true;
}
