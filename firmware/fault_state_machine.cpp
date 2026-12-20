// fault_state_machine.cpp - Task 4: Fault State Machine with Structured Recovery
#include "fault_state_machine.h"
#include <string.h>

// Verification window during FAILSAFE -> DEGRADED recovery
static const uint32_t FAILSAFE_VERIFY_MS = 2000;
static const uint32_t DEGRADED_VERIFY_MS = 1500;

// ---- Module state ----------------------------------------------------------
static FaultState g_fsm_state         = FSTATE_NORMAL;
static uint32_t   g_fsm_state_since   = 0;
static uint8_t    g_fsm_sources       = 0;  // bitmask of active FaultSource
static uint8_t    g_fsm_cell_faults   = 0;  // bitmask of cell indices
static uint8_t    g_fsm_fault_count   = 0;  // total distinct faults ever latched
static uint32_t   g_fsm_transitions   = 0;
static bool       g_fsm_comm_down     = false;
static bool       g_fsm_adc_fault     = false;
static bool       g_fsm_relay_override = false;

// ---- Log ring buffer --------------------------------------------------------
static FaultTransition g_fsm_log[FSM_LOG_SIZE];
static uint8_t         g_fsm_head  = 0;
static uint16_t        g_fsm_count = 0;
static uint32_t        g_fsm_total = 0;

// ---- Helpers ----------------------------------------------------------------
static void log_transition(FaultState prev, FaultState next, FaultSource src,
                           uint8_t fid, int16_t detail) {
  g_fsm_log[g_fsm_head].timestamp_ms = millis();
  g_fsm_log[g_fsm_head].prev_state   = prev;
  g_fsm_log[g_fsm_head].new_state    = next;
  g_fsm_log[g_fsm_head].source       = src;
  g_fsm_log[g_fsm_head].fault_id      = fid;
  g_fsm_log[g_fsm_head].detail        = detail;
  g_fsm_head = (uint8_t)((g_fsm_head + 1) % FSM_LOG_SIZE);
  if (g_fsm_count < FSM_LOG_SIZE) g_fsm_count++;
  g_fsm_total++;
}

static void change_fsm_state(FaultState next, FaultSource src, uint8_t fid, int16_t detail) {
  if (next == g_fsm_state) return;
  FaultState prev = g_fsm_state;
  g_fsm_state       = next;
  g_fsm_state_since = millis();
  g_fsm_transitions++;
  log_transition(prev, next, src, fid, detail);
}

const char* faultStateName(FaultState s) {
  switch (s) {
    case FSTATE_NORMAL:   return "NORMAL";
    case FSTATE_DEGRADED: return "DEGRADED";
    case FSTATE_FAILSAFE: return "FAILSAFE";
    case FSTATE_SHUTDOWN: return "SHUTDOWN";
    default:              return "UNKNOWN";
  }
}

const char* faultSourceName(FaultSource s) {
  switch (s) {
    case FAULT_CELL:          return "CELL";
    case FAULT_RELAY:         return "RELAY";
    case FAULT_COMMUNICATION: return "COMM";
    case FAULT_ADC:           return "ADC";
    default:                  return "UNKNOWN";
  }
}

void fsm_init() {
  g_fsm_state         = FSTATE_NORMAL;
  g_fsm_state_since   = millis();
  g_fsm_sources       = 0;
  g_fsm_cell_faults   = 0;
  g_fsm_fault_count   = 0;
  g_fsm_transitions   = 0;
  g_fsm_comm_down     = false;
  g_fsm_adc_fault     = false;
  g_fsm_relay_override = false;
  g_fsm_head = g_fsm_count = 0;
  g_fsm_total         = 0;
  memset(g_fsm_log, 0, sizeof(g_fsm_log));

}

const FsmStatus& fsm_get_status() {
  static FsmStatus s;
  s.state           = g_fsm_state;
  s.state_since_ms  = g_fsm_state_since;
  s.active_sources  = g_fsm_sources;
  s.fault_count     = g_fsm_fault_count;
  s.cell_faults     = g_fsm_cell_faults;
  s.transitions     = g_fsm_transitions;
  s.events          = g_fsm_total;
  s.relay_override  = g_fsm_relay_override;
  return s;
}

void fsm_set_comm_down(bool down, uint8_t detail) {
  if (down == g_fsm_comm_down) return;
  g_fsm_comm_down = down;
  if (down) {
    g_fsm_sources |= (1u << FAULT_COMMUNICATION);
    g_fsm_fault_count++;
  }
  // Note: sources are latched for lifetime. Clear only via operator_reset.
}

void fsm_set_adc_fault(bool on, uint8_t detail) {
  if (on == g_fsm_adc_fault) return;
  g_fsm_adc_fault = on;
  if (on) {
    g_fsm_sources |= (1u << FAULT_ADC);
    g_fsm_fault_count++;
  }
  // Note: sources are latched for lifetime. Clear only via operator_reset.
}

bool fsm_operator_reset() {
  if (g_fsm_state != FSTATE_SHUTDOWN) return false;
  // Clear latched faults and return to NORMAL
  g_fsm_sources     = 0;
  g_fsm_cell_faults = 0;
  g_fsm_comm_down   = false;
  g_fsm_adc_fault   = false;
  g_fsm_relay_override = false;
  change_fsm_state(FSTATE_NORMAL, FAULT_CELL, 0xFF, 0);
  return true;
}

uint8_t fsm_log_count() { return (uint8_t)g_fsm_count; }

const FaultTransition* fsm_log_at(uint8_t idx) {
  if (idx >= g_fsm_count) return 0;
  uint8_t pos = (uint8_t)((g_fsm_head + FSM_LOG_SIZE - g_fsm_count + idx) % FSM_LOG_SIZE);
  return &g_fsm_log[pos];
}

uint16_t fsm_effective_mv(uint8_t i, uint16_t raw_mv) {
  // Pass-through to bms snapshot for now; hooks into test harness if needed
  return raw_mv;
}

// ============================================================================
// State machine transitions (fsm_update)
// ============================================================================
bool fsm_update() {
  const BmsSnapshot& snap = bms_get_snapshot();
  const RelayStatus& r = safety_get_status();
  uint32_t now = millis();

  // 1. Evaluate incoming fault conditions. A steady voltage is valid battery
  // data, so frozen-ADC failures must be reported by the ADC diagnostic rather
  // than inferred from an unchanged average.
  bool cell_breach   = snap.breach;
  bool relay_mismatch = (r.state == RELAY_PROTECTED && !r.relay_energized);
  bool adc_fail      = g_fsm_adc_fault || (snap.avg_mv == 0);
  bool comm_fail     = g_fsm_comm_down;

  // 3. Latch fault sources (lifetime) - they stay set until operator reset or explicit clear
  if (cell_breach) {
    g_fsm_sources |= (1u << FAULT_CELL);
    g_fsm_cell_faults |= (1u << snap.weakest_idx);
    if (g_fsm_sources && g_fsm_sources == (1u << FAULT_CELL)) g_fsm_fault_count++;
  }
  // If cell breach is cleared, we DO NOT clear the source, it remains latched.
  // Only operator_reset clears it.

  if (relay_mismatch) {
    g_fsm_sources |= (1u << FAULT_RELAY);
  }
  if (comm_fail) {
    g_fsm_sources |= (1u << FAULT_COMMUNICATION);
  }
  if (adc_fail) {
    g_fsm_sources |= (1u << FAULT_ADC);
  }

  bool any_fault = (g_fsm_sources != 0);

  // 4. Also track transient relay_mismatch for immediate escalation
  // (relay_mismatch is live, not latched for long term)
  bool live_fault = cell_breach || relay_mismatch || comm_fail || adc_fail;

  // 5. Deterministic State Transitions
  FaultState prev = g_fsm_state;

  switch (g_fsm_state) {
    case FSTATE_NORMAL:
      if (adc_fail) {
        change_fsm_state(FSTATE_SHUTDOWN, FAULT_ADC, 0xFF, (int16_t)snap.avg_mv);
      } else if (relay_mismatch) {
        change_fsm_state(FSTATE_FAILSAFE, FAULT_RELAY, 0xFF, 0);
      } else if (live_fault) {
        FaultSource src = cell_breach ? FAULT_CELL : (comm_fail ? FAULT_COMMUNICATION : FAULT_RELAY);
        change_fsm_state(FSTATE_DEGRADED, src, snap.weakest_idx, (int16_t)snap.imbalance_mv);
      }
      break;

    case FSTATE_DEGRADED:
      if (adc_fail) {
        change_fsm_state(FSTATE_SHUTDOWN, FAULT_ADC, 0xFF, (int16_t)snap.avg_mv);
      } else if (relay_mismatch) {
        change_fsm_state(FSTATE_FAILSAFE, FAULT_RELAY, 0xFF, 0);
      } else if (!live_fault) {
        // Verification window required before returning to NORMAL
        if (now - g_fsm_state_since >= DEGRADED_VERIFY_MS) {
          // Also ensure fault sources have been cleared by explicit clear
          // For cell/ADC/Comm faults, we need them to be latched clear.
          // In this design, we allow DEGRADED -> NORMAL only if live_fault is gone and we have waited.
          // The fault sources remain latched for history, but we can recover.
          change_fsm_state(FSTATE_NORMAL, FAULT_CELL, 0xFF, 0);
        }
      }
      break;

    case FSTATE_FAILSAFE:
      g_fsm_relay_override = true;
      if (adc_fail) {
        change_fsm_state(FSTATE_SHUTDOWN, FAULT_ADC, 0xFF, 0);
      } else if (now - g_fsm_state_since >= FAILSAFE_VERIFY_MS) {
        // Proper verification process: check stability over the verify window.
        // We already waited FAILSAFE_VERIFY_MS, and we need relay_mismatch and adc_fail clear.
        if (!relay_mismatch && !adc_fail) {
          g_fsm_relay_override = false;
          change_fsm_state(FSTATE_DEGRADED, FAULT_RELAY, 0xFF, 0);
        }
      }
      break;

    case FSTATE_SHUTDOWN:
      g_fsm_relay_override = true;
      break;

    default:
      change_fsm_state(FSTATE_NORMAL, FAULT_CELL, 0xFF, 0);
      break;
  }

  return (g_fsm_state != prev);
}