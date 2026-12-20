// fault_state_machine.h - Task 4: Fault State Machine with Structured Recovery
//
// A deterministic, total state machine with four operating states:
//   NORMAL  -> DEGRADED -> FAILSAFE -> SHUTDOWN
//
// Every transition is logged to a structured ring buffer with a timestamp,
// previous state, new state, and the fault source/id that caused it. The
// state machine is total (every state defines an action for every input) so
// continuous fault injection can never deadlock it or skip a transition.
//
// Faults are *isolated by source* and the source is retained for the lifetime
// of the fault so downstream consumers (dashboard, LCD, report) always know
// what broke, not just that something broke.
//
// This module is intentionally decoupled from the relay hardware: it consumes
// the BMS snapshot and the relay status, and it *commands* the relay through
// a small set of callbacks so the same state machine can drive a real coil,
// a simulated one, or a test double.
#pragma once
#include <Arduino.h>
#include "bms_engine.h"
#include "safety_relay.h"

// ---- Compile-time configuration -------------------------------------------
#ifndef FSM_TICK_MS
#define FSM_TICK_MS              100     // how often fsm_update() is expected to run
#endif

// Fault-source isolation: one bit per source so multiple simultaneous faults
// can be tracked independently.
enum FaultSource : uint8_t {
  FAULT_CELL         = 0,   // a battery cell / imbalance / anomaly
  FAULT_RELAY,               // relay coil mismatch or failed trip
  FAULT_COMMUNICATION,       // telemetry link down / stale snapshot
  FAULT_ADC                  // ADC subsystem (frozen bus, implausible all-cells)
};

// ---- Operating states ------------------------------------------------------
enum FaultState : uint8_t {
  FSTATE_NORMAL    = 0,
  FSTATE_DEGRADED,
  FSTATE_FAILSAFE,
  FSTATE_SHUTDOWN
};

const char* faultStateName(FaultState s);
const char* faultSourceName(FaultSource s);

// ---- Structured transition log ---------------------------------------------
// Every state transition records: when, where we came from, where we went,
// which source triggered it, and a detail value (cell index, mV delta, etc.).
#define FSM_LOG_SIZE            32      // ring buffer capacity

struct FaultTransition {
  uint32_t   timestamp_ms;
  FaultState prev_state;
  FaultState new_state;
  FaultSource source;
  uint8_t    fault_id;               // cell index for FAULT_CELL, 0 otherwise
  int16_t    detail;                 // context: mV, tick count, etc.
};

// ---- Transition table ------------------------------------------------------
// Implemented inside fsm_update() as an explicit switch; the table below is
// the canonical allowed transition list, documented for the report.
//
//   NORMAL    -> DEGRADED   : first fault detected (any source)
//   NORMAL    -> FAILSAFE   : relay commanded ON but coil readback says OFF
//   NORMAL    -> SHUTDOWN   : unrecoverable ADC failure
//   DEGRADED  -> NORMAL     : all faults cleared AND verification window passed
//   DEGRADED  -> FAILSAFE   : fault escalates (2nd cell fault, relay mismatch)
//   DEGRADED  -> SHUTDOWN   : critical escalation
//   FAILSAFE  -> DEGRADED   : verification passed (re-read ADC, stable, plausible)
//   FAILSAFE  -> SHUTDOWN   : verification failed or timed out
//   SHUTDOWN  -> NORMAL     : explicit operator reset, only from SHUTDOWN
//   SHUTDOWN  -> DEGRADED   : (reserved) operator reset with acknowledged fault

// ---- Public interface ------------------------------------------------------
void fsm_init();

// Call every loop() iteration (non-blocking). Drives the state machine from
// the latest BMS snapshot + relay status. Returns true if the state changed.
bool fsm_update();

// Read-only view of the current state + latched fault bookkeeping.
struct FsmStatus {
  FaultState state;
  uint32_t   state_since_ms;
  uint8_t    active_sources;     // bitmask of currently-latched fault sources
  uint8_t    fault_count;        // total distinct faults ever latched (lifetime)
  uint8_t    cell_faults;        // bitmask of cells currently flagged
  uint32_t   transitions;        // total state transitions (churn metric)
  uint32_t   events;             // total transitions logged
  bool       relay_override;     // true when FSM has forced the relay ON
};
const FsmStatus& fsm_get_status();

// ---- Fault injection / external setters (used by Tasks 5/6 and tests) ------
// Mark a communication link down/up. The telemetry module (Task 5) calls these
// when Wi-Fi or Blynk connectivity changes so the state machine reflects the
// real link health.
void fsm_set_comm_down(bool down, uint8_t detail = 0);
void fsm_set_adc_fault(bool on, uint8_t detail = 0);

// Operator reset: clears SHUTDOWN back to NORMAL. Refused unless the FSM is
// actually in SHUTDOWN (so a stray call cannot silently clear a real fault).
bool fsm_operator_reset();

// ---- Transition log access -------------------------------------------------
uint8_t  fsm_log_count();                       // entries currently stored
const FaultTransition* fsm_log_at(uint8_t idx); // idx 0 = oldest .. count-1 = newest

// ---- Diagnostic helpers (no hardware) --------------------------------------
// Returns the mV the FSM should act on for a cell: real sample, or the value
// the fault injector is currently forcing (test harness only).
uint16_t fsm_effective_mv(uint8_t i, uint16_t raw_mv);