// safety_relay.h - Task 2: Non-Blocking Protection Relay and Safety System
//
// A fully non-blocking, state-machine based protection relay. No delay()
// anywhere — all timing is millisecond-based (millis() elapsed checks).
//
// Features (per assignment):
//   - Hysteresis + debounce on the protect/release decision (anti-chatter).
//   - Sensor anomaly detection:
//       * Frozen readings  (stuck value for too long)
//       * Unrealistic jumps (single-sample spike beyond a rate-of-change limit)
//       * Out-of-range readings (below min / above max plausible mV)
//   - Distinguishes genuine rapid load changes from sensor noise via a
//     sliding-window statistical test (mean + robust spread).
//   - Timed recovery sequence after a fault clears (staged cooldown).
//   - Every state transition is logged to the event ring buffer.
//   - Stays stable under continuous fault injection (no reset, no missed
//     transitions) because the state machine is total: every state has a
//     defined action for every input.
#pragma once
#include <Arduino.h>
#include "bms_engine.h"

// ---- Compile-time configuration -------------------------------------------
#ifndef PROTECT_RELAY_PIN
#define PROTECT_RELAY_PIN 25          // relay coil driver (high = energized = circuit OPEN/protected)
#endif

// Hysteresis band around the imbalance threshold. Relay only protects when
// imbalance has crossed (threshold + PROTECT_HYSTERESIS_MV) and stays latched
// until it drops below (threshold - RELEASE_HYSTERESIS_MV).
#define PROTECT_HYSTERESIS_MV   30
#define RELEASE_HYSTERESIS_MV   30

// Debounce: the protect condition must persist this many consecutive
// analysis ticks before the relay actually energizes; the release condition
// must persist this many ticks before de-energizing. Prevents single-sample
// chatter near the boundary.
#define PROTECT_DEBOUNCE_TICKS  3
#define RELEASE_DEBOUNCE_TICKS  5

// Anomaly detection windows (in analysis ticks; 1 tick = BMS_SAMPLE_INTERVAL_MS = 100 ms).
#define FROZEN_WINDOW_TICKS     15     // same value 15x in a row (1.5 s) => frozen
#define JUMP_WINDOW_TICKS       8      // window for jump / rate-of-change test
#define JUMP_LIMIT_MV           300    // single-tick move beyond this = candidate spike
#define GENUINE_SLEW_MV         60     // sustained move >= this per tick across the
                                       // whole window = genuine load change (not noise)

// Recovery sequence durations (ms) after a fault clears.
#define RECOVERY_COOLDOWN_MS    2000   // relay stays energized this long after clear
#define RECOVERY_OBSERVE_MS     3000   // then a supervised "observe" window before NORMAL

// Event log
#define EVENT_LOG_SIZE          32     // ring buffer capacity

// ---- Event log entry -------------------------------------------------------
enum EventCode : uint8_t {
  EVT_NONE = 0,
  // relay state transitions
  EVT_RELAY_PROTECTED,      // relay energized (circuit opened)
  EVT_RELAY_RELEASED,       // relay de-energized back to normal
  // protection reasons
  EVT_PROTECT_IMBALANCE,
  // anomaly detections
  EVT_ANOMALY_FROZEN,       // one cell stuck
  EVT_ANOMALY_JUMP,         // unrealistic single-sample spike
  EVT_ANOMALY_OUT_OF_RANGE, // reading outside plausible window
  EVT_ANOMALY_GENUINE_LOAD, // detected as a genuine (accepted) rapid change
  // recovery
  EVT_RECOVERY_START,
  EVT_RECOVERY_DONE,
  // fault injection test helpers
  EVT_TEST_FAULT_INJECT,
  EVT_TEST_FAULT_CLEAR
};

struct EventEntry {
  uint32_t timestamp_ms;
  EventCode code;
  uint8_t  cell_idx;       // affected cell (255 = n/a / pack-wide)
  int16_t  detail;         // context value (mV delta, tick count, etc.)
};

// ---- Relay state machine states -------------------------------------------
enum RelayState : uint8_t {
  RELAY_NORMAL = 0,        // healthy, relay de-energized, pack in service
  RELAY_DEBOUNCE_ON,       // protect condition present, counting to latching
  RELAY_PROTECTED,         // relay energized; latched until fault clears
  RELAY_COOLDOWN,          // fault cleared; timed cooldown, relay still on
  RELAY_OBSERVE            // supervised window before returning to NORMAL
};

const char* relayStateName(RelayState s);
const char* eventName(EventCode c);

// ---- Public interface ------------------------------------------------------
void safety_init();

// Call every loop() iteration (non-blocking). Feeds on the latest
// bms_engine snapshot. Returns true if the relay state changed this call.
bool safety_update();

// Read-only view of the current relay state + counters.
struct RelayStatus {
  RelayState state;
  bool       relay_energized;      // actual coil drive level
  uint32_t   state_since_ms;       // time entered current state
  uint8_t    protect_debounce;     // current on-debounce count
  uint8_t    release_debounce;     // current release-debounce count
  uint8_t    active_faults;        // number of distinct anomalies latched
  uint8_t    frozen_cells;         // bitmask of cells currently flagged frozen
  uint32_t   transitions;          // total relay on/off transitions (chatter metric)
  uint32_t   events;               // total events logged
};
const RelayStatus& safety_get_status();

// Event ring buffer access (newest index first).
uint8_t  event_log_count();                       // entries currently stored
const EventEntry* event_log_at(uint8_t idx);      // idx 0 = oldest .. count-1 = newest

// ---- Test hooks (used by the fault-injection harness, not by production) ---
// Force a specific anomaly for `ticks` samples regardless of real input.
// kind: 0 = none, 1 = frozen, 2 = jump/spike, 3 = out_of_range, 4 = genuine slew
void safety_inject_fault(uint8_t cell_idx, uint8_t kind, uint16_t ticks);
void safety_clear_injected_faults();
void safety_reset_counters();
