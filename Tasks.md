# Internship Tasks

## Task 1: Modular Battery Management Engine
*Assigned: 12/16/2026*

Design a modular Battery Management System (BMS) engine that operates on an array of battery cells using a scalable architecture where the number of cells can be changed from a single compile-time constant. The engine should continuously identify the weakest and strongest cells, calculate the voltage imbalance, and monitor whether the imbalance is increasing or decreasing over time. It must implement adaptive imbalance thresholds based on battery State of Charge (SoC) or discharge rate instead of using fixed limits. A clean interface should expose all battery information so that subsequent tasks can reuse the same analysis module without duplicating logic. The report should also explain how the design scales from 4 cells to 16 cells, considering memory usage, execution time, and data structures.

## Task 2: Non-Blocking Protection Relay and Safety System
*Assigned: 12/16/2026*

Develop a fully non-blocking safety system using timer- or state-machine-based logic instead of delay functions. The protection relay should include anti-chatter mechanisms with hysteresis and debounce timing to prevent rapid switching near threshold values. The system must detect multiple sensor anomalies such as frozen readings, unrealistic value jumps, and out-of-range measurements while distinguishing genuine rapid load changes from sensor noise using statistical or window-based techniques. After a fault is cleared, the relay should follow a timed recovery sequence before returning to normal operation, with every transition clearly logged. The system must remain stable under continuous fault injection without resets or missed state transitions.

## Task 3: Flicker-Free LCD Display Engine
*Assigned: 12/16/2026*

Create an optimized LCD rendering engine that updates only the portions of the display whose values have changed, eliminating unnecessary screen clearing and visible flickering. The display should automatically rotate among at least three information pages, such as battery status, system state, and telemetry information, using a non-blocking timer. During any critical fault, the LCD must immediately override the normal display and show a dedicated fault screen until the fault is explicitly cleared. The report should justify the selected display refresh interval based on LCD characteristics and the importance of the displayed information.

## Task 4: Fault State Machine with Structured Recovery
*Assigned: 12/16/2026*

Implement a deterministic state machine with the four operating states: `NORMAL`, `DEGRADED`, `FAILSAFE`, and `SHUTDOWN`, using an enum and a clearly defined transition table. The system should isolate faults by identifying their source, such as battery cells, relay, communication, or ADC failures, and maintain this information throughout operation. It must detect frozen ADC values, relay mismatches, and log every state transition with timestamps, previous state, new state, and fault ID in a structured format. Recovery from `FAILSAFE` should follow a verification process instead of immediately returning to normal, ensuring reliable and deadlock-free system behavior.

## Task 5: Event-Driven Telemetry and Live Blynk Dashboard
*Assigned: 12/16/2026*

Develop an event-driven telemetry system that transmits data only when meaningful events or significant parameter changes occur. When Wi-Fi or Blynk connectivity is lost, telemetry events should be stored in a fixed-size offline queue and transmitted in the correct order once the connection is restored. Wi-Fi reconnection must use a non-blocking state machine, while RSSI should be monitored to assess communication quality. The live Blynk dashboard should display real-time cell voltages, weakest and strongest cells, relay status, fault state, Wi-Fi health, and offline queue depth, allowing operators to distinguish between live and queued data. The demonstration should include successful handling of both fault injection and network outage scenarios.

## Task 6: Enterprise Blynk Analytics and Decision Dashboard
*Assigned: 12/16/2026*

Build an advanced Blynk analytics dashboard that provides historical trends, calculated risk analysis, structured fault history, and intelligent operator recommendations based on battery health. The dashboard should display time-series graphs, compute a composite risk score using factors such as imbalance trends, fault frequency, and SoC, and present human-readable maintenance suggestions generated from live system data. Severity levels should be clearly visualized using colors or icons that match the Task 4 state machine, while an executive summary should present overall battery health, uptime, fault count, and current operating state. The dashboard must accurately reflect every state transition occurring in the backend throughout the demonstration.
