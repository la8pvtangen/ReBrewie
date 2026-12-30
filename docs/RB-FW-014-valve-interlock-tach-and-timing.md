# RB-FW-014 — Qualified valve fault interlock, tachometer sampling, timing evidence

Status: DEV only; offline host tests passed; not approved for flashing.
Baseline RB-FW-013: 73d21c01c48ec565998c5fadb03be626f339ab1a.
No change to the physical .5 or .7, no added hardware, no frontend changes.

## Scope and design decisions

A low-current valve fault already qualified by the original ADC <30 rule
now latches immediately after servo power is deasserted. The callback
orders both pump DAC commands to zero, directly calls both heater drivers'
turnOff methods, closes both water inlet commands, cancels the recipe,
sparge and fill state, and blocks ordinary Start, Continue, manual actuator
and new-step requests. The existing E200–E209 status field is retained and
independently queued even with notifications disabled/full. The latch is
not cleared by a software Stop or Reset; it is RAM-resident, not persisted
across a full MCU power loss. Explicit shutdown remains available.
A qualified fault is not an instruction to automatically acknowledge or
resume, and this work neither modifies nor hides E007.

Faulted valve cache is invalidated (unknown value 255); no angle sensor
exists in this driver. Invalid valve index/angle are rejected and latched;
an invalid index has no valid E20x ordinal and is recorded in diagnostics
instead of fabricating a UI code. The intermediate-current behavior (ADC
30–89) is unchanged; it can cache a commanded angle without measured
movement. Qualification still occurs at the existing end of a blocking
move, not at motion start. The stop orders are commands, not measured
physical pump, valve or heater states.

Removed redundant preliminary 40-DAC commands before step route setup;
final recipe speeds remain unchanged. Secondary-mode-4 water inlet starts
after route setup rather than before valve commands finish. These are
intentional conservative ordering decisions. No routing redesign, current
threshold change, timer change or protocol change.

Widened ISR tach sample counters from 8 to 16 bits, atomic AVR
snapshot/clear; zero-elapsed samples retain pulses. Existing cumulative
flow counter and rate calibration are unchanged. This corrects the
demonstrated sample-wrap mechanism, not proof of actual water volume.

## Local verification

Host sanitizer tests compile actual Pump.cpp and Valves.cpp together with
extracted production scheduler and protocol functions. Direct heater
helper/entry guards separately tested against mock Heater drivers. All
previous standalone, scheduler, diagnostic, protocol, pump, real-pump and
real-valve suites passed. No MCU connected. Synthetic valve current,
GPIO, clock, UART queue, temperatures and tach counts; no physical
hydraulic, current/thermal protection, SSR or frontend validation.

| Scenario | Offline result |
|---|---|
| Full synthetic brew, six timed/manual sparge handoffs | Pass; 104 diagnostic records, no loss |
| User history 20 + 31 steps | Both replayed successfully |
| Low-current fault at initial route, notification disabled or full | E209 emitted; zero nonzero DAC writes after latch; start/continue blocked |
| Fault during manual operation, sparge both directions, pump-out both sides, fill | Outputs commanded off, E20x retained, no automatic restart |
| Invalid angle/index | Rejected and latched |
| Heater helper | Both direct off calls and cooling inlet low; preserves qualified thermal flags |
| Standalone delayed 500 pulses over 4 s | All 500 sampled (125/s), zero elapsed preserves input |

| Mode | RB-FW-013 tach wraps | RB-FW-014 tach wraps | RB-FW-014 max status gap |
|---|---:|---:|---:|
| Synthetic full | 1 | 0 | 3400 ms |
| Recorded 20 steps | 3 | 0 | 5000 ms |
| Recorded 31 steps | 1 | 0 | 5800 ms |

The timings are from replay, not from field log measurements.
The 31-step replay changed from 11 to 8 changed-valve requests during
active pump drive; other active moves remain (including unrelated hop or
cooling valves). Physical routing cannot be inferred solely from them.

## Diagnostic additions

RB1 identity revision 14. Event 24 VALVE_FAULT: valve ordinal, existing
error count, averaged raw ADC current (65535 sentinel for invalid command),
angle evidence (requested angle in rev 14, cached angle in rev 13).
Event 25 VALVE_TRIP: latch mask, valve ordinal. Event 26 VALVE_BLOCK:
latch mask, blocked command number. Existing front-end E20x field stays.
Message delivery is not proof of UI acknowledgement or display.
Diagnostic queue can still drop records under sufficiently heavy load.

## Remaining timing blocker

A queued synthetic P125 arrived 10 ms into the first actual blocking
valve movement during a four-valve step setup; MCU ACK was observed
3225 ms after injection versus the 1500 ms UI ACK timer identified in
RB-FW-009. The host mock buffers the whole incoming frame; real UART FIFO
capacity, timeout/retry behavior, and Qt event processing are unverified.
The short-step precedent also remains: a 1 s step still reported 1 s
remaining after 3200 ms of blocking route setup. Do not silently change
recipe time accounting: active process time vs wall time requires a
separate protocol/ownership review. The next offline task should
characterize timeout/retry and idempotence; physical test approval remains
blocked by uncertain valve position/hydraulic routing, timing and
hardware fault qualification. .7's known successful frontend 4.1.0 /
MCU 4.0.1 combination remains untouched.
