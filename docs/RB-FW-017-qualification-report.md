# RB-FW-017 — Cooperative valve architecture qualification

Date: 2026-12-31
Branch: `rabalder/dev`
Architecture: ARC-FW-017
Implementation source commit: `c65f9edccc1199af8950acd054d0660f352289e8`
RB-FW-016 qualified source baseline: `d9e4d00a6afacf626f25dfcc8a9b1d39eca39d2c`
Latest previous CI commit: `427776c7959ac325003bbc575bce58e2da595b39`

## Executive summary

**Final disposition: GO for development and offline qualification; NO-GO for
firmware installation.** RB-FW-017 replaces synchronous valve movement with a
cooperative, main-loop-owned action queue and preserves the existing 800 ms
physical movement window. Serial RX, temperature, safety and status processing
continue during movement.

Measured qualification results against RB-FW-016:

| Measurement | RB-FW-016 baseline | RB-FW-017 result | Target |
|---|---:|---:|---:|
| Simulated ACK latency | 3,195 ms | 6 ms | Below 1,500 ms; engineering target below 500 ms |
| UART bytes dropped | 111 | 0 | 0 |
| Simulated telemetry gap | 4,200 ms | 1,011 ms maximum in real-valve qualification | Target below 1,500 ms |
| Historical recipe replay | 51/51 | 51/51 | 51/51 |
| Duplicate P103 stress | PASS | PASS with 100 duplicate P103 frames across 20/31-step sequences | PASS |
| Physical valve timing | Existing | 800 ms unchanged | Unchanged |
| Safety interlocks | Retained | Retained | Retained |

The result does not authorize flashing or physical operation. The RB-FW-016
check-byte integrity gate remains unresolved and no new checksum algorithm was
invented. No actual Qt frontend execution or physical hardware qualification
was performed.

## Baseline verification

The differences from `d9e4d00a6afacf626f25dfcc8a9b1d39eca39d2c` to
`427776c7959ac325003bbc575bce58e2da595b39` comprised documentation and
RB-FW-016 report updates only: no firmware or test source changed. The
historical evidence package was already SHA-256 verified outside the Git
worktree.

`c65f9edccc1199af8950acd054d0660f352289e8` introduces the actual RB-FW-017
firmware, test and architecture changes.

## Architecture

ARC-FW-017 defines three distinct states for each valve:

1. requested target angle;
2. movement in progress;
3. cached commanded movement completed.

The cache is not physical position feedback. A low-current sample can invalidate
the cache and latch the existing valve fault protection.

`setValve()` validates and queues at most ten one-valve actions. Repeated
identical requests are coalesced. Conflicting requests replace neither safety
state nor the queued sequence arbitrarily: each queued target remains ordered.
`Valve_Process()` runs once per main loop, starts one movement and advances it
through 650 ms of sampling and 150 ms settling. The existing PWM, 800 ms total
window and low-current threshold remain unchanged.

Recipe activation stores the pump, heater and inlet requests while valve work is
busy. The route is applied only after `Valve_Movement_Busy()` returns false.
Autonomous sparge and fill transitions also wait for their queued valves before
starting pumps. Pump-out sequences stop the pump before pinch/reroute commands.

Stop, reset and valve/thermal fault paths cancel or queue close operations
through `Valve_Cancel()` and existing fault latches.

## Blocking-operation review

The valve driver was the only changed blocking operation. Existing pressure/I2C
and initialization delays remain outside this architectural scope. The implementation
removes the `650 ms + 150 ms` valve blocking loop and preserves its elapsed-time
contract. Serial receive and Brewie status remain main-loop operations.

## Qualification results

### Serial and communication

The dedicated serial suite passes 15 of 16 case names; the check-byte case remains
an explicit BLOCKER. In the finite-ring qualification:

- ACK latency: 6 ms.
- Three queued retry frames: 0 UART bytes dropped.
- 63 usable RX bytes, 63-byte/126-byte tested frames, no loss.
- 1,011 ms maximum status gap in the real-valve replay.

The 100 duplicate P103/P204 stress from the 20/31-step evidence replay passed.
The actual 4.1.0 executable and ten logs remain evidence-only and are not
executed or modified. No real UART capture or Qt event loop is claimed.

### Recipe and brewing

- 51 historical recipe steps: PASS host replay.
- 100 synthetic duplicate P103 frames: PASS with the two primary sequences.
- Complete synthetic brew: PASS.
- 109 RB1 records on the real-valve synthetic full cycle: no sequence gaps or drops.
- Timed/manual sparge-to-boiling states 3, 5 and 7: PASS.
- Pump-out terminal and successor states: PASS.
- Heater, valve, pause/continue, stop, retry and reset paths: PASS.

The real-pump and real-valve variants each cover the state and fixture combinations
they can represent faithfully. State-5 and state-7 flow-fault and zero-tach
ambiguities remain documented synthetic fixtures rather than physical measurements.

### Native build

Two independent clean builds used the pinned native Windows environment:

| Measurement | Result |
|---|---|
| Arduino CLI | 1.2.2 |
| AVR core | 1.8.6 |
| AVR GCC | 7.3.0-atmel3.6.1-arduino7 |
| OneWire | 2.3.8 |
| DallasTemperature | 3.9.0 |
| FQBN | `arduino:avr:mega:cpu=atmega2560` |
| Header | `B20Plus.h` |
| Flash | 46,236 / 253,952 bytes (18.21%) |
| Global SRAM | 2,434 / 8,192 bytes (29.71%) |
| Remaining global/static accounting | 5,758 bytes |
| Local HEX SHA-256 | `448addd103e5b6b08aea7eda9f836c22b5d311b114dae3bac35c09411b647398` |
| Independent clean build match | PASS |
| Intel HEX integrity | PASS |

Both local build hashes matched the downloaded GitHub Actions artifact for
commit `c65f9edccc1199af8950acd054d0660f352289e8`.

GitHub Actions runs:

- [Offline regression](https://github.com/la8pvtangen/ReBrewie/actions/runs/52865700817)
- [B20+ DEV qualification](https://github.com/la8pvtangen/ReBrewie/actions/runs/52865700698)

## Test inventory

Every existing native Python test passed. ASan/UBSan passed for:

- full synthetic brew;
- real-pump simulation;
- real-valve simulation;
- dedicated serial communication qualification.

The complete suite includes 51 historical recipe replay and 100 synthetic
duplicate P103 frames. Test evidence is stored in the existing ignored
`.dev/native/test-results/` and `.dev/serial-qualification/` directories.

## Remaining risks

- The 4.1.0 check-byte table algorithm remains unresolved; corrupted frames are
  not rejected.
- Host timing and UART models are not physical AVR/UART measurements.
- The stack high-water mark was not instrumented; static SRAM remains 5,758 bytes
  unallocated by section accounting, but runtime interrupt/stack margin is unknown.
- Servo position, fluid routing, pump tach calibration and heater output remain
  unverified on physical hardware.
- Actual frontend execution and reconnect behavior remain unqualified.
- No firmware package or rollback firmware was created.

## Release recommendation

**GO — continued development and offline qualification.**

**NO-GO — firmware installation or physical operation.** The RB-FW-017 timing
and finite-UART gates pass in host/simulator evidence, but the unresolved
check-byte gate and required physical verification block installation.

No physical Brewie was modified, no firmware was flashed and no physical
hardware was requested.
