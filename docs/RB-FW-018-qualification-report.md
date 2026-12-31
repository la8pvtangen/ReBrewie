# RB-FW-018 — Valve transaction lifecycle and actuator interlock qualification

Date: 2026-12-31
Branch: `rabalder/dev`
Baseline implementation: `c65f9edccc1199af8950acd054d0660f352289e8`
RB-FW-018 implementation: `1b50040cfa6bd57388869eec69f1cae1784b5784`

## Executive summary

**Continued development: GO.**
**Offline frontend integration: CONDITIONAL GO.**
**Physical installation: NO-GO.**

RB-FW-018 preserves the RB-FW-017 cooperative valve state machine and adds:

- explicit route identity and epoch;
- stale-route invalidation;
- Pause/thermal/P204/P127 cancellation;
- pump, heater and inlet activation guards;
- latest-target valve queue coalescing;
- bounded route/queue/movement diagnostics;
- a six-defect independent host regression mode.

The complete native suite passed. The real-valve ASan/UBSan suite passed and
reported the six RB-FW-018 defect assertions. The 51 historical recipe steps,
100 duplicate P103/P204 stress, 63-byte/126-byte finite UART cases and 800 ms
physical valve movement contract remain covered as offline evidence.

## Baseline and measured regressions

| ID | Scenario | RB-FW-017 baseline | RB-FW-018 result |
|---|---|---|---|
| DEF-001 | Pause during pending route | Pump 120, boil target 100°C and inlet reactivated | PASS — route and outputs cancelled |
| DEF-002 | Thermal fault during pending route | Same actuator reactivation | PASS — thermal latch inhibits and cancels |
| DEF-003 | P204 during pending route | Previous recipe pump activated | PASS — previous route cancelled |
| DEF-004 | P127 during pending route | Pending recipe restarted boil pump | PASS — P127 invalidates route |
| DEF-005 | Valve queue pressure | Ten-action queue silently cancelled/replaced | PASS — latest-target coalescing/no silent discard |
| DEF-006 | OPEN→CLOSE→OPEN | Cached position remained CLOSED | PASS — final cached position remains OPEN |

The defect suite uses the production valve queue and extracted firmware lifecycle
functions with synthetic actuators and clock. It is host evidence, not physical
hardware evidence.

## Qualification measurements

| Measurement | RB-FW-017 | RB-FW-018 |
|---|---:|---:|
| Simulated ACK latency | 6 ms | 1 ms in the queued-retry fixture |
| UART bytes dropped | 0 | 0 |
| Maximum status gap | 1,011 ms | 1,014 ms |
| Historical recipe replay | 51/51 | 51/51 |
| Duplicate P103/P204 stress | PASS | PASS |
| Valve movement window | 800 ms | 800 ms unchanged |
| Independent six-defect suite | Not present | PASS |

## Build

Two independent clean native Windows builds passed:

- Flash: 47,186 / 253,952 bytes (18.55%)
- Global SRAM: 3,207 / 8,192 bytes (39.15%)
- Static/accounted remaining: 4,985 bytes
- HEX SHA-256:
  `05b27f229490655ddec9abd352366bdeb905d82732270258049707a1cec7061d`
- Two local outputs matched.
- Intel HEX record lengths, checksums and EOF passed.

GitHub Actions implementation run:

- [Offline regression](https://github.com/la8pvtangen/ReBrewie/actions/runs/52872336225)
- [B20+ DEV qualification](https://github.com/la8pvtangen/ReBrewie/actions/runs/52872336371)

## Tests

Complete native suite:

- diagnostics
- frontend protocol replay
- pump driver
- recipe preservation
- resume
- serial communication
- sparge
- transition
- valve/heater interlock
- mock full brew
- real-pump full brew with ASan/UBSan
- real-valve full brew with ASan/UBSan
- six RB-FW-018 defect scenarios

The diagnostic queue was raised to a fixed 64-record bounded FIFO. It remains
non-heap, status-gated and best-effort.

## Remaining limitations

- The 4.1.0 frontend check-byte algorithm remains unverified.
- UART and timing measurements are host/simulator results.
- Physical valve position, fluid routing and pump/heater output remain unverified.
- Runtime stack high-water was not measured.
- No original frontend executable was executed during these RB-FW-018 changes.
- No firmware package or rollback firmware was created.

## Formal recommendations

- **Continued development:** GO.
- **Offline frontend integration:** CONDITIONAL GO, pending actual Qt/raw-UART
  execution and check-byte evidence.
- **Physical installation:** NO-GO.

No physical Brewie was accessed or modified and no firmware was flashed.
