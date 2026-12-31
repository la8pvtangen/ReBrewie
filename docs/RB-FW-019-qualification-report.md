# RB-FW-019 – independent firmware correction and qualification report

Date: 2026-12-31 (Europe/Berlin)
Repository: la8pvtangen/ReBrewie
Qualification branch: rabalder/fw019-qualification
Starting commit: `84c152f3a9a71a43febe4920081ed603edc35190`
Lifecycle correction commit: `476dfa60dad55ca0b5d25886a3d60ec780ee274c`
Qualified source commit: `b062bf22e2a5ef458288977570c0126d6ab366b2`

## 1. Decision

- **PASS:** defined offline host regression, independent actuator lifecycle probes, historical recipe replay and checksum reconstruction/corruption tests.
- **PASS:** two clean, independent AVR builds on GitHub; byte-identical HEX and Intel HEX integrity.
- **GO:** continue offline integration from the qualified source commit.
- **CONDITIONAL / NOT EXECUTED:** original ARM/Qt 4.1.0 frontend with a virtual MCU and actual raw UART capture. The supplied executable was statically inspected; it was not run. No ARM emulator or compatible ARM Qt runtime was installed in the selected execution environment.
- **NO-GO:** physical installation or unattended operation. No test HEX package is released under the requirement that all offline release gates, including original-frontend integration, pass first. No physical Brewie was accessed, flashed, or deployed to. The development branch was not merged.

The previously unresolved CRC-algorithm gate is no longer an unknown: the exact frontend table symbol and instructions plus logged frame checks establish CRC-8/MAXIM-DOW. Actual high-bit bytes in lossy historical logging remain unobserved, but the original executable appends the calculated byte directly to the outgoing byte array.

## 2. Work packages

| WP | Work performed | Result / limits |
|---|---|---|
| 1 — Actuator lifecycle review | Reviewed route begin/activate/cancel, status inlet control, automatic and manual ownership, pause, stop, reset, shutdown and pump driver restart. Reproduced 25 failing cases out of 36 initial independent probes on the starting branch. | Corrected and retested the reproduced RB-FW-019 defects. Legacy safety paths outside the transaction changes remain noted below. |
| 2 — Valve scheduler | Production valve driver, all ten commanded positions, conflicting queued angles, completion-boundary race, invalid indices/setpoints, qualified low-current latch, and idle fault diagnostics. | PASS, modelled servo current/command cache; not physical position feedback. One valve moves at a time; no parallel servo movement introduced. |
| 3 — Actuator ownership | Actual P103 recipe path, manual liquid-route change and pump stop, manual start during pending route, buffered successor, explicit Continue and Next, cooling activation after route. | PASS. Manual interruption holds automatic successor acceptance until explicit Start/Continue/Next. A direct output-start command conflicting with a recipe or a busy route is not executed. |
| 4 — Fault injection | Qualified E007 driver flag injected at four movement offsets, low-current valve fault, fault during power-off, and combined E007/E008 flags during both sparge transfer directions. Original heater stop helper also exercised separately. | PASS for scheduler fault handling, shutdown and notifications. Heater temperature qualification itself is not physically simulated; existing physical thresholds unchanged. |
| 5 — Brewing transitions | Full synthetic fill/mash/sparge/boil/cool/drain cycle, passive natural sparge flow in both directions, fill closure/settle, timed/manual transitions and 51 recorded P103 steps. | PASS. 31 + 20 historical steps and 61 + 39 duplicate P103/P204 frames replayed locally; raw private logs not pushed. |
| 6 — Communication | Exact frontend CRC table, static instruction evidence, 530 historical frame comparisons, independent sender oracle, 16 serial qualification cases, finite UART simulation, ID/retry and status/short-write cases. | PASS for offline parser/CRC and replay; real original frontend execution and raw bidirectional UART capture remain unperformed. |
| 7 — Regression integrity | Retained prior suites; added fresh-process passive independent probe mode using actual P103, production Pump.cpp and Valves.cpp, direct fault flags rather than manually writing thermal latch, sustained checks for 10 seconds, and actual power-off function. | PASS 48/48 independent scenarios in GitHub. Legacy fixture limitations disclosed below. |
| 8 — Build and release verification | 13 host regression steps on GitHub, ASan/UBSan, pinned Arduino CLI/core/libs, two clean builds, byte comparison and HEX record validation; inspected job logs and commit association. | PASS build/defined regressions; no physical release or HEX artifact published. |

## 3. Findings and corrections

| Finding | Starting branch evidence | Delivered correction |
|---|---|---|
| DEF-001 pause / DEF-002 thermal during route | Independent real P103 at offsets 0, 100, 650, 790 ms: all pass already. | Retained and strengthened checks: 10 s without nonzero DAC write, E007 report and persistent thermal latch. |
| DEF-003 Next / DEF-004 pump-stop / DEF-007 manual-close | 12/12 starting tests failed sustained checks: old secondary-4 step opened inlet again during status processing. | Inlet maintenance requires powered, active, nonpending, nonpaused, nonheld, fault-free recipe. Cancel clears pumps, thermal/cooling requests and inlets. |
| Inlet starts before a route completes | 4/4 failed while waiting for valves. | Gate the status-driven inlet write on completed active route. |
| Manual pump start cancels pending route and starts against unknown routing | 4/4 failed immediately with nonzero DAC; route cancellation alone was insufficient. | Reject conflicting start and invalidate automatic route. Hold automatic successor acceptance until explicit operator transition. |
| Active manual close / stop / buffered successor | Three independent starting cases failed, including an unintended successor activation. | Stop dependent outputs before conflicting liquid-route changes; hold successor; test explicit Continue and Next restoration. |
| Reset closure queue discarded | Starting test failed to reach all ten closed command positions. | Reset first; then enqueue closure; no subsequent reset cancelling the closure. |
| Fault-idle repeated cancel | Starting test showed the epoch repeatedly advancing while valve fault stayed latched. | Only cancel a still-busy queue on valve fault; keep fault latched. |
| Queue completion boundary | Source audit found a completed target could bypass a conflicting queued target. | Resolve the queue before cache equality shortcut. Assert final latest target for all ten valves and completion boundary. |
| Prior output during replacement / cooling setup | Source audit found REPLACE exempt from stopping outputs and SetCooling selected prior to route completion. | Turn off outputs at replacement; apply heating/cooling targets only at activation. |
| Fill case 7 advanced state before closure; case 9 could skip inlet-off | Source audit; new real-valve fill-closure probe. | Explicit state 15 waits for queued closure, then starts settle timer; case 9 transitions once to inlet off. |
| Shutdown queued valve positions but switched power off immediately | Source audit; actual shutdown routine newly included in host test. | Keep servo rail while shutdown movements finish, close down on completion or latch; ignore new output commands during shutdown. |
| Pump-out retry independent of valve busy | Source audit; original real-pump and real-valve pump-out regressions retained. | Require queued valve movement to finish before retrying pump-out. |
| Sparge recirculation could still be active before new route | Source audit and passive independent natural-flow test. | Stop existing pumps before initiating the next mash-to-boil valve route. |
| Historical recipe mode diagnostic logged stale index/raw rather than effective requests | Replayed 31-step history initially failed at first recipe index. | Emit PUMP_MODE against current accepted recipe and effective actuator requests. Both histories now pass. |
| Unknown UART payload check byte; previously corrupt frames accepted | Old explicit BLOCKER and binary/log evidence. | Verify known CRC algorithm before field parsing, ACK or command execution. All 255 invalid check bytes for valid P127 rejected; intact retry executes. |

The initial 25/36 failures count test instances, not distinct bugs. Thirty-six starting probes comprised seven scenarios at four movement offsets plus eight single scenarios. Not every later additional issue was reproduced on the starting commit; source-audit findings are separated from measured baseline failures above.

## 4. Evidence and measurements

GitHub final source revision: `b062bf22e2a5ef458288977570c0126d6ab366b2`.

- [Offline regression run 52933590400](https://github.com/la8pvtangen/ReBrewie/actions/runs/52933590400): success, job 163882134175. All thirteen regression commands succeeded, including 48 independent scenarios and 16 serial cases. Job log reviewed: no failed assertions or ASan/UBSan errors.
- [Clean AVR build run 52933590379](https://github.com/la8pvtangen/ReBrewie/actions/runs/52933590379): success, job 163882134178. Both builds passed.
- Earlier lifecycle-only [regression run 52932721601](https://github.com/la8pvtangen/ReBrewie/actions/runs/52932721601) and [build run 52932721655](https://github.com/la8pvtangen/ReBrewie/actions/runs/52932721655): success, source commit 476dfa60. The serial check-byte case was still an explicit blocker at that earlier revision; the final CRC-enabled revision supersedes it.

| Metric | RB-FW-018 reported | RB-FW-019 measured |
|---|---:|---:|
| Independent regression cases | 6 | 48/48 |
| Serial cases | Algorithm blocked | 16/16, including checksum rejection |
| Recorded recipe steps, local | 51/51 | 51/51 |
| Recorded injected duplicates, local | 100 | 100 |
| Full real-valve diagnostic trace | 275 records | 276 records, no sequence gaps or drops |
| Queued retry ACK latency | 1 ms | 1 ms, 3 ACKs / 1 Next execution |
| Full-cycle max simulator status gap | 1,014 ms | 1,095 ms |
| Valve command movement contract | 800 ms | 800 ms unchanged |
| Compile flash use | 47,186 bytes | 47,328 / 253,952 bytes (18.64%) |
| Static global RAM use | 3,207 bytes | 3,190 / 8,192 bytes (38.94%) |
| Static unallocated SRAM | 4,985 bytes | 5,002 bytes; not runtime stack measurement |

CRC evidence: 375 exact logged checks, 155 compatible lossy high-byte renderings, 0 mismatches, 79 distinct exact payloads. More detail: `RB-FW-019-crc-evidence.md` and `RB-FW-019-crc-evidence.json`. Checksum is payload-only; ID/length integrity and authentication are not provided by this legacy protocol.

## 5. Build

Both clean builds used the project's pinned Arduino CLI 1.2.2, AVR core 1.8.6, OneWire 2.3.8, DallasTemperature 3.9.0, B20Plus.h and ATmega2560 FQBN. Build ID embeds the first eight characters of the qualified commit SHA.

Identical HEX SHA-256 for both GitHub clean builds:

`f27b9954e9efaa3ae43a47e4ee17591fe208b1f4aa451ffc43713a23961fd236`

Intel HEX record lengths, checksum and EOF pass. Source builds were verified; no upload/flash commands were used. The workflow intentionally did not archive a HEX while the full integration gate remains open. This build hash is a qualification reference, not a released file.

## 6. Remaining limitations and gates

1. **Original 4.1.0 frontend execution/actual raw UART:** not performed. The ARM ELF and logs establish the checksum algorithm and provide good historical compatibility evidence, but an isolated run of the original application plus virtual MCU and capture is needed to check all live UI behaviors, including command retries, new manual hold semantics and shutdown delay. New CRC rejects any nonconforming command before ACK; unverified tools sending arbitrary check bytes will require correction.
2. **Physical outputs, servo positions, liquid flow, actual thermal qualification:** not performed or authorized. The real valve and pump code runs in a host simulation with synthetic current, tachometer, GPIO and clock. Physical valve position is not measured by the command cache. The heater model is a mock; production interlock stop helper is separately tested. No hardware temperature/current safety claim is made.
3. **Runtime AVR stack and interrupt nesting:** static SRAM is measured by build, not worst-case runtime high-water. Host sanitizers are not an AVR runtime stack proof.
4. **Legacy regression fixture:** original full-brew simulator wrapper services the valve driver during requests, and some existing sparge waiting fixtures seed pump speed and tach. The new independent mode bypasses that wrapper activity and observed both real scheduler transfer directions without injecting speed or tach state, but it does not simulate full hydraulic dynamics.
5. **Inherited safety policy:** source inspection shows some legacy nonthermal safety paths (e.g. E210, E220/E221) still condition pause on successful AddNotification, and the legacy empty-tank safety counter is incremented without a corresponding trip in this routine. These are separate inherited safety policy questions; no new thresholds or notification bypass were introduced and no proof of adequate protection is claimed. They require a separate qualification before physical use.
6. **Changed operator behavior by design:** manual stop or conflicting liquid-route change now inhibits automatic resume/next-step acceptance until an explicit operator command. Cooling/heat and pumps are turned off during replacement, and recipe timing is held during pending movement. Power-off waits on commanded valve positioning. These changes are deliberate, tested offline, but need original-UI integration review.

## 7. Conclusion

RB-FW-019's defined host and GitHub source/build qualification is complete and green. It has not been merged or deployed, and full frontend/physical release qualification remains open. The next gate is to run the original frontend isolated from hardware against the virtual MCU, capture raw UART traffic and validate operator flows, then reassess readiness. No installable test HEX is distributed before that gate.
