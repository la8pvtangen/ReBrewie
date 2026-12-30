# RB-FW-016 — Serial communication qualification report

Date: 2026-12-30
Branch: `rabalder/dev`
Qualification source commit: `d9e4d00a6afacf626f25dfcc8a9b1d39eca39d2c`
Original upstream baseline: `eea949f6c73f2ffba4e056b86cfd1728909ca0ab`
Latest qualified functional baseline: `1b8973f7f2c4dcded133e55bab9f3a1e4628068c`

## Executive summary

**Disposition: NO-GO for offline release qualification.** The bounded parser,
recipe validation and telemetry changes compile and pass the native regression
suite, but two mandatory serial gates remain unresolved:

1. A bad or corrupted check byte is still accepted. Static analysis proves the
   4.1.0 frontend uses an 8-bit table lookup, but the exact table-independent
   implementation could not be reconstructed and verified, so no guessed
   checksum was added or enforced.
2. Synchronous valve movement prevents the main loop from servicing UART RX.
   The test's 63-byte usable AVR receive ring dropped 111 bytes during three
   retry transmissions. The MCU ACK delay in the same model was 3,195 ms,
   exceeding the approximately 1,500 ms frontend ACK timer documented in
   RB-FW-009.

The change preserves the existing valve movement duration and actuator
interlocks; it does not claim to correct those timing limitations. Neither
original 4.1.0 frontend execution nor physical behavior was tested. Do not
flash or install this DEV build. No firmware package was prepared.

## Authorization and safety boundary

Work was limited to `rabalder/dev`. No change was made to `main`; no physical
Brewie was accessed, connected, reset or flashed; no frontend executable or
additional hardware was changed or used; and no WSL repair was attempted.
Existing RB-FW-001 through RB-FW-015 source corrections and regression tests
were preserved. The environment commit `459f2ad8f08246c8235f47be2e709cac1da25430`
remains in branch history.

## WP1 — Existing RB-FW-016 review

The implementation history was inspected:

- `6e0f63e27c5551afed87383557777b6b84a7234a` bounds command echo accumulation
  and removes the command string as a format string.
- `ec9a84f02f326c91b48df49bd89951b80f8b7f9d` adds a length-bounded receiver
  and preserves the packet and ACK layout. Its return behavior was changed so
  incomplete packets do not suspend the main-loop scheduler.
- `1b8973f7f2c4dcded133e55bab9f3a1e4628068c` independently guards the recipe
  destination capacity.

The current receiver bounds the frame length to 4–116 bytes, parses at most
23 fields, reads at most 32 bytes per call and expires partial input after
100 ms without a byte. `Brewie_Step()` independently parses and validates the
complete recipe before copying any recipe state. No malformed packet is ACKed
or passed to command execution. Rejected packets leave the tested recipe and
actuator state unchanged.

## WP2 — Telemetry and notification protection

`Brewie_Status_Write()` now builds into its 255-byte output buffer with checked
`vsnprintf` appends and a `size_t` length. The legacy field order, tabs,
notification codes and six-character float fields are retained; a byte-for-byte
normal-status golden test passes. The float converter formats into a 56-byte
temporary, then writes only the six legacy characters, tab and terminator to
an 8-byte destination.

The command echo is optional and inserted only if the complete echo fits.
Under maximum fixture pressure, the complete mandatory telemetry record was
163 bytes and the 119-byte optional echo was omitted as a whole. A short status
write does not clear notifications, latched fault reports, the step request or
echo state. Critical pending thermal and valve fault bits clear only after a
complete status containing them is written.

The pinned AVR build reports 2,349 bytes of global SRAM used and 5,843 bytes
remaining out of 8,192. The status buffer is 255 bytes; the largest explicit
parser numeric token temporary is 117 bytes; float formatting uses 56 bytes
plus an 8-byte field. These are local-buffer sizes, not a measured maximum
stack high-water mark. AVR runtime stack use, including library formatting
calls and interrupt nesting, was not instrumented; this remains a qualification
limitation.

## WP3 — Protocol integrity and command validation

Existing documentation records static inspection of the user-supplied ARM
4.1.0 frontend binary. That evidence describes a command frame as `$`, an
8-bit packet identifier, an 8-bit payload length, payload, one check byte and
`*`. The firmware ACK remains `$`, `0x01`, packet identifier, `*`, CR, LF.
The same documentation reports that retries reuse the packet ID and payload
and that reconnect occurs after repeated ACK timeouts. This was source/binary
inspection evidence, not execution of the frontend or raw UART capture.

The exact check-byte calculation remains **unverified**. Static disassembly of
the supplied 4.1.0 ARM executable identifies an 8-bit table lookup used by
`SerialParser::sendData()`: the payload is converted to UTF-8, each low byte
indexes a table after XOR-ing the accumulated state, and the result is appended
as the check byte before `*`. The source and binary evidence identify the
algorithm family, but do not provide enough provenance to reconstruct or verify
the table independently for a firmware-side implementation. Raw `send data`
frames in the historical logs confirm that the check is a frame-specific byte
and that P204 also carries a check byte. The receiver deliberately does not
enforce an invented value. Tests send different check-byte values and confirm
they are accepted, which is an explicit release blocker rather than a passing
integrity gate.

Validated command forms include:

- `P103`: exactly 21 or 22 recipe parameters; empty fields, excess/missing
  fields, non-integer text and integer overflow are rejected. Destination
  ranges are checked for step index, valve angles, pump speed, primary-step
  and secondary-step values. Negative magnitudes continue to produce `P303`
  with legacy magnitude behavior. Recipe state is copied only after all
  fields validate.
- `P128`, `P150`, `P151`: one finite numeric value in the representable
  command range.
- `P800`–`P899`: five finite numeric fields; the scale must be positive and
  the zero offset must fit the existing `uint16_t` use.
- `P205`: one binary flag. `P998` and `P999`: legacy zero-parameter or
  one-binary-parameter forms. Supported manual actuator, run-control and
  Next commands require their expected zero-parameter form.

The physical calibration and target-temperature limits used by the original
frontend were not present in the workspace, so no new physical limits were
invented. Those ranges and the compatibility of every original frontend
command remain unqualified. A one-entry, 10-second exact-ID/payload retry
filter for adjacent P103/P204 retries remains intact: retries are ACKed but
not executed twice; a different packet ID still permits an intentional Next.

## WP4 — Serial fault-injection tests

The dedicated suite compiles and exercises the production parser, decoder,
status builder, Pump and Valves integration through the host simulator under
ASan and UBSan. All 16 cases execute; 14 pass and two deliberately report
release blockers:

Run the full native qualification from the repository root with:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\Invoke-RegressionTests.ps1 -Native
```

| Case | Result |
|---|---|
| Syntax and supported command shape | PASS |
| Recipe field, type and destination bounds | PASS |
| Legacy negative recipe behavior | PASS |
| Partial header/payload and timeout recovery | PASS |
| Bad terminator, invalid/oversized length, embedded framing and resync | PASS |
| Bounded 32-byte parser work and 63-byte usable AVR RX ring | PASS |
| Worst telemetry formatting and optional echo omission | PASS |
| Legacy status byte-for-byte compatibility | PASS |
| Short status-write notification retention | PASS |
| Notification code validation | PASS |
| Float destination-boundary cases | PASS |
| Packet ID and `millis()` wrap cases | PASS |
| Check-byte corruption characterization | **BLOCKER** — algorithm unavailable; bad check bytes accepted |
| Valid command during modeled valve movement | PASS |
| Multiple retries during valve movement | **BLOCKER** — 111 RX bytes dropped |
| Deterministic malformed numeric fuzz cases | PASS |

The full existing native suite also passes: diagnostics, protocol replay,
pump-driver, recipe-preservation, resume, sparge, transition and
valve/heater-interlock tests, plus all three full-brew simulator variants
(mock, real pump and real valve) with ASan/UBSan. The full synthetic brew
produced 107 decoded diagnostic events with no diagnostic sequence gaps or
drops. Simulator successes do not establish operation on hardware.

The suite exercises timeout recovery, duplicate P103/P204 behavior, intentional
new-ID Next, frame resynchronization, packet-ID wrap, `millis()` wrap and
bounded receive capacity. It does not execute the original frontend, model all
frontend disconnect/reconnect state, or prove behavior after a physical MCU
restart. Lost/delayed ACK behavior is simulated at the command/retry level,
not with a physical UART or Qt event loop.

## WP5 — Timing and actuator ownership

The actual production valve driver remains synchronous; its physical movement
timing was not shortened. In the host timing model, the three queued retry
transmissions during valve setup caused 111 drops in a 63-byte usable AVR RX
ring. A queued command ACK took 3,195 ms, versus the approximately 1,500 ms
frontend timer in RB-FW-009. The modeled status gap reached 4,200 ms in this
scenario. RB-FW-013/014 historical host replays recorded status gaps up to
5,800 ms; those numbers are simulator results, not hardware measurements.

Decision: retain current valve timing and safety/interlock behavior rather
than attempt an unqualified asynchronous valve rewrite in this serial
qualification. The existing blocking interval is a critical unresolved
communication risk and blocks release. A non-blocking valve state machine
would require separately designed cancellation, fault and exclusive actuator
ownership transitions and dedicated qualification. It is not safe to claim
that buffering/retry logic alone resolves the risk.

## WP6 — Frontend compatibility

The synthetic 11-stage brewing cycle and existing command/recipe tests pass.
The user-provided evidence archive is now available and was extracted outside
the Git worktree. It contains the actual 4.1.0 ARM frontend executable,
multiple MCU HEX images and ten brew logs. All 15 listed non-ZIP evidence
files pass the archive's SHA-256 manifest. The exact ARM binary fingerprint,
prefix dispatch instructions, debug-only return path and 15-second RX timer
instructions pass the existing replay test. The 2026-12-29 and 2026-10-24
logs replay through the 4.1.0 protocol model and the real-pump/real-valve
firmware harness:

- 20-step 2026-12-29 sequence: PASS, with 39 injected duplicate P103 frames
  in the retry variant.
- 31-step 2026-10-24 sequence: PASS, with 61 injected duplicate P103 frames
  in the retry variant.

This is source/binary inspection and host replay, not execution of the Qt
frontend or a raw UART integration. The replay was not a physical hardware
test and it does not claim actual frontend execution.

The evidence archive search resolved these paths:

- Repository: `C:\Users\Kjetil Tangen\OneDrive - tangen.de\Privat\ReBrewie`
- Archive: `C:\Users\Kjetil Tangen\OneDrive - tangen.de\Privat\ReBrewie-RB-FW-016-evidence\RB-FW-016-evidence.zip`
- Archive SHA-256: `7CCF71E7880EE1EBCBFD310653BCB71460AAFF47A1CCF406040BF8DCC2850BFD`
- Extracted evidence: `C:\Users\Kjetil Tangen\OneDrive - tangen.de\Privat\ReBrewie-RB-FW-016-evidence`
- Evidence extraction is outside the Git worktree; no evidence files or private
  logs were copied into or committed to the repository.

## WP7 — Build and regression results

Local qualification used the RB-ENV-001 native Windows environment:

| Tool/measurement | Result |
|---|---|
| Arduino CLI | 1.2.2 (`c11b9dd5`) |
| Arduino AVR core | 1.8.6 |
| AVR GCC | 7.3.0-atmel3.6.1-arduino7 (GCC 7.3.0) |
| Libraries | OneWire 2.3.8; DallasTemperature 3.9.0 |
| Board/header | `arduino:avr:mega:cpu=atmega2560`; `B20Plus.h` |
| Native host compiler | Clang 23.1.8; C++17; ASan/UBSan |
| Flash | 45,392 / 253,952 bytes (17.87%) |
| Global SRAM | 2,349 / 8,192 bytes (28.68%); 5,843 bytes remaining |
| Two clean local HEX SHA-256 values | Both `974436445969dfeba25ea1391c2e8dfc4c15516e9def1d909d17050cc0701007` |
| Intel HEX validation | PASS (record lengths/checksums and EOF) |

The exact source commit was clean when both independent builds were made.
The local pinned build and full native regression suite passed. GitHub Actions
Linux qualification for the same source commit completed successfully. The
downloaded CI HEX is 127,691 bytes and has the same SHA-256 as both local
clean builds. This establishes local/CI artifact parity for this commit:

- Offline regression: run
  [52861314735](https://github.com/la8pvtangen/ReBrewie/actions/runs/52861314735)
- B20+ DEV compile: run
  [52861314561](https://github.com/la8pvtangen/ReBrewie/actions/runs/52861314561)

The CI compiler install log confirms
`avr-gcc@7.3.0-atmel3.6.1-arduino7`; the compile/link, Intel HEX checks and
all Linux regression steps passed. No generated HEX is committed. No rollback
firmware was available or substituted.

## Release gates and final disposition

| Gate | Result |
|---|---|
| Existing/new native regressions and sanitizer simulations | PASS |
| Bounded telemetry and critical-notification retention | PASS |
| Local reproducible pinned AVR builds and HEX integrity | PASS |
| Original protocol check-byte compatibility | **BLOCKED** |
| UART loss and ACK timing during blocking valve movement | **BLOCKED** |
| Historical 51-command replay | PASS — 20-step and 31-step host replay |
| Actual frontend execution / physical verification | NOT PERFORMED |
| Linux GCC compile, link, HEX validation and complete CI regression | PASS |
| Local-vs-Linux HEX SHA-256 parity | PASS — identical to both local builds |

**Final disposition: NO-GO.** The build remains DEV-only and is not offline
release qualified. The evidence needed to revisit this disposition includes
the original check-byte specification or trusted raw packet evidence, a
qualified correction for RX loss/ACK delay without reducing physical valve
timing or weakening safety interlocks. Offline qualification would still not
authorize physical installation.
