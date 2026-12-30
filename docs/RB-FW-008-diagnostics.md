# RB-FW-008 — diagnostic logging (DEV / offline qualification)

Transport update: RB-FW-009 adds a status-linked transmission gate; see [frontend protocol review](RB-FW-009-frontend-protocol.md).

Purpose: make the existing FIX-001–007 routes and state transitions observable when reviewing a brew log. No heater threshold, fault notification, acknowledgement, pump/valve decision, or pause behavior is changed. No deployment is authorized by this source change.

## Capturing and interpreting

The MCU produces best-effort ASCII lines starting with `!RB1,` on the existing serial interface. Historical 4.1.0 BrewieApplication brew logs already record conventional `!` messages; compatibility of these new records with the actual frontend/parser and physical control timing remains unverified. An MCU reset/boot message may precede the frontend connection, so a build identity is also emitted at a normal Start. The build identifier is the first eight hexadecimal characters of the GitHub workflow commit SHA, not a cryptographic proof on its own. Local builds without RB_BUILD_ID report 00000000. Use the full manifest and HEX SHA256 to distinguish artifacts.

Run on the PC with a downloaded *existing* brew log (does not access either Brewie):

    python3 tools/rb_log_decode.py brewing_example.log

The decoder shows the host timestamp (if present), sequence number, MCU milliseconds since boot, recipe index and decoded payload. It reports malformed frames, sequence gaps and explicit dropped counts; it exits with status 2 when no records exist or any warnings are raised. Do not treat absence of an event as proof that the action did not occur. A complete log and independent physical verification are necessary for validation.

## What to look for

- Manual Next: TRANSFER_STOP reason=1 when an autonomous mode was active, then NEXT accepted=1. A rejected Next has accepted=0. STEP_ACCEPT occurs on receipt/acceptance of the actual buffered recipe.
- Automatic transition: TRANSFER_STOP reason=2 if an autonomous mode was still active; SPARGE_STATE / FILL_STATE ending at state 0 if either internal state was nonzero. STEP_ACCEPT precedes recipe and effective routing messages. For timed sparge completion, reason=3 precedes STEP_COMPLETE.
- RECIPE_PUMPS / RECIPE_VALVES capture input requests; EFFECTIVE_PUMPS / EFFECTIVE_VALVES capture the corresponding software requests after override. The four valve fields are mash inlet, boil return, mash return, boil inlet; these are neither measured positions nor a complete list of all valves. VALVES_SKIPPED means routing calls were skipped for a zero-duration step. Pump commands are final requested values, not verified speed or actual flow.
- SPARGE_STATE / FILL_STATE record old/new internal state numbers, raw mass sensor sample and additional context. State 3 is waiting for mash-to-boil sparge flow, state 5 is waiting for boil-to-mash sparge flow.
- SPARGE_TIMEOUT records which wait timed out and that shutdown/pause was requested and the flow latch set, not actual output de-energization. CALIBRATION records accepted/rejected positive-sample qualification (side 0 boil, 1 mash), with signed raw mass delta. START / RESUME with accepted=0 and sparge_latch=1 document the existing block. RESET records whether the old latch was present. PAUSE reports existing fault and brewing flags, not proof of safe hardware state.
- Unchanged existing E007/other heater notifications remain in the normal protocol/log; no hiding, auto-confirmation or filtering.

## Transport design

52 bytes per line; 12 records in a fixed-size FIFO; sequence increments even for dropped events; explicit DROPPED event once the queue empties. At most one frame is transmitted per main-loop call, only if UART has room for the whole frame. No delay, dynamic allocation, filesystem writes, or ISR logging. Serial transmission still adds bounded traffic and CPU use; no guarantee of unchanged real-time timing on hardware. If frontend treats a new diagnostic line unexpectedly, stop qualification and use the known baseline. The compile-time RB_DIAGNOSTICS=0 option disables these new diagnostic messages; it is not a fault-handling setting. No automatic hardware installation or flash command.

Offline regression: the existing 17 scenarios now assert applicable log events and unchanged mocked outcomes. The dedicated diagnostics tests exercise actual logger framing, UART backpressure, FIFO ordering, overflow, signed conversion and decoder handling of missing/malformed frames. Actual frontend acceptance, RAM/flash consumption, latency and mechanical behavior require separate qualification.
