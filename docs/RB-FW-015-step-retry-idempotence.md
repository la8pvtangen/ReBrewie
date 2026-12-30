# RB-FW-015 — Step-command retry idempotence

Status: DEV only; offline host qualification; not approved for physical installation.
Baseline RB-FW-014: 702b5c8cf36a07ccf01744c2dfad6f5f4a13fc17.
Neither physical Brewie (.5 or .7) touched; no new hardware; no frontend change.

## Why this matters

P103 provides recipe-step parameters (including route/temperature/pump
requests); P204 requests Next Step. Retrying a command because an ACK is
late is not the same as requesting another step.

The user-supplied ARM 4.1.0 BrewieApplication (SHA256
d63680c8575529c9774a25f368897e68f7e135486acf3cf49654269df36aec5e)
was statically inspected, not executed or modified.
- SerialParser::sendData (0x3c1dc) selects the next 8-bit packet identifier
  at 0x3c22c–0x3c24c and 0x3c374–0x3c37c; appends ID at 0x3c684, length
  at 0x3c698, UTF-8 payload and existing check byte, then '*' at 0x3c6e8;
  starts ACK timer at 0x3c840.
- SerialParser::resendLastData (0x3fa5c) stops the timer and adjusts the
  packet identifier backward at 0x3fb98–0x3fbbc, prepends the prior command,
  then calls sendData at 0x3fc18 or 0x3fcb0. Ordinary retries reuse the
  same packet ID and command payload, including the skip-10 case.
- SerialParser::handleAckTimeout (0x3fda4) calls resendLastData.
  Counter >4 branch at 0x3fec4 also closes/reopens the serial port.
  Full reconnection state and RT timing not characterized.
- SerialParser::readData ACK branch stops its ACK timer at 0x405b4 before
  checking the ACK type and ID at 0x405cc–0x405dc. Matching ACK path calls
  sendData at 0x40c00. Thus a late old ACK may interfere with the next
  outstanding command. This is a separate candidate frontend defect;
  exact event-loop behavior is untested. Do not remove repeat ACKs: an
  original ACK may actually have been lost.

Historical evidence: ten user-provided brewing logs contained 248
'ACK OK:' records and zero explicit 'ACK timeout', 'resending data:' or
'ACK NOT OK:' serial log lines. 238 ACKs could be paired with a preceding
matching 'write data:' payload, with logged elapsed times 17–1135 ms.
The 20-step .7 test log had max 153 ms among 23 pairs; the separate
31-step historical log max 1135 ms among 46 pairs. First ACKs can lack a
matching send line. These are frontend log timestamps, not raw UART
timestamps; lack of logs is not proof of no retransmission. Recipe
payloads in ACKed P103 commands corresponded to frame lengths 51–63 bytes
(5 bytes framing overhead). No evidence that this retry issue caused
the user's observed reverse water transport.

## Reproduced failures and fixes

Actual production scheduler, UART parser, Pump.cpp and Valves.cpp were
run with simulated sensors, timings, GPIO, DAC, valve current and UART.
The same tests on baseline produced:

| Scenario | RB-FW-014 | RB-FW-015 |
| --- | --- | --- |
| Same-ID P103 retry while successor buffered | E300; paused, current step -2 | No E300; remains in original step; successor buffered once |
| Same-ID P103 retry after successor accepted | Accepted recipe index buffered again | Buffer remains empty, accepted step unchanged |
| Same-ID P204 retry after sparge state 3, 5 or 7 -> boil | Two Next executions, current step -1, inactive | Exactly one Next; remains in active boil step 1 |
| Distinct packet ID for another P204 | Not baseline fault | Intentional new Next still accepted |
| Same-ID different payload and repeated P999 Stop | Not filtered | Both stop commands execute |
| 3 P204 copies arriving during four blocking valve moves, 1.5 s apart | Not baseline test | 3 ACKs, 1 Next execution, 2 retry events |
| Replay 20 and 31 recorded steps normally | Pass | Pass |
| Replay with an immediate duplicate of every P103 and synthetic P204 | Not baseline test | 39+61 injected duplicates; all 51 steps accepted exactly once and matching valve/pump commands |

The latter history stress uses additional synthetic immediate duplicates,
not a claim that the historical frontend sent them. No original private
logs or executable in repo. The full previous synthetic 11-step cycle,
six healthy timed/manual sparge handoffs, thermal and valve interlocks,
diagnostics and independent pump-driver tests also pass.

## Minimal protocol change

After the existing complete-frame recognition, every packet still gets
the existing ACK. A main-loop-only one-entry cache records the previous
complete P103/P204 frame's packet ID, length and exact payload bytes.
Suppress *execution* (not acknowledgement) only when immediately
adjacent, same ID and payload, and at most 10,000 ms since first receipt.
No refresh of the window on repeats. Any other decoded frame invalidates
or replaces the cache, so packet-ID wrap/new ID and different contents
are not confused. No new echo for a suppressed duplicate; the original
echo remains as before. No change to normal command handling, including
manual Next with a new ID, Stop, Pause, heater/valve errors or water route
logic. No E007 handling, thresholds, timers or frontend changes. One
additional fixed payload buffer of 116 bytes plus metadata; no heap
allocation. Helper tests cover packet ID wrap through zero, skipped
ID 10, same ID with different recipe, invalidation, 10s expiry and
uint32 millis wrap.

**Design choice/limitation:** the 10s window is a conservative development
choice informed by the 1.5s ACK timer and measured simulated valve delays,
not a negotiated session protocol. A truly new identical ID+payload after
a frontend reconnect within the window may be suppressed; retries after
expiry or intervening decoded commands may execute again. No persistent
transaction identity, whole-session dedup, transport integrity/checksum
validation or malformed frame handling was added. This cannot guarantee
exactly-once execution over arbitrary link loss or MCU/frontend restarts.
Do not globally suppress other commands without verifying their semantics.

RB1 identity revision 15, new event 27 STEP_RETRY: packet ID, command
(103/204), age in ms, payload length. The diagnostic remains bounded and
best effort; existing ACK/status timing and transport gating unchanged.

## Remaining showstoppers and next step

The real-valve simulation still reproduces 3225 ms ACK latency and up
to 5800 ms status gap; it uses a synthetic unbounded UART RX queue.
Two maximum historical P103 frames require 126 bytes of storage; a
hypothetical 63-byte usable receive buffer would not hold both. Actual
AVR ring capacity, timing/drop/reassembly, checksum behavior, frame/field
and status/echo bounds, stale ACK handling, and safe handling of
incomplete frames require separate qualification. The existing parser
can accept malformed input and lacks integrity/bounds checks in several
paths. No parser rewrite in RB-FW-015. A single queued Stop still waits
for blocking valve operation. The 1-second recipe-timing overrun
observed in RB-FW-014 remains. Physical current, valve position, routing,
heater/cooling output behavior and actual Qt event loop are not validated.
Next: RB-FW-016 serial-receive robustness and retry/reconnect model.
Do not install this DEV binary based only on CI or simulator results.
The successful 4.1.0 frontend + 4.0.1 MCU on .7 remains untouched.
