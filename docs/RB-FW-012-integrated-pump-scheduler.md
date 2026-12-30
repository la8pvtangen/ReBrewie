# RB-FW-012 — Integrated pump driver / recipe scheduler

Status: DEV only; **not approved for flashing or physical operation**.
Baseline: RB-FW-011, 20846e601b68864819b1822e72bd72f9bcc24520.
Neither Brewie (.5 or .7) changed. Keep the known working .7 configuration
(4.1.0 frontend / 4.0.1 MCU) until qualification is complete.

## What was exercised

The existing full-brew simulator now has a second mode which links the actual
production Pump.cpp (rather than the previous pump mock) to the same extracted
production recipe, UART decoder, sparge, water fill, safety and status functions.
DAC SPI bytes are decoded on the host; the actual firmware's mash=channel 1 and
boil=channel 0 assignment is used. Valve requests capture timestamp and current
DAC command per channel. A simulated clock, mass input, tach counts and pump
current drive the actual state machines. Synthetic wet/dry current and tach
inputs are deliberately independent, not a model of measured water or current
in a physical unit. Heater responses and valve movement remain mocks. Driver
objects are static and zero-initialized, not a validation of heap startup.

## Baseline -> corrected DEV results

| Scenario | RB-FW-011 (reproduced) | RB-FW-012 |
|---|---|---|
| Terminal pump-out, both channels | DAC command 150 while both returns were closed | DAC zero before terminal return closures; dry flag still reaches scheduler |
| Terminal pump-out, successor delayed | DAC still 150 after five simulated seconds | Zero command maintained; no autonomous restart |
| Terminal pump-out, successor buffered | Old pump output stopped only after scheduler accepted successor | Old output stopped at terminal event; successor recipe explicitly commands its required pump |
| Manual Next during pump-out, no successor yet | Old DAC 150 after three simulated seconds | Both pumps commanded off immediately; no restart while waiting |
| Manual Next, next recipe reuses same pump | Special pump-out mode persisted; both return valves received pinch request after a synthetic dry condition in ordinary circulation | New speed command resets mode; ordinary circulation does not issue pump-out pinch requests |
| Healthy sparge -> boil, timed/manual at states 3, 5 and 7 | All six scenarios passed with actual Pump.cpp | All six pass |
| Slow tach during sparge, both transfer directions | Timeout stop and latch | Unchanged; passes |
| Zero tach during sparge, both transfer directions | Clog warning and pause before timeout | Unchanged; passes |

The baseline reproduction was executed before modifying production firmware.
The regression tests in the corrected source now require the corrected outcomes.
The special pump-out workflow itself still uses the inherited two-return-valve
pinch behavior; its flow assumptions remain unvalidated on physical equipment.

## Minimal corrective decisions

1. A fresh external setPumpSpeed command establishes ordinary circulation
   mode. The scheduler explicitly arms pump-out mode only for the selected
   nonzero drain pump, **after** its final recipe speed assignment. Internal
   retry commands still retain the active intentional mode.
2. Terminal pump-out stops the driver before the final return-valve closures,
   disables autonomous retry, and keeps the dry flag visible to the scheduler.
3. Manual Next Step during a pump-out stops both pump commands and closes the
   water inlet commands before releasing the step. This applies also when the
   next P103 is delayed. No broad changes to ordinary step valve routing.

No heater/pump fault thresholds, E007 treatment, normal dry-run retry algorithm,
status protocol version, or hardware safeguards are removed or weakened.
These are conservative changes to command ordering and ownership, not a claim
of physical machine safety. Startup initialization and actual hydraulic routing
still require validation.

## Diagnostic revision 12

- PUMP_MODE (event 22): pump-out mode (0 ordinary, 1 mash, 2 boil), mash speed
  command, boil speed command.
- PUMP_DRY (event 23): side (1 mash, 2 boil), driver isRunning flag, diagnostic
  state at a transition to dry. Expected terminal pump-out running flag is 0.
- Existing TRANSFER_STOP reason 4: manual departure from pump-out.
- Existing RB1 sequence, recipe and effective valve/pump records are unchanged.
  These are software requests/status, not sensor feedback proving actuator motion.

## Historical evidence and limitations

20 and 31 recorded P103 commands from the two user-provided historical logs
(51 in total) were replayed with the real driver and synthetic inputs. Raw logs
are not committed. These recordings contain sparge -> mash pump-out -> boil
circulation, and the pump-out steps switch to the *other* pump in the next
recorded recipe. They therefore do not establish that the same-pump stale-mode
defect caused the user's original water movement. The terminal command defect
also exists in this sequence but the log replay does not prove a hydraulic
cause. No physical liquid, valve timing, current sensor calibration, real
frontend interaction or hardware E007 fault qualification is verified here.

## Test command and remaining gates

Host regression: python3 tests/full_brew_simulation.py --real-pump --sanitize
Existing host tests, standalone real driver tests, and CI compile continue to run.
Run the same suite with --history pointing to locally provided logs for private
recipe-command replay. The project keeps the raw inputs private.

Next gates:
- Verify actual valve driver state/feedback vs high-level requests, including
  handoffs and the inherited shared valve pinch.
- Review deterministic heap/constructor initialization and electrical/physical
  safe-stop behavior; host mocks cannot establish these.
- Verify frontend handling of revision 11 qualified fault latch and revision 12
  diagnostic records on an isolated bench/controlled test with protections intact.
- Review a supervised qualification plan before selecting any install image.
