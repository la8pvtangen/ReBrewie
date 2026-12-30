# RB-FW-013 — Real pump + real valve driver + recipe scheduler

Status: DEV only; **not approved for flashing or physical operation**.
Baseline: RB-FW-012, 3c7d2f390c7b45a7709df8c66eff6288d87fd75c.
Neither Brewie (.5 nor .7) changed. No additional hardware used.

## Simulation fidelity

The host harness compiles the production Valves.cpp as well as Pump.cpp and the
existing extracted production MCU scheduler, serial decoder, notification and
status paths. The original valve function is renamed only in the host harness
so a passive wrapper can observe calls and elapsed time. The mock Arduino
clock advances during analogRead and delay, and synthetic tach counts continue
while the main loop is blocked, using the production 8-bit counter semantics.
Timer4 PWM register settings, port bit mappings and ISR set/clear operations
are exercised. The source's 650 ms sampling window plus 150 ms settling delay
is simulated; ADC sampling is synthetic at 1 ms. The synthetic actuator moves
to its command only when the simulated current indicates movement. This is
not a physical valve model, servo pulse timing qualification, or measured flow.
The MCU has no angle-feedback measurement in Valves.cpp. The cached angle is
not proof that the valve moved.

## Baseline -> corrected behavior

| Scenario | RB-FW-012 reproduced | RB-FW-013 |
|---|---|---|
| Initial special pump-out pinch | Changed valve commands executed before pump drive was stopped | Pump-out pump DAC command zero before pinch/rerouting |
| Repeated cached valve request | Servo supply command left HIGH although no movement required | Supply command remains LOW |
| Invalid angle 226 | PWM for angle 0 sent and cached | Rejected, no movement and prior cache preserved |
| Invalid valve index | Unchecked array indexing in source (not executed on baseline) | Rejected before array indexing |
| Full-cycle diagnostic capture | Two dropped records under real driver timing | 104 records, no gaps or drops |
| Terminal pump-out and manual handoffs | RB-FW-012 corrected exit behavior | Existing tests remain passing |
| Healthy sparge -> boil, manual/timed (6 cases) | Passed | Passed |

The special pump-out entry fix does not change ordinary dry-run qualification or
retry behavior. The diagnostic buffer is enlarged from 12 to 24 fixed-size
records; the original maximum of three 52-byte records after a normal status
frame and the existing backpressure/drop protections remain unchanged. No
other warning or fault thresholds were changed. Runtime diagnostic revision 13
includes VALVE_FAULT event 24: valve ordinal, existing error count, measured
averaged raw ADC current, and cached commanded angle. Event emission is in the
existing fault-report path, before its pause logic. It is not a physical
position report, and absence of an event does not rule out a valve fault.

## Timing evidence with the corrected driver

| Input | Changed valve commands | Total blocking movement time | Changed commands while either pump had a nonzero DAC | Largest status gap | Synthetic tach counter wraps |
|---|---:|---:|---:|---:|---:|
| Synthetic 11-step brew | 45 | 36.0 s | 4 | 3.4 s | 1 |
| User history 20 steps | 56 | 44.8 s | 17 | 5.0 s | 3 |
| User history 31 steps | 60 | 48.0 s | 11 | 5.8 s | 1 |

The historical P103 sequences were replayed with synthetic sensor inputs and
deliberate manual advancement; these timing figures are from the simulated
replay, not measured durations in the source brewing logs. They do not prove
that a particular changed valve under a running pump was unsafe: some motions
are legitimate hop/cooling commands unrelated to that flow path. The current
route-specific ownership and the actual hydraulics are not validated. The
125-pulse/s synthetic input can overflow an 8-bit ISR counter during blocked
intervals. Actual physical pulse rates are unmeasured. This can affect
calculation of accumulated flow; scheduler acceptance is not proof of correct
water volume. A 15 s UI RX watchdog and separate 1.5 s ACK timer were previously
identified offline (RB-FW-009). The model's multi-second blocked intervals
therefore merit explicit ACK/latency verification; they do not prove a UI error.

## Release blockers discovered and not changed

1. **Qualified valve fault after pump command.** The low-current fixture for
   boil inlet (raw ADC 10, below the existing threshold of 30) left the
   synthetic valve closed, while the firmware cached open and commanded boil
   DAC 120. Existing E209 handling then requested pause and stopped DAC. This
   evidence shows the qualified fault is not an interlock before pump start.
   The E209 status and revision 13 raw-current diagnostic both remain present.
2. **Ambiguous current / cache mismatch.** Synthetic ADC 60 (existing
   intermediate current branch) left the synthetic valve closed while the
   firmware cached open, error counter zero, repeated command no movement.
   Actual position cannot be proven from current alone. Do not invent a
   physical calibration, fault threshold or automatic retry.
3. **Timing / tach count.** The main loop may be blocked by multiple synchronous
   valve changes; the model reproduces actual 8-bit tach wrap and a 1-second
   recipe timer remaining at 1 after a 3.2-second setup interval. Changing the
   recipe clock basis or counter width requires deciding the timing and flow
   contract and verifying atomic ISR handling. The normal route configurations
   may move some valves with a pump active; qualify each affected flow path.
4. **Incomplete hardware qualification.** Servo power, valve movement, current
   detection, physical liquid routing, actual pump/relay output and true
   electronics initialization remain untested. The pump fixtures use static
   storage, not target heap startup. Fault thresholds and existing protective
   handling (including E007) are unchanged; no auto-acceptance is implemented.

## Test evidence

The actual valve-driver integration runs with host AddressSanitizer and
UndefinedBehaviorSanitizer. All existing standalone and mock/real-pump tests
passed. The real-valve run additionally exercises 11-step full cycle,
six healthy timed/manual sparge handoffs, both timeout directions and both
zero-tach clog directions, thermal fault scenarios, four terminal pump-out
cases, six handoffs out of different pump-out phases, two manual waits,
direct valve power/command validation, and explicit unresolved fault/timing
characterizations. The two private history sequences replayed all 51 P103
commands. No raw history or frontend binary is committed.

Reproducible host qualification:
    python3 tests/full_brew_simulation.py --real-valve --sanitize

The CI result means the tested contracts/characterizations ran, including
the openly reported release blockers. It is not a release approval.

## Next milestone

RB-FW-014: define a fail-closed valve-command/current fault contract before
pump/heater activation and test it across ordinary steps, sparge, pump-out,
water fill, reset and manual commands. Then qualify blocking-time tach/ACK/
recipe timing independently. Preserve existing thermal protections and the
working .7 frontend 4.1.0 / MCU 4.0.1 configuration.
