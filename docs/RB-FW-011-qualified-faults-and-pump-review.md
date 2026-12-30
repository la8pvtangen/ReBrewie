# RB-FW-011 — Qualified fault reporting and pump driver characterization

Status: DEV only; **not approved for flashing or physical operation**.
Baseline: RB-FW-010, commit 72103105c68d75f01a9bb77beeb83cfb5e13bb5f.
Reference configuration: B20+ .7 with 4.1.0 frontend / 4.0.1 MCU, reported working test brew. Do not change .5 or .7 in this work package.

## Fault handling

The inherited ReBrewie status loop skipped safety checks while awaiting the next recipe step. Actual Brewie.cpp temperature-target operations also clear the heater-error flags. RB-FW-010 simulated an already-qualified E007 at a recipe boundary and observed that it never appeared in the status frame. Notification capacity and enable state were additional possible barriers to reporting/shutdown.

The DEV candidate reads already-qualified flags during powered operation (including manual heating outside a recipe) before accepting serial commands or changing recipe steps. All three are sampled before requesting the existing pause/output shutdown. A qualified fault remains latched until the existing explicit reset, independently of notification capacity or enable state, and its status code remains pending until the status writer reports the write completed. The existing four-notification status limit is retained. A full normal notification queue delays but does not intentionally discard a thermal report. An explicit reset, power cycle, or unverified frontend behavior still limits end-to-end report delivery. The status field is the existing E006/E007/E008 field, not a new protocol.

No fault qualification threshold, control-loop algorithm, valve/pump driver, or physical safety mechanism is modified. This changes recovery policy: ordinary Start/Continue/direct P1 commands no longer release this thermal latch; explicit reset is required. This is intentionally more conservative than the inherited Continue behavior, and must not be interpreted as eliminating a nuisance E007. Real UI interpretation and real heater shutoff have not been verified. In particular setTemperatures(0,0) requests both heaters off; a simulated command is not measured relay output. Neither reduced sensitivity, automatic acknowledgement, nor warning suppression is implemented.

### Diagnostic evidence

RB1 revision 11 adds:
- THERMAL_FAULT: qualified flag bit mask, pending next request, awaiting-recipe flag, notification queue count.
- THERMAL_BLOCK: bit mask and blocked command number.
- RESET: second payload field records previous thermal fault mask.
- Fault mask: 1=E006, 2=E007, 4=E008. Combined masks represent simultaneous flags.
- Existing PAUSE, STEP_ACCEPT, RECIPE_PUMPS, EFFECTIVE_PUMPS, RECIPE_VALVES and EFFECTIVE_VALVES provide ordering and requested routing evidence.

Diagnostics remain bounded and tied to a successfully written regular status frame; they do not prove physical output/position. A diagnostic queue-overflow indicator must be checked when reading a captured log.

## Offline evidence

Host ASan/UBSan full-cycle tests:
- complete 11-step simulated brew, 96 ordered RB1 events.
- six manual/timed transition cases, two sparge flow fault latches and fill interruption.
- active recipe and powered manual E007 qualification inputs cause pause/output stop requests and report.
- manual and timed recipe-boundary faults cancel the transition.
- simultaneous E006/E007/E008 with normal queue full and notifications disabled; all status reports appear, with existing queued messages retained.
- Start, Continue and direct pump command blocked while thermal fault latched; explicit reset clears latch.

All six existing standalone test scripts passed locally. Historical input replay additionally passed 20 and 31 recorded recipe commands, respectively (51 total), without publishing private raw logs. The real pump driver additionally ran on the host against mocked SPI, GPIO, time, tachometer, current and valve request interfaces.

## Pump driver findings (unchanged inherited code)

| Case | Observation |
|---|---|
| Speed requested on independent channels | Real DAC framing interpreted correctly, maximum command clamped, explicit stop clears appropriate channel |
| Synthetic normal flow and tach signals | Accumulated flow and tach reading; clog flag with zero tach |
| Synthetic dry current | Driver stops and automatically retries; explicit stop prevented further retries |
| Pump-out routine | Both return valves receive pinch, both inlets close; terminal dry flag observed with both return valves closed while DAC remained nonzero and isRunning() true |
| Startup | Static storage test objects start zeroed. Actual firmware heap allocation and partially initialized fields are unverified |
| Physical functions | Actual fluid routing, valve movement/feedback, relay behavior, calibration and pump current are not simulated by this hardware abstraction |

The terminal pump-out observation is a **release blocker**, not proof of actual damage. Higher-level scheduling may issue a subsequent stop, but this test alone cannot establish that the real pump is stopped before both return valves close. The shared-valve ownership and actual driver/recipe interactions need integrated verification. The retry behavior and partial initialization need review before a hardware test. Do not release the DEV build for installation. Next: integrated real Pump.cpp with the recipe scheduler, explicit terminal pump-out contract and tests for all valve routes, then review against protocol and build results.
