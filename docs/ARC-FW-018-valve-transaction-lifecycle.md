# ARC-FW-018 — Valve transaction lifecycle and actuator interlock

Status: accepted corrective architecture for DEV.

## Transaction model

Every recipe, fill or sparge route that depends on valve movement is represented
by a single route transaction:

- monotonic route identity;
- owner: none, recipe, sparge or fill;
- captured route epoch;
- captured active step;
- queued pump, heater and water-inlet requests.

Pending requests are inert until the matching route epoch completes and the
route owner, step and all safety latches remain valid.

## Cancellation

Pause, reset, Stop, P204 Next, P127, P127, valve fault, thermal fault and
queue overflow cancel a pending transaction and invalidate its epoch.
Cancellation stops dependent pumps and inlets and, for safety faults, stops
temperature targets.

P204 invalidates the previous route before requesting a successor. P127 invalidates
the pending boil-pump request and cannot be followed by delayed activation.

## Valve queue

The queue retains ten entries, coalesces repeated requests for the same valve,
and replaces an earlier target for that valve with the latest conflicting target.
This makes OPEN→CLOSE→OPEN end in OPEN. A true queue over-capacity or invalid
command invokes the existing fault-latch path and emits bounded diagnostics.

## Actuator ownership

Only `Brewie_ActivateRoute()` may convert a completed route transaction into
pump, heater or water-inlet outputs. It is not called while thermal, valve or
sparge faults are latched. It is rechecked every main-loop activation opportunity.

Pump-out, fill and autonomous sparge callers remain responsible for stopping
pumps before valve rerouting. Valve movement completion is command cache
completion, not verified physical position.

## Diagnostics

RB1 records route begin/activate/cancel/inhibit, valve queue/move/overflow,
actuator activation and manual/automatic transitions. The diagnostic queue is
fixed-size and 64 records in this revision.
