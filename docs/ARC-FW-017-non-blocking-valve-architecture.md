# ARC-FW-017 — Cooperative non-blocking valve architecture

Status: accepted implementation architecture for DEV.

## Decision

Replace the synchronous `setValve()` blocking loop with a cooperative one-valve
state machine driven by the main loop. Valve movement retains the existing
800 ms total window: 650 ms of PWM/current sampling followed by 150 ms of
settling before each result is evaluated.

## State model

Each valve has:

- a requested/target angle;
- a cached commanded angle;
- a movement-in-progress flag;
- the existing sample current and fault error.

The cached `valveState` remains `255` while a movement is unresolved. It is
never described as independently verified position.

One main-loop-owned action queue holds at most ten requested valve movements.
`setValve()` validates an index and angle, coalesces repeated identical requests,
and queues conflicting requests without starting a blocking delay. The queue
is processed one valve at a time. `Valve_Process()` owns PWM and servo power
during movement and does not run pump or heater activation that depends on the
pending route.

## Ownership and completion

- Recipe setup queues the route, then marks recipe activation pending.
- Pump and heater activation is delayed until `Valve_Movement_Busy()` is false.
- Autonomous sparge and filling transitions queue their routes and wait for
  queue completion before starting or changing pumps.
- Pump-out pinches stop the selected pump before queuing route changes.
- Stop, Pause, reset and thermal/valve faults cancel pending movement and queue
  an explicit close route as appropriate.
- Continue requeues the interrupted recipe route.

The main loop continues to service `Brewie_Read()`, sensors, temperature
control, safety checks and status output while `Valve_Process()` advances
movement. No 650 ms or 150 ms blocking delay remains in the valve driver.

## Rejected alternatives

This architecture does not assume asynchronous valve movement has proven physical
position. It does not shorten the physical 800 ms interval or disable low-current
fault detection. It does not change pump/valve timing requirements merely to
improve serial responsiveness.

## Remaining limitations

The host state machine does not measure a physical servo or valve position.
The AVR ring, serial RT behavior and frontend ACK behavior still require actual
UART/integration qualification. The check-byte gate remains unresolved and no
checksum algorithm is invented.
