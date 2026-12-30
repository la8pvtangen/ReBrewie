# ARC-FW-002 — Adaptive sparge recovery

Status: proposed design; not implemented. Baseline timeout correction 65d973c passed host regression run 52716694884.

Goal: avoid unnecessary brew interruptions without weakening protection. Distinguish measured pump rotation from verified liquid flow; tachometer alone cannot establish liquid availability. Retain the existing 60-second timeout until physical limits and sensor semantics are qualified.

On timeout stop both pumps, terminate sparge ownership, and enter existing pause path. Verify heater inhibition, inlet closure, valve feedback, and frontend fault visibility before permitting any automatic retry. No automatic retry on dry-run, overcurrent, unknown liquid level, valve fault, communication loss, or safety shutdown. Any future retry must be bounded and validated with representative logs and supervised water tests. No automatic bypass of heater or pump protections.

Regression scope: normal flow, slow progress, no progress, both transfer directions, zero denominator, pause/resume, stale ownership, sensor failure, repeated fault notification, and heater/inlet state. Host mocks do not qualify physical behavior. No deployment authorized.
