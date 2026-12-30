# RB-FW-009 — 4.1.0 diagnostic protocol qualification (offline)

## Scope and finding

RB-FW-008 introduced bounded diagnostic records with prefix `!RB1,`. This review used the user-supplied 32-bit ARM BrewieApplication (SHA256 `d63680c8575529c9774a25f368897e68f7e135486acf3cf49654269df36aec5e`). The binary was not executed, modified or uploaded to this repository. All analysis and replay were offline, no communication with either physical machine.

Disassembly of its named `SerialParser::readData()` function (0x40028) shows:

- After reading a line, the leading byte is tested. At 0x40104/0x40108, dollar-sign-prefixed messages route to ACK handling. At 0x4010c/0x40110, at-sign-prefixed messages route to framed-message handling.
- At 0x40114 and 0x40138, a leading exclamation mark selects a dedicated debug branch (0x403b4). This branch logs the original text with the "Received:" prefix and returns to the read loop (0x40504 and cleanup paths). It does not call `MachineState::update` at 0x402c4.
- The RX timer is restarted before that classification (0x40094–0x400a0). The constructor sets this timer to 15000 ms (0x3af18–0x3af1c). Thus the extra diagnostic lines could refresh the frontend's existing communication-loss timer even though they are not status messages. The ACK timer is a separate 1500 ms timer.
- The debug prefix is supported by existing real-world logs: conventional exclamation-mark messages with payload lengths up to 118 bytes (excluding CRLF) are recorded; RB1 payloads are 50 bytes plus CRLF.

The ARM parser evidence is specific to the exact supplied binary. The original dynamically linked ARM/Qt5 application and its full event loop were not runnable in the analysis environment. A prefix-routing model is not a substitute for execution of the original frontend.

## Transport revision

RB-FW-009 does not change the RB1 wire schema. Runtime build identity revision becomes 9. A complete return from the existing normal status text write (matching the expected byte count and ending CRLF) opens a 25 ms diagnostic transmission window. At most three new diagnostic frames may be queued to the UART in that window. The status writer still runs as before. No logging before the first normal status, on a short write, or after the window expires without new normal status. The sender also defers if existing RX bytes are waiting.

This prevents a sustained RB1-only heartbeat from the diagnostic queue, even with a backlog. It does **not** make the frontend timer status-aware: any received debug line, including pre-existing upstream debug output, still refreshes that timer. The window is measured locally after the status write returns; it cannot guarantee frontend receipt/parse validity or host scheduling. At 115200 baud, 52 bytes take approximately 4.5 ms of wire time (nominal 8N1), so a small additional receive-timer refresh remains possible shortly after the final normal status. No timer threshold, ACK, notification/E007, actuator control, or UI source is changed. Under congestion or long control operations some diagnostic messages may be delayed or dropped, intentionally; existing sequence/drop reporting remains.

## Offline evidence

The actual new C++ logger is compiled on the host. A mock UART exercises absent status, short/malformed status writes, TX space, 3-frame limit, 25 ms expiry, cancellation and uint32 millis rollover. A separately implemented complete-line prefix-routing model receives its actual generated RB1 records interleaved with representative ACK, status (including P103 and E007) and debug messages. Every byte, 7-byte, 52-byte, 4096-byte and deterministic varying-size input chunks are exercised. Non-debug frames remain byte-for-byte identical and in order; old/new debug records remain separated. It does not simulate full CRC/ACK handling, Qt, physical outputs or runtime latency.

Optional local history replay reconstructs tab-separated status text from the existing frontend's semicolon-delimited debug logs; these are not raw UART captures. No recipe content or original logs are stored in this repository.

| User-provided historical log | Reconstructed status records | ACK records | Existing ! records | Injected RB1 stress records |
|---|---:|---:|---:|---:|
| brewing_20261229_145926.log | 11628 | 24 | 1024 | 14488 |
| brewing_20261024_091027.log | 13393 | 47 | 1187 | 16720 |
| Total | 25021 | 71 | 2211 | 31208 |

Both replayed without any change in the modeled status/ACK sequence. The second log contains a historical status mentioning E007; the replay preserves status records rather than evaluating or changing E007 handling.

Run the portable synthetic qualification from the repo root:

    python3 tests/frontend_protocol_replay.py

Optionally add `--frontend /path/to/BrewieApplication` and repeated `--history /path/to/log` arguments for the local binary fingerprint/instruction checks and history reconstruction. The standard GitHub CI runs the synthetic test without the private binary/logs.

## Release boundary

Offline only: actual 4.1.0 parser execution, USB/UART and timer timing on the target, adequacy of the capture window, completeness of real-world diagnostic capture and physical behavior remain unverified. These tests are not authorization for physical operation. The already successful .7 mixed-version setup and .5 production machine are untouched. No new firmware is flashed.
