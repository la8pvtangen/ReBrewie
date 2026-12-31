# RB-FW-019 — frontend payload CRC evidence

Status: independently reconstructed and host-qualified; original Qt application itself has not been executed.

The user-supplied ARM ELF `BrewieApplication` has SHA-256 `d63680c8575529c9774a25f368897e68f7e135486acf3cf49654269df36aec5e`. Its unstripped symbol `crcTable` is a 256-byte object at virtual address `0x114790` (file offset `0x104790`). The table SHA-256 and aggregate frame counts are in the adjacent JSON. The generated table is identical at all 256 indices to the reflected polynomial 0x8c (CRC-8/MAXIM-DOW, initial state and final XOR zero).

Static ARM inspection of `SerialParser::sendData()` corroborates the calculation: the table address is loaded PC-relatively at `0x3c600`/`0x3c608`; state R6 is zeroed at `0x3c5fc`, updated by XOR/table lookup at `0x3c628`/`0x3c62c`, and appended via `QByteArray::append(char)` at `0x3c6e0`, followed by the terminator at `0x3c6ec`. The resulting byte array is written through `QIODevice::write` at `0x3c82c`. This is a raw single check byte, not UTF-8 conversion of the check byte. The original implementation operates on ASCII for supported protocol commands.

`tools/verify_frontend_crc.py` checks the ELF symbol and its mapped bytes, then walks the original user logs by frame length (preserving CR, LF, NUL, quotes and backslashes). Of 530 matched logged frames, 375 match the actual visible check byte exactly (79 distinct payloads). The other 155 have a logged `?` and a predicted high byte; these are compatible with the log's lossy conversion but are **not exact raw-byte measurements**. No mismatches or unparseable frames remain in these matching records. No private recipe payloads, logs or binary have been uploaded to GitHub.

The AVR implementation computes the same CRC without a SRAM table and rejects a mismatch before ACK, field parsing, retry-cache updates or command execution. Host sender tests use an independent non-reflected implementation and standard/observed golden vectors, including all 256 single-byte table indices, all 255 invalid CRCs of P127, mutation of a valid command and recovery via an intact retry. Header ID and length are not included in the CRC; the original frontend protocol has no authentication. No fault qualification threshold or E007 notification was modified.

This resolves the RB-FW-016 *unknown algorithm* blocker for the supplied binary at the offline source/evidence level. It does not substitute for running the original frontend with a virtual UART and a raw capture, or physical validation.
