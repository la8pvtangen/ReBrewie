# RB-ENV-001 — Development environment qualification

Qualification date: 2026-12-30. DEV environment only. The firmware and existing
regression tests and workflows are unchanged. Neither physical Brewie was
connected to, reset, flashed or modified. RB-FW-016 functional work was not begun.

**Final status: CONDITIONAL GO — Environment operational with documented limitations.**
The native Windows environment passes all 11 regression commands and ASan/UBSan
runtime probes. Two clean pinned AVR builds match each other and CI byte for byte.
WSL2 startup/upgrade remains unresolved; Linux host parity has not been qualified
locally. Use the native Windows tasks for current work.

## Repository baseline

- Repository: <https://github.com/la8pvtangen/ReBrewie>.
- Branch: `rabalder/dev`, starting at `1b8973f7f2c4dcded133e55bab9f3a1e4628068c`.
- Required upstream ancestor: `eea949f6c73f2ffba4e056b86cfd1728909ca0ab` (verified).
- Initial checkout: clean `main` at the upstream ancestor. Fetched origin and
  switched to the existing remote development branch without modifying `main`.
- Git fetch, remote head lookup and authenticated GitHub Actions access succeeded.
  The remote development head matched the starting commit.
- GitHub credentials remain in the existing credential store. No credentials or
  machine-specific paths are committed.

The authoritative configuration is `.github/workflows/rabalder-dev-build.yml`
and `.github/workflows/rabalder-regression.yml`. All requested Arduino pins agree
with the workflows. The core's selected AVR GCC package is also verified locally.

## Workstation and tools

| Component | Observed version / configuration |
| --- | --- |
| Windows | Windows 11 Pro, 26H2, build 26300.10253, x64 |
| Windows registry compatibility name | Windows 10 Pro; build and Python identify Windows 11 |
| PowerShell | Desktop 5.1.26100.10248 |
| Git for Windows | 2.52.0.windows.1 |
| Windows Python | 3.14.0 |
| GitHub CLI | 2.102.0 (2026-09-30) |
| Native host compiler | LLVM-MinGW 20261215 UCRT x86_64; Clang 23.1.8 |
| VS Code | 1.151.1, x64 |
| C/C++ extension | ms-vscode.cpptools 1.35.6 |
| PowerShell extension | ms-vscode.powershell 2025.4.0 |
| Remote WSL extension | ms-vscode-remote.remote-wsl 1.104.7 (installed for this assignment) |
| WSL before repair | 2.3.26.0, kernel 5.15.167.4-1; no distributions originally installed |

The Windows Python and Git installations and existing editor extensions were
reused. No system-wide Arduino installation or PATH changes were needed.
Dependencies and generated output reside under ignored `.dev/`. Windows Arduino
dependencies use `.dev/native/`; Linux dependencies use `.dev/` directly.
The native host toolchain is also local to `.dev/native/host/`; it changes PATH
only in child processes. Its archive SHA-256 is pinned in the lock file and was
verified before extraction. It provides the `g++`-compatible executable used by
the unchanged harnesses; this is Clang, not GCC. The AVR compiler remains GCC.

## Compiler pins and hardware

The portable lock file is `tools/dev-environment.lock.json`.

| Component | Required and installed for the native build |
| --- | --- |
| Arduino CLI | 1.2.2, commit c11b9dd5 |
| Arduino AVR core | 1.8.6 |
| AVR GCC package | 7.3.0-atmel3.6.1-arduino7 |
| AVR compiler version | GCC 7.3.0 |
| OneWire | 2.3.8 |
| DallasTemperature | 3.9.0 |
| Board / MCU | Arduino Mega, ATmega2560 |
| FQBN | arduino:avr:mega:cpu=atmega2560 |
| Selected hardware header | B20Plus.h; B20.h remains commented out |
| Baseline build property | compiler.cpp.extra_flags=-DRB_BUILD_ID=0x1b8973f7UL |

Host regressions require C++17. Firmware intentionally retains the AVR core's
existing `gnu++11` flags, matching CI. These are separate compiler requirements.
Arduino CLI downloads are verified against the official versioned release
checksum file before extraction. No newer core or library versions are substituted.

## Reproduce from PowerShell

Run the following commands from the repository root, in order. The process-level
execution policy applies only to the launched PowerShell process. It leaves the
machine's persistent policy unchanged.

1. Install pinned native Windows Arduino and sanitizer host dependencies:

   ```powershell
   powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\Setup-DevEnvironment.ps1 -Native
   ```

2. Compile and compare two independent clean DEV builds:

   ```powershell
   powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\Build-Firmware.ps1 -Native
   ```

3. Verify the native compiler and sanitizer runtimes:

   ```powershell
   powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\Test-DevEnvironment.ps1 -Native
   ```

4. Execute all native regression commands:

   ```powershell
   powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\Invoke-RegressionTests.ps1 -Native
   ```

The following optional Linux sequence is implemented but remains unqualified on
this workstation until WSL can start. Do not treat these commands as verified
results from this assignment.

5. Set up the Linux host and pinned Arduino environment in WSL2 Ubuntu:

   ```powershell
   powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\Setup-DevEnvironment.ps1
   ```

6. Verify the Linux compiler, pinned dependencies and sanitizer runtimes:

   ```powershell
   powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\Test-DevEnvironment.ps1
   ```

7. Execute the complete discovered regression suite and all CI simulation variants:

   ```powershell
   powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\Invoke-RegressionTests.ps1
   ```

8. Compile twice using Linux's pinned toolchain:

   ```powershell
   powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\Build-Firmware.ps1
   ```

For the optional Linux backend, WSL2 must be able to start a distribution. Setup installs Ubuntu if
absent. The default WSL user is `root` for noninteractive package initialization;
`-Distribution` and `-LinuxUser` support an existing configured distribution/user.
Linux package installation uses apt (sudo for a non-root user). Setup requires
network access; compilation and tests use installed dependencies without fetching
source code or accessing any Brewie. Setup is repeatable and refuses a mismatched
existing local Arduino CLI.

Inside Linux/Remote WSL, the equivalent entry point is
`python3 tools/dev_environment.py` with `setup`, `verify`, `test`, `simulate` or
`build`. Native Windows uses the same driver with `python`; `setup-host` installs
the pinned native host compiler, and `verify-host` requires host sanitizer support.

## VS Code

Tasks provide setup, verification, firmware builds, the complete test suite, and
the three sanitizer simulations. Windows tasks use the verified native backend;
the same tasks use Python directly when opened in Linux/Remote WSL. The optional
PowerShell WSL backend is selected by omitting `-Native`.
`.ino` files use C++ navigation. Setup/verification generates ignored
`.vscode/c_cpp_properties.json` with the actual AVR compiler, core, Mega variant,
SPI and pinned library paths. Builds generate a compilation database. The selected
backend regenerates the local editor configuration; run verification/setup after
switching between native Windows and a Remote WSL window. For Linux IntelliSense,
open the folder using VS Code's WSL extension. C/C++ IntelliSense is a navigation
aid; the pinned AVR build is the authority for target correctness.

## Native firmware results

Two clean builds compiled and linked successfully, with distinct `first` and
`repeat` build directories. B20+ selection and upstream ancestry were checked.
Every Intel HEX record passed its length and checksum checks; the EOF record was
verified. SHA-256 matched between builds and matched baseline CI exactly.

| Measurement | Native Windows | GitHub Actions baseline |
| --- | --- | --- |
| Flash | 43,854 / 253,952 bytes (17.27%) | 43,854 bytes |
| Global SRAM | 2,339 / 8,192 bytes (28.55%) | 2,339 bytes |
| Remaining SRAM for stack/locals | 5,853 bytes | 5,853 bytes |
| HEX SHA-256 | `0d813ac51c7bee7d4b190baad26019ff85d253ff95073699a8a6bc4cca87b41e` | identical |

Global SRAM accounting is static allocation, not a measured runtime stack margin.

Primary artifact:
`.dev/native/artifacts/first/Rabalder-B20Plus-DEV-unvalidated.hex`.
Repeated artifact: `.dev/native/artifacts/repeat/Rabalder-B20Plus-DEV-unvalidated.hex`.
Both directories and their manifests are ignored. All binaries are DEV only and
unqualified for physical installation, including the compiler's original output
names. No upload operation is implemented by these scripts.

Machine-local evidence:

- `.dev/native/artifacts/build-manifest.json`: pins, source commit, sizes, checksums,
  firmware dirty status and reproducibility.
- `.dev/native/artifacts/{first,repeat}/compile.log`: compiler/linker summaries.
- `.dev/native/environment-manifest.json`: tool and library inventory.
- `.dev/native/test-results/results.json` and individual logs: native test attempts.
- `.dev/github-build-52779799345.log`: baseline CI compiler log.
- `.dev/github-regression-52779799516.json`: baseline CI regression job result.

Baseline [firmware qualification run](https://github.com/la8pvtangen/ReBrewie/actions/runs/52779799345)
and [regression run](https://github.com/la8pvtangen/ReBrewie/actions/runs/52779799516)
both succeeded at `1b8973f7f2c4dcded133e55bab9f3a1e4628068c`.
Artifacts are compared using the raw HEX checksum printed in the build log, not
the different checksum of GitHub's artifact ZIP container.

Build IDs track the current Git commit, as CI does. A later environment-only
commit changes the embedded build ID, so a later build should be compared with CI
for that later commit, not with this baseline hash. Firmware dirty status is
recorded separately; a source edit must not be mistaken for an exact committed
baseline build.

## Regression gates

The runner discovers all `tests/*.py` scripts and runs the full simulation three
times with the sanitizer flags required by the regression workflow. No tests are
disabled or rewritten.

| Command (after Python) | Baseline CI | Final native result |
| --- | --- | --- |
| tests/sparge_regression.py | PASS | PASS |
| tests/transition_regression.py | PASS | PASS |
| tests/recipe_preservation.py | PASS | PASS |
| tests/resume_regression.py | PASS | PASS |
| tests/diagnostics_regression.py | PASS | PASS |
| tests/frontend_protocol_replay.py | PASS | PASS |
| tests/serial_communication_regression.py | — | PASS (14 cases; 2 blockers documented) |
| tests/pump_driver_simulation.py | PASS | PASS |
| tests/valve_heater_interlock.py | PASS | PASS |
| tests/full_brew_simulation.py --sanitize | PASS | PASS |
| tests/full_brew_simulation.py --real-pump --sanitize | PASS | PASS |
| tests/full_brew_simulation.py --real-valve --sanitize | PASS | PASS |

Initial Windows attempts failed at launching `g++` with `WinError 2`. After the
native host compiler was installed, nine commands passed and two byte-format
assertions failed because Windows CRT text stdout translated firmware CRLF into
CR-CR-LF. `tools/windows_host_stdio.h` configures only host stdout as binary,
matching Linux's byte-stream semantics. Setup/verification injects this header
through the local LLVM-MinGW host config. It does not enter the AVR build or
change test source or assertions. All 11 commands then passed. These resolved
failures were environment issues, not firmware defects.

Both host backends require a successful C++17 compilation, a clean sanitizer
probe, and failing positive detections of intentional ASan and UBSan defects.
Native probes passed for both sanitizers. Existing simulation settings
disable LeakSanitizer only; AddressSanitizer and UndefinedBehaviorSanitizer remain
enabled and terminate on errors, as in CI.

## Environment issues and decisions

- WSL2 was evaluated for Linux GCC parity. Its startup failure led to evaluation
  of LLVM-MinGW's documented native [ASan and UBSan support](https://github.com/mstorsjo/llvm-mingw).
  The pinned UCRT build passed actual positive/negative runtime probes and the
  complete unchanged regression suite. Windows is the verified execution backend.
  Clang warns that the existing Linux `-no-pie` flag is unused for Windows PE
  binaries; ASan and UBSan still execute. No test flags are removed.
- The preinstalled WSL 2.3.26.0 registered Ubuntu but returned
  `Wsl/Service/E_UNEXPECTED` on startup. The catalogue did not accept
  `Ubuntu-24.04`; its available `Ubuntu` package was installed and initialized.
- The normal WSL updater failed with access denied. With explicit user approval,
  the administrator updater was attempted; it returned failure. The official
  standalone WSL 3.0.5 x64 MSI was then downloaded and its Microsoft Corporation
  Authenticode signature verified as Valid. Installer evidence is in ignored
  `.dev/wsl-repair/`. The installer stalled at `InstallValidate`; its client was
  stopped after confirming `InstallInitialize` had not started. No reboot was
  performed. WSL remains at 2.3.26.0, Ubuntu is registered but unusable, and local
  Linux setup/build/tests are not claimed as passed. Repairing WSL is deferred.
- The agent sandbox denied credential-store access, WSL enumeration and Arduino
  traversal of OneDrive reparse points. Operations with normal user access
  succeeded, including GitHub authentication and the complete native build.
  An empty Arduino platform inventory is treated as verification failure.
- The default Windows script policy blocks direct script execution. Tasks and the
  documented commands use a process-scoped policy; persistent policy is unchanged.

## Disposition

CONDITIONAL GO: pinned AVR firmware compilation, exact CI HEX parity, native
regression testing including ASan/UBSan, and VS Code tasks are operational.
The remaining limitation is local Linux/WSL execution. CI continues to provide
Linux GCC coverage; native host tests use Clang/Windows, so compiler, ABI and CRT
differences remain explicit. No physical deployment is qualified or authorized by
this result. Relevant portable scripts, configuration, the lock file and this
report are committed on `rabalder/dev`; generated tools and binaries are excluded.
The portable evidence summary is `docs/RB-ENV-001-qualification.json`.
