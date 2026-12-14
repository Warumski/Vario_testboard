# X_VARIO — notes for the agent working in this project

## What this is

X_VARIO is a new RP2040 firmware project. It was started on 2026-11-21 as a
**copy of the X_IN14 project at v0.5.6** (`C:\Programing\RP2040\X_IN14`, GitHub
`Warumski/IN14_8digit_driver_RP2040`): firmware for an 8-digit IN-14 nixie-tube
clock. On 2026-11-21 it was stripped down, at the user's request, to a base
for a bare RP2040: USB-NCM network, web page, A/B firmware update over the
web, plus a communication-test counter (removed again 2026-12-13). All clock
functionality (tubes, HV, LEDs, core1, ...) is gone; the I2C bus check for
the VarioV1 board was added afterwards.

- Everything is renamed to X_VARIO: main source `X_VARIO.c`, CMake project
  `X_VARIO`, targets `X_VARIO_slotA`/`X_VARIO_slotB`, combined output
  `build/X_VARIO.uf2`.
- Git repo since 2026-12-06, GitHub `https://github.com/Warumski/Vario_testboard`
  (created by the user; no history from X_IN14). Tags `v0.1`, `v0.2`, `v0.3`, ...
  (the user's choice, like X_IV11). The on-device version string comes from
  `git describe` (see `GenerateVersion.cmake`).

**Hardware: `C:\DEV_PCB\VarioV1`** (RP2040 U7, W25Q64 8MB flash). The firmware
checks its I2C devices (BMP581 barometer, BMI270 IMU, RV-3028 RTC; nPM1300
PMIC on the same bus) — see `i2c_bus.c` and the I2C1 row in `ARCHITECTURE.md`.
The device's purpose is a vario: vertical speed, later signalled by the piezo.
The step plan agreed 2026-12-13 is in `ARCHITECTURE.md` ("Vario") — step 1
(barometer only, `vario.c`) and step 2 (IMU vertical acceleration,
`imu_vert.c`) are in, plus a 6-side accelerometer calibration (`acc_cal.c`,
stored in the data flash); step 3 (Kalman fusion, `fusion.c`) is being
tested and tuned; step 4 (buzzer) comes after. Ask before going beyond the
plan. **U3 (BMP581) on the first board was found faulty on 2026-12-14**
(drifts by hundreds of Pa per minute, reads ~85 hPa low; see ARCHITECTURE.md
"Sensors") — barometer results from that board are not usable until U3 is
replaced. No case or foam for the test board yet: cover the barometer
(opaque, not airtight) for barometer tests.

**Read `ARCHITECTURE.md` first.** It is the detailed, up-to-date design document
of the copied firmware (peripherals, cores, boot/update system, web interface,
known pitfalls, open TODOs).

## Building

Toolchain (installed by the VS Code Raspberry Pi Pico extension, shared by all
projects on this PC):

- Pico SDK 2.3.0: `C:/Users/user/.pico-sdk/sdk/2.3.0`
- GCC 15.2: `C:/Users/user/.pico-sdk/toolchain/15_2_Rel1`
- CMake 4.3.4 and Ninja 1.13.2 under `C:/Users/user/.pico-sdk/`

A `build/` folder is already configured (Release, board `pico`). Rebuild with
`ninja` inside `build/`. To configure from scratch:

```
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DPICO_BOARD=pico ^
  -DPICO_SDK_PATH=C:/Users/user/.pico-sdk/sdk/2.3.0 ^
  -DCMAKE_C_COMPILER=C:/Users/user/.pico-sdk/toolchain/15_2_Rel1/bin/arm-none-eabi-gcc.exe ^
  -DCMAKE_CXX_COMPILER=C:/Users/user/.pico-sdk/toolchain/15_2_Rel1/bin/arm-none-eabi-g++.exe ^
  -DCMAKE_MAKE_PROGRAM=C:/Users/user/.pico-sdk/ninja/v1.13.2/ninja.exe
```

Outputs: `build/X_VARIO.uf2` is the one file to flash (both A/B slots combined);
`build/erase_boot_flag.uf2` is a last-resort reset of the A/B boot flag.
Flashing: BOOTSEL drag-and-drop, or upload through the device's web page.
The copy built cleanly on 2026-11-21 with no warnings — keep it that way and
report any new warnings.

**Required local Pico SDK patch:** the SDK's TinyUSB `ncm_device.c` needs a
fix for Windows' NCM driver (Code 10) until an SDK release includes it — see
"Required local Pico SDK patch" in `ARCHITECTURE.md`. It is applied in this
PC's shared SDK; a fresh SDK install or the user's second PC needs it again.

## Hardware and schematics

- Board schematics live in the separate DEV_PCB repo, `C:\DEV_PCB\<Project>\`
  (Altium). X_VARIO's board is `C:\DEV_PCB\VarioV1` (its OutJob `Job1.OutJob`
  was added 2026-11-21; netlist/BOM/PDF under `Project Outputs for VarioV1`).
- Read schematics with the skill in `C:\DEV_PCB\.claude\skills\altium-schematics\`
  (its `SKILL.md` explains the parser script, netlist and PDF outputs, and how
  to regenerate outputs in the user's open Altium). Take connectivity from the
  netlist, never from guesses; run its `status` command first and regenerate
  stale outputs.
- Datasheets: `C:\DEV_PCB\Datasheets\` with an index `README.md`. Add new
  downloads there and to the index.
- The test boards often differ from the schematic (hand-fitted values,
  swapped lines). When a measurement disagrees with the code, ask the user for
  multimeter/scope readings at the pins before concluding anything — a past
  "ADC error" turned out to be two swapped inputs on the board.

## Working with this user

- **Commit only when the user asks** ("commit", "go for a commit"). Finish a
  change, build it, tell the user it's ready to flash and test, and stop.
- On each requested commit: check `git status -sb` for a detached HEAD
  first, `git fetch` and look for incoming commits (the user also works from
  a second PC), commit with a descriptive message (one-line title,
  bullet-list body, as in X_IN14/X_IV11), tag the version (lowercase `v`,
  lightweight tag; the user names the version when asking — `v0.1`-`v0.3` so far ("next version" = next minor, as v0.3) —
  otherwise the next patch, e.g. `v0.1.1`), push the commit and the tag (once
  a GitHub remote exists), then **rebuild** so the embedded version string is
  the clean tag. Git identity uses the GitHub noreply email
  `324153118+Warumski@users.noreply.github.com` — keep the real email out of
  commits.
- The user flashes and tests every build on real hardware and reports back.
  Never claim something works on hardware that you only compiled; say what to
  check when testing.
- Explain hardware reasoning with numbers (pin voltages, divider ratios,
  timings) and say which datasheet facts are verified vs. recalled.
- Keep `ARCHITECTURE.md` in sync with every functional change.

## Pitfalls carried over from X_IN14 (see `ARCHITECTURE.md` for details)

- `html_files/status.shtml` is positional: line N ↔ `ssi_tags[N]` in the C code
  ↔ `lines[N]` in `index.html`'s JavaScript. Add tags only at the end, in all
  three places. lwIP SSI tag names are limited to 8 characters.
- The firmware is single-core and relies on `PICO_FLASH_ASSUME_CORE1_SAFE=1`
  (CMakeLists.txt) for `flash_safe_execute()` to work at all. If core1 is ever
  started, remove that define and call `flash_safe_execute_core_init()` on
  core1 — otherwise flash writes are unsafe.
- Flash writes (web uploads, A/B flag writes) mask interrupts for each 4KB
  sector; keep that in mind once anything timing-critical is added.
- Without a USB host, network sends must not wait (`linkoutput_fn()` drops at
  once when `tud_connected()` is false).
