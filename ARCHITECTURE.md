# Architecture

Structural/functional overview of the project, meant as a reference point
for future work. Update this alongside structural changes (new
peripherals, new core responsibilities, new subsystems) — it's a living
document, not a one-time snapshot. Open work is collected under
[Open TODOs](#open-todos) near the end.

## What this is

Firmware for the **VarioV1** board (`C:\DEV_PCB\VarioV1`, RP2040 U7): the
chip acts as its own USB-networked web server. Its native USB is presented
to the host as a CDC-NCM network device (inbox drivers on Windows 10 1703+,
macOS, Linux, Android and iOS), paired with a hand-rolled DHCP server and a
DNS responder, and it serves a small web page with:

- a **communication test** (device uptime, a poll counter, a click
  counter), showing that page and device really talk to each other;
- an **I2C bus check**: green/red dot per known device (barometer, IMU,
  RTC) plus a scan of every address on the bus;
- **board test controls** for everything else on VarioV1: RGB LED, piezo,
  SPI data flash, a read-only nPM1300 PMIC monitor, interrupt-line levels;
- **live sensor readings** (`sensors.c`): BMI270 acceleration/rotation/
  temperature, BMP581 pressure/temperature/altitude, RV-3028 time with a
  "set from PC" button;
- a self-contained **A/B dual-slot firmware update** — flash a new build
  over the web page, with automatic rollback if it doesn't come up healthy.

It was stripped down on 2026-11-21 from the X_IN14 nixie-clock firmware
(v0.5.6); everything clock-specific (tubes, HV multiplexing, LEDs, ADC,
I2C sensors, RTC, core1) was removed. The X_VARIO-specific functionality
is still to be defined.

## Peripherals

| Peripheral | Pin(s) / channel | Purpose | Driven from |
|---|---|---|---|
| USB (native, CDC-NCM) | internal | Network link to the host; carries the HTTP server. Single USB configuration (`CFG_TUD_NCM=1`, `CFG_TUD_ECM_RNDIS=0` in `tusb_config.h` — TinyUSB's net_device.h `#error`s if both are enabled at once); a BOS + MS OS 2.0 descriptor block in `usb_descriptors.c` (ported from TinyUSB's own `net_lwip_webserver` example) lets Windows 10 auto-load its inbox NCM driver. `tud_network_mac_address[]` (`02:00:00:00:00:01`) is the MAC the *host* adapter takes; lwIP's own is the same with the last bit flipped (`…:00`), so the two ends differ | TinyUSB (`tud_task()`, main loop) |
| QSPI flash (2MB, memory-mapped) | — | Dual firmware slots + boot-selector flag sector | see Flash layout below |
| I2C1 | GPIO18 SDA (U7-29), GPIO19 SCL (U7-30) — RP2040 datasheet table 2, F3 | VarioV1 sensor bus, 100kHz, 4k7 pull-ups R10/R9 to 3V3 on the board (internal pulls off). Devices (netlist 2026-11-21): U3 BMP581 barometer at **0x47** (SDO→3V3; CHIP_ID reg 0x01 = 0x50), U4 BMI270 IMU at **0x68** (SDO→GND; CHIP_ID reg 0x00 = 0x24), U1 RV-3028-C7 RTC at **0x52** (ID reg 0x28, factory value — read, not matched), B1 nPM1300 PMIC (address not checked; visible in the bus scan). Both Bosch parts have CSB→3V3 (I2C mode). Interrupt lines, not used yet: BMP581 INT→GPIO25, BMI270 INT1/INT2→GPIO23/24, RV-3028 INT→GPIO22 | main loop: `i2c_bus_scan()` + `sensors_retry()` once a second, `sensors_poll()` every 100ms |
| SPI0 | GP2 SCK, GP3 MOSI, GP4 MISO, GP5 /CS (GPIO, driven high first thing at boot — no pull-up on the board) | U6 W25Q16JV 2MB data flash, mode 0, 4MHz (`dataflash.c`). /WP, /HOLD tied to 3V3 | main loop (`dataflash_task()`) |
| PWM slice 3 A | GP6 (DIN), GP8 EN1 / GP7 EN2 (GPIO; 100k pull-downs R1/R2) | U5 PAM8904 piezo driver → IC1 piezo: 50% square wave at the tone frequency (integer divider, 16-bit wrap), EN1/EN2 = charge-pump mode (`buzzer.c`) | main loop (`buzzer_task()`) |
| PIO0, one SM | GP9 | LED1 FZ2812-0807 RGB LED, SDK ws2812 program at 800kHz, GRB (`led.c`, from X_IV11) | main loop (`led_task()`) |
| GPIO in, pull-ups | GP22 RTC INT, GP23/24 BMI270 INT1/2, GP25 BMP581 INT | Levels shown on the page; no interrupts configured in the sensors yet | SSI handler |
| Hardware watchdog | — | Only `watchdog_reboot()` — the reboot after `/reset`, `/flipslot` and a successful upload. No liveness watchdog yet | main loop |

Pin names: `vario_pins.h`. GP10/GP11 (nPM1300 GPIO0/1) are left as
inputs. Not connected on VarioV1: GP0, GP1, GP12-17, GP20, GP21, GP26-29,
SWD. Crystal: the schematic is ambiguous (12 MHz value, 8 MHz part
number), but working USB proves 12 MHz — the SDK derives USB's 48 MHz from
an assumed 12 MHz crystal; with 8 MHz everything would run at 2/3 speed
and USB would never enumerate. Stdio is off (UART and USB both disabled in
`CMakeLists.txt`). The flash layout needs at least 2MB of flash (Slot B
ends at 1.5MB); VarioV1 has a W25Q64 (8MB, U8) on QSPI.

## Cores

**Single-core.** Everything runs on core0. Core1 is never started and
stays parked in the boot ROM, which never reads flash. That's why
`CMakeLists.txt` defines `PICO_FLASH_ASSUME_CORE1_SAFE=1`: with
`pico_multicore` linked (needed for `multicore_reset_core1()` in
`boot_redirect.c`), `flash_safe_execute()` otherwise wants core1 to have
called `flash_safe_execute_core_init()` and refuses with
`PICO_ERROR_NOT_PERMITTED` — every upload and A/B flag write would fail.
With the define it just masks core0's interrupts around the write.
**If core1 is ever started, remove the define and call
`flash_safe_execute_core_init()` on core1.**

## Core 0 — networking, web server, update

**Startup (`main()`), in order:**
1. `boot_redirect_maybe_jump()` — literal first line; may jump into the
   other A/B slot and never return (see Boot/update subsystem below).
2. `stdio_init_all()` — no-op for output (stdio disabled).
   Then the outputs go to a safe state — `dataflash_init()` (/CS high,
   SPI0, JEDEC ID read), `buzzer_init()` (EN1/EN2 and DIN low),
   `led_init()` (PIO, LED off — it keeps its colour across an RP2040
   reset), `intpins_init()` — then
   `i2c_bus_init()` — I2C1 on GPIO18/19 — and `sensors_init()`:
   BMI270 config upload + normal mode, BMP581 setup (details below). The
   BMI270 upload blocks ~0.8s (8KB at 100kHz), before USB starts; skipped
   when the chip still reports init_ok from an earlier run (an RP2040
   reboot doesn't power-cycle it).
3. `tusb_init()` + `init_lwip_network()` — USB CDC-NCM + lwIP, static
   link-local address `169.254.7.1/16` for the device itself, plus a
   minimal fixed-single-lease DHCP server (`dhcp_server.c`, hands out
   `169.254.7.2`) so a client gets an IPv4 address without relying on
   APIPA self-assignment — Windows does that on its own when DHCP goes
   unanswered, but Android does not (confirmed via adb logcat on a Pixel 7
   in X_IN14: it broadcasts DHCPDISCOVER repeatedly and gives up with only
   an IPv6 link-local address).
   Getting the DHCP server to receive anything also required
   `#define LWIP_IP_ACCEPT_UDP_PORT(port) ((port) == 0x4300u)` in
   lwipopts.h (0x4300 = port 67 in network byte order read as a
   little-endian u16 — the same pre-swapped-constant trick `PP_HTONS()`
   uses, which isn't available that early in opt.h's include chain).
   Without it, lwIP's `ip4_input()` silently drops every DHCP client
   packet: its RFC 1122 3.2.1.3 "source is broadcast?" check treats a
   source of 0.0.0.0 (which every DHCPDISCOVER/REQUEST legitimately uses)
   as invalid, and the guard that lets DHCP bypass that check compiles out
   unless `LWIP_DHCP` or `LWIP_IP_ACCEPT_UDP_PORT` is defined.
   Also starts a minimal "black hole" DNS responder (`dns_server.c`,
   port 53) that answers every query with the device's own address —
   Android/iOS resolve fixed hostnames (e.g.
   connectivitycheck.gstatic.com) before probing them over HTTP. Paired
   with three captive-portal CGI routes (`/generate_204`, `/gen_204`,
   `/hotspot-detect.html`) that return `/index.html` instead of the exact
   response those probes expect. That reads as "captive portal present",
   so the OS offers a "sign in to network" prompt that opens this page,
   without Wi-Fi/mobile data having to be turned off first. Verified on
   Android in X_IN14; iOS/macOS not tested.
4. `http_set_cgi_handlers()` / `http_set_ssi_handler()` / `httpd_init()`.

`linkoutput_fn()` (lwIP → USB send) waits up to 3s for USB to take a
frame, then drops it (TCP resends). That covers both the window right
after boot before USB is mounted, and a host that stops reading while the
link stays up — which used to freeze the main loop for good. With no USB
host on the bus at all (`tud_connected()` false — powered from a plain
power supply) it drops at once instead: lwIP's ARP announcement at
interface-up would otherwise stall the boot for 3s.

**Main loop, every iteration:**
- `tud_task()` — TinyUSB device stack.
- `service_traffic()` — deferred inbound-frame processing (kept out of
  `tud_network_recv_cb()` itself to avoid reentering `tud_task()`).
- `sys_check_timeouts()` — lwIP timers.
- 3s after boot (once): `boot_redirect_confirm_healthy()` — the A/B
  auto-rollback safety net's "I survived" signal.
- Deferred `/reset` and `/flipslot` reboots, once their 500ms delay (to
  let the HTTP response transmit first) has elapsed.
- `flash_upload_poll()` — reboots ~800ms after a successful `/upload`
  flips the A/B flag.
- `i2c_bus_scan()` — once a second, first 1s after boot: reads each known
  device's ID register (write register address, repeated start, read 1
  byte; 2ms timeout per transfer), then probes every non-reserved 7-bit
  address (1-byte read). Before that it reads both line levels; if SDA or
  SCL sits low the scan is skipped and reported as "bus low". Blocking,
  roughly 15-20ms at 100kHz (estimate, not measured). Followed by
  `sensors_retry()`: re-runs the init of a sensor that isn't running
  (BMI270 config upload at most 3 times per boot, each blocking ~0.8s).
- `sensors_poll()` — every 100ms: BMI270 12 data bytes + temperature,
  BMP581 6 bytes, RV-3028 7 time registers + status; ~3ms of I2C at
  100kHz (estimate).
- `pmic_poll()` — every 250ms: nPM1300 status reads, reads the ADC
  results started by the previous poll, starts the next VBAT + die
  temperature conversion, counts and clears SW2 (SHPHLD) events.
- `led_task()` (a frame every 20ms in rainbow mode, else only after a
  change), `buzzer_task()` (beep end, 10ms sweep steps),
  `dataflash_task()` (polls BUSY of a running test: erase up to 400ms,
  program up to 3ms — never blocks).

**HTTP surface:**
| CGI endpoint | Effect |
|---|---|
| `/count` | Click counter +1; replies with `/status.shtml`, so the new value comes back at once |
| `/countreset` | Click counter = 0; replies with `/status.shtml` |
| `/led?rgb=RRGGBB&br=0-255&mode=0\|1&order=0\|1` | RGB LED: colour (switches to static), brightness, mode static/rainbow, order GRB/RGB — any subset; replies with `/status.shtml` |
| `/buzz?mode=0-3&f=Hz&tone=0\|1&beep=ms&sweep=1` | Piezo: mode off/1x/2x/3x and frequency (100-10000Hz) applied first, then tone on/off, a beep (default 200ms, max 5s) or a 400→2000Hz sweep in 1.5s; replies with `/status.shtml` |
| `/dflash?test=1` | Starts the data flash test (ignored while one runs): erase the last 4KB sector 0x1FF000, check blank, program one 256-byte page (pattern changes per run), read back; replies with `/status.shtml` |
| `/rtcset?y=&mo=&d=&wd=&h=&mi=&s=` | Writes the PC's local time into the RV-3028 (24h, weekday 0-6 as JS `getDay()`, year 2000-2099, range-checked) and clears PORF; replies with `/status.shtml`. The page sends it at the PC's next full second |
| `/imurange?acc=0-3&gyr=0-4` | BMI270 ranges, register codes (acc ±2/4/8/16 g, gyr ±2000/1000/500/250/125 °/s); kept across a re-init, lost on reboot; replies with `/status.shtml` |
| `/reset` | Deferred plain reboot |
| `/flipslot` | Deferred A/B slot switch + reboot (manual, no upload) |
| `/upload` (POST, see `flash_upload.c`) | Streams a UF2 payload into the inactive slot |
| `/generate_204`, `/gen_204`, `/hotspot-detect.html` | Captive-portal probe routes (Android + Apple) — all return `/index.html` |

| SSI tag (`status.shtml`, line N) | Source |
|---|---|
| 0 `fwver` | `firmware_info.version_str` (git-tag-derived, see `GenerateVersion.cmake`). Filling this tag also counts the poll (`status_polls_served`) — tag 0 is filled exactly once per reply |
| 1 `slot` | `BOOT_SLOT_ID` (compile-time, "A"/"B") |
| 2 `peek` | Raw boot2/vector-table words read from the *other* slot's flash |
| 3 `flag` | Live A/B flag state (current slot, boot attempt count) |
| 4 `upload` | Result of the most recent `/upload` this boot |
| 5 `uptime` | ms since boot (`to_ms_since_boot()`), shown as h:mm:ss.t |
| 6 `polls` | `status_polls_served` — status replies sent since boot |
| 7 `clicks` | `click_counter` — the page's click counter |
| 8 `i2c` | Known devices, `state,id` per device, `;`-separated, order barometer;IMU;RTC. state `-` (not scanned), `ok`, `nak` (no answer), `badid` (answered, wrong chip ID), `alt` (no answer at the expected address but at the part's other strap address — BMP581 0x46, BMI270 0x69 — id is then `<id>@<addr>`); id = ID register read (hex) or `--` |
| 10 `imu` | BMI270: `ok,ax,ay,az,gx,gy,gz,temp,acc_code,gyr_code` (g, °/s, °C; temp `--` while invalid; range register codes, see Sensors), `absent`, `failed,<INTERNAL_STATUS hex>`, or `noread` |
| 11 `baro` | BMP581: `ok,pressure_Pa,temp_C`, `absent`, `failed,<STATUS hex>`, or `noread` |
| 12 `rtc` | RV-3028: `ok,YYYY-MM-DD HH:MM:SS,weekday,porf` or `absent` |
| 13 `led` | `mode,brightness,order,RRGGBB` (mode 0 static / 1 rainbow, order 0 GRB / 1 RGB) |
| 14 `buzz` | `mode,frequency_Hz,playing` (mode 0-3 = off/1x/2x/3x) |
| 15 `dflash` | `JEDEC(hex6),runs,result` — result `not run`, `running`, `ok,<erase µs>,<program µs>` or `fail,<step>` |
| 16 `pmic` | `absent` or `ok,vbus_status,ilim,cc_detect,charge_status,charge_error` (hex) `,vbat_mV,die_C,sw2_presses,sw2_down` (ADC fields `--` until the first result) |
| 17 `intpins` | `rtc,imu1,imu2,baro` levels of GP22-25, 0/1 |
| 9 `i2cscan` | Every 7-bit address that acknowledged in the last scan (hex, space-separated), `none`, `-` before the first scan, or `bus low (SDA=x SCL=y)` |

`status.shtml` is positional: line N ↔ `ssi_tags[N]` in `X_VARIO.c` ↔
`lines[N]` in `index.html`'s `handleStatus()`. Add tags only at the end,
in all three places. Tag names are capped at 8 characters
(`LWIP_HTTPD_MAX_TAG_NAME_LEN`) — a longer name silently never matches.

**Web page (`html_files/index.html`)** polls `/status.shtml` about 10×/s,
each poll scheduled only after the previous one finished, with a 2s
abort — fixed-interval polling piled up overlapping requests on the small
TCP stack while the device was busy (flash writes, reboots).
- *Communication Test*: link dot (green = last poll answered, red = it
  failed or timed out); device uptime; device-side poll count next to
  the page's own count of answered and failed polls — the two counts
  climb together (the device's runs ahead after a page reload, since it
  counts from boot); the click counter with +1/Reset, whose value is only
  ever the one the device reports back; round-trip time of the last poll
  and the average of the last 20.
- *I2C Bus*: one row per known device — dot (green = answered with the
  right chip ID, or for the RTC answered at all; red = no answer or wrong
  ID; grey = not scanned yet), part, address, and the ID read back; under
  it the bus-scan address list.
- *Sensors*: three cards. IMU (full width) — range dropdowns (follow the
  device's readback unless focused); one level-meter bar per accel axis,
  fill = |a| / range, colour hsl 120→0 (green → red), full at the range
  limit, signed value next to it; |a| (~1.00 g at rest); gyro X/Y/Z with
  "(at range limit)" at ≥99 % of the range; chip temperature; a round
  attitude display (SVG artificial horizon) of tilt from gravity, chip
  axes: roll = atan2(ay, az), pitch = atan2(−ax, √(ay²+az²)), 1.6 px/°,
  with "Set level" (page-side zero). No heading: the board has no
  magnetometer. Barometer — pressure (hPa),
  temperature, standard-atmosphere altitude h = 44330.8·(1 − (p/101325
  Pa)^0.190263) m, and a page-side relative altitude with a Zero button.
  RTC — its time, PORF state, RTC minus PC in seconds, "Set from this PC".
- *Board Test*: five cards. RGB LED — red/green/blue/white/off
  swatches, any colour, brightness, Static/Rainbow, GRB/RGB (red must show
  red). Piezo — mode, frequency slider + number, Tone on/Stop, Beep,
  Sweep. Data flash — JEDEC ID with name (EF4015 = W25Q16JV-IQ/JQ,
  EF7015 = -IM/JM, 000000/FFFFFF = no answer), test button and result
  with erase/program times. PMIC — VBUS flags, input current limit, CC
  detection, charger status (bit names from memory) and error, VBAT, die
  temperature, SW2 state and press count. Interrupt lines — GP22-25
  levels. Confirmed on the first board 2026-12-06 (user test): data
  flash test, SW2 button events, RGB LED, piezo, and all I2C devices.
- *Firmware*: version, running slot, file selection + client-side UF2
  check, Upload & Flip, Flip Slot, Reset, last upload result, diagnostics.
- Dark/light theme toggle (saved in `localStorage`).

## Sensors (`sensors.c`)

Every register value and conversion, with the datasheet page it comes
from, is in the comment blocks of `sensors.c`. In short:

- **BMI270** (0x68): datasheet §3 start-up — PWR_CONF=0x00, ≥450µs,
  INIT_CTRL=0, 8KB config file into INIT_DATA (in 64-byte chunks, offset
  via INIT_ADDR_0/1 in bytes/2), INIT_CTRL=1, ≥20ms, INTERNAL_STATUS =
  0x01 (init_ok); then normal mode PWR_CTRL=0x0E, ACC_CONF=0xA8 (100Hz),
  GYR_CONF=0xA9 (200Hz), PWR_CONF=0x02. While adv_power_save is on (reset
  state) writes need ≥450µs spacing (p.27) — 1ms is used. Ranges: the
  lowest at boot, ACC_RANGE=0 (±2g, 16384 LSB/g) and GYR_RANGE=4 (±125°/s,
  262.4 LSB/(°/s)); selectable from the page (`/imurange`), scale =
  32768/full scale for acc, table p.103 for gyr. Temperature 23°C +
  raw/512 (0x8000 invalid).
- **BMP581** (0x47): checks CHIP_ID 0x50 and STATUS nvm_err=0. It comes
  up in DEEP STANDBY (p.16), where STATUS reads 0x01 — nvm_rdy is 0 there
  and only turns 1 in plain STANDBY (p.29), so it must not be required
  (the first version did, and reported `failed,01` on a healthy chip).
  Mode changes go through STANDBY: ODR_CONFIG=0xDC (standby, deep standby
  off), wait 3ms (t_standby 2.5ms max, p.11), OSR_CONFIG=0x60 (pressure
  on, ×16 / temperature ×1, 0.21 Pa RMS), ODR_CONFIG=0xDD (10Hz, normal),
  read back pwr_mode = 01. Data: 6 bytes from 0x1D — temperature
  s24/2^16 °C, pressure u24/2^6 Pa. Verified on the first board
  2026-12-06: 987.9 hPa, 25.5 °C.
- **RV-3028** (0x52): no init. Time registers 00h-06h (BCD, 24h) and
  Status 0Eh PORF (1 = time not set since power-up). VBACKUP comes from
  the main battery through U2, so without a battery the time is lost
  with 3V3, and PORF is 1 after every power-up.

## Boot / firmware-update subsystem (`boot_redirect.c/h`, `flash_upload.c/h`)

Two identical copies of the same firmware, built at different flash
origins, distinguished at compile time by `BOOT_SLOT_ID`:

| Region | Address | Size |
|---|---|---|
| Slot A | `0x10000000` | 512KB (BOOTSEL/UF2 drag-and-drop always writes here) |
| Boot flag sector | `0x10080000` | 4KB |
| Slot B | `0x10100000` | 512KB (only reachable via the software jump below) |
| (reserved) | `0x10180000` | ~1MB |

The current build uses ~108KB of each 512KB slot.

- **Switching slots** is a software jump (`jump_to_reset_handler()`),
  mirroring boot2's own hand-off routine — set VTOR, load SP/PC from the
  target's vector table, branch — never a hardware reset, so the already
  configured QSPI/XIP state stays valid (Slot B's own boot2 can never run:
  the boot ROM always starts at `0x10000000`). Core1 is reset first
  (`multicore_reset_core1()`) so it's parked in the boot ROM either way.
- **Sticky selection + auto-rollback**: the flag names which slot should
  run and persists across power cycles; `boot_attempts` counts consecutive
  unconfirmed attempts at a non-default slot, auto-reclaiming back to Slot
  A after `BOOT_MAX_ATTEMPTS` (3) — no physical intervention needed.
  `boot_redirect_confirm_healthy()` (main loop, 3s after boot) resets
  that counter.
  BOOTSEL-flashing the combined `X_VARIO.uf2` rewrites both slots, so
  whichever one the flag selects runs the new build. Flashing only Slot A
  is **not** enough while the flag selects Slot B: Slot A's
  `boot_redirect_maybe_jump()` jumps on into the old Slot B. To force Slot
  A, BOOTSEL-flash `erase_boot_flag.uf2` too.
- **Web upload** (`flash_upload.c`) streams a POSTed UF2 payload straight
  into the inactive slot, sector-batched through `flash_safe_execute()`,
  re-validating every block itself (never trusting what the browser's
  client-side parser already checked) — including that each block's
  payload fits inside its 4KB sector buffer. Only flips the sticky flag if
  the entire upload completed cleanly, the image contains the
  `firmware_info_t` marker (magic `FWI1` followed by a plausible epoch),
  and it passes the same plausibility check the boot-time redirect uses.
  The browser picks out only the blocks for the inactive slot from the
  combined file before sending.
- **Flash writes mask interrupts** for their duration (one 4KB sector
  erase+program, tens of ms): USB and HTTP pause briefly during an upload
  and the 3s health-confirm write. Harmless now; matters once something
  timing-critical is added.
- **Distribution**: `X_VARIO.uf2` holds both slots' builds as **one
  continuously numbered UF2 image** (`ConcatUf2.py`: block_no 0..N-1 and
  num_blocks = N across both slots). It's the one file normally flashed
  via BOOTSEL and the one to pick for a web upload. A separate standalone
  `erase_boot_flag.uf2` is kept as an independent last-resort escape hatch.
  - *Why renumbered:* the RP2040 boot ROM tracks a drag-and-drop by
    num_blocks plus a bitmap of block_no values (pico-bootrom-rp2040,
    `virtual_disk.c`). X_IN14 plainly concatenated the two slot files;
    both slots have the same block count, so the ROM wrote Slot A, skipped
    all of Slot B as duplicate block numbers and rebooted — **BOOTSEL never
    wrote Slot B**. Unnoticed there because web uploads always rewrote it;
    found on 2026-11-21 when a chip whose boot flag still pointed at Slot B
    kept booting the old firmware after a BOOTSEL flash.
  - *Web upload:* the page takes only the inactive slot's blocks and
    renumbers them 0..n-1 / n (`concatRawBlocks()` in `index.html`), since
    `flash_upload.c` requires one complete image starting at block 0.
    Firmware older than this change (e.g. X_IN14's page) doesn't renumber
    and rejects the new combined file — go through BOOTSEL once instead.

## Required local Pico SDK patch (USB NCM / Windows "Code 10")

**Every fresh Pico SDK install/reinstall needs this reapplied — it lives
outside this repo and git can't track it.**

Starting with the Windows Update `KB5124008` (Sept 2026), Windows' inbox
USB-NCM host driver (`usbncm.sys`) enabled a feature-flag-gated NTB
parameter validation that rejects this device with Device Manager's
"Code 10 / This device cannot start (fatal device hardware error)" —
confirmed via WinDbg kernel debugging (KDNET) cross-referenced against
Microsoft's own published NCM host driver reference source
([microsoft/NCM-Driver-for-Windows](https://github.com/microsoft/NCM-Driver-for-Windows)).
The new check requires `wNdbOutDivisor` (and by symmetry `wNdbInDivisor`)
to be ≥4 and a power of 2; TinyUSB's NCM class driver hardcodes both to
`1` — spec-legal, but now rejected. This is a genuine upstream TinyUSB
bug (Pico SDK 2.3.0's bundled copy), not something specific to this
project's configuration.

A related, separate bug found and fixed along the way: TinyUSB's default
weak `tud_descriptor_device_qualifier_cb()` returns `NULL`, causing a
STALL on that standard request — spec-legal for a full-speed-only device,
but the same Windows update's driver stack (`usbxhci.sys`) stopped
tolerating that STALL cleanly either. That one's fixed in this repo
itself, in `usb_descriptors.c` (`tud_descriptor_device_qualifier_cb()`
answers with a real descriptor instead of relying on a STALL).

**The divisor fix itself is NOT in this repo** — it's a two-line edit to
the installed SDK:

`C:\Users\<user>\.pico-sdk\sdk\2.3.0\lib\tinyusb\src\class\net\ncm_device.c`,
inside the `ntb_parameters` struct definition:
```c
.wNdbInDivisor  = 4,  // was 1
...
.wNdbOutDivisor = 4,  // was 1
```
(That same file also has `TUD_NCM_ALIGNMENT` bumped from `4` to `64` —
turned out not to be the actual failing check, but harmless/reasonable
to keep; see the comments left in place at both edit sites in that file.)

If the SDK is ever reinstalled/updated and this device starts showing
Code 10 on Windows again, re-apply this patch first before re-opening an
investigation from scratch.

**Fixed upstream:** the divisor change was contributed to TinyUSB
([issue #3913](https://github.com/hathach/tinyusb/issues/3913),
[PR #3914](https://github.com/hathach/tinyusb/pull/3914), merged
2026-09-14). This local patch is only needed until a Pico SDK release
bundles a TinyUSB version that includes it — after upgrading to such a
release, check `ncm_device.c` and drop this section.

## Open TODOs

- **X_VARIO functionality** — not defined yet; this is the base to build on.
- **VarioV1 hardware note** — BMI270 U4 has ASDx/ASCx (pins 2/3) tied to
  GND; its datasheet (p.135) says for an unused secondary interface
  "connect to VDDIO or leave unconnected. Do not connect to GND". OSDO
  (pin 11) at GND is allowed only while `IF_CONF.ois_en = 0` (default) —
  firmware must never enable OIS. Not expected to stop I2C presence
  detection; open question for the next board revision.
- **BMP581 (U3) not answering — resolved** (first VarioV1 board,
  2026-11-21; answering by 2026-12-06 after work on the board, cause not
  recorded). Kept for reference. Checked and ruled out: read sequence (register
  write + repeated start + read = datasheet §5.6.2), 100kHz (supported),
  no 0x7E I3C broadcast on the bus (would switch it to I3C, §5.1), pinout
  (symbol = table 28), PCB pad nets = netlist (0 differences, 0 opens),
  footprint `QFN10_BMP581_BOS` = fig. 23 top view rotated 90° with pads
  overlapping the package pads. INT (pin 7) is an output only, to GPIO25
  (left as a plain input) — can't affect I2C. Open: assembly — part
  rotation (port hole should sit up-right of centre with pad 1 at the left
  upper side), LGA solder joints, especially CSB (low + SCK edges latches
  SPI mode until power-off, §5.1) and SDO (low → 0x46, now detected as
  `alt`).
- **nPM1300 (B1)** — answers at 0x6B (bus scan). Its product
  specification is still not on file (Nordic's download refused
  automated access): `pmic.c` uses the register map from Nordic's
  Zephyr drivers and only reads (plus ADC triggers and SW2 event clears).
  Open, needs the PS and the user's decisions: VBUS input current limit
  (starts low — the review says 100 mA), charger current/termination
  voltage for the actual cell, NTC setting (R5 is a fixed 10k), RV-3028
  backup switchover once a battery feeds VBACKUP.
- **Watchdog** — nothing recovers from a main-loop hang after
  `boot_redirect_confirm_healthy()` has run; the device freezes until
  power-cycled.
- **iOS/macOS testing** — captive-portal and NCM behavior only verified
  on Windows and Android (in X_IN14).
- **Pico SDK patch** — drop once a Pico SDK release includes the TinyUSB
  fix (see "Required local Pico SDK patch" above).

## Source map

| File | Role |
|---|---|
| `X_VARIO.c` | `main()`, USB↔lwIP glue, network setup, communication-test counters, CGI and SSI handlers |
| `vario_pins.h` | VarioV1 pin map (netlist) |
| `led.c/h`, `ws2812.pio` | RGB LED test driver (from X_IV11; PIO program = Raspberry Pi SDK example, BSD-3-Clause) |
| `buzzer.c/h` | PAM8904 piezo: PWM tone, charge-pump mode, beep, sweep |
| `dataflash.c/h` | W25Q16JV: JEDEC ID, non-blocking erase/program/verify test |
| `pmic.c/h` | nPM1300 read-only monitor; interrupt-line levels |
| `sensors.c/h` | BMI270 / BMP581 / RV-3028 init and readings, SSI formatting, RTC set. The comment blocks there list every register value with its datasheet page |
| `bmi270_config.h` | Bosch's 8KB BMI270 config file, extracted unchanged from BMI270_SensorAPI `bmi270.c` v2.86.1 (BSD-3-Clause, notice kept in the file) |
| `i2c_bus.c/h` | VarioV1 I2C bus: known-device ID checks + full bus scan, formatting for the SSI tags |
| `boot_redirect.c/h` | A/B slot flag + software jump |
| `flash_upload.c/h` | Web-based firmware upload into the inactive slot |
| `dhcp_server.c/h` | Minimal fixed-single-lease DHCP server, so non-Windows clients (confirmed needed for Android) get a real IPv4 address over the USB link. Also hands out itself as the DNS server (option 6) — without it Android accepts the lease but configures zero DNS servers for the link and its resolver refuses to send any query, silently breaking captive-portal detection |
| `dns_server.c/h` | Minimal "black hole" DNS responder — answers every query with this device's own address, pairing with the captive-portal CGI routes in `X_VARIO.c` |
| `usb_descriptors.c` | TinyUSB CDC-NCM device descriptors (+ BOS/MS-OS-2.0 block for Windows auto driver load) |
| `html_files/index.html`, `status.shtml` | Web UI + SSI template |
| `CMakeLists.txt` | Builds both slot targets, the combined UF2, and the flag-erase UF2 |
| `GenerateVersion.cmake` | Produces `version.h` every build — git-tag-derived version string, build timestamp without a repo |
| `ConcatUf2.py`, `GenerateBlankFlag.py` | Build helpers for the combined UF2 and the flag-erase UF2 |
