# firmware_rs — the firmware

Rust (`no_std`, esp-hal): motion-gated location tracker on ESP32-C3 SuperMini +
SIM7600CE-T + LIS2DH.

**Status: partially bench-verified on hardware.** All
parsing/classification/validation logic is host-tested (51 tests, `cargo test`
command below). Board smoke (2026-10-29, no peripherals): flash + boot ✔,
esp-hal/esp-rtos init ✔, RTC-fast state surviving deep sleep ✔, stable
wake → classify → report → sleep loop ✔, bounded absent-modem probe ✔.

**Bench-verified 2026-11-05 (ESP32-C3 ↔ SIM7600CE-T, SIM+antennas, Telkomsel
LTE):** AT link, SIM ready, registration, GNSS fix, and **end-to-end HTTP POST
to Adafruit IO (200)** via `AT+HTTP` (`http_probe`/`net_probe`; `http-probe`
landed in the feed). `PPP` (`ATD*99***1#`) was exercised but is **not usable**
on this carrier/firmware: TCP connects, the first request is reset with zero
bytes returned — so the uplink uses the module's own HTTP stack.

**Bench-verified 2026-11-05 (IMU):** LIS2DH-family clone at I²C `0x18`
(WHO_AM_I `0x33`), accelerometer reads ~1 g magnitude, and `INT1_SRC` shows
activity.

**Still unverified:** physical INT1→GPIO0 deep-sleep wake, SMS round trip,
`AT+CPOF` recovery, deep-sleep current, and a live report from the full
`firmware_rs` image carrying GNSS coordinates (USB-JTAG serial re-enumerated
after the full-image flash on this bench; replug/monitor to capture). Treat
those paths as bench-pending until `docs/hardware.md`'s checklist runs.

## Issues #1–#6 fixed by construction

The tracker repo's open issues #1–#6 share one root cause: the original
prototype assumed `loop()` runs forever, but every cycle ends in deep sleep.
This firmware fixes them by construction instead of patching:

| Issue | Fix |
|---|---|
| #1 state lost on sleep | `#[esp_hal::ram(unstable(rtc_fast, persistent))]` static, magic + CRC16 (`state.rs`) |
| #2 hysteresis in function-local statics | streaks live in the persisted state (`motion.rs`) |
| #3 `millis()` resets on wake | firmware-accumulated `mono_ms` counter in RTC memory |
| #4 modem PWRKEY on every loop | `AT` probe first, PWRKEY pulse only if silent (`ensure_modem_on`) |
| #5 PWRKEY driven direct | N-MOSFET gate, idle LOW, HIGH pulse 1500 ms, level set at construction |
| #6 second UART for NMEA | single AT port, `AT+CGNSSINFO` with `AT+CGPSINFO` fallback |

#7–#10 (docs/test claims) are addressed by the honest satellite-count handling
in `gpsinfo.rs` (0 or omitted, never guessed) and the host test suite.

Uplink: **GPS + internet both via the SIM7600**. The ESP32's own WiFi/BT radio
is unused. The channel is a **hardware switch** on GPIO10, sampled on every
wake (`read_mode()` in `bin/main.rs`):

| Switch | Channel | Pros | Cons |
|---|---|---|---|
| open / not fitted (pin HIGH) | HTTP via `AT+HTTP` to Adafruit IO | effectively free per report, full JSON point (lat/lon/age/time), map renders itself | needs a data SIM with credit, LTE data coverage and a PDP context; dies where data is weak |
| closed to GND (pin LOW) | SMS to `owner` | works on voice-grade coverage, no APN/data plan, arrives even with no mobile data | billed per message (so a slower cadence), 160-char text instead of a point, nothing renders it |

Because SMS costs money per report, the cadence is channel-dependent:
`SEND_MOVING_MS`/`SEND_IDLE_MS` (60 s / 15 min) for HTTP,
`SEND_MOVING_SMS_MS`/`SEND_IDLE_SMS_MS` (5 min / 1 h) for SMS — both guesses
until Telkomsel's per-SMS tariff is checked.

Flipping the switch takes effect at the next wake and pulls the next report
forward, so the new channel can be seen working. Set to SMS with no `owner`
configured, the firmware logs `sms=disabled owner_not_configured fallback=http`
and sends over HTTP rather than going silent. `MODE_SWITCH_FITTED = false` in
`config.rs` ignores the pin and uses `REPORT_VIA_DEFAULT`.

TLS is not enabled yet; the AIO key travels in the URL query string over plain
HTTP (see Known limitations).

## Stack

- `esp-hal` 1.2.2 (`unstable`) — drivers, deep sleep, `#[ram]` persistent statics
- `esp-rtos` 0.4 (embassy) — async runtime
- Modem-side `AT+HTTP` for the uplink (no TCP/IP stack on the ESP32). PPP was
  evaluated on hardware and abandoned: `ATD*99***1#` connects but the first
  request is reset with zero bytes returned on this carrier/firmware.
- no allocator, no TLS — plain HTTP POST, `heapless` strings only

## Building

Toolchain: stable, target `riscv32imc-unknown-none-elf` (pinned in
`rust-toolchain.toml`; `.cargo/config.toml` sets it as the default build
target).

```sh
nix develop -c bash -c 'cd firmware_rs && cargo build'   # or: cd firmware_rs && cargo build
cargo test --no-default-features --target x86_64-unknown-linux-gnu   # host tests
```

⚠️ The host test command **must** pass the explicit host target: esp-generate's
`.cargo/config.toml` makes the riscv target the default, and `cargo test`
without `--target` would try to link `std` into `no_std`.

Lints, for the same reason, are two commands — `cargo clippy --all-targets`
alone tries to build the test harness for the bare-metal target and buries you
in bogus "can't find crate for `std`" errors:

```sh
cargo clippy --bins                                                   # firmware
cargo clippy --no-default-features --target x86_64-unknown-linux-gnu --all-targets
cargo fmt --check
```

Both are warning-free, and `stack-size-threshold` in `.clippy.toml` is raised
to 2048 (from esp-generate's 1024) because the report path legitimately holds
the AT line buffer and, on the HTTP leg, the URL plus the JSON point.

### Flashing

With Nix (recommended — toolchain and `espflash` pinned by
[`../flake.nix`](../flake.nix), from the repo root):

```sh
nix run .#flash     # builds, flashes /dev/ttyACM0, attaches the monitor
nix run .#monitor   # monitor only
```

Bench probes (flash with espflash, capture serial separately — `espflash
--monitor` needs an interactive TTY):

```sh
cd firmware_rs
cargo build --bin modem_probe   # raw AT/UART link, no SIM/antenna needed
cargo build --bin http_probe    # module-side AT+HTTP POST to Adafruit IO
cargo build --bin net_probe     # same path through the async driver + uplink.rs
cargo build --bin mode_probe    # uplink mode switch (GPIO10) level + channel
espflash flash --chip esp32c3 target/riscv32imc-unknown-none-elf/debug/<bin>
```

Without Nix, install `espflash` and from `firmware_rs/`:

```sh
cargo build
espflash flash --chip esp32c3 --monitor target/riscv32imc-unknown-none-elf/debug/firmware_rs
```

The C3 SuperMini programs over its native USB Serial/JTAG (`/dev/ttyACM0`); no
BOOT button is needed as long as the current app doesn't wedge USB. On Linux
you must be in the `dialout` group (udev grants `rw` to it).

Verified flash (2026-10-29): ESP32-C3 rev v0.4, 4MB, boot + first-cycle run OK.

### Configuration

- Board pins, cadences and thresholds live in [`src/config.rs`](src/config.rs).
- Adafruit IO + SIM settings live in [`adafruit.toml`](adafruit.toml) (copy from
  `adafruit.toml.example`): `key`, `user`, `host`, `port`, feed names, optional
  `owner` (SMS), and `apn` (carrier PDP context, e.g. `internet` for Telkomsel).
  The build script turns them into compile-time constants; edit the TOML, not
  the source. `adafruit.toml` is gitignored — never commit a real key.

## Pin map (must match [`../docs/hardware.md`](../docs/hardware.md))

Full wiring tables, voltage/power notes, and the sensor/modem pad-by-pad
pinout live in [`../docs/hardware.md`](../docs/hardware.md). Quick reference:

| C3 pin | Function | Direction / notes |
|---|---|---|
| GPIO0 | LIS2DH **INT1** (RTC wake pin) | Input, active-high, internal pull-down. **Required for motion wake**; wire sensor INT1 pad here, not INT2. Without it the tracker only wakes on timers. |
| GPIO4 | UART1 TX → modem RXD (HAT pin 4) | Output, 3.3 V, 115200 8N1. |
| GPIO5 | UART1 RX ← modem TXD (HAT pin 3) | Input, 3.3 V. |
| GPIO6 | N-MOSFET gate → modem PWRKEY | Output, idle LOW. Optional; **never** connect GPIO6 directly to PWRKEY. Bench auto-power build leaves it unconnected. |
| GPIO8 | I²C SDA → LIS2DH SDA | 3.3 V open-drain; onboard GPIO8 LED must be removed first; pull up to 3V3. Strapping pin. |
| GPIO9 | I²C SCL → LIS2DH SCL | 3.3 V open-drain; pull up to 3V3. Strapping/BOOT pin. |
| GPIO10 | Uplink mode switch to GND | Input, internal pull-up; open = HTTP, closed = SMS (optional). |
| GPIO18/19 | USB Serial/JTAG D−/D+ | Reserved for flashing/monitor (`/dev/ttyACM0`). |
| 3V3 | LIS2DH VCC + HAT VCCIO | Regulated 3.3 V only; never connect a 4.2 V cell directly. |
| 5V/VBUS | Modem supply | 3.4–4.3 V / 2 A burst capable via HAT USB or battery boost; **not** C3 3V3, never two 5 V sources at once. |
| GND | Common ground | Mandatory across C3, LIS2DH, HAT and power source. |

LIS2DH I²C address: **0x18** (SDO/SA0 low; bench-verified 2026-11-05,
`WHO_AM_I=0x33`; `0x19` if SA0 is high, but production `IMU_ADDR` is `0x18`).

## Runtime model

- One task, no spawned futures that outlive a wake. A report wake borrows the
  modem UART, runs `AT+HTTP` (init → set URL/body → `HTTPACTION` → term), and
  returns before sleeping. No PPP session, no DNS-in-AT-context handoff.
- Wake causes (`wakeup_cause()`): GPIO = motion (IMU INT1), Timer = heartbeat.
  Every non-power-on wake classifies motion and checks the report deadline, so
  motion wakes normally never touch the modem, but an overdue report still runs
  even during a burst of GPIO wakes or simultaneous GPIO+Timer causes.
- A hardware RTC timer (ms since power-up) keeps running through deep sleep.
  The persisted `rtc_anchor_ms` records when sleep was entered, so every wake
  advances `mono_ms` by the real elapsed time (timer and GPIO alike); awake
  `Instant` deltas are added before sealing.
- Cadences advance only on a successful send; failures retry after 60 s.
  Deep sleep always clamps to ≥ 2 s (the RTC deadline panics if too near) and
  ≤ 1 h; that upper clamp is the heartbeat backstop when the IMU is silent.
- The mode switch is read with the internal pull-up, then dropped to
  `Pull::None` before sleep: a closed switch across the ~45 kΩ pull-up draws
  ~73 µA, more than the entire sleep budget. Three samples 2 ms apart debounce
  it; a disagreeing read keeps the previous channel. Selecting SMS without a
  configured `owner` resolves to HTTP *before* bring-up, so the APN is set and
  the HTTP cadence is used.
- Satellite count is reported only when a fix actually carried it — 0 or
  omitted otherwise (issue #7).
- Modem power-on is idempotent (probe before pulse); power-off prefers
  `AT+CPOF`, with a PWRKEY pulse as fallback. Every report exit that may have
  left the modem powered runs best-effort shutdown before sleeping.
- UART writes loop over short FIFO writes; SMS waits for the bare `>` prompt
  byte (no trailing newline), and HTTP sends exactly the declared
  `AT+HTTPDATA` length then waits for `+HTTPACTION` without consuming an
  interleaved `OK` first.

## Bench checklist (before trusting any of it)

1. **UART + modem link**: `modem_probe` — `AT`/`ATI`/`AT+CGMR` answer, `+CPIN`
   READY with a SIM, `+CSQ`/`+CREG`/`+CPSI` show registration. ✔ 2026-11-05.
2. **AT+HTTP uplink**: `http_probe` or `net_probe` — `+HTTPACTION: 1,200,...`
   and the point lands in the Adafruit feed. ✔ 2026-11-05. Note: `AT+HTTPINIT`
   errors if a prior session is open (term + retry), the param is `CONTENT`
   (not `CONTENTTYPE`) on this firmware, and `AT+HTTPREAD` after POST returns
   ERROR — status comes from `+HTTPACTION`.
3. **PPP (diagnostic only)**: `dial_probe`/`net_probe`'s PPP history confirmed
   the carrier resets port-80 traffic on this path; do not use PPP for the
   uplink.
4. **INT1 wake**: verify the IMU actually wakes the chip (GPIO0 path). If not,
   rewire to a different RTC-capable pin and change the GPIO binding in
   `src/bin/main.rs` (and the probes); the `config::IMU_INT1` value is
   documentation only. The pull-down on the wake pin is load-bearing — a
   floating pad wakes immediately and forever. Also verify `INT1_SRC` IA stays
   low at rest: the driver enables the INT1 high-pass filter so gravity does
   not hold the interrupt asserted; threshold LSB is 16 mg at ±2 g.
5. **`AT+CPOF`**: confirm the module powers down and that the next `AT` probe
   (not PWRKEY) is the right recovery after it.
6. **RTC memory**: verify `mono_ms` advances across sleeps by comparing two
   consecutive report timestamps.
7. **Full image report**: flash `firmware_rs`, capture serial, confirm a live
   `http=200` report with real GNSS coordinates lands in the feed.
8. **SMS body length** (if using SMS fallback): keep reports under 160 chars.

## Known limitations

- **No TLS.** Plain HTTP: the Adafruit key is in the URL query string and the
  body is in the clear (operators encrypt at the link layer only). Enabling TLS
  means probing `AT+HTTPSSL=1` + `AT+CSSLCFG` on this firmware (issue #16) or
  adding a TLS-capable path — not done yet.
- **PPP unusable on this path.** `ATD*99***1#` negotiates but port-80 requests
  were reset with no response (2026-11-05, Telkomsel). The module-side `AT+HTTP`
  stack works reliably; keep PPP probes as diagnostics only.
- **No WiFi/BT.** Intentional — the modem is the radio.
