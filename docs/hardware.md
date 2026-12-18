# wheelchair-tracker hardware

Modem module: Waveshare SIM7600X 4G & LTE Cat-1 HAT (SIM7600CE).
Reference: https://www.waveshare.com/wiki/SIM7600X_4G_%26_LTE_Cat-1_HAT

The pin map applies to `firmware_rs/` (the firmware in this repo). Verify
against the silkscreen on your board — C3
SuperMini pinouts differ between sellers. GPIO18/19 are the USB Serial/JTAG pair
and are unusable if you program over USB, which is the only programming path on
this board.

| C3 | To | Note |
|---|---|---|
| GPIO0 | LIS2DH INT1 | active-high wake input, internal pull-down (RTC wake pin) |
| GPIO4 | modem RXD | UART TX |
| GPIO5 | modem TXD | UART RX |
| GPIO6 | PWRKEY gate | optional; N-MOSFET gate, **not** PWRKEY direct |
| GPIO8 | LIS2DH SDA | onboard LED — remove it (see below) |
| GPIO9 | LIS2DH SCL | |
| GPIO10 | uplink mode switch | SPST to GND: open = internet/HTTP, closed = SMS |
| 3V3 | LIS2DH VCC | fine, draws µA |
| 5V/VBUS | modem VBAT via boost | **not** 3V3 |
| GND | everything | mandatory common ground |

## Uplink mode switch

One SPST (slide or toggle) switch between GPIO10 and GND picks the reporting
channel, so the mode can be changed on the chair without reflashing:

- **Open** (or no switch fitted) — internal pull-up holds the pin high — the
  tracker reports over mobile **data** (`AT+HTTP` to Adafruit IO). Near-free
  per report and carries a full point, but needs a data SIM with credit and
  usable LTE data coverage.
- **Closed to GND** — the tracker reports by **SMS** to `owner`. Works wherever
  voice-grade coverage reaches and needs no APN or data plan, but each message
  is billed and carries only a 160-char text, so the firmware uses a slower
  cadence (5 min moving / 1 h parked instead of 60 s / 15 min).

No external resistor is needed: the firmware samples with the internal pull-up
and then releases it before sleep, because a closed switch across the ~45 kΩ
pull-up would draw ~73 µA — more than the whole deep-sleep budget. If a board
ever reads the pad as floating in sleep, fit an external 1 MΩ pull-up to 3V3
(~3 µA) instead.

The switch is read on every wake, so a flip takes effect at the next wake (at
most one watchdog period, 1 h) and pulls the next report forward.

PWRKEY idles high on a pull-up to VBAT and the module powers on when pulled low
~1.5 s. Drive it through a 2N7002/AO3400; the C3 must only touch the gate.

The modem cannot be powered from the C3's 3.3 V rail. VBAT needs 3.4–4.3 V and
the radio pulls close to 2 A in transmit bursts. On 3V3 it browns out mid-burst
and drops off the network, and it will fail USB enumeration outright.

## Remove the onboard LED — do this first

The C3 SuperMini LED on GPIO8 draws 1.3–2 mA. Continuous:

```
2 mA × 3.3 V × 24 h  = 570 J/day   (370 J/day at 1.3 mA)
5 µA × 3.3 V × 24 h  = 1.43 J/day
```

The LED is roughly **260–400× the C3 sleep budget** — it will dominate battery
life no matter how good the motion gating is.

Options, best first:

1. **Desolder the LED.** Cleanest, and frees GPIO8 for I²C.
2. **Remove the series resistor**, then drive GPIO8 low so the LED stays dark.
   GPIO8 then reads low, which is safe for I²C only if it is not driving SDA —
   so pick a different pin for SDA instead.
3. Drive GPIO8 high permanently. Saves nothing if the LED is between the pin and
   a rail that lights it on high — on this board the LED is active-low, so
   driving high does turn it off. This costs nothing and frees nothing.

Verify with a multimeter in series before and after. Do not trust the silkscreen
for which polarity is which.

## Power budget

| Item | Current | Notes |
|---|---|---|
| C3 deep sleep | ~5 µA | the design target |
| C3 active | ~30 mA | during a GNSS read cycle |
| LIS2DH low-power | ~3 µA | 10 Hz ODR, threshold interrupt armed |
| SIM7600 idle | ~10 mA | registered, PSM off |
| SIM7600 GNSS acquisition | ~120 mA | **~35 s** cold start |
| SIM7600 TX burst | up to 2 A | milliseconds, but must not brown out |

One GNSS fix:

```
35 s × 120 mA × 3.3 V ≈ 13.9 J
```

A full day at the 5 µA C3 target is about 1.4 J (1.4 + 0.9 J with the LIS2DH
sleeping too). **One cold fix costs about 10 days of C3-only sleep (~6 days
with the sensor).** This modelled ratio is why the firmware never acquires
while parked, and why it reports a stale cached fix instead of re-fixing.

The shipping firmware uses LIS2DH INT1 deep-sleep wake; `POLL_MS` is only a
conservative accounting increment for a motion wake, not a 5 s polling loop.

## Battery

Li-ion cell + boost to 4.0 V, sized for the two supplies separately:

- **C3 + LIS2DH** run from a regulated 3.3 V rail. Never connect a full 4.2 V
  cell to the C3 3V3 pin.
- **Modem** needs a boost converter that holds 4.0 V under a 2 A burst. A
  marginal one is the single most common cause of "it works on the bench but not
  in the chair" — brownouts look like flaky registration, not like power faults.

The modem must be switched **hard** to save power, or its ~10 mA idle will
outweigh everything else combined. This is not implemented yet — see the open
items below.

## GNSS antenna

Required, not optional. Without one there is no fix at all, not degraded
accuracy. Must be mounted clear of the chair's frame and any body — a metal
wheel or frame will attenuate badly. Keep it away from the boost converter's
inductor and the Li-ion cell.

## Module notes (Waveshare SIM7600X HAT)

- UART is 3.3 V/5 V compatible; the ESP32-C3's 3.3 V rail is fine.
- New-version boards auto-power when PWR is shorted to 3V3; if your board
  does this, `ensure_modem_on()` probes first and skips the PWRKEY pulse.
  Otherwise pulse PWRKEY ~1 s via the N-MOSFET gate.
- **UART selection jumper (A/B/C).** The HAT routes the module UART to one
  destination at a time, so the choice is exclusive:
  - `A` — host header ↔ CP2102: log in to a Pi through the HAT's USB port.
  - `B` — module ↔ host header: **use this**, it is the wiring above.
  - `C` — module ↔ CP2102: AT console from a PC over the HAT's USB port.

  `B` occupies two positions on the 2×4 header, one per column; move both
  caps. With `B` the HAT's USB-to-UART port no longer reaches the modem, so
  PC-side AT debugging needs `C` temporarily.
- **VCCIO must be 3.3 V** (solder bridge on newer boards, jumper on older
  ones). Measure the idle level on the modem TXD pin: it should sit near
  3.3 V, not 5 V and not 1.8 V.
- The USB-to-UART port's VBUS feeds the same 5 V rail as the header, so the
  HAT can be powered from that port with only GND/TXD/RXD going to the C3.
  Never connect two 5 V sources (header pin 1 plus USB) at the same time.
- Control header pinout (silkscreen names): `1` 5V, `2` GND, `3` TXD
  (module out), `4` RXD (module in), `15` PWR. Leave PWR, FLIGHT, P4 and P6
  open. The same pair is on the 40-pin header at pin 8 (TXD) and pin 10
  (RXD).
- Current bench build has **no PWRKEY MOSFET**: keep PWR↔3V3 fitted for auto
  power-on, PWR↔D6 and Flight↔D4 open, and GPIO6 unconnected. The firmware
  still pulses GPIO6 when the first `AT` probe fails, which is harmless with
  the gate floating.
- Cold-start TTFF is about 1 minute in the open; the firmware's
  `FIX_DEADLINE_MS` (45 s) may need raising for a truly cold module.
- GNSS antenna required; place the module label-side down in the open.

## Bench checklist

Run in this order; each step gates the next. `firmware_rs/` covers all of
these via its own code paths (`lis2dh::probe`, `sim7600::position`).

0. **UART link.** `nix run .#probe` flashes the standalone AT probe. It needs
   no SIM and no antenna: `AT`, `ATI` and `AT+CGMR` answering is the pass
   condition. `+CME ERROR: 10` from `AT+CPIN?` (empty slot) and `+CSQ: 99,99`
   are the correct replies without a card and antenna.
1. **I2C scan.** The bus must list `0x18` on this bench (SA0/SDO low,
   bench-verified; `0x19` if SA0 is high). Nothing works until this passes.
2. **LIS2DH register readback.** Confirm `WHO_AM_I` returns `0x33` and that
   `OUT_X_L` changes when you tilt the device. Static readings mean the driver
   or the address is wrong, not the sensor.
3. **Motion threshold tuning.** The firmware enables the INT1 high-pass filter
   so static gravity is ignored; `INT1_CFG=0x3F` covers both directions on all
   axes. The threshold register is 16 mg/LSB at ±2 g (`IMU_THRESHOLD` = 16 is
   ~256 mg). At rest `INT1_SRC` IA and GPIO0 must stay low; shake/tilt and
   confirm the interrupt fires and classifies. Verify on the actual chair, not
   a desk.
4. **GNSS acquisition.** Confirm a fix arrives via `AT+CGNSSINFO` (needs outdoor
   sky view; indoors this will not succeed and that is expected).
5. **SMS round trip.** Verify a ping arrives before trusting SMS on battery:
   the firmware waits for the bare `>` prompt, sends the body, and requires
   `+CMGS` plus `OK`.
6. **Mode switch.** Flash `mode_probe`: open reads `level=high via=http`,
   closed reads `level=low via=sms`. Then confirm on `firmware_rs` that a
   report actually goes out over each channel, and re-measure sleep current
   with the switch **closed** — a pull-up left enabled shows up as ~73 µA.
7. **AT+HTTP uplink**. Flash `http_probe`/`net_probe`: `+HTTPACTION: 1,200,...`
   and the point appears in the Adafruit feed. ✔ 2026-11-05 over the ESP32
   UART (SIM7600CE-T, Telkomsel). `PPP` (`ATD*99***1#`) was exercised but
   port-80 traffic was reset on this path — do not use PPP. See
   `firmware_rs/README.md`.
8. **Current draw.** Measure deep-sleep current with the LED removed. If it is
   above ~50 µA something else is awake — check for a floating pin or the modem
   not entering sleep.
9. **Endurance.** Log a full day parked, then a full day moving, and measure
   actual cell drain. Compare against the modelled budget before shipping.

## Open items

- **Modem VBAT load switch is not installed.** The firmware powers the module
  down at the AT/PWRKEY level (`AT+CPOF` with a PWRKEY-pulse fallback in
  `firmware_rs/`), but cutting VBAT entirely needs a load switch plus
  re-registration time — separate piece of work. Until then the module's own
  power-down is what the budget assumes.
- **Intervals are unvalidated against real costs.** 60 s while moving is a
  plausibility guess, not a calculation from Telkomsel's actual tariff. Check
  the per-SMS price and recalculate before committing.
- **Motion thresholds are untuned** and depend entirely on how the sensor is
  mounted relative to the frame.
