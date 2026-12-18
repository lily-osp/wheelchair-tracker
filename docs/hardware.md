# wheelchair-tracker hardware

Modem module: Waveshare SIM7600X 4G & LTE Cat-1 HAT (SIM7600CE).
Reference: https://www.waveshare.com/wiki/SIM7600X_4G_%26_LTE_Cat-1_HAT

The pin map applies to `firmware_rs/` (the firmware in this repo). Verify
against the silkscreen on your board — C3 SuperMini pinouts differ between
sellers. GPIO18/19 are the USB Serial/JTAG pair and are unusable if you program
over USB, which is the only programming path on this board. The constants in
`firmware_rs/src/config.rs` document the canonical assignment; esp-hal binds
pins by concrete peripheral type in `src/bin/main.rs` and the probe binaries,
so update those bindings too if you rewire a pin.

## Pinout

### ESP32-C3 SuperMini

| Pin | Function in this build | I/O / level | Wiring notes |
|---|---|---|---|
| GPIO0 | LIS2DH **INT1** motion wake input | Input, active-high, internal pull-down | **Required for deep-sleep motion wake.** Wire the sensor's `INT1` pad here (not `INT2`). RTC wake-capable; firmware arms high-level wake with the low-power path. Without this wire the tracker still runs on timer/heartbeat wakes, but has no motion-gated wake. |
| GPIO1 | unused | — | Leave unconnected. |
| GPIO2 | unused | — | Strapping pin; leave unconnected. |
| GPIO3 | unused (alternate RTC wake pin) | — | Could be used as the wake input only after changing the GPIO binding in `main.rs`/probes; not used now. |
| GPIO4 | UART1 TX → SIM7600 HAT **RXD** (header pin 4) | Output, 3.3 V | Crossed UART: C3 TX must go to modem RX; 115200 8N1. |
| GPIO5 | UART1 RX ← SIM7600 HAT **TXD** (header pin 3) | Input, 3.3 V | Crossed UART: C3 RX from modem TX. |
| GPIO6 | N-MOSFET gate → modem **PWRKEY** | Output, idle **LOW** | Optional; only with an external N-MOSFET (source to GND, drain to PWRKEY, gate to GPIO6). **Never wire GPIO6 directly to PWRKEY.** Current bench auto-power build has no MOSFET and leaves GPIO6 unconnected; the floating gate is harmless. |
| GPIO8 | I²C **SDA** → LIS2DH SDA | Bidirectional/open-drain, 3.3 V | Remove the onboard GPIO8 LED first (see below). Strapping pin — I²C pull-up holds it high at reset. External 4.7–10 kΩ pull-up to 3V3 if the sensor breakout lacks one. |
| GPIO9 | I²C **SCL** → LIS2DH SCL | Output/open-drain, 3.3 V | Strapping/BOOT pin — keep pulled high at reset; don't let a slave hold it low during boot. |
| GPIO10 | uplink mode switch input | Input, internal pull-up (~45 kΩ) | SPST switch to GND. Open/high = HTTP; closed/low = SMS. See [Uplink mode switch](#uplink-mode-switch). |
| GPIO18 / GPIO19 | USB D− / D+ Serial/JTAG | USB | Reserved for flashing and serial monitor (`/dev/ttyACM0`); do not connect sensors or modem signals here. |
| 3V3 | Regulated 3.3 V rail | Power | Powers the C3, LIS2DH VCC, and HAT VCCIO (logic reference). Never connect a Li-ion cell (4.2 V) directly here. |
| 5V / VBUS | Modem supply rail | Power | Bench: HAT 5V/VBUS header or HAT USB VBUS. Battery build: boost to 4.0 V capable of 2 A bursts into the modem VBAT/HAT 5V input. **Not** the C3 3V3 rail. Never connect header 5V and HAT USB VBUS at the same time. |
| GND | Common ground | Power | Mandatory common ground between C3, LIS2DH, HAT, battery/boost, and any USB source. |

### LIS2DH / LIS3DH-family accelerometer

| Sensor pad | To | Notes |
|---|---|---|
| VCC / VDD | C3 **3V3** | 3.3 V only; sensor draws µA in low-power 10 Hz mode. |
| GND | Common **GND** | Same ground as the C3 and modem. |
| SDA | C3 **GPIO8** | I²C data, 3.3 V logic. |
| SCL | C3 **GPIO9** | I²C clock, 3.3 V logic. |
| **INT1** | C3 **GPIO0** | **Required for motion wake.** Push-pull active-high interrupt output. Firmware routes `IA1` to INT1 (`CTRL_REG3=0x40`) and arms GPIO0 as a high-level deep-sleep wake source. Do **not** wire INT2 to GPIO0 instead. |
| INT2 | No connect | Not used by this firmware; leave unconnected. |
| SA0 / SDO | GND (low) | Gives I²C address **0x18** (bench-verified 2026-11-05, `WHO_AM_I=0x33`). If the pad is tied high the address is `0x19`; the production firmware uses `IMU_ADDR=0x18`, while `imu_probe`/`sleep_wake_probe` scan both. |

**I²C alone is not enough for motion wake.** It provides configuration and
acceleration samples, but the C3 cannot know the chair moved while in deep
sleep unless the sensor's `INT1` pad reaches GPIO0. Diagnostic signature of a
missing INT1 wire: while shaking, `imu_probe` shows `INT1_SRC` setting `IA`
(bit `0x40`, e.g. `0x6A`) but `int1_gpio0=false` never changes; with the wire
present GPIO0 reads high when IA asserts.

Interrupt configuration written by the driver: low-power 10 Hz (`CTRL_REG1=0x2F`),
high-pass filter routed to INT1 (`CTRL_REG2=0x01`) so static gravity does not
hold the interrupt asserted, `INT1_CFG=0x3F` (both directions on all axes),
threshold 16 mg/LSB (`IMU_THRESHOLD=16` → ~256 mg), 2-sample duration, latched
until `INT1_SRC` is read (`CTRL_REG5=0x08`), output data unfiltered for the
magnitude check (`CTRL_REG4=0x80`, BDU, ±2 g).

### Waveshare SIM7600X HAT / SIM7600CE-T modem

| HAT signal | To | Notes |
|---|---|---|
| HAT control header pin **3 TXD** (module out) | C3 **GPIO5** (UART1 RX) | 3.3 V logic (VCCIO = 3.3 V); 115200 8N1. |
| HAT control header pin **4 RXD** (module in) | C3 **GPIO4** (UART1 TX) | Crossed pair with TXD above. |
| HAT control header pin **2 GND** | Common **GND** | Mandatory. |
| HAT control header pin **1 5V** | Modem supply | Bench: HAT 5V/VBUS or HAT USB VBUS; battery build: boost 4.0 V ≥2 A pulse. Never feed modem from C3 3V3. Never connect two 5 V sources at once. |
| HAT control header pin **15 PWR** | Auto-power jumper | Current bench has **PWR↔3V3 fitted** for auto power-on; leave FLIGHT, P4 and P6 open. With an N-MOSFET PWRKEY circuit fitted instead, GPIO6 drives the gate (idle LOW, 1500 ms HIGH pulse pulls PWRKEY low). |
| HAT **PWRKEY** | Optional N-MOSFET drain | PWRKEY idles high via pull-up to VBAT and powers the module when pulled low ~1.5 s. Use 2N7002/AO3400: source GND, drain PWRKEY, gate GPIO6. Never drive directly from the C3. |
| HAT **VCCIO** | **3.3 V** | Jumper on older boards / solder bridge on newer; verify modem TXD idle is ~3.3 V, not 5 V or 1.8 V. |
| HAT **UART selection jumper** | **B** | `B` = module ↔ host header (required wiring above). `A` = host header ↔ CP2102; `C` = module ↔ CP2102 for PC AT console. With `B`, the HAT USB-to-UART bridge no longer reaches the modem. Fit both caps in the two `B` positions. |
| HAT **USB port** | CP2102 only / power | With jumper B, HAT USB is a USB-UART to the header, not the modem. Its VBUS feeds the HAT 5 V rail; do not also feed header 5V. |
| HAT **SIM slot** | SIM card | Required for network/HTTP/SMS; absent card gives `+CME ERROR: SIM not inserted` and `bring_up`/registration fail (GNSS polling itself still runs). |
| HAT **GNSS antenna connector** | GNSS antenna | Required for any fix; mount with sky view, away from metal/boost inductor/cell. Cold-start TTFF ~35–60 s. |

The same UART pair is also on the HAT 40-pin header at pin 8 (TXD) and pin 10
(RXD). The module is a SIM7600CE-T (LTE Cat-1); AT port quirks and `AT+HTTP`
behaviour are documented in [`modem-quirks.md`](modem-quirks.md).

### Uplink mode switch

Optional SPST slide/toggle switch between **GPIO10** and **GND**:

| Switch state | GPIO10 sampled level | Effective channel | Cadence (moving / parked) |
|---|---|---|---|
| Open, or switch not fitted | HIGH (internal pull-up, then released before sleep) | HTTP via `AT+HTTP` to Adafruit IO | 60 s / 15 min |
| Closed to GND | LOW (debounced 3 samples, 2 ms apart) | SMS to `owner`; falls back to HTTP if `owner` is empty (with APN configured) | 5 min / 1 h |

No external resistor is needed for the switch: the firmware enables the
internal pull-up only while sampling and drops it to `Pull::None` before deep
sleep, because a closed switch across the ~45 kΩ pull-up draws ~73 µA — more
than the whole sleep budget. If the open pad floats in your environment, fit an
external 1 MΩ pull-up to 3V3 (~3 µA) instead. The switch is read on every wake,
so a flip takes effect at the next wake (at most one watchdog period, 1 h) and
pulls the next report forward.

### Minimum wiring checklist

- [ ] **IMU:** `VCC→3V3`, `GND→GND`, `SDA→GPIO8`, `SCL→GPIO9`, **`INT1→GPIO0`**
      (required for motion wake), `INT2→NC`, `SA0/SDO→GND` (address `0x18`).
- [ ] **Modem:** HAT jumper on **B**, `VCCIO=3V3`, `TXD(pin 3)→GPIO5`,
      `RXD(pin 4)→GPIO4`, `GND(pin 2)→GND`, `5V(pin 1)` from HAT USB VBUS or
      battery boost (not C3 3V3), `PWR↔3V3` for auto-power or MOSFET gate on
      GPIO6, SIM card fitted, GNSS antenna attached.
- [ ] **Mode switch (optional):** SPST between GPIO10 and GND; open = HTTP,
      closed = SMS.
- [ ] **USB:** GPIO18/19 left reserved for the C3 native USB Serial/JTAG port.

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
  (module out), `4` RXD (module in), `15` PWR. Leave FLIGHT, P4 and P6 open.
  The same pair is on the 40-pin header at pin 8 (TXD) and pin 10 (RXD).
- Current bench build has **no PWRKEY MOSFET**: keep **PWR↔3V3** fitted for
  auto power-on and leave the GPIO6 gate unconnected (the firmware pulses it
  harmlessly when the first `AT` probe fails). With a MOSFET fitted, wire
  GPIO6→gate, source→GND, drain→PWRKEY as in the pinout table.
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
3. **Motion threshold tuning + INT1 wire check.** The firmware enables the
   INT1 high-pass filter so static gravity is ignored; `INT1_CFG=0x3F` covers
   both directions on all axes. The threshold register is 16 mg/LSB at ±2 g
   (`IMU_THRESHOLD` = 16 is ~256 mg). Flash `imu_probe` and shake/tilt: the
   `INT1_SRC` `IA` bit (bit 6, `0x40`) must assert **and** `int1_gpio0` must
   read `true`. If `IA` asserts but `int1_gpio0` stays false, the sensor INT1
   pad is not reaching GPIO0 (wrong pin/INT2/missing jumper). At rest `IA` and
   GPIO0 should stay low. Then flash `sleep_wake_probe`, let it sleep, and
   shake/tilt to confirm it prints `WAKE=GPIO` and stays awake. Verify on the
   actual chair, not a desk.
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
