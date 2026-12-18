# Modem quirks — SIM7600CE-T, firmware LE20B05SIM7600M22

Module: Waveshare SIM7600X 4G & LTE Cat-1 HAT (uses SIM7600CE).
Reference: https://www.waveshare.com/wiki/SIM7600X_4G_%26_LTE_Cat-1_HAT

Verified against the live module over USB. The parsers in
`firmware_rs/src/at.rs` encode all of these — if you write your own transport,
read this first:

- **The probed AT data commands all fail.** `AT+CIPSOCK`, `AT+CIPSTART`,
  `AT+CIPSTATUS`, `AT+CIFSR`, all `AT+CHTTP*`, all `AT+CMQ*` return `ERROR` on
  this module — but the probe was not exhaustive: SIM7600 also documents
  `AT+NETOPEN`/`AT+CIPOPEN` and `AT+CMQTT*` sets that we did not test. What is
  certain: SMS and `AT+CDNSGIP` work, and the module-side **`AT+HTTP*`**
  service (`AT+HTTPINIT`/`HTTPPARA`/`HTTPDATA`/`HTTPACTION`/`HTTPTERM`) does
  work — `firmware_rs/` uses it for the internet uplink. PPP (`ATD*99***1#`)
  is a separate, unusable data path on this carrier/firmware (see below).
- **GNSS is `AT+CGPS` / `AT+CGPSNMEAPORTCFG`, not `AT+CGNSPWR`.** Every standard
  GNSS form errors on this firmware.
- **`AT+CGPSNMEAPORTCFG=3` is a trap** — it routes NMEA onto the AT port and
  wedges the command channel. Use port 1.
- **With `ATE0`, action-form commands return bare values** — `AT+CGMM` →
  `SIM7600CE-T`, no `+CGMM:` prefix, with leading blank lines. A parser that
  only looks for prefixed lines silently returns nothing for identity.
- **`+CPIN`/`+CEREG` must not be treated as unsolicited result codes**, or the
  reply to the query that asked for them gets discarded.
- **`AT+CIFSR` is broken**; use `AT+CGPADDR`.

## Verified over USB (bench, 2026-10-31)

Port mapping on the composite device (`1e0e:9001`, six interfaces):

- `/dev/ttyUSB3` — primary AT port. `AT+CGMM` → `SIMCOM_SIM7600CE-T`,
  APN `cmnet`, registered on Telkomsel. Earlier PPP dial (`ATD*99***1#`) reached
  `CONNECT` and IPCP on the bench, but on the target carrier port-80 traffic on
  that path was reset with zero bytes returned; **PPP is diagnostic only, not
  the uplink.**
- `/dev/ttyUSB4` — secondary AT port (also answers `AT`).
- GNSS: `AT+CGPS=1` then poll `AT+CGNSSINFO` returns a live fix, e.g.
  `2,...,0613.04xx,S,10647.60xx,E,311026,1616xx,...` (≈ 6.13°S 106.48°E).
- Do **not** use `AT+CGPSNMEAPORTCFG=3` (wedges the AT channel); port 1 is safe.
- On firmware LE20B05SIM7600M22, `AT+CGNSSINFO` prefixes four status fields before
  lat/N/S/lon/E/W (`status,sats_used,sats_view,fix_mode,`); parse by locating the
  hemisphere markers, not by fixed index. `AT+CGPS=1` returns `ERROR` if GNSS is
  already on (idempotency must probe `AT+CGPS?` first).
- `AT+CGMR` is prefixed (`+CGMR: LE20B05SIM7600M22`); `AT+CGMI`/`AT+CGMM` are bare.
- **AT+HTTP quirks on this firmware:** `AT+HTTPINIT` can `ERROR` if a session is
  left open (send `AT+HTTPTERM` then retry); the content parameter is
  `AT+HTTPPARA="CONTENT","application/json"` (`CONTENTTYPE` errors); custom
  headers are unavailable via `HTTPPARA`, so the Adafruit key travels as the
  `X-AIO-Key` query parameter; `AT+HTTPREAD` after a POST may return `ERROR`,
  so success comes from the `+HTTPACTION: <method>,<status>,<len>` URC.

## Adafruit IO sink (configured 2026-10-31)

- Host `io.adafruit.com:80` (plain HTTP; no TLS in firmware). Key travels as the
  `?X-AIO-Key=<key>` query parameter (see `adafruit.toml`).
- Feed: `location` (JSON point with `value`, `lat`, `lon`, `created_at`).
- Path: `/api/v2/<user>/feeds/location/data`.
- Verified end-to-end over `AT+HTTP` (POST returns 200 and data appears in the
  feed).

Use `ttyUSB3` for any bench AT/PPP work; the CP2102 bridge on `/dev/ttyUSB0`
is separate and not needed for the modem.

## On third-party libraries

TinyGSM and the community SIM7600 libraries assume a working `AT+CIPSOCK`/
`AT+CIPSTART`. On this module those commands fail, so their network paths are
dead on arrival here. `firmware_rs/` bypasses the broken AT data layer and runs
its uplink through the module's own `AT+HTTP` stack (no TCP/IP stack on the
ESP32, no PPP); its AT transport was written against this module's actual
verified behaviour.
