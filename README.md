# Ford Focus Mk1 (2002) — J1850 PWM / Ford SCP bus reverse engineering

Reverse engineering the broadcast traffic of a 2002 Ford Focus 1.6 (Zetec-SE)
on its SAE J1850 PWM network, using an ELM327 interface and a Python toolchain.
Every decoded signal is validated against standard OBD-II PIDs.

## Setup

- Vehicle: Ford Focus Mk1, 2002, 1.6 petrol (Zetec-SE)
- Bus: SAE J1850 PWM, 41.6 kbps (OBD pins 2 and 10), confirmed with `ATDP`
- Interface: ELM327 v1.3a (USB)
- Tooling: `tools/j1850_sniffer.py` (capture, analysis, plotting, OBD validation)

## Method

1. **Passive capture** with `ATMA` (monitor all), headers on, J1850 CRC-8 checked on every frame.
2. **Event tagging**: markers inserted during capture (idle, throttle blips, release).
3. **Per-header statistics**: period, jitter, and which data bytes change.
4. **Hypothesis by plotting** candidate bytes/words against the tagged events.
5. **Validation**: alternate OBD-II requests (PIDs 0C, 05, 11) with short
   bus-listening windows and compare both sources side by side.

## Bus overview

| Header | Source | Period | Notes |
|---|---|---|---|
| `81 1B 10` | 0x10 (PCM) | ~63 ms | Engine dynamic data (see below) |
| `A1 29 10` | 0x10 (PCM) | ~63 ms | Constant `02 00 00` so far |
| `A1 7B 10` | 0x10 (PCM) | ~63 ms | Constant `02 00` so far |
| `81 49 10` | 0x10 (PCM) | ~1 s | Engine temperature |
| `81 3B 10` | 0x10 (PCM) | ~1 s | Constant `04 40` so far |
| `81 88 10` | 0x10 (PCM) | ~1 s | Constant `30 01` so far |
| `A1 83 60` | 0x60 (unknown) | ~130 ms | Slowly varying byte |
| `81 83 60` | 0x60 (unknown) | ~1 s | Constant `12 A5` so far |

Header byte 0 = priority/type, byte 1 = functional target, byte 2 = source address.

## Decoded signals

| Frame | Bytes | Signal | Formula | Status | Evidence |
|---|---|---|---|---|---|
| `81 1B 10` | b1-b2 | Engine speed | `(b1*256 + b2) / 4` rpm | ✅ Confirmed | 280 steady samples vs PID 0C, 700–2500 rpm: mean error −1 rpm, σ 10 rpm (0.7 %) |
| `81 1B 10` | b5 | Relative throttle | `PID11_raw − 48` (closed position) | ✅ Confirmed | Exact match at 4 steady points: 0, 15, 42, 44 |
| `81 1B 10` | b3-b4 | Engine speed rate (signed) | int16, scale TBD | 🟡 Hypothesis | Zero-centred, + on rpm rise, − on rpm fall |
| `81 49 10` | b1 | Engine temperature (not PID 05) | `b1 − 40` °C (assumed) | ❓ Open | Cold start: ~25 °C below PID 05 for 4 min, then converges to 2–6 °C. Monotonic but non-linear vs PID 05; starts at −4 °C |
| `A1 83 60` | b2 | Unknown (fuel level?) | — | ⚪ Speculative | Small variation, independent of rpm |

## Plots

<!-- Add images from docs/img/ -->
![Engine speed](docs/img/rpm.png)
![Throttle](docs/img/throttle.png)
![RPM rate](docs/img/rpm_rate_signed.png)
![Cold-start validation](docs/img/validation_cold_start.png)

## Limitations

- Timestamps are PC arrival times (ELM327 buffer + USB latency), not bus times.
- The ELM327 can either monitor or request, not both; validation alternates in ~2 s cycles.
- Some frames are lost under load (`BUFFER FULL`).

## Next steps

- Key-on / engine-off reading after an overnight soak (both temperatures vs intake air PID 0F) to pin down the bus temperature offset.
- Body events (lights, brake, doors) to decode module 0x60 and the constant frames.
- Logic analyser on pins 2/10 for true timing and J1850 PWM bit-level analysis.

## Usage

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python3 tools/j1850_sniffer.py log --port /dev/ttyUSB0 --out captures/run.csv
python3 tools/j1850_sniffer.py analyze captures/run.csv
python3 tools/j1850_sniffer.py plot captures/run.csv "81 1B 10" 1-2 --scale 0.25
python3 tools/j1850_sniffer.py validate --cycles 30
```
