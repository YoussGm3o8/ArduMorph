<div align="center">

# ArduMorph

**Zero-shot PID tuning, notch filters, and adaptive Lua scheduling for ArduPilot 4.7 vehicles**

[![CI](https://github.com/YoussGm3o8/ArduMorph/actions/workflows/ci.yml/badge.svg)](https://github.com/YoussGm3o8/ArduMorph/actions/workflows/ci.yml)
[![SITL](https://github.com/YoussGm3o8/ArduMorph/actions/workflows/sitl.yml/badge.svg)](https://github.com/YoussGm3o8/ArduMorph/actions/workflows/sitl.yml)
[![ArduPilot 4.7](https://img.shields.io/badge/ArduPilot-4.7-0284c7.svg)](https://ardupilot.org)
[![Python 3.11+](https://img.shields.io/badge/Python-3.11%2B-3776ab.svg)](https://www.python.org)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-16a34a.svg)](LICENSE)
[![Docs](https://img.shields.io/badge/Docs-Online-6366f1.svg)](https://youssgm3o8.github.io/ArduMorph/)

[Quick Start](#quick-start) · [Supported Vehicles](#supported-vehicles) · [Desktop & Browser App](#desktop-and-browser-app) · [Measured Results](#measured-results) · [Documentation](#documentation)

</div>

---

ArduMorph computes flight-ready PID gains, harmonic notch filters, VTOL transition parameters, and an onboard Lua adapter directly from an airframe specification. Every output meets `>= 45 deg` phase margin and `>= 6 dB` gain margin across payload extremes, frame flex, and loop delay.

<div align="center">
  <img src="docs/images/app-tune.png" alt="ArduMorph GUI showing frame layout, hover throttle, stability margins, and parameter export" width="880" />
  <br />
  <sub><em>ArduMorph desktop and WebAssembly browser interface: airframe inputs, motor test diagram, stability margins, and one-click export (screenshot from an earlier UI revision; current builds add the First-flight margin toggle, Export all, View report, and 30 s calibration hover prompt).</em></sub>
</div>

## Supported Vehicles

| Firmware | Vehicle class | Support | Validation |
|---|---|---|---|
| **ArduCopter 4.7** | Standard multirotors | All 40 standard matrix frames (Quad, Hexa, Octa, OctaQuad, Y6, DodecaHexa, Deca) | **SITL-verified** (100+ unseen frames) |
| **ArduCopter 4.7** | Custom multirotors | Arbitrary `[[motors]]` layouts with canted axes, heterogeneous props, and `FRAME_CLASS = 17` Lua mixer | **SITL-verified** (`deadcat7`, `tquad`) |
| **ArduCopter 4.7** | Non-matrix rotorcraft | Tricopter (`class = 7`), SingleCopter (`8`), CoaxCopter (`9`), Bicopter (`10`) | Model-space only (bench & careful maiden required) |
| **ArduCopter-Heli 4.7** | Helicopters | Traditional single-rotor (`class = 6`) and tandem dual-rotor (`11`) (`arducopter-heli` build) | Model-space only (bench & careful maiden required) |
| **ArduPlane 4.7** | Fixed-wing planes | Conventional planes, flying wings, and V-tail aircraft with `[[surfaces]]` | Model-space only (bench & careful maiden required) |
| **ArduPlane 4.7** | VTOL aircraft | Motors-only tailsitters (**SITL-verified**); lift+cruise QuadPlanes, tiltrotors, and control-surface tailsitters | Motors-only tailsitters: **SITL-verified**; others: model-space only |
| **Both** | Fast rate loops | Custom loop rates (`50–400 Hz` standard; `FSTRATE_ENABLE` fast rate loops on ArduCopter only) | Model-space + schema-verified |

<div align="center">
  <img src="docs/images/random-airframes.png" alt="Randomized airframes verified across all ArduPilot 4.7 vehicle classes" width="880" />
  <br />
  <sub><em>Randomized airframes across ArduPilot 4.7 classes with computed worst-case phase and gain margins. Standard/custom multirotors and motors-only tailsitters are SITL-verified; helicopters, non-matrix rotorcraft, fixed-wing planes, QuadPlanes, tiltrotors, and surface tailsitters are currently model-space verified only.</em></sub>
</div>

## Quick Start

Install Python 3.11 or newer and [`uv`](https://docs.astral.sh/uv/), then clone and sync:

```sh
git clone https://github.com/YoussGm3o8/ArduMorph.git
cd ArduMorph
uv sync
```

Generate a first-flight parameter file, Lua script, and margin report from a TOML specification:

```sh
uv run ardumorph predict examples/tquad.toml --first-flight
```

1. Load `ardumorph.param` in Mission Planner (`Config` -> `Full Parameter List` -> `Load from file` -> `Write Params`).
2. Copy `ardumorph.lua` to `APM/scripts` on the flight controller SD card and reboot.
3. Hover **30 s (minimum 25 s airborne)** in AltHold with four crisp roll, pitch, and yaw stick doublets, then calibrate from the `.bin` log:

```sh
uv run ardumorph calibrate examples/tquad.toml flight.bin
uv run ardumorph predict examples/tquad_calibrated.toml
```

### Generated Outputs

| File | Purpose |
|---|---|
| `ardumorph.param` | ArduPilot 4.7 parameters checked against firmware limits (`ATC_*`, `MOT_*`, `INS_HNTCH_*`, `Q_*`, `RLL_*`/`PTCH_*`). |
| `ardumorph.lua` | 25 Hz onboard script for payload mass scheduling, airspeed gain scheduling, custom motor mixing, feel dial, and oscillation guard. |
| `report.md` | Model summary, tuned gains, and worst-case phase and gain margins across all flight cases. |

## Desktop and Browser App

Run the desktop app from the repository root (`.NET 10 SDK` and `uv sync` required):

```sh
dotnet run --project app/desktop
```

See [Install](docs/install.md) for standalone binaries and the self-contained WebAssembly browser build (`app/browser`).

## Measured Results

All numbers below come from ArduCopter 4.7.3 and ArduPlane 4.7.3 SITL flights (see [Measured results](docs/results.md) for full tables):

| Check | Scope | Result |
|---|---|---|
| **Unseen multirotors** | 100 random frames (`2.4–50 in` props, `0.04–75.4 kg`, 4–8 motors) | **100 / 100** meet `>= 45 deg` PM and `>= 6 dB` GM at both masses (lowest: `48.7 deg`, `8.4 dB`) |
| **Firmware replica** | 5 example frames across both masses | Largest error near crossover: `0.32 dB`, `4.9 deg`, `2.6%` RMS step rate |
| **Baselines with noise & errors** | 10 noisy SITL cases per tuner | ArduMorph **9 / 10** pass limits; Prop-size rules, QuickTune, and AutoTune **0 / 10** |
| **Tailsitter transitions** | `wing45` & `tandem` (`QHOVER <-> FBWB`, ArduPlane 4.7.3) | `wing45`: **-15%** forward altitude loss (`4.06 m` vs `4.78 m`); back climb from 17 m/s **1.8 m** with `Q_TAILSIT_THR_VT` (9.2 m before, `CHANGELOG.md`); zero timeouts |

## Documentation

| Guide | Contents |
|---|---|
| [Getting Started](docs/index.md) & [User Guide](docs/guide.md) | End-to-end workflow from airframe measurements to flight |
| [Airframe Spec (TOML)](docs/spec.md) | All TOML sections for multirotors, helis, planes, and VTOLs |
| [Fixed-Wing & VTOL](docs/wing.md) | Wings, control surfaces, tandem wings, and VTOL transitions |
| [CLI Commands](docs/commands.md) & [Limits](docs/limits.md) | Full command reference and validated operating envelope |
| [Results](docs/results.md) & [Method](docs/method.md) | SITL validation tables and physics/control derivation |
