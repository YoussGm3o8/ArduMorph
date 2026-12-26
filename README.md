<div align="center">

# ArduMorph

**Zero-shot PID tuning, notch filters, and adaptive Lua scheduling for ArduPilot 4.7 vehicles**

[![CI](https://github.com/YoussGm3o8/ArduMorph/actions/workflows/ci.yml/badge.svg)](https://github.com/YoussGm3o8/ArduMorph/actions/workflows/ci.yml)
[![SITL](https://github.com/YoussGm3o8/ArduMorph/actions/workflows/sitl.yml/badge.svg)](https://github.com/YoussGm3o8/ArduMorph/actions/workflows/sitl.yml)
[![ArduPilot 4.7](https://img.shields.io/badge/ArduPilot-4.7-0284c7.svg)](https://ardupilot.org)
[![Python 3.11+](https://img.shields.io/badge/Python-3.11%2B-3776ab.svg)](https://www.python.org)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-16a34a.svg)](LICENSE)
[![Docs](https://img.shields.io/badge/Docs-Online-6366f1.svg)](https://youssgm3o8.github.io/ArduMorph/)

</div>

---

ArduMorph computes flight-ready PID gains, harmonic notch filters, VTOL transition parameters, and an onboard Lua adapter directly from an airframe specification. In the model, the gains that the vehicle flies meet `>= 45 deg` phase margin and `>= 6 dB` gain margin at both payload extremes, with frame flex, a slow motor, and extra loop delay.

<div align="center">
  <img src="docs/images/app-tune.png" alt="ArduMorph Tune tab with stability margins against their limits, the predicted step response, the gains and the pre-flight checklist" width="880" />
  <br />
  <sub><em>The Tune tab after a first-flight tune of the Winged Tailsitter (45°) example. The desktop app and the browser app are the same.</em></sub>
  <br /><br />
  <img src="docs/images/app-wing.png" alt="ArduMorph Airframe tab with the motor layout, spin directions and a 3D view of the wing" width="880" />
  <br />
  <sub><em>The Airframe tab: motor layout, spin directions, hover throttle and a 3D view of the wing.</em></sub>
</div>

## Supported Vehicles

| Firmware | Vehicle class | Support | Validation |
|---|---|---|---|
| **ArduCopter 4.7** | Standard multirotors | All 40 standard matrix frames (Quad, Hexa, Octa, OctaQuad, Y6, DodecaHexa, Deca) | **SITL-verified**: quad, hexa, X8 and Y6. The other frames use the same mixer rules and have no flight |
| **ArduCopter 4.7** | Custom multirotors | Arbitrary `[[motors]]` layouts with canted axes, heterogeneous props, and `FRAME_CLASS = 17` Lua mixer | **SITL-verified** (`deadcat7`, `tquad` and 100 random layouts of 4 to 8 motors) |
| **ArduCopter 4.7** | Non-matrix rotorcraft | Tricopter (`class = 7`), SingleCopter (`8`), CoaxCopter (`9`), Bicopter (`10`) | **SITL-verified** (full test flight, 45 deg and 6 dB or more) |
| **ArduCopter-Heli 4.7** | Helicopters | Traditional single-rotor (`class = 6`) and tandem dual-rotor (`11`) (`arducopter-heli` build) | **SITL-verified**: single rotor and tandem |
| **ArduPlane 4.7** | Fixed-wing planes | Conventional planes, flying wings, and V-tail aircraft with `[[surfaces]]` | SITL cruise flight with measured roll and pitch margins (`plane`, `flying_wing`); V-tail planes: model-space only |
| **ArduPlane 4.7** | VTOL aircraft | Motors-only tailsitters (**SITL-verified**); lift+cruise QuadPlanes, tiltrotors (also bicopter tiltrotors, `Q_TILT_TYPE = 3`), and control-surface tailsitters | Motors-only tailsitters: **SITL-verified**; QuadPlanes and tiltrotors: SITL transition, and measured roll and pitch margins at cruise; surface tailsitters: SITL transitions, and measured margins in hover and at cruise. Bicopter tiltrotors: stock ArduPlane 4.6 and later cut the forward thrust after the transition (`docs/wing.md`) |
| **Both** | Fast rate loops | Custom loop rates (`50–400 Hz` standard; `FSTRATE_ENABLE` fast rate loops on ArduCopter only) | Model-space + schema-verified |

<div align="center">
  <img src="docs/images/random-airframes.png" alt="Randomized airframes verified across all ArduPilot 4.7 vehicle classes" width="880" />
  <br />
  <sub><em>Randomized airframes across ArduPilot 4.7 classes with computed worst-case phase and gain margins. Standard/custom multirotors, Tricopters, SingleCopters, CoaxCopters, Bicopters, helicopters and tailsitters are SITL-verified; planes, QuadPlanes and tiltrotors have measured SITL margins at cruise in calm air.</em></sub>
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
uv run ardumorph predict examples/quad10.toml --first-flight
```

> **Remove the propellers before the bench work.** These steps are the short form. Read the [flight test procedure](docs/flight-test.md) before the first flight.

1. Do the usual ArduPilot setup: frame, accelerometer, compass, radio, ESC calibration, battery monitor and failsafes.
2. Load the parameters and the script over USB: `uv run --extra upload ardumorph upload quad10_ardumorph/ COM3` (or load `ardumorph.param` in Mission Planner and copy `ardumorph.lua` to `APM/scripts` on the SD card).
3. Check that the `ArduMorph adapter loaded` message appears after the reboot. A plane or a flying wing has no `ardumorph.lua`, and no message.
4. With Motor Test, check the order and the direction of each motor. Then install the propellers.
5. Hover **30 s (minimum 25 s airborne)** in AltHold, at 5 m or higher, without payload, with four crisp roll, pitch, and yaw stick doublets, then calibrate from the `.bin` log:

```sh
uv run ardumorph calibrate examples/quad10.toml flight.bin
uv run ardumorph predict examples/quad10_calibrated.toml
```

6. Load the final tune in the same way as in step 2.

### Generated Outputs

| File | Purpose |
|---|---|
| `ardumorph.param` | ArduPilot 4.7 parameters checked against firmware limits (`ATC_*`, `MOT_*`, `INS_HNTCH_*`, `Q_*`, `RLL_*`/`PTCH_*`). |
| `ardumorph.lua` | 25 Hz onboard script for payload mass scheduling, airspeed gain scheduling, custom motor mixing, feel dial, and oscillation guard. |
| `report.md` | Model summary, tuned gains, and worst-case phase and gain margins across all flight cases. |

## AI Agents (MCP)

`ardumorph mcp` gives an AI agent the tools to check an airframe, tune it, read flight logs and load the tune. Add it to Claude Code:

```sh
claude mcp add ardumorph -- uv run --directory /path/to/ArduMorph --extra mcp --extra upload ardumorph mcp
```

See [`ardumorph mcp`](docs/commands.md#mcp) for the tools and other clients.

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
| **Unseen multirotors** | 100 random frames (`2.4–50 in` props, `0.04–75.4 kg`, 4–8 motors) | `predict` accepts 94, and **94 / 94** meet `>= 45 deg` PM and `>= 6 dB` GM at both masses (lowest: `53.4 deg`, `9.9 dB`) |
| **Unseen multirotors with noise, sag, ESC delay and specification errors** | The same random frames, one random plant each, calm air | Specification only: 57 / 91 meet both limits. First-flight tune: 46 / 48. **Calibrated from one hover: 98 / 98** |
| **Firmware replica** | 5 example frames across both masses | Largest error near crossover: `0.32 dB`, `4.9 deg`, `2.6%` RMS step rate |
| **Baselines with noise & errors** | 10 perturbed SITL plants per tuner, calm air | ArduMorph from the specification only: **9 / 9** flown pass both limits. Calibrated from one hover: 6 / 7, and the calibration showed that 3 airframes cannot carry their maximum payload. QuickTune and QuickTune + AutoTune **0** pass. |
| **All tunes in gusts** | 5 frames, four perturbed plants each (2026-12-23) | **Calibrated from one hover: 20 / 20** inside both limits. Specification only: 16 of 18 completed flights. QuickTune and QuickTune + AutoTune: 0 of 16 and 0 of 7. The **sport** tune (35 deg, 4.5 dB): 20 / 20, with 0.6 times the attitude error of the calibrated tune. For 6 of the 20 vehicles, the calibration found too little thrust and gave a smaller payload |
| **Tailsitter transitions** | `wing45` & `tandem` (`QHOVER <-> FBWB`, ArduPlane 4.7.3) | `wing45` (2026-12-22): forward loss **1.4 m**, back climb **3.9 m**. `tandem`: forward loss 1.4 m, back climb 3.5 m |

## Documentation

| Guide | Contents |
|---|---|
| [Getting Started](docs/index.md) & [User Guide](docs/guide.md) | End-to-end workflow from airframe measurements to flight |
| [Airframe Spec (TOML)](docs/spec.md) | All TOML sections for multirotors, helis, planes, and VTOLs |
| [Fixed-Wing & VTOL](docs/wing.md) | Wings, control surfaces, tandem wings, and VTOL transitions |
| [CLI Commands](docs/commands.md) & [Limits](docs/limits.md) | Full command reference and validated operating envelope |
| [Results](docs/results.md) & [Method](docs/method.md) | SITL validation tables and physics/control derivation |

## Release

1. Update the version in `pyproject.toml`, `ardumorph/__init__.py`, `app/desktop/ArduMorph.csproj`, and `app/browser/ArduMorph.Browser.csproj`.
2. Move the entries under `## Unreleased` in `CHANGELOG.md` to a new `## <version>` heading.
3. Run `pytest` to check that all versions match and that the wheel contains `surrogate.npz` and `ardumorph.lua`.
4. Commit the changes on `main`.
5. Create and push a `v<version>` tag (for example, `git tag v0.1.0 && git push origin v0.1.0`).
6. Wait for the `release` workflow to finish. It builds the Python package, desktop archives, and browser archive. It then creates a draft GitHub release with the changelog notes.
7. Review and publish the draft release on GitHub.

## Credits

The propeller and battery catalogs (`ardumorph/data/props.json`, `batteries.json`) come from [FPV-DB](https://fpv-db.com) under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) and from [OpenCopterCalc](https://github.com/TotallyNotAHackerTrustMeIAmADolphin/opencoptercalc) under the MIT license (`ardumorph/data/LICENSE-OpenCopterCalc.txt`). ArduMorph changed the data: it keeps only the fields that it uses, converts the units to kg and m, and leaves out implausible propeller masses and entries that the spec refuses. Rebuild them with `python bench/parts.py`. The airfoil table (`ardumorph/data/airfoils.json`) has results of [XFOIL](https://web.mit.edu/drela/Public/web/xfoil/). Rebuild it with `python bench/airfoils.py`. The idea and the NACA 4412 polars for the check come from [mad-calc-2](https://github.com/McGill-Aerial-Design/mad-calc-2) (McGill Aerial Design).
