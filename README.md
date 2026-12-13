# ArduMorph

ArduMorph computes ready-to-fly PID tunes, notch filters, and Lua scripts for ArduPilot 4.7 vehicles directly from physical specifications.

## Supported vehicles

- **Multirotors (ArduCopter 4.7)**: All 40 standard matrix frames (Quad, Hexa, Octa, OctaQuad, Y6, DodecaHexa, Deca) and custom `[[motors]]` layouts with canted or heterogeneous motors.
- **Non-matrix rotorcraft (ArduCopter 4.7)**: Tricopter (`class = 7`), SingleCopter (`class = 8`), CoaxCopter (`class = 9`), and Bicopter (`class = 10`).
- **Helicopters (ArduCopter 4.7)**: Traditional single-rotor (`class = 6`) and tandem dual-rotor (`class = 11`) helicopters.
- **Fixed-wing planes (ArduPlane 4.7)**: Conventional planes, flying wings, and V-tail aircraft with `[[surfaces]]`.
- **VTOL aircraft (ArduPlane 4.7)**: Lift+cruise QuadPlanes, tiltrotors, control-surface tailsitters, and motors-only tailsitters.
- **Fast rate loops**: Supports custom loop rates (`50–4000 Hz`) and `FSTRATE_ENABLE` fast rate loops.

## Quick start

Install Python 3.12 or newer and `uv`, then install ArduMorph:

```sh
git clone https://github.com/ArduMorph/ArduMorph
cd ArduMorph
uv sync
```

Create a parameter file, Lua script, and margin report from an airframe TOML file:

```sh
uv run ardumorph predict examples/tquad.toml --first-flight
```

Load `ardumorph.param` in Mission Planner, copy `ardumorph.lua` to `APM/scripts` on the SD card, and reboot the flight controller.

Calibrate the airframe specification after a short hover flight:

```sh
uv run ardumorph calibrate examples/tquad.toml flight.bin
uv run ardumorph predict examples/tquad_calibrated.toml
```

## Outputs

- `ardumorph.param`: ArduPilot 4.7 parameters validated against firmware bounds.
- `ardumorph.lua`: Onboard 25 Hz script for dynamic payload scheduling, airspeed gain scheduling, custom motor mixing (`FRAME_CLASS = 17`), feel dial, and oscillation guard.
- `report.md`: Model properties, tuned gains, and worst-case stability margins across all flight cases.

## Desktop and browser apps

Run the desktop app from the repository root (`uv sync` and .NET 10 SDK required):

```sh
dotnet run --project app/desktop
```

See [Install](docs/install.md) for standalone binaries and WebAssembly browser builds.

## Documentation

- [Getting started](docs/index.md) and [User guide](docs/guide.md)
- [Airframe specification (TOML)](docs/spec.md)
- [Fixed-wing and VTOL aircraft](docs/wing.md)
- [CLI commands](docs/commands.md) and [Scope and limits](docs/limits.md)
- [Validation results](docs/results.md) and [Method](docs/method.md)
