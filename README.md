# ArduMorph

[![ci](https://github.com/YoussGm3o8/ArduMorph/actions/workflows/ci.yml/badge.svg)](https://github.com/YoussGm3o8/ArduMorph/actions/workflows/ci.yml)
[![sitl](https://github.com/YoussGm3o8/ArduMorph/actions/workflows/sitl.yml/badge.svg)](https://github.com/YoussGm3o8/ArduMorph/actions/workflows/sitl.yml)
[![docs](https://img.shields.io/badge/docs-online-black)](https://youssgm3o8.github.io/ArduMorph/)
[![license](https://img.shields.io/badge/license-GPL--3.0--or--later-black)](LICENSE)
![status](https://img.shields.io/badge/status-beta-black)

ArduMorph calculates the tuning parameters of an ArduPilot vehicle from its hardware data.
You give the frame, the weight, the motors, the propellers and the battery.
ArduMorph gives a parameter file and an onboard Lua script.
You do not need tuning flights before the first hover.

- **Multirotors** on ArduCopter 4.7: quad, hexa, octa, coaxial and custom layouts.
- **Tailsitters with a wing** on ArduPlane 4.7 (QuadPlane, motors only).
- **Payload changes in flight**: the Lua script changes the gains when the mass changes.

ArduMorph keeps the standard ArduPilot control loops. It sets their parameters only.

![The ArduMorph app with a first-flight tune](docs/images/app-tune.png)

> **Beta.** All results come from simulation (ArduPilot SITL). No real vehicle has flown an ArduMorph tune yet.
> Do the first flight as [docs/flight-test.md](docs/flight-test.md) tells you. A wrong value in the specification gives wrong gains.

## Contents

- [How it works](#how-it-works)
- [Install](#install)
- [Quick start with the app](#quick-start-with-the-app)
- [Quick start with the command line](#quick-start-with-the-command-line)
- [Output files](#output-files)
- [Results in simulation](#results-in-simulation)
- [Limits](#limits)
- [Documentation](#documentation)
- [Development](#development)
- [License](#license)

## How it works

| Layer | Name | Function |
|---|---|---|
| 1 | Physics model | Calculates the inertia, the mixer, the hover throttle, the motor lag and the filters from the specification. |
| 2 | Tuner | A trained model gives the start gains. An optimizer refines them for the vehicle. It checks the stability margins at the minimum and the maximum mass. |
| 3 | Lua adapter | Runs on the flight controller. It changes the gains with the mass and the airspeed, stops an oscillation, and trims the centre of gravity. |

The method is in [docs/method.md](docs/method.md).

## Install

You need Python 3.11 or later. The flight controller needs ArduCopter 4.7 or ArduPlane 4.7 with Lua scripting.

Install the Python package:

```
pip install "ardumorph @ git+https://github.com/YoussGm3o8/ArduMorph"
```

The training of the model also needs PyTorch:

```
pip install "ardumorph[torch] @ git+https://github.com/YoussGm3o8/ArduMorph"
```

The app has three versions:

| Version | How to get it | Limits |
|---|---|---|
| Browser | Open [the browser app](https://youssgm3o8.github.io/ArduMorph/app/). Install nothing. | No wing, no training. |
| Desktop, Windows or Linux | Download the zip file from [Releases](https://github.com/YoussGm3o8/ArduMorph/releases). Unzip it and start `ArduMorph`. | Needs the Python package above. |
| Desktop, from the source | `dotnet run --project app/desktop` (needs the .NET 10 SDK). | Needs the Python package above. |

The desktop app runs `python -m ardumorph.app` (`python3` on Linux). To use a different Python, set `ARDUMORPH_PYTHON` to its path.

More details are in [docs/install.md](docs/install.md).

## Quick start with the app

1. Fill in the ten values from the parts list, or click **Example**.
   While you type, the app shows the motor layout, the hover throttle and the thrust-to-weight ratio.
2. Click **Make the first-flight tune**. Save the three files.
3. Do the steps that the app shows. Then fly one hover with stick movements.
4. Click **Open flight log...** and select the log of that flight.
5. Click **Make the final tune**. Save the three files again.

| Custom motor layout | Vehicle with a wing |
|---|---|
| ![Custom layout](docs/images/app-custom.png) | ![Wing](docs/images/app-wing.png) |

The app guide is in [docs/guide.md](docs/guide.md).

## Quick start with the command line

1. Write a specification file for your vehicle. Ten values are sufficient. Refer to [docs/spec.md](docs/spec.md) and the files in [examples/](examples/).
2. Make the first-flight tune:

   ```
   ardumorph predict my-drone.toml --first-flight -o first
   ```

3. Read `first/report.md`. It shows the vehicle model, the gains and the stability margins.
4. Load the files and fly one hover. Refer to [docs/flight-test.md](docs/flight-test.md).
5. Make the final tune from the log of that hover:

   ```
   ardumorph calibrate my-drone.toml 00000001.BIN
   ardumorph predict my-drone_calibrated.toml -o final
   ```

All commands and options are in [docs/commands.md](docs/commands.md).

## Output files

| File | Content |
|---|---|
| `ardumorph.param` | The parameters for the minimum mass. Format: `NAME,value  # comment`. |
| `ardumorph.lua` | The Lua adapter with the data of this vehicle. |
| `report.md` | The vehicle model, the gains and the stability margins. |

To load the files:

1. Load `ardumorph.param` with Mission Planner, QGroundControl or ArduPilot Methodic Configurator.
2. Copy `ardumorph.lua` to the `APM/scripts` folder on the SD card.
3. Restart the flight controller.
4. Make sure that the message `ArduMorph adapter loaded` shows in the ground station.

A vehicle with a custom layout uses the Lua script as its motor mixer (`FRAME_CLASS` 17). It cannot fly without `ardumorph.lua`.

Without the Lua script, the vehicle keeps the gains for the minimum mass at all masses.
At the minimum mass, the margins are 45 deg and 6 dB or more. At the maximum mass, they are 25 deg and 3 dB or more.

## Results in simulation

All results come from ArduPilot 4.7.3 SITL with the ArduMorph physics plant. The details are in [docs/results.md](docs/results.md).

| Test | Result |
|---|---|
| 100 unseen multirotors, phase margin of 45 deg or more on all axes at both masses | 100 of 100. Lowest: 48.7 deg. |
| Vehicles with a wing (random batch), all margin limits met | 31 of 34 flights. |
| Model against firmware, five example frames | Gain within 0.32 dB, phase within 4.9 deg near crossover. |
| Recovery after a 50% payload drop, target 0.2 s | Median 0.41 s. Target not met. |
| Hover on a real vehicle | Not done yet. |

## Limits

The main limits are below. The full list is in [docs/limits.md](docs/limits.md).

- No real flight has used an ArduMorph tune yet.
- Vehicles with a wing: simulation only, motors only. Two or more wings (tandem) use an approximate downwash model.
- 400 Hz main loop only (`FSTRATE_ENABLE` = 0).
- ArduCopter 4.7 and ArduPlane 4.7 parameter names only.
- The browser app does not tune vehicles with a wing and does not train the model.

## Documentation

The documentation is online at <https://youssgm3o8.github.io/ArduMorph/>. The same pages are in [docs/](docs/):

| Page | Content |
|---|---|
| [Install](docs/install.md) | The Python package, the apps and SITL. |
| [The app](docs/guide.md) | The functions of the app. |
| [Command line](docs/commands.md) | All commands and options. |
| [Specification file](docs/spec.md) | All values of the specification. |
| [Flight test](docs/flight-test.md) | The first flight and the validation flight. |
| [Vehicles with a wing](docs/wing.md) | Tailsitters on ArduPlane. |
| [Gazebo](docs/gazebo.md) | Watch a SITL flight in 3D. |
| [Results](docs/results.md) | Measured results in simulation. |
| [Method](docs/method.md) | The method and its formulas. |
| [Limits](docs/limits.md) | What ArduMorph does not do. |

## Development

Install the package with the development tools:

```
uv sync
```

Run the tests:

```
uv run pytest
```

The SITL tests fly ArduCopter and ArduPlane 4.7.3. Set `ARDUMORPH_SITL_BIN` to the `arducopter` binary first. The `arduplane` binary must be in the same folder.

```
uv run pytest -m sitl
```

Continuous integration (`.github/workflows/`):

| Workflow | Jobs |
|---|---|
| `ci.yml` | Lint, tests (Python 3.11 to 3.13, Linux and Windows), package check, desktop apps, documentation site with the browser app. It publishes the site from `main` and makes a draft release from a `v*` tag. |
| `sitl.yml` | Builds the SITL binaries once (cached), then flies the SITL tests. Runs on `main`, each week and on request. |

Each job is separate. Run a failed job again from the Actions page.

## License

GPL-3.0-or-later. Refer to [LICENSE](LICENSE).
