# ArduMorph

ArduMorph calculates ArduCopter tuning parameters from the hardware data of a multirotor.
You write one specification file. ArduMorph writes a parameter file and an onboard Lua script.
No tuning flights are necessary before the first hover.
The onboard script then adjusts the gains in flight when the payload mass changes.

ArduMorph keeps the standard ArduCopter control loops. It sets their parameters only.

## How it works

| Layer | Name | Function |
|---|---|---|
| 1 | Physics engine | Calculates inertia, mixer factors, hover throttle, thrust lag and filter values from the specification. |
| 2 | Meta-tuner | A trained model gives start gains. An optimizer refines them for the vehicle. Stability margins are checked. |
| 3 | Lua adapter | Runs on the flight controller. Schedules gains with mass, stops oscillation, trims the centre of gravity. |

The method is in [docs/method.md](docs/method.md).

## Requirements

- Python 3.11 or later.
- ArduCopter 4.7 on the flight controller, with Lua scripting.

## Installation

```
pip install .
```

Or, with `uv`:

```
uv sync
```

## Quick start

1. Write a specification file for your airframe. Use a file in `examples/` as a start. Refer to [docs/spec.md](docs/spec.md).
2. Run the `predict` command:

   ```
   ardumorph predict examples/quad10.toml -o out
   ```

3. Read `out/report.md`. It shows the airframe model, the gains and the stability margins.

## Output files

| File | Content |
|---|---|
| `ardumorph.param` | Parameters for the minimum mass. Format: `NAME,value  # comment`. |
| `ardumorph.lua` | The Lua adapter with the data of this vehicle. It has the gains for minimum mass and maximum mass. |
| `report.md` | Airframe model, tuned gains, stability margins. |

### Load the files

1. Load `ardumorph.param` with Mission Planner, QGroundControl or ArduPilot Methodic Configurator.
2. Copy `ardumorph.lua` to the `APM/scripts` folder on the SD card.
3. Restart the flight controller.
4. Make sure that the message `ArduMorph adapter loaded` shows in the ground station.

The parameter file sets `SCR_ENABLE` to 1.
An airframe without a `[frame]` section uses `FRAME_CLASS` = 17. Then `ardumorph.lua` is the motor mixer, and the vehicle cannot fly without it.

### Flight without the Lua adapter

The parameter file has the gains for minimum mass only.
Without `ardumorph.lua`, the vehicle keeps these gains at all masses.
At minimum mass, the stability margins are 45 deg and 6 dB or more.
At maximum mass, the limits are lower: 25 deg and 3 dB.
Use the Lua adapter when the vehicle carries payload.

**WARNING: Do the first flight as given in [docs/flight-test.md](docs/flight-test.md). A wrong specification gives wrong gains.**

## Commands

| Command | Function |
|---|---|
| `ardumorph predict <spec> [-o DIR] [--iters N]` | Writes the three output files. Default directory: `<name>_ardumorph`. Default: 300 refinement iterations. |
| `ardumorph analyze <log>` | Shows tracking data and measured stability margins from a dataflash log. The log can have one SYSID chirp for each axis. |
| `ardumorph sitl <spec> [-o DIR] [--mode MODE]` | Flies the standard test flight in ArduCopter SITL and shows the measurements. Default directory: `<name>_sitl`. |
| `ardumorph view <spec>` | Shows a SITL demo flight with a payload drop in Gazebo. |
| `ardumorph train [--vehicles N] [--seed N] [--chunk N] [--device D] [--work DIR] [--model FILE]` | Makes the dataset and trains the model. Defaults: 5000 vehicles, seed 0, chunk 84, work directory `local/train`. |

The trained model is in the package. `train` is necessary only when you change the method.

## Validation in simulation

ArduMorph can fly a vehicle in ArduCopter SITL with its own physics model.
Set `ARDUMORPH_SITL_BIN` to the path of the `arducopter` SITL binary before you use `sitl` or `view`.

The `sitl` command has these modes:

| `--mode` | Parameters |
|---|---|
| `ardumorph` (default) | The ArduMorph gains with the Lua adapter. |
| `fixed` | The ArduMorph gains for the middle mass, with no mass schedule. |
| `amc` | ArduCopter default gains with the propeller-size rules of ArduPilot Methodic Configurator. |
| `quicktune` | As `amc`, then the gains from the ArduPilot quicktune script at maximum mass. |
| `autotune` | As `amc`, then the gains from the ArduCopter AUTOTUNE mode at maximum mass. |
| `quicktune_min`, `autotune_min` | The same two tuners at minimum mass. |

The test flight has SYSID chirps and stick doublets at maximum mass, a payload drop, then chirps and doublets at minimum mass.
The SITL physics model has no ESC telemetry. SITL flights use the throttle-based notch filter.

To see a flight, refer to [docs/gazebo.md](docs/gazebo.md).

For measured results, refer to [docs/results.md](docs/results.md).

## Limits

- Vehicles with a wing: new, simulation only, motors only. Refer to [docs/wing.md](docs/wing.md).
- 400 Hz main loop only (`FSTRATE_ENABLE` = 0). Fast rate loops are planned.
- ArduCopter 4.7 parameter names only.
- Standard frames in the `[frame]` section: quad plus, quad X, hexa X, octa-quad X. Other layouts use the Lua mixer.
- Without `prop.thrust_max_n`, the median thrust error is 10% (182 published static tests). Propellers of 6 inch and less read approximately 25% high. Give the measured thrust when you have it.
- `ardumorph analyze` reads one SYSID chirp for each axis in a log. The loop crossover must be in the chirp band.

## Documentation

- [docs/spec.md](docs/spec.md): the specification file.
- [docs/method.md](docs/method.md): the method and its formulas.
- [docs/flight-test.md](docs/flight-test.md): the first flight and the validation flight.
- [docs/gazebo.md](docs/gazebo.md): the Gazebo viewer.
- [docs/wing.md](docs/wing.md): vehicles with a wing (ArduPlane).
- [docs/results.md](docs/results.md): measured results in simulation.

## License

GPL-3.0-or-later. See [LICENSE](LICENSE).
