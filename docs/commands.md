# Command line

Run `ardumorph <command> --help` for the options of a command.

| Command | Function |
|---|---|
| `ardumorph predict <spec> [-o DIR] [--iters N] [--first-flight]` | Writes the three output files. Default directory: `<name>_ardumorph`. Default: 300 refinement iterations. `--first-flight` gives a tune with more margin for a vehicle that has not flown yet. |
| `ardumorph calibrate <spec> <log> [-o FILE]` | Reads the log of one hover and writes the specification with the measured values. Default file: `<spec>_calibrated.toml`. |
| `ardumorph analyze <log>` | Shows tracking data and measured stability margins from a dataflash log. The log can have one SYSID chirp for each axis. |
| `ardumorph sitl <spec> [-o DIR] [--mode MODE]` | Flies the standard test flight in ArduCopter or ArduPlane SITL and shows the measurements. Default directory: `<name>_sitl`. |
| `ardumorph view <spec> [--compare BASELINE] [--follow] [--flex] [--stock-frame CLASS,TYPE]` | Shows a SITL flight with a payload drop in Gazebo. Refer to [Watch a flight in Gazebo](gazebo.md). |
| `ardumorph train [--vehicles N] [--seed N] [--chunk N] [--device D] [--work DIR] [--model FILE]` | Makes the dataset and trains the model. Defaults: 5000 vehicles, seed 0, chunk 84, work directory `local/train`, the model file of the package. Needs PyTorch. |

The package contains a trained model. Use `train` only when you change the method.

## Output files

| File | Content |
|---|---|
| `ardumorph.param` | The parameters for the minimum mass. Format: `NAME,value  # comment`. |
| `ardumorph.lua` | The Lua adapter with the data of this vehicle. It has the gains for the minimum and the maximum mass. |
| `report.md` | The vehicle model, the gains and the stability margins. |

## Load the files

1. Load `ardumorph.param` with Mission Planner, QGroundControl or ArduPilot Methodic Configurator.
2. Copy `ardumorph.lua` to the `APM/scripts` folder on the SD card.
3. Restart the flight controller.
4. Make sure that the message `ArduMorph adapter loaded` shows in the ground station.

The parameter file sets `SCR_ENABLE` to 1.
A specification without a `[frame]` section uses `FRAME_CLASS` 17. Then `ardumorph.lua` is the motor mixer, and the vehicle cannot fly without it.

For a vehicle with a wing, load the parameter file two times. Refer to [Vehicles with a wing](wing.md).

## Flight without the Lua adapter

The parameter file has the gains for the minimum mass only.
Without `ardumorph.lua`, the vehicle keeps these gains at all masses.
At the minimum mass, the stability margins are 45 deg and 6 dB or more.
At the maximum mass, the limits are lower: 25 deg and 3 dB.
Use the Lua adapter when the vehicle carries payload.

## Validation in SITL

ArduMorph can fly a vehicle in ArduPilot SITL with its own physics model.
Set `ARDUMORPH_SITL_BIN` to the `arducopter` SITL binary before you use `sitl` or `view`.
A vehicle with a wing also needs the `arduplane` binary in the same folder. Refer to [Install](install.md).

The `sitl` command has these modes:

| `--mode` | Parameters |
|---|---|
| `ardumorph` (default) | The ArduMorph gains with the Lua adapter. |
| `fixed` | The ArduMorph gains for the middle mass, with no mass schedule. |
| `amc` | ArduCopter default gains with the propeller-size rules of ArduPilot Methodic Configurator. |
| `quicktune` | As `amc`, then the gains from the ArduPilot quicktune script at the maximum mass. |
| `autotune` | As `amc`, then the gains from the ArduCopter AUTOTUNE mode at the maximum mass. |
| `quicktune_min`, `autotune_min` | The same two tuners at the minimum mass. |

The test flight has SYSID chirps and stick doublets at the maximum mass, a payload drop, then chirps and doublets at the minimum mass.
The SITL physics model has no ESC telemetry. SITL flights use the throttle-based notch filter.

For the measured results, refer to [Measured results](results.md).
