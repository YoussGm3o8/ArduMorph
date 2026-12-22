# CLI commands

Run all commands with `uv run ardumorph <command>` or `ardumorph <command>`.

## `predict`

Compute parameters, Lua script, and markdown report from an airframe TOML file:

```sh
ardumorph predict SPEC [-o OUT_DIR] [--iters 300] [--first-flight] [--profile standard|sport]
```

- `SPEC`: Path to airframe `.toml` specification.
- `-o`, `--out`: Output directory (default: `<name>_ardumorph` in the current working directory).
- `--iters`: Optimizer iterations (default: `300`).
- `--first-flight`: Reduce loop bandwidth to add extra robustness margin on uncalibrated airframes.
- `--profile sport`: Tune to a margin floor of 35 deg and 4.5 dB for faster disturbance rejection. Only for a calibrated multirotor that `calibrate` gives a motor time constant (not for helicopters, SingleCopters, CoaxCopters, Bicopters or winged frames).

## `upload`

Load `ardumorph.param` and `ardumorph.lua` into the flight controller over MAVLink. Install the extra first: `uv sync --extra upload`.

```sh
ardumorph upload OUT_DIR DEVICE [--baud 115200] [--dry-run]
```

- `OUT_DIR`: The output folder of `predict`.
- `DEVICE`: A serial port (`COM3`, `/dev/ttyACM0`) or a network link (`udp:0.0.0.0:14550`, `tcp:127.0.0.1:5760`).
- The vehicle must be disarmed. The command sets each parameter and reads it back, reboots for new parameters, writes the script with MAVFTP and reboots.
- Before the first set, the command writes all parameters of the vehicle to `OUT_DIR/backup_<date>_<time>.param` (Mission Planner format). Load this file to restore the old values. The desktop app writes it to `~/ArduMorph/backups`.
- The command prints each change as `NAME: old -> new`. It warns when `BATT_MONITOR` is 0 and the tune sets `MOT_BAT_VOLT_MAX`: the voltage compensation does not work without a battery monitor.
- If the upload fails after the backup, the error message gives the path of the backup.
- `--dry-run`: Write the backup and print the changes. Set nothing, write no script, do not reboot.

## `calibrate`

Extract hover throttle, axis authority, inertia, and motor lag from an ArduPilot `.bin` dataflash log:

```sh
ardumorph calibrate SPEC LOG [-o OUT_SPEC]
```

- `SPEC`: Path to input `.toml` specification.
- `LOG`: Dataflash `.bin` file with `RATE` messages at 90 Hz or faster (`ATT` at 25 Hz or faster is used for roll/pitch desired-angle regression when present; otherwise falls back to `RATE.RDes/PDes` above 1 Hz).
- `-o`, `--out`: Output `.toml` path (default: `<spec>_calibrated.toml`).

If the log has `BAT` messages, `calibrate` also fits the pack resistance: `BAT.Volt` against `BAT.Curr` in the hover window, with a slow trend removed (the pack drains). It writes `battery.resistance_mohm` only when the current varies enough and the fit is good. A value that you gave stays, and the command prints the measured value next to it. The resistance changes the report (sag, hover time), not the gains. The command does not use `BAT.Res` of the firmware: it is a filtered estimate with a cap from the first samples.

Supports all rotorcraft, VTOLs, tailsitters, and helicopters. The tandem helicopter (class 11) calibration is not checked in SITL, so the app does not offer it. On vane, tilt-servo, and helicopter frames (classes 6, 8, 9, 10, 11), `calibrate` keeps `motor.tau_s` unchanged. When yaw does not come from motor torque (tricopters, SingleCopters, Bicopters, vectored-yaw tiltrotors, helicopters), `calibrate` puts the yaw error into `Izz` instead of `prop.torque_scale`. Helicopters calibrate `mass.inertia_kgm2` and skip `prop.thrust_max_n`.

## `design`

Find the best multirotor for the requirements that you give. All the options are optional:

```sh
ardumorph design --hover-min 20 --payload-kg 0.5 --speed-ms 15 -o new.toml
```

- `--hover-min`, `--speed-ms`, `--twr`: The smallest hover time (min), top speed (m/s) and thrust to weight, with the full payload.
- `--takeoff-kg`, `--size-m`, `--prop-in`: The largest takeoff weight with payload (kg), frame diagonal (m) and propeller (in).
- `--payload-kg`: The payload (kg).
- `--cells`, `--rotors`, `--chemistry`: The exact cell count, rotor count (4, 6 or 8) and battery type (`lipo` or `liion`).
- `--avionics-w`: The power of the electronics and the payload (W). With `--avionics-separate`, a second battery gives this power.
- `--altitude-m`, `--temperature-c`: The air at the flying site.
- `--goal`: `light` (default), `time` or `small`. `time` needs a limit for the weight, the frame or the propeller.
- `-o`, `--out`: Write the specification of one option. `--option N` selects it (default: 1).

The result is in numbers. Choose products near them, and put their values in the specification. Refer to [Method](method.md) for the model.

## `analyze`

Print step tracking metrics and SYSID frequency-domain margins from a `.bin` flight log:

```sh
ardumorph analyze LOG
```

For a Plane chirp on the control surfaces (`SID_AXIS` 22 for roll, 23 for pitch), the command prints the forward-flight margins.

The command also prints the cuts of the oscillation guard (the `AMRG` log message), with time and reason.
It prints the lowest `Dmod` of each axis from the PID log messages.
A `Dmod` below 1 shows that the rate controller output went above `ATC_RAT_x_SMAX` and the firmware lowered P and D.
For a VTOL transition that the firmware stopped (`Q_TRANS_FAIL`), the command prints the highest airspeed and the settings that explain the failure.
An axis with no rate controller in the log (yaw of a flying wing) has a message in place of the metrics.
A guard cut or a low `Dmod` in normal flight is a problem: examine the log before the next flight.

The **Log** tab of the app shows the same results.

## `train`

Generate synthetic multirotors and train the 5-MLP ensemble warm-start surrogate (`--extra torch` required):

```sh
ardumorph train [--vehicles 5000] [--seed 0] [--chunk 84] [--device cuda] [--work local/train] [--model MODEL.npz]
```

- `--work`: The folder of the dataset. A second run with the same `--vehicles` and `--seed` uses the dataset again.
- `--model`: The output file. The default replaces the model of the installed package.

## `sitl`

Fly the test flight in ArduCopter or ArduPlane SITL (`uv sync --extra sitl` required for `pymavlink`). Set `ARDUMORPH_SITL_BIN` to the `arducopter` SITL binary. The `arduplane` binary must be in the same folder.

```sh
ardumorph sitl SPEC [-o RUN_DIR] [--mode ardumorph]
```

## `view`

Run a visual Gazebo SITL comparison with a mid-flight payload drop (`uv sync --extra sitl` required for `pymavlink`):

```sh
ardumorph view SPEC [--compare BASELINE] [--follow] [--flex] [--stock-frame CLASS,TYPE]
```

## `gazebo-export`

Export a physics-matched Gazebo Harmonic model, runway world, and ArduPilot setup `.param` file (without rate or angle gains):

```sh
ardumorph gazebo-export SPEC OUT_DIR [--payload KG] [--step FILE [--front-deg DEG] [--propellers NAME]]
```

`--step` shows the shape of your own vehicle in Gazebo. See [Export to Gazebo](gazebo-export.md#use-the-shape-of-your-vehicle).

## `step`

Read the geometry of a multirotor, a tiltrotor or a QuadPlane from a STEP file of the whole vehicle. The command needs the extra `cad` (`uv sync --extra cad`):

```sh
ardumorph step FILE [--spec SPEC -o NEW.toml] [--front-deg DEG] [--propellers NAME]
```

- It finds the propellers from the names of the parts. It then gives the motor positions, the frame, the propeller diameter, the blades and the drag area.
- The blades and the hub of one propeller must touch. If they are separate parts, each one must have the name of a propeller, or its number in `--propellers`. Without the hub, each blade counts as a propeller.
- Open the blades of folding propellers in the CAD program before you save the STEP file. Folded blades give a wrong diameter and a wrong direction.
- `-o` writes a new specification: the geometry comes from the STEP file, and the weight, the motor and the battery come from `--spec`. When the arm length changes by more than 10 %, the command removes `mass.arm_kg` and `mass.body_size_m` of the old frame. ArduMorph then estimates them.
- A Y6 with equal angles between its arms gets the ArduPilot frame Y6B. Each motor keeps its real position.
- `--front-deg` is the direction of the nose, counterclockwise from above, from the CAD X axis (the Y axis when X is up). Without it, the command takes a direction that fits a standard frame.
- `--propellers` is a part of the names of the propellers, or the numbers of the parts (`3,8,12,15`). One number alone (`5045`) is a part of a name. Use it when the names do not contain "prop" or "rotor". The error message gives the numbers of the largest parts.

For a vehicle with a wing, start from a specification with the same layout, for example `examples/tricopter_tiltrotor.toml`. The command also reads the wing, the tail and the fin. It turns tilted motors to the hover position. The origin of the new specification is the quarter chord of the wing: set the battery position to get your balance point.

The command prints the position and the spin of each motor that it writes. A STEP file does not give the weight, the motor data, the propeller pitch and the spin directions. Check these values.

## `mcp`

Serve ArduMorph to an AI agent with the Model Context Protocol (MCP). The agent starts the command and talks to it over stdin and stdout.

```sh
ardumorph mcp
```

Add the server to Claude Code:

```sh
claude mcp add ardumorph -- uv run --directory /path/to/ArduMorph --extra mcp --extra upload ardumorph mcp
```

For a client with a JSON configuration:

```json
{
  "mcpServers": {
    "ardumorph": {
      "command": "uv",
      "args": ["run", "--directory", "/path/to/ArduMorph", "--extra", "mcp", "--extra", "upload", "ardumorph", "mcp"]
    }
  }
}
```

| Tool | Result | Changes |
|---|---|---|
| `spec_guide` | The specification format, or one example | Nothing |
| `find_parts` | Motors, propellers or batteries from the catalog | Nothing |
| `design_airframe` | The best multirotors, in numbers, for a set of requirements | Nothing |
| `check_airframe` | Hover throttle, thrust to weight, hover time, currents and warnings | Nothing |
| `tune_airframe` | The safety checks and the gains | Writes `ardumorph.param`, `ardumorph.lua` and `report.md` |
| `calibrate_airframe` | The measured values against the expected values | Writes a new specification |
| `analyze_log` | The guard cuts, rate errors and stability margins of a flight | Nothing |
| `preview_upload` | The parameters that an upload changes, the script and a token. Without a device: the serial ports | Writes a backup to `~/ArduMorph/backups` |
| `upload_tune` | The number of parameters set | **Sets the parameters of the vehicle and reboots it** |

`upload_tune` needs the token of `preview_upload`. The token is valid for one upload of the same files to the same device. Let your client ask you before each call of this tool. Remove the propellers before the upload.
