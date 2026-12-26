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

- `OUT_DIR`: The output folder of `predict`, or an undo folder.
- `DEVICE`: A serial port (`COM3`, `/dev/ttyACM0`) or a network link (`udpin:0.0.0.0:14550`, `tcp:127.0.0.1:5760`).
- The vehicle must be disarmed. The command sets each parameter and reads it back, reboots for new parameters, writes the script with MAVFTP and reboots.
- Before the first set, the command writes all parameters of the vehicle to `OUT_DIR/backup_<date>_<time>.param` (Mission Planner format). The desktop app writes it to `~/ArduMorph/backups`.
- The command also writes the folder `undo_<date>_<time>` next to the backup. It contains the old values of the changed parameters, the old `ardumorph.lua` of the vehicle and the ID of the board. If the command cannot save the old script, it stops and sets nothing.
- The old values are the saved values, not the gains that the old script set in flight. If the old script is off (`AMRF_ENABLE` = 0), the command first reboots the vehicle to read them. `--dry-run` does not reboot: it gives a warning.
- If the vehicle does not send its full parameter list, the command stops and sets nothing: an undo is not possible without the list.
- **To undo an upload**, upload its undo folder: `ardumorph upload OUT_DIR/undo_<date>_<time> DEVICE`. This upload also writes an undo folder next to the first one, so you can reverse it. The command warns you when the undo folder is from another vehicle. In SITL, the ID comes from the computer and the instance number.
- The undo folder has only parameters that the vehicle had before the upload. A parameter that came with the tune (for example `INS_HNTCH_FREQ`) keeps its value, but the firmware does not use it while its function is off.
- The vehicle ends with the script of `OUT_DIR`, or with no ArduMorph script. If `OUT_DIR` has no `ardumorph.lua`, the command removes the old `ardumorph.lua` from the vehicle. It does not change other files on the SD card.
- The command prints each change as `NAME: old -> new`. It warns when `BATT_MONITOR` is 0 and the tune sets `MOT_BAT_VOLT_MAX`: the voltage compensation does not work without a battery monitor.
- An upload of a tune also sets `AMRF_ENABLE` to 1 (AutoTune and QuickTune set it to 0) and `AMRF_OSC` back from the value of a chirp flight (1000 or more). It keeps a lower value that you set. An undo brings the old values back. `--dry-run` shows these changes when the script runs on the vehicle.
- If the upload fails, the error message tells what the vehicle has now: new parameters, the old script or the new script. It also gives the undo command and the path of the backup.
- After a failed upload or undo, start it again. The second try uses the same undo folder, so the undo goes back to the values before the first try.
- For this, the command must know the ID of the board. If the ID does not arrive, the command stops and sets nothing. It looks for the failed upload only in the folder of its backups: `OUT_DIR`, or `~/ArduMorph/backups` in the app.
- `--dry-run`: Write the backup and print the changes. Tell if an upload writes or removes `ardumorph.lua`. Set nothing, write no script, do not reboot.

## `calibrate`

Extract hover throttle, axis authority, inertia, and motor lag from an ArduPilot `.bin` dataflash log:

```sh
ardumorph calibrate SPEC LOG [-o OUT_SPEC]
```

- `SPEC`: Path to input `.toml` specification.
- `LOG`: Dataflash `.bin` file with `RATE` messages at 90 Hz or faster (`ATT` at 25 Hz or faster is used for roll/pitch desired-angle regression when present; otherwise falls back to `RATE.RDes/PDes` above 1 Hz).
- `-o`, `--out`: Output `.toml` path (default: `<spec>_calibrated.toml`).

If the log has `BAT` messages, `calibrate` also fits the pack resistance: `BAT.Volt` against `BAT.Curr` in the hover window, with a slow trend removed (the pack drains). It writes `battery.resistance_mohm` only when the current varies enough and the fit is good. A value that you gave stays, and the command prints the measured value next to it. The resistance changes the report (sag, hover time), not the gains. The command does not use `BAT.Res` of the firmware: it is a filtered estimate with a cap from the first samples.

If the gyro data shows a peak that can be the bending mode of the frame, `calibrate` prints its frequency. It does not write the value to the file, because a fan or a loose part can give the same peak. Confirm the value as follows:

1. Remove the part that can give the peak, and make another hover log. If the peak stays, it is the frame.
2. If you cannot fly without the part, remove the propellers and set `INS_RAW_LOG_OPT` to `9` and `LOG_DISARMED` to `1`. Tap the frame and look for the peak in the gyro log.
3. If this is not possible, tap the frame and measure the frequency of the sound.
4. If the peak is the frame, add the printed line to `[mass]` in the new file, for example `bending_hz = 44.2`. Then run `predict`.

The tuner then uses the measured mode in place of the estimate from the arm length. Refer to [`analyze`](#analyze) for the log settings.

`calibrate` also prints the margins of the gains that flew, without a chirp:

```
roll with the gains of this flight: phase margin 3 to 27 deg, gain margin 0.4 to 4.3 dB: too low, the gains are too high
```

- The higher number is the margin of the corrected model with these gains.
- The lower number adds errors that a hover log does not show: a frame that bends near the estimated frequency, and 5 ms more delay of the ESCs.
- The numbers are for calm air. A slow ESC (15 ms) or a very soft frame can have less margin than the lower number.
- `cannot tell` shows that wind or small stick movements hide the margins. Fly again in calm air.
- `too low, make a new tune` shows that the gains are wrong in relation to each other: a common factor does not correct them.
- `near the limit` shows that only the lower number is below 45 deg or 6 dB.
- The PID messages of the log give the rate gains, so the result is also correct with `ardumorph.lua`. Without these messages, the parameters of the log give them. If the log is slower than the rate loop (for example with `FSTRATE_ENABLE`), only P comes from the messages, and I and D come from the parameters. There is no result if the gains changed in the hover, or for a helicopter.
- `the gains are too low` can also show an I gain or an angle P that is too high for the other gains. Make a new tune in both cases.
- Test in SITL: `quad5`, `quad10` and `hexa15`, four plants with errors, 0.35 to 2.2 times the gains of the tune, also only I or only angle P too high. In 57 calm hovers, 136 of 169 phase margins from a chirp were in the range, 31 were above it and 2 were below it (3.4 deg at most; 0.5 deg outside counts as in the range). In 48 hovers with gusts, 27 axes of 144 gave `cannot tell`. Of the 117 other axes, 73 were in the range and 44 above it, and 4 axes that meet the limits got `the gains are too low`. No axis below 45 deg or 6 dB got the verdict `good`.
- With an angle P that is much too high, the range of yaw can be much too low (19 to 26 deg for 47 deg).
- With an ESC delay of 12 ms or more, or a bending mode at 20 Hz or less, the verdict `good` can be wrong. This is a test in simulation, not on real vehicles.

Six vehicles flew in SITL with a mode that is 25 % or more away from the estimate (`python tests/noise_flights.py compare`, commit `149c2f3`). The table gives the lowest roll and pitch margins of the two tunes in the same plant:

| Vehicle | Profile | Mode: true, estimate, found (Hz) | Tune without the mode | Tune with the mode |
|---|---|---|---|---|
| `quad10` | standard | 113.9, 59.9, 113.0 | 50.6 deg, 9.6 dB | The same tune |
| `deadcat7` | standard | 32.1, 91.7, 31.8 | 33.3 deg, 4.0 dB | The same tune |
| `x8_coax` | standard | 12.7, 21.2, 12.4 | 48.2 deg, 9.7 dB | The same tune |
| `y6` | sport | 15.5, 51.8, 15.0 | 45.6 deg, 4.9 dB | 47.3 deg, 7.0 dB |
| `quad10` | sport | 18.0, 59.9, 17.6 | 39.7 deg, 7.1 dB | 39.3 deg, 7.5 dB |
| `hexa15` | sport | 12.5, 31.2, 12.0 (1) | 38.1 deg, 6.5 dB | 37.2 deg, 6.7 dB |

(1) The present version does not find this mode: it is at the limit of the check.

In these flights, `calibrate` wrote the mode to the file. The present version only prints it.

The measured mode changes a tune only when the mode is much lower than the estimate. Only the `y6` has a clear gain: 2.1 dB. The changes of the `quad10` and the `hexa15` are not larger than the difference between two flights.

Supports all rotorcraft, VTOLs, tailsitters, and helicopters. The calibration of a tandem helicopter (class 11) corrects the roll and the yaw. Its pitch inertia stays as in the specification, because a hover does not show it. On vane, tilt-servo, and helicopter frames (classes 6, 8, 9, 10, 11), `calibrate` keeps `motor.tau_s` unchanged. When yaw does not come from motor torque (tricopters, SingleCopters, Bicopters, vectored-yaw tiltrotors, helicopters), `calibrate` puts the yaw error into `Izz` instead of `prop.torque_scale`. Helicopters calibrate `mass.inertia_kgm2` and skip `prop.thrust_max_n`.

## `design`

Find the best multirotor, or with `--plane` the best plane, for the requirements that you give. All the options are optional:

```sh
ardumorph design --hover-min 20 --payload-kg 0.5 --speed-ms 15 -o new.toml
ardumorph design --plane --flight-min 60 --payload-kg 0.5 -o new_plane.toml
```

Options for a multirotor:

- `--hover-min`, `--speed-ms`, `--twr`: The smallest hover time (min), top speed (m/s) and thrust to weight, with the full payload.
- `--takeoff-kg`, `--size-m`, `--prop-in`: The largest takeoff weight with payload (kg), frame diagonal (m) and propeller (in).
- `--rotors`: The exact rotor count (4, 6 or 8).
- `--avionics-separate`: A second battery gives the avionics power.

Options for a plane, with `--plane`. All the values are for the full payload:

- `--flight-min`, `--range-km`: The smallest flight time (min) and range (km), at the cruise speed. Default: 30 min.
- `--cruise-ms`: The cruise speed (m/s). Default: the speed of the best range, and at least 1.4 times the stall speed.
- `--speed-ms`, `--climb-ms`: The smallest top speed and climb rate (m/s). Default climb rate: 3 m/s.
- `--stall-ms`: The largest stall speed (m/s). Default: 12 m/s.
- `--takeoff-kg`, `--span-m`: The largest takeoff weight with payload (kg) and wing span (m).

Options for the two kinds:

- `--payload-kg`: The payload (kg).
- `--cells`, `--chemistry`: The exact cell count and battery type (`lipo` or `liion`).
- `--avionics-w`: The power of the electronics and the payload (W).
- `--altitude-m`, `--temperature-c`: The air at the flying site.
- `--goal`: `light` (default), `time` or `small`. `time` needs a limit for the weight or the size: the frame, the propeller or the wing span.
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
For a VTOL transition that did not end in `Q_TRANS_FAIL` seconds, the command prints the highest airspeed and the settings that explain the failure.
An axis with no rate controller in the log (yaw of a flying wing) has a message in place of the metrics.
A guard cut or a low `Dmod` in normal flight is a problem: examine the log before the next flight.

### Motor noise and gyro filters

`analyze` measures the motor noise in one hover log. If the log has good ESC telemetry (RPM) of all motors, it checks `INS_GYRO_FILTER` and the harmonic notch:

```
gyro noise: raw gyro, 1200 Hz, 120 windows of hover
motor lines: 147.3, 148.9, 151.2, 153.8 Hz, 35 dB over the noise
bending mode: not found (no peak that stays when the motors change speed)
filters: gyro noise 9.17 -> 1.78 deg/s, delay 3.9 ms
filter verdict: the notch is at 119 Hz and takes only 4 dB off the motor noise at 151 Hz
check first: the change is right only if the motors turn at 9018 RPM in this hover and a motor has 14 magnets (SERVO_BLH_POLES)
change: INS_HNTCH_FREQ 107.2 -> 150.6, INS_HNTCH_BW 53.6 -> 80.2, INS_HNTCH_REF 0.0725 -> 0.08996
after the change, the filters have another phase: tune again before the flight
```

Without ESC telemetry, the log does not show which lines are the motors. Then `analyze` prints the measured lines and no `change`:

```
motor lines: cannot tell, the log has no good ESC telemetry (RPM) of all motors, and only that shows which lines are the motors
lines that follow the motors: 78.6 Hz (the filters take 17 dB), 157.2 Hz (the filters take 28 dB)
```

- `motor lines`: The rotation frequency of the motors in the hover, or `cannot tell` and the reason.
- `lines that follow the motors`: Only with `cannot tell`. The 8 highest lines that change with the motor speed, the lines that agree with the motor outputs, and what the filters take off each line.
- `bending mode`: A peak that can be the first bending mode of the arms, or the reason why the log does not show one.
- `filters`: The gyro noise above 20 Hz before and after the filters, and the delay of the filters. A log with only the gyro after the filters shows one value. The crossover is an estimate from the stick movement.
- `check first`: The condition of the `change`. Examine it before you use the `change`.
- `change`: The parameters that correct the filters.
- `after the change`: The phase of the filters at the crossover, with and without the change. More phase decreases the margins of your gains. Tune again, then fly and analyze again.

A loose part, a belt or a bearing cage can turn with the motors. Its line then looks like a motor line, and it can be the higher one. A blade-pass line looks like the line of a motor with a higher speed. The line at the true motor speed can be under the noise. Thus `analyze` prints a `change` only when the log has all of these:

- Good ESC telemetry (RPM) of all motors: valid values in 90 % of the flight or more.
- The raw gyro or gyro batches, and a change of the motor speed.
- Lines at the logged RPM that are 20 dB or more over the noise.
- No line or peak at 1/2, 1/3 or 1/4 of the motor speed.
- No line above the motor speed that is not a multiple of it.
- The same filter parameters in the flight and at the end of the log. If you changed them after the landing, fly again.

These checks find most wrong pole numbers, but not all. With a wrong pole number, the RPM can be at the blade-pass lines. If the line at the true motor speed is then more than about 25 dB lower, the log does not show it. If a loose part turns at the wrong RPM, the log also does not show the error. Thus examine the condition that is printed before each `change`:

1. Measure the RPM of the motors in the hover, for example with a tachometer. Compare it with the printed RPM.
2. Alternatively, count the magnets of a motor. Compare the number with the printed number.
3. If one of them is different, do not use the `change`. Correct the number of motor poles, and fly again.

Without a `change`, find the motor lines as follows:

1. Measure the RPM of the motors in the hover. Divide it by 60.
2. Look for a line at this frequency, and read what the filters take off it.
3. If other lines follow the motors, look for a loose part, and fly without it.

Record the log as follows:

1. Set `INS_RAW_LOG_OPT` to `9`. The log then has the gyro data before and after the filters.
2. Take off and hover for 30 seconds or more, at 5 m or higher.
3. Move the roll, pitch and yaw sticks quickly from side to side.

The takeoff and the stick movement change the motor speed. A motor line moves with the motor speed, and a bending mode stays at its frequency. Without this change, `analyze` does not report a bending mode. It also does not report a mode that is in only one half of the hover.

`analyze` rejects a thin line that stays, such as the line of a fan with a constant speed. A fan that changes its speed by about 1 % looks like a bending mode. A fan near the frequency of the mode moves the result. Thus confirm each mode: fly without the part, or tap the frame. `analyze` does not report a peak within 3 % of 1/2, 1/3 or 1/4 of the motor lines, or of the logged RPM. Such a peak can be the weak line of the motors.

On the ground, the noise, the bending mode and the throttle are not those of flight. If the barometer does not show 3 m or more, `analyze` gives no noise result and `calibrate` stops with an error. Only the barometer shows the height: with an error of 3 m or more, a ground test looks like a hover. Do not use the log of a ground test.

`analyze` also prints `cannot tell` and no `change` in these conditions:

- The vehicle is a helicopter.
- The log has less than 6 s of hover with one motor speed, for example with two payloads.
- The parameters of the filters changed in the flight, or the log has no parameters.
- The motors can turn faster than half the rate of the log.
- The gyro batches are too short for the motor speed. Set `INS_RAW_LOG_OPT` to `9` for the next flight.
- The log has only the gyro after the filters. The filters can hide the motor lines, and the edge of a notch can look like a bending mode.

The command uses the best gyro data in the log: raw gyro (`GYR`), gyro batches (`INS_LOG_BAT_MASK`), or the filtered gyro in `RATE`. `RATE` shows only noise below half the loop rate. If the log has no gyro data, the command prints the parameter for the next flight.
With `INS_HNTCH_MODE` 2 to 5, the check needs the `FCNS` messages with the frequency of the notch. With `INS_HNTCH_REF` 0, the notch stays at `INS_HNTCH_FREQ` in all modes.
If the notch is off, the command proposes `INS_HNTCH_MODE` 3: the notch then follows the RPM of the motors. This mode needs 20 new RPM values each second or more, and not more than 0.2 % of zero, invalid or frozen values. With fewer good values, the command proposes `INS_HNTCH_MODE` 1: the notch then follows the throttle.
The verdict is for the parameters of the flight.

The check comes from 133 SITL hover logs of 10 frames with a known truth (`python tests/noise_flights.py score`, commit `4ead919`). These flights are clean hovers with a takeoff, short stick movements and a landing. They have no ESC telemetry. Thus no log gives a `change`. `score` counts the logs without an answer separately:

| Check | Logs | Result |
|---|---|---|
| Lines at the motor speed | 133 | All found, largest error 2.3 % |
| Bending mode, 6 dB or more over the noise, raw gyro or batches | 50 | 42 found, largest error 3.0 %. 8 not reported: 1/2, 1/3 or 1/4 of the motor speed |
| Bending mode, 6 dB or more over the noise, only `RATE` | 17 | `cannot tell` |
| No bending mode over the noise | 66 | No false mode |
| Harmonic notch: 106 right, 27 wrong | 133 | `cannot tell`, no false correction |

ESC telemetry and `INS_RAW_LOG_OPT` 9 are necessary for a `change`. The corrections were checked only with synthetic telemetry. Most of these logs were in use during the development.

The **Log** tab of the app shows the margins, the guard cuts and the slew limiter.

## `train`

Generate synthetic multirotors and train the 5-MLP ensemble warm-start surrogate (`--extra torch` required):

```sh
ardumorph train [--vehicles 5000] [--seed 0] [--chunk 84] [--device cuda] [--work local/train] [--model MODEL.npz]
```

- `--vehicles`: 1 or more. The shipped model has 5000.
- `--work`: The folder of the dataset. A second run with the same `--vehicles` and `--seed` uses the dataset again. The name of the file also has a code of the tuner and the plant model: after a change in these, the command makes a new dataset.
- `--model`: The output file. The default replaces the model of the installed package. With fewer than 1000 vehicles, the default is `surrogate.npz` in the `--work` folder: such a model is only a test of the command.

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

- It finds the propellers from the names of the parts. When no part with such a name has twisted blades, it takes the parts that have them. It then gives the motor positions, the frame, the propeller diameter, the blades and the drag area.
- The blades and the hub of one propeller must touch. If they are separate parts, each one must have the name of a propeller, or its number in `--propellers`. Without the hub, each blade counts as a propeller.
- Open the blades of folding propellers in the CAD program before you save the STEP file. Folded blades give a wrong diameter and a wrong direction.
- `-o` writes a new specification: the geometry comes from the STEP file, and the weight, the motor and the battery come from `--spec`. When the arm length changes by more than 10 %, the command removes `mass.arm_kg` and `mass.body_size_m` of the old frame. ArduMorph then estimates them.
- A Y6 with equal angles between its arms gets the ArduPilot frame Y6B. Each motor keeps its real position.
- `--front-deg` is the direction of the nose, counterclockwise from above, from the CAD X axis (the Y axis when X is up). Without it, the command takes a direction that fits a standard frame. For a QuadPlane, the cruise propeller, the tail and the fin give the direction. The command stops when they do not show which end is the front.
- `--propellers` is a part of the names of the propellers, or the numbers of the parts (`3,8,12,15`). One number alone (`5045`) is a part of a name. Use it when the names do not contain "prop" or "rotor". The error message gives the numbers of the largest parts.

For a vehicle with a wing, start from a specification with the same number of motors and the same wing, tail and fin:

- QuadPlane: `examples/quadplane.toml`.
- Tiltrotor with 3 motors: `examples/tricopter_tiltrotor.toml`.
- Tiltrotor with 4 motors: `examples/quadplane.toml` with the `[vtol]` table of `examples/tiltrotor.toml`. The import does not support a V-tail of two panels.

The command also reads the wing, the tail and the fin. It turns tilted motors to the hover position. One motor or more must point up in the file: the command refuses a tiltrotor with all its motors tilted forward. The origin of the new specification is the quarter chord of the wing: set the battery position to get your balance point.

The command prints the position and the spin of each motor that it writes. A STEP file does not give the weight, the motor data, the propeller pitch, the spin directions and the incidence of the wings. Check these values.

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
| `design_airframe` | The best multirotors or planes (`vehicle`), in numbers, for a set of requirements | Nothing |
| `check_airframe` | Hover throttle, thrust to weight, hover time, currents and warnings | Nothing |
| `tune_airframe` | The safety checks and the gains | Writes `ardumorph.param`, `ardumorph.lua` and `report.md` |
| `calibrate_airframe` | The measured values against the expected values | Writes a new specification |
| `analyze_log` | The guard cuts, rate errors and stability margins of a flight. With `spec`, a hover log without a chirp also gives margins | Nothing |
| `preview_upload` | The parameters that an upload changes, the script that it writes or removes, and a token. Without a device: the serial ports | Writes a backup to `~/ArduMorph/backups` |
| `upload_tune` | The number of parameters set and the undo folder | **Sets the parameters of the vehicle and reboots it** |

`upload_tune` needs the token of `preview_upload`. The token is valid for one upload of the same files to the same device. Let your client ask you before each call of this tool. Remove the propellers before the upload. To undo an upload, use both tools with the undo folder as `out_dir`.
