# User guide

## Find a design from requirements

Use this step when you do not have a vehicle yet. In the app, open the **Design** tab:

1. Select **Multirotor** or **Plane**.
2. Type only the requirements that you have, for example the flight time and the payload. Leave the other fields blank.
3. Select the goal: the lightest vehicle, the longest flight, or the smallest frame or wing span.
4. Click **Find the best design**. The table shows up to four designs in numbers: motor, propeller, ESC, battery, and frame or wing.
5. Click **Use** below an option. The app puts its values in the vehicle fields.
6. Choose products that are near these numbers. Then replace the estimates with the values of your parts.

The flight time and the range of a plane are for the cruise speed in the table. The flight time of a plane is less exact than the hover time. Refer to [Method](method.md) for the errors against published planes.

When no design meets all the requirements, the tab shows the changes that make a design possible. One of them is enough.
On the command line, use [`ardumorph design`](commands.md#design).

## 1. Write the specification

Start from an example in `examples/` or create a new `.toml` file. See [Specification](spec.md) for all sections.

Examples included in the repository:

- `examples/tquad.toml`: Asymmetric quadcopter with custom motor positions.
- `examples/x8_coax.toml`: Coaxial X8 octocopter.
- `examples/y6.toml`: Coaxial Y6B hexacopter.
- `examples/tricopter.toml`: Tricopter with tail yaw servo.
- `examples/heli500.toml`: 500-class collective-pitch helicopter.
- `examples/heli_tandem.toml`: Tandem helicopter with two collective-pitch rotors.
- `examples/plane.toml`: Conventional 3-axis fixed-wing plane.
- `examples/flying_wing.toml`: Tailless elevon flying wing.
- `examples/quadplane.toml`: Lift+cruise QuadPlane.
- `examples/tiltrotor.toml`: Dual-front tiltrotor with V-tail.
- `examples/bicopter_tiltrotor.toml`: Bicopter tiltrotor (`Q_TILT_TYPE = 3`) with V-tail.
- `examples/wing45.toml`: Motors-only QuadPlane tailsitter.
- `examples/tandem.toml`: Motors-only biplane tailsitter.
- `examples/tailsitter.toml`: Biplane tailsitter with elevons in the propeller wash.

## 2. Generate the first-flight tune

Run `predict` with `--first-flight` when motor lag, thrust, or inertia values come from estimates:

```sh
uv run ardumorph predict my_drone.toml --first-flight -o out/
```

Review `out/report.md` for warnings, estimated parameters, and stability margins.

## 3. Load parameters and script

Remove all propellers before bench testing.

**Upload command.** Connect the flight controller with USB (or a telemetry radio) and close Mission Planner. Then run:

```sh
uv run --extra upload ardumorph upload out/ COM3
```

Use the serial port of your board (`/dev/ttyACM0` on Linux), or `udpin:0.0.0.0:14550` for a network link.
The command first saves all parameters of the board to `out/backup_<date>_<time>.param` and prints each change as `NAME: old -> new`. Add `--dry-run` to see the changes and set nothing.
The command sets each parameter and reads it back. It reboots when new parameters appear (for example `Q_` parameters after `Q_ENABLE`), then sets them.
It writes `ardumorph.lua` to `APM/scripts` with MAVFTP and reboots the board. The vehicle must be disarmed.
After the reboot, it checks that the script runs. A warning tells you when the script did not start: do not fly then.
If `out/` has no `ardumorph.lua`, the command removes the `ardumorph.lua` of an older tune from the board.
After the upload, do step 6 below.
In the desktop app, open the arrow menu of **Export tune…** and click **Upload to flight controller**. Then click the port.

**Undo an upload.** Each upload writes a folder `undo_<date>_<time>` with the old parameters and the old script. To go back, upload this folder:

```sh
uv run --extra upload ardumorph upload out/undo_<date>_<time> COM3
```

In the desktop app, open the same arrow menu, click **Undo the last upload** and click the port. The app shows the date of the upload and each change. Click **Undo the upload on …** to start the undo.
The app uses the newest undo folder of the connected vehicle.
If an upload or an undo fails, start it again. The undo then goes back to the values before the first try.

**Manual load.** Use these steps if you do not use the upload command:

1. Remove all propellers before bench testing.
2. In Mission Planner, open **Config > Full Parameter List**.
3. Load `out/ardumorph.param` and click **Write Params**.
4. For QuadPlanes or tailsitters, reboot the flight controller and write `ardumorph.param` a second time so `Q_` parameters apply. For **Tiltrotors**, reboot a **second time** after `Q_TILT_ENABLE = 1` and write `ardumorph.param` a third time so `Q_TILT_*` parameters apply. For helicopters (`FRAME_CLASS` 6 or 11), flash the `arducopter-heli` firmware build (standard `arducopter` rejects helicopter frames).
5. Copy `out/ardumorph.lua` to `APM/scripts` on the SD card (not needed for rotorless fixed-wing planes), then reboot.
6. Confirm `"ArduMorph"` messages appear in **Messages** and verify motor spin directions in **Motor Test** (for helicopters, bench-verify swashplate, tail, and governor blades-off instead).

## 4. Calibrate from a flight log

For multirotors, helicopters and VTOL hover frames, first read the [flight test procedure](flight-test.md). Hover **30 s (minimum 25 s airborne)** in AltHold or QLoiter, at 5 m or higher, without payload, applying four crisp roll, pitch, and yaw stick doublets. Fixed-wing planes have no calibration. Download the `.bin` log and run:

```sh
uv run ardumorph calibrate my_drone.toml flight.bin
uv run ardumorph predict my_drone_calibrated.toml -o out/
```

Write the updated `out/ardumorph.param` and `out/ardumorph.lua` to the vehicle.

**Sport profile (multirotors).** For faster disturbance rejection, predict the calibrated file with `--profile sport`:

```sh
uv run ardumorph predict my_drone_calibrated.toml --profile sport -o out_sport/
```

The sport tune keeps a margin of 35 deg and 4.5 dB (standard: 45 deg and 6 dB) and gives less weight to motor noise.
In SITL in gusts, its attitude error was 0.6 times that of the standard tune (0.26 deg against 0.45 deg RMS). Its lowest phase margin was 40 deg.
After a payload drop in calm air, it settled in 0.42 s (standard: 0.69 s).
The motor commands were 1.5 times more noisy, so the motors become hotter. ArduMorph refuses the sport profile for a specification that is not calibrated.

## 5. Onboard controls

`ardumorph.lua` registers three `AMRF_*` parameters on the flight controller and supports an optional RC feel dial:

- `AMRF_ENABLE` (default `1`): Set to `1` to schedule gains by mass and airspeed, or `0` to stop all parameter changes (the `FRAME_CLASS = 17` mixer stays loaded). When you are armed in `AUTOTUNE` (or `QAUTOTUNE`), the script saves `AMRF_ENABLE = 0`. The gains that AutoTune saves then stay. To use the ArduMorph schedule again, set `AMRF_ENABLE` to `1`.
- `AMRF_OSC` (default `5`, helicopters `2`): Sensitivity of the oscillation guard. It is the lowest slew-rate limit (`SRate` in the PID messages). A value above the default also raises the gyro limit. See [Flight test](flight-test.md) for the counts of the guard. Set to `1000000` during SYSID chirps and restore immediately afterward.
- `AMRF_CG` (default `1`): Enable (`1`) or disable (`0`) continuous CG throttle-factor trim on custom `FRAME_CLASS = 17` mixers.
- **Feel dial (`RCx_OPTION = 300`)**: Assign a spare RC knob/switch to Scripting1 (`300`) to blend in flight between gentle (`0`) and full tuned (`1`) attitude response.
  The applet `VTOL-quicktune.lua` also uses option `300` by default (`QUIK_RC_FUNC`). If you use QuickTune, set `QUIK_RC_FUNC` to another option (for example `301`), or a dial that is not low looks like the tune switch: the script then saves `AMRF_ENABLE = 0`.

## 6. Desktop and browser app

Both the Avalonia desktop app and WebAssembly browser app share the same split-pane workbench:

- **Top toolbar**: Pick a starting preset, or **Open…** and **Save…** a `.toml` specification. **Calibrate from log…** reads a hover log (`.bin`) of a supported rotorcraft or VTOL frame. **Gentle first flight** gives a first-flight tune at 70% bandwidth; clear it for a full-bandwidth tune. Click **First-flight tune** or **Final tune**. The moon or sun button changes the theme. Only one button has the primary look: the tune button before a tune, and **Export tune…** after it. After a tune, the tune button reads **Tune again**.
- **Left inspector**: Configure **Frame and mass**, **Propulsion and battery** (or helicopter rotor / servo / vane panels), **Per-motor overrides**, **Wing and VTOL (ArduPlane 4.7)** (wings, control surfaces, and VTOL mode), and **Controller and measured data** (loop rate, `FSTRATE_ENABLE` on Copter, ESC RPM telemetry, CAD inertia, and thrust-stand data).
- **Motor from the catalog**: At the top of **Propulsion and battery**. Type words of the name in any order (`velox 2207`), then press Enter for the first match or click a motor. The motor fills KV, stator size, resistance, no-load current and mass. The catalog has 285 motors from MAD Components (226), T-Motor, SunnySky, EMAX, iFlight, Scorpion and BrotherHobby. Each value comes from the data sheet of the maker; the app shows the source page. Some makers do not give the stator size. It then comes from the model number (5008: 50 x 8 mm), from a motor with the same case, or from an estimate. The notes of the motor say which. An estimated diameter can be 10 % wrong; for three vehicles with large motors (M6C12, M10 and M20) this changed the gains by 3 % at most. Motors for more than 14 cells are in the list, but ArduMorph cannot tune them. The app also warns when the battery cells are outside the range of the maker.
- **Per-motor overrides**: Each override has the same motor and propeller catalogs, for a frame with different parts on some arms. A pick also sets the resistance, the no-load current and the mass, which the row does not show. If you then type a new KV, stator size or propeller, these values go and ArduMorph estimates them.
- **Propeller from the catalog** and **Battery from the catalog**: Below the motor, with the same search. Pick a propeller to fill diameter, pitch, blades and mass. Pick a battery to fill chemistry, cells, capacity, C rating, mass and size; the cell voltages and the resistance then come from the chemistry. The data is from [FPV-DB](https://fpv-db.com) (CC BY 4.0) and [OpenCopterCalc](https://github.com/TotallyNotAHackerTrustMeIAmADolphin/opencoptercalc) (MIT): about 530 propellers from 1.2 to 73 in, and 550 packs from 1S to 14S and up to 84 Ah. The app shows the shop page of each part. A propeller mass far from the estimate for its size is a pack mass on the shop page, so the catalog leaves it out. A LiPo C rating from a shop is often a burst rate, not a continuous rate.
- **Airframe tab**: Shows the key figures of the airframe at the top: hover throttle, thrust to weight, takeoff weight, hover time, currents, lean limit, motor heat, range and level speed. A line below each figure gives its good range or its condition. A range goes from no payload to full payload. Below them, it shows the 2D motor layout (ArduPilot motor numbers, Motor Test letters after a tune, spin colors) and the 3D view of wings, coaxial offsets and canted thrust axes. Drag the 3D view to turn it. In the desktop app, **Import STEP file…** reads the motor positions, the propellers and the drag area from a CAD file of a multirotor, and **Export to Gazebo…** writes a simulation model. A helicopter shows its main rotor and tail rotor, or its two tandem rotors.
- **Tune tab**: Opens after a tune. Each section has one line that tells what it shows.
  - **Headline**: The tune type, and a badge that tells if all the safety checks pass. When a check fails, the badge is red and **Export tune…** is no longer the primary button. When a check passes within 10% of its limit, its row is amber and a note next to the badge gives the count.
  - **Safety**: One row for each check: the value, a bar and the limit. The rows are phase and gain margin, the same margins across the payload range and through the wing stall, and on a motor-only tailsitter the large-disturbance checks. The tick is at the limit on every row, a longer bar is safer, and **Spare** gives the distance to the limit (negative: the check fails). A row that fails its limit is red. Point at a row to see what it checks.
  - **Gains**: P, I, D, FF and angle P of each axis. A vehicle with a wing has one set for hover and one for each airspeed of the Lua gain schedule. Point at a gain to see its parameter name. A gain that `ardumorph.lua` sets in flight has no parameter. A dash is a gain of zero. The FF column is hidden when every FF gain is zero.
  - **Predicted step response**: The model response of each axis to a 20° step at minimum mass, with the exported gains. Select **Roll**, **Pitch** or **Yaw**. In a wide window, the gains and the step response are side by side.
  - **Before the first flight**: The bench and flight steps as a checklist.
  - **Export tune…**: Writes `ardumorph.param`, `ardumorph.lua` and `report.md` to a folder. A tune without a script removes the `ardumorph.lua` of an older tune from that folder. The arrow menu saves one file, uploads the tune to a flight controller on USB, the network or SITL, or undoes the last upload. Before the upload, the app shows each parameter that changes, with its old and new value. It sets nothing until you click **Upload to …**. In the browser app, the button opens the menu. **View report** shows the full report.
- **Compare tab**: Click **Keep this airframe**. Then change a motor, a propeller, a battery or a weight in the fields. The tab shows the figures of up to three kept airframes next to those of the fields, with the longest flight and the climb rate. **Use** puts a kept airframe back in the fields. The takeoff weight is your value: if you change to a heavier part, correct the weight too. The tab warns you when you did not.
- **Log tab**: Click **Open log…** and pick the DataFlash log (`.bin`) of a flight. The tab shows the results of [`ardumorph analyze`](commands.md#analyze):
  - **Oscillation guard**: Each gain cut of `ardumorph.lua`, with its time and reason.
  - **Failed transitions**: Each VTOL transition that did not end in `Q_TRANS_FAIL` seconds, with the airspeed that it reached and the reason.
  - **Stability margins**: The phase and gain margin of each axis that has a SYSID chirp. A margin below 45° or 6 dB is red.
  - **Margins without a chirp**: The margins of the gains that flew, from a hover with stick movement. The vehicle in the fields must be the vehicle of the log. **Too high** and **Too low** are about the gains. The numbers are for calm air. With a slow ESC or a very soft frame, the margin can be below the lower number. Click **Make a new tune from this log** to correct the vehicle and tune it.
  - **Rate controller**: The rate error, the target rate and the lowest `Dmod` of each axis.
  - **Gyro noise and filters**: The motor lines, a possible bending mode, and what the filters do. A **Change** is right only if the **Check first** line before it is true.
- **Status strip** (bottom): Shows progress, errors and the result of a log calibration.
