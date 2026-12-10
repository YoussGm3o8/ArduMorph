# Specification file

The specification file is a TOML file. It gives the hardware data of one airframe.
Each field is necessary unless the table shows a default value.
A field name that ArduMorph does not know is an error.

## Conventions

- **Body frame:** x points forward, y points right, z points down. The origin is the centre of the frame.
- **Positions and sizes:** metres. A size is the length of a box along x, y and z.
- **Mass case:** the vehicle at one takeoff mass. ArduMorph tunes two mass cases: minimum mass (no payload) and maximum mass (full payload).
- All motors and propellers are the same type.

## Top level

| Field | Default | Meaning |
|---|---|---|
| `name` | File name | Name of the vehicle in the report and the Lua script. Use only letters, digits, `_`, `.` and `-`. |

## Short specification

Only these fields are necessary: `frame.class`, `frame.type`, `frame.size_m`, `mass.min_kg`, `motor.kv`, `motor.stator_diameter_mm`, `motor.stator_height_mm`, `prop.diameter_in`, `prop.pitch_in` and `battery.cells`.
ArduMorph estimates the other fields. The report lists each estimated value.

| Estimated field | Estimate |
|---|---|
| `mass.max_kg` | `mass.min_kg`: no payload. |
| `motor.resistance_ohm`, `motor.no_load_current_a` | Fit to 86 motors, from the stator size and the KV. Standard deviation 22% and 25%. |
| `motor.mass_kg` | Fit to catalogue values, from the stator size. Standard deviation 11%. |
| `prop.mass_kg`, `prop.blades` | 12 g for a 10 inch propeller with 2 blades, scaled with the diameter and the blades. 2 blades. |
| `battery.mass_kg`, `battery.position_m`, `battery.size_m` | Typical proportions of a multirotor. |
| `mass.arm_kg`, `mass.body_size_m`, `mass.payload_position_m`, `mass.payload_size_m` | Typical proportions of a multirotor. |

Use the stator size from the data sheet of the motor.
The number in a motor name is often the stator size: a 2212 motor has a 22 x 12 mm stator.
But names do not agree: a MAD 1005 motor has a 100 x 5 mm stator.

The estimates are sufficient for the first-flight tune. The log of one hover then gives the measured values. Refer to [flight-test.md](flight-test.md).

## `[frame]` (optional)

Use this section for a standard ArduPilot frame. Give `class` and `type` together.
Without this section, ArduMorph sets `FRAME_CLASS` = 17 and `ardumorph.lua` is the motor mixer.

| Field | Unit | Meaning |
|---|---|---|
| `class` | - | `FRAME_CLASS` value. An integer. |
| `type` | - | `FRAME_TYPE` value. An integer. |
| `size_m` | m | Optional. Distance between opposite motors. ArduMorph then makes the `[[motors]]` blocks. Do not give `[[motors]]` with this field. |

Permitted pairs:

| `class` | `type` | Frame |
|---|---|---|
| 1 | 0 | Quad plus |
| 1 | 1 | Quad X |
| 1 | 12 | Quad X, Betaflight motor order |
| 2 | 0 | Hexa plus |
| 2 | 1 | Hexa X |
| 3 | 0 | Octa plus |
| 3 | 1 | Octa X |
| 4 | 1 | Octa-quad X (coaxial X8) |

## `[mass]`

| Field | Unit | Default | Meaning |
|---|---|---|---|
| `min_kg` | kg | | Takeoff mass without payload. Includes the battery. |
| `max_kg` | kg | `min_kg` | Takeoff mass with full payload. Not less than `min_kg`. |
| `arm_kg` | kg | Estimated | Mass of one arm. Zero or more. |
| `body_size_m` | m | Estimated | Box at the origin. It holds the mass that is not in motors, propellers, arms or battery. |
| `payload_position_m` | m | Estimated | Centre of the payload. |
| `payload_size_m` | m | Estimated | Box size of the payload. |
| `inertia_kgm2` | kg m² | Calculated | Measured inertia [Ixx, Iyy, Izz] at `min_kg`, about the centre of gravity. Calibration field. |

To get the inertia from a CAD model:

1. Model all parts with their real masses: frame, motors, propellers, ESCs, flight controller, battery and cables. Do not include the payload.
2. Set the axes of the model: x forward, y right, z down.
3. Read the moments of inertia about the centre of mass from the mass properties of the CAD program. Use Ixx, Iyy and Izz. ArduMorph ignores the products of inertia.
4. Convert to kg m². 1 kg m² = 1 000 000 kg mm² = 1 000 000 000 g mm².

A value that is not 0.5 to 2 times the model value is an error. This usually shows a unit error.
The log of the first hover gives a measured inertia. It replaces the CAD values.

To measure the inertia about one axis:

1. Hang the vehicle, without payload, on two vertical strings of equal length. The axis must point up. The centre of gravity must be in the middle between the strings.
2. Turn the vehicle a few degrees about the vertical axis and release it.
3. Measure the time of 20 swings. Divide by 20 to get the period `T`.
4. Calculate `I = m g d² T² / (16 π² L)`. `d` is the distance between the strings and `L` is their length.

## `[battery]`

| Field | Unit | Default | Meaning |
|---|---|---|---|
| `cells` | - | | Number of cells in series. An integer from 1 to 14. |
| `mass_kg` | kg | Estimated | Battery mass. |
| `position_m` | m | Estimated | Centre of the battery. |
| `size_m` | m | Estimated | Box size of the battery. |
| `cell_v_max` | V | 4.2 | Cell voltage when full. |
| `cell_v_min` | V | 3.3 | Cell voltage when empty. More than 0 and less than `cell_v_max`. |

## `[motor]`

| Field | Unit | Default | Meaning |
|---|---|---|---|
| `kv` | rpm/V | | Speed constant. |
| `stator_diameter_mm` | mm | | Stator diameter, from the data sheet. |
| `stator_height_mm` | mm | | Stator height, from the data sheet. Necessary if `mass_kg`, `resistance_ohm` or `no_load_current_a` is not given. |
| `resistance_ohm` | ohm | Estimated | Winding resistance from the data sheet. |
| `no_load_current_a` | A | Estimated | No-load current. Zero or more. |
| `mass_kg` | kg | Estimated | Mass of one motor. Include the ESC if it is on the arm. |
| `tau_s` | s | Calculated | Measured thrust time constant. Calibration field. |

## `[prop]`

| Field | Unit | Default | Meaning |
|---|---|---|---|
| `diameter_in` | inch | | Propeller diameter. |
| `pitch_in` | inch | | Propeller pitch. Pitch divided by diameter must be 0.25 to 1.0. |
| `blades` | - | 2 | Number of blades. An integer, 2 to 16. |
| `mass_kg` | kg | Estimated | Mass of one propeller. |
| `thrust_max_n` | N | Calculated | Measured static thrust of one rotor at full throttle and full battery. Calibration field. |

## `[esc]` (optional)

| Field | Default | Meaning |
|---|---|---|
| `telemetry` | `false` | `true` if the ESCs send RPM to the flight controller. Selects the notch filter mode. |

## `[[motors]]`

Write one `[[motors]]` block for each motor. They are not necessary with `frame.size_m`.
Write the blocks in ArduPilot motor number order: the first block is motor 1.

| Field | Unit | Default | Meaning |
|---|---|---|---|
| `position_m` | m | | Position of the rotor. |
| `spin` | - | | `"cw"` or `"ccw"`, as seen from above. |
| `axis` | - | `[0, 0, -1]` | Thrust direction. The default is up. Not `[0, 0, 0]`. |

A minimum of three motors is necessary.
For a standard frame, ArduMorph compares each motor with the firmware table. A wrong order or spin is an error.
A rotor directly below another rotor is a coaxial lower rotor. ArduMorph gives it 70% thrust. Its reaction torque does not change.

## `[wing]` (optional)

A `[wing]` section makes the vehicle a winged vehicle with no control surfaces.
The motors control the attitude in hover and in forward flight.
The output is then for ArduPlane (QuadPlane tailsitter), not for ArduCopter.
Refer to [wing.md](wing.md).

| Field | Unit | Default | Meaning |
|---|---|---|---|
| `span_m` | m | | Wing span. |
| `area_m2` | m^2 | | Wing area. |
| `incidence_deg` | deg | | Angle from the rotor plane to the wing chord. From 20 to 90. |
| `position_m` | m | | Quarter-chord point at the middle of the span. |
| `mass_kg` | kg | | Wing mass. It is a part of `mass.min_kg`. |
| `cruise_ms` | m/s | | Highest airspeed of the gain schedule, at minimum mass. |
| `cd0` | - | `0.03` | Profile drag coefficient of the wing. |
| `body_drag_area_m2` | m^2 | `0.02` | Drag area (drag coefficient times area) of all other parts. |

`incidence_deg = 90` is a tailsitter: the chord is along the thrust direction.
`incidence_deg = 45` is a vehicle that cruises tilted 45 deg forward.
The leading edge points forward and up in the hover attitude.

## `[[wings]]` and `[aero]` (optional)

Use these sections for a vehicle with two or more wings, for example a tandem with a front wing and a rear wing.
Do not use them together with `[wing]`.

Each `[[wings]]` table is one wing. It has these fields of `[wing]`: `span_m`, `area_m2`, `incidence_deg`, `position_m`, `mass_kg`.
The `[aero]` section has the fields for the full vehicle: `cruise_ms` (necessary), `cd0` and `body_drag_area_m2`. `cd0` applies to each wing.

The first wing is the reference wing. Its `incidence_deg` sets the fixed-wing frame of ArduPlane (`Q_TRIM_PITCH`) and the airspeed sensor axis.
Refer to `examples/tandem.toml` and to [wing.md](wing.md).

A `[wing]` file and the same wing as one `[[wings]]` table with `[aero]` give the same tune.

## Calibration fields

The model is an estimate. Three measured values replace model values.
`ardumorph calibrate` and the app set them from the log of one hover. Refer to [flight-test.md](flight-test.md).

- `prop.thrust_max_n` sets the thrust of the rotor. Without it, the median thrust error is 10%, and propellers of 6 inch and less read approximately 25% high.
  The value must be 0.5 to 2 times the model thrust.
- `motor.tau_s` sets the thrust time constant.
- `mass.inertia_kgm2` sets the inertia without payload. Each value must be 0.5 to 2 times the model value.

In simulation, the time constant and the inertia are more important for the margins than the thrust. Refer to [results.md](results.md).

## Example

```toml
name = "quad10"

[frame]
class = 1
type = 1

[mass]
min_kg = 1.1
max_kg = 2.1
arm_kg = 0.035
body_size_m = [0.16, 0.10, 0.05]
payload_position_m = [0.02, 0.0, 0.08]
payload_size_m = [0.10, 0.10, 0.08]

[battery]
cells = 4
mass_kg = 0.47
position_m = [0.0, 0.0, -0.04]
size_m = [0.14, 0.045, 0.035]

[motor]
kv = 920
resistance_ohm = 0.117
no_load_current_a = 0.5
mass_kg = 0.075
stator_diameter_mm = 22

[prop]
diameter_in = 10
pitch_in = 4.5
blades = 2
mass_kg = 0.012
thrust_max_n = 11.0

[esc]
telemetry = false

[[motors]]            # motor 1: front right
position_m = [0.177, 0.177, 0.0]
spin = "ccw"

[[motors]]            # motor 2: rear left
position_m = [-0.177, -0.177, 0.0]
spin = "ccw"

[[motors]]            # motor 3: front left
position_m = [0.177, -0.177, 0.0]
spin = "cw"

[[motors]]            # motor 4: rear right
position_m = [-0.177, 0.177, 0.0]
spin = "cw"
```

More examples are in `examples/`.

## Errors

| Message | Cause | Correction |
|---|---|---|
| `missing field X` | A necessary field is not in the file. | Add the field. |
| `give frame.size_m or [[motors]], not the two` | The file has the frame size and a motor list. | Remove one of the two. |
| `unknown field in X: ...` | A field name is not in the tables above. | Correct the spelling or remove the field. |
| `X must be a table` | A section is not a TOML table. | Write the section as `[X]`. |
| `X must be a number` | The value is text, or is not finite. | Give a number without quotation marks. |
| `X must be an integer` | `cells` or `blades` has a fraction. | Give a whole number. |
| `X must be a list of 3 numbers` | A position, size or axis is not `[x, y, z]`. | Give three numbers. |
| `X must be > 0` | A value is zero or negative. | Correct the value. |
| `X must be >= 0` | `no_load_current_a` or `arm_kg` is negative. | Correct the value. |
| `battery.cells must be from 1 to 14` | The cell count is out of range. | Correct the value. |
| `esc.telemetry must be true or false` | The value is text or a number. | Write `true` or `false` without quotation marks. |
| `motors must be a list of [[motors]] tables` | `motors` is a number or a single table. | Write one `[[motors]]` table for each motor. |
| `battery.cell_v_min must be > 0 and < battery.cell_v_max` | The cell voltages are in the wrong order. | Correct the voltages. |
| `name can have only letters, digits, '_', '.' and '-'` | The name has a space or a special character. | Change the name. |
| `frame.class must be an integer` | `class` or `type` is not a whole number. | Give a whole number. |
| `motors[i].axis must not be zero` | The thrust direction has no length. | Give a direction. |
| `prop.blades must be from 2 to 16` | Fewer than 2 or more than 16 blades. | Correct the value. |
| `motors[i].spin must be "cw" or "ccw"` | Wrong spin text. | Use `"cw"` or `"ccw"`. |
| `a multirotor needs at least 3 motors` | Fewer than three `[[motors]]` blocks. | Add the motors. |
| `motors cannot all be at the centre` | All motor positions are at the origin. | Correct the positions. |
| `battery.size_m must have values > 0`, `mass.body_size_m must have values > 0` | A box size has a zero or negative value. | Correct the size. |
| `mass.payload_size_m must have values >= 0` | A payload size is negative. | Correct the size. |
| `mass.inertia_kgm2 must have values > 0` | An inertia value is zero or negative. | Correct the value. |
| `wing.cd0 and wing.body_drag_area_m2 must be >= 0` | A drag value is negative. | Correct the value. |
| `wing.incidence_deg must be from 20 to 90` | The wing angle is out of range. `wings[i].incidence_deg` for a wing of a list. | Correct the value. |
| `give one wing as [wing], or the wings as [[wings]] with [aero]; not both` | The file has `[wing]` and `[[wings]]` or `[aero]`. | Keep one of the two forms. |
| `missing field spec.aero` | The file has `[[wings]]` and no `[aero]`. | Add `[aero]` with `cruise_ms`. |
| `[aero] needs [[wings]]` | The file has `[aero]` and no wing. | Add the wings or remove `[aero]`. |
| `no level trim at X m/s: ...` | The motors cannot hold level flight at this airspeed. | Decrease the cruise airspeed (`wing.cruise_ms` or `aero.cruise_ms`), increase the propeller pitch, or move the wing nearer to the centre of gravity. |
| `mass.max_kg must be >= mass.min_kg` | The mass values are in the wrong order. | Correct the masses. |
| `prop pitch/diameter ... is outside the model range` | The propeller is outside the thrust model. | Use a propeller with a ratio of 0.25 to 1.0. |
| `frame.class and frame.type must be given together` | Only one of the two fields is given. | Give the two fields, or remove `[frame]`. |
| `frame class/type ... is not supported` | The pair is not in the table above. | Remove `[frame]` to use the Lua mixer. |
| `frame class/type ... has N motors, the spec has M` | Wrong number of `[[motors]]` blocks. | Correct the motor list. |
| `motors[i] does not match frame class/type` | Motor order or spin does not agree with the firmware. | Put the motors in ArduPilot motor number order. Check `spin`. |
| `mass.min_kg is less than motors + props + arms + battery + wing` | The parts are heavier than the minimum mass. | Correct the masses. |
| `prop.thrust_max_n ... is N times the model value` | The measured thrust is less than 0.5 or more than 2 times the model thrust. | Check the motor, propeller and battery data. |
| `mass.inertia_kgm2 is N times the model value` | A measured inertia is less than 0.5 or more than 2 times the model value. | Check the unit and the axis order. |
| `the battery voltage cannot overcome motor.resistance_ohm and motor.no_load_current_a` | The motor cannot turn at full throttle in the model. | Check the motor and battery data. |
| `the vehicle cannot lift ...` | Maximum thrust is less than the weight. | Check the mass and propulsion data. |
| `hover throttle ... the firmware limit is 0.6875` | The vehicle is too heavy for its thrust. | Decrease `max_kg` or use more thrust. |
| `the motor layout cannot control roll, pitch, yaw and thrust independently` | The layout has no control on one axis. | Check positions and spins. |
| `the motor layout needs negative thrust on a motor to hover` | The centre of gravity is outside the motor layout. | Check positions and masses. |
| `a mixer axis has no control authority` | One axis has zero or negative torque. | Check positions and spins. |

One more error comes from the tuning, not from the specification file:

| Message | Cause | Correction |
|---|---|---|
| `the margin limits are not met for ...` | No gain set is stable enough for the two mass cases. The message shows all margins. | Decrease `mass.max_kg`. A smaller payload range makes the two mass cases closer. |
