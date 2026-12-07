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

## `[frame]` (optional)

Use this section for a standard ArduPilot frame. Give the two fields together.
Without this section, ArduMorph sets `FRAME_CLASS` = 17 and `ardumorph.lua` is the motor mixer.

| Field | Meaning |
|---|---|
| `class` | `FRAME_CLASS` value. An integer. |
| `type` | `FRAME_TYPE` value. An integer. |

Permitted pairs:

| `class` | `type` | Frame |
|---|---|---|
| 1 | 0 | Quad plus |
| 1 | 1 | Quad X |
| 2 | 1 | Hexa X |
| 4 | 1 | Octa-quad X (coaxial X8) |

## `[mass]`

| Field | Unit | Meaning |
|---|---|---|
| `min_kg` | kg | Takeoff mass without payload. Includes the battery. |
| `max_kg` | kg | Takeoff mass with full payload. Not less than `min_kg`. |
| `arm_kg` | kg | Mass of one arm. Zero or more. |
| `body_size_m` | m | Box at the origin. It holds the mass that is not in motors, propellers, arms or battery. |
| `payload_position_m` | m | Centre of the payload. |
| `payload_size_m` | m | Box size of the payload. |
| `inertia_kgm2` | kg m² | Optional. Measured inertia [Ixx, Iyy, Izz] at `min_kg`, about the centre of gravity. Calibration field. |

To measure the inertia about one axis:

1. Hang the vehicle, without payload, on two vertical strings of equal length. The axis must point up and the centre of gravity must be in the middle between the strings.
2. Turn the vehicle a few degrees about the vertical axis and release it.
3. Measure the time of 20 swings. Divide by 20 to get the period `T`.
4. Calculate `I = m g d² T² / (16 π² L)`. `d` is the distance between the strings and `L` is their length.

## `[battery]`

| Field | Unit | Default | Meaning |
|---|---|---|---|
| `cells` | - | | Number of cells in series. An integer from 1 to 14. |
| `mass_kg` | kg | | Battery mass. |
| `position_m` | m | | Centre of the battery. |
| `size_m` | m | | Box size of the battery. |
| `cell_v_max` | V | 4.2 | Cell voltage when full. |
| `cell_v_min` | V | 3.3 | Cell voltage when empty. More than 0 and less than `cell_v_max`. |

## `[motor]`

| Field | Unit | Default | Meaning |
|---|---|---|---|
| `kv` | rpm/V | | Speed constant. |
| `resistance_ohm` | ohm | | Winding resistance from the data sheet. |
| `no_load_current_a` | A | | No-load current. Zero or more. |
| `mass_kg` | kg | | Mass of one motor. Include the ESC if it is on the arm. |
| `stator_diameter_mm` | mm | | Stator diameter. For a 2207 motor, this is 22. |
| `tau_s` | s | Calculated | Measured thrust time constant. Calibration field. |

## `[prop]`

| Field | Unit | Default | Meaning |
|---|---|---|---|
| `diameter_in` | inch | | Propeller diameter. |
| `pitch_in` | inch | | Propeller pitch. Pitch divided by diameter must be 0.25 to 1.0. |
| `blades` | - | | Number of blades. An integer, 2 or more. |
| `mass_kg` | kg | | Mass of one propeller. |
| `thrust_max_n` | N | Calculated | Measured static thrust of one rotor at full throttle and full battery. Calibration field. |

## `[esc]` (optional)

| Field | Default | Meaning |
|---|---|---|
| `telemetry` | `false` | `true` if the ESCs send RPM to the flight controller. Selects the notch filter mode. |

## `[[motors]]`

Write one `[[motors]]` block for each motor.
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

## Calibration fields

The model is an estimate. Three measured values replace model values:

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
| `prop.blades must be >= 2` | Fewer than two blades. | Correct the value. |
| `motors[i].spin must be "cw" or "ccw"` | Wrong spin text. | Use `"cw"` or `"ccw"`. |
| `a multirotor needs at least 3 motors` | Fewer than three `[[motors]]` blocks. | Add the motors. |
| `wing.incidence_deg must be from 20 to 90` | The wing angle is out of range. | Correct the value. |
| `no level trim at X m/s: ...` | The motors cannot hold level flight at this airspeed. | Decrease `wing.cruise_ms`, increase the propeller pitch, or move the wing nearer to the centre of gravity. |
| `mass.max_kg must be >= mass.min_kg` | The mass values are in the wrong order. | Correct the masses. |
| `prop pitch/diameter ... is outside the model range` | The propeller is outside the thrust model. | Use a propeller with a ratio of 0.25 to 1.0. |
| `frame.class and frame.type must be given together` | Only one of the two fields is given. | Give the two fields, or remove `[frame]`. |
| `frame class/type ... is not supported` | The pair is not in the table above. | Remove `[frame]` to use the Lua mixer. |
| `frame class/type ... has N motors, the spec has M` | Wrong number of `[[motors]]` blocks. | Correct the motor list. |
| `motors[i] does not match frame class/type` | Motor order or spin does not agree with the firmware. | Put the motors in ArduPilot motor number order. Check `spin`. |
| `mass.min_kg is less than motors + props + arms + battery` | The parts are heavier than the minimum mass. | Correct the masses. |
| `prop.thrust_max_n ... is N times the model value` | The measured thrust is less than 0.5 or more than 2 times the model thrust. | Check the motor, propeller and battery data. |
| `mass.inertia_kgm2 is N times the model value` | A measured inertia is less than 0.5 or more than 2 times the model value. | Check the unit and the axis order. |
| `the vehicle cannot lift ...` | Maximum thrust is less than the weight. | Check the mass and propulsion data. |
| `hover throttle ... the firmware limit is 0.6875` | The vehicle is too heavy for its thrust. | Decrease `max_kg` or use more thrust. |
| `the motor layout cannot control roll, pitch, yaw and thrust independently` | The layout has no control on one axis. | Check positions and spins. |
| `the motor layout needs negative thrust on a motor to hover` | The centre of gravity is outside the motor layout. | Check positions and masses. |
| `a mixer axis has no control authority` | One axis has zero or negative torque. | Check positions and spins. |

One more error comes from the tuning, not from the specification file:

| Message | Cause | Correction |
|---|---|---|
| `the margin limits are not met for ...` | No gain set is stable enough for the two mass cases. The message shows all margins. | Decrease `mass.max_kg`. A smaller payload range makes the two mass cases closer. |
