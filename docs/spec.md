# Airframe specification (TOML)

Every vehicle specification uses SI units (metres, kilograms, seconds, newtons, degrees) except propeller diameter and pitch (inches) and stator dimensions (millimetres). Axes follow ArduPilot convention about the CG without payload: `+x` forward, `+y` right, `+z` down.

Optional fields shown with defaults can be omitted. ArduMorph estimates omitted hardware properties from motor stator size and airframe geometry.

## Top-level

```toml
name = "my_drone"
```

- `name`: Letters, digits, `_`, `.`, `-`. Defaults to the file stem.

## `[frame]` and `[[motors]]`

Use `[frame]` for standard ArduPilot layouts, or omit `[frame]` and list `[[motors]]` for custom asymmetric or canted layouts (`FRAME_CLASS = 17` Lua mixer).

```toml
[frame]
class = 1       # 1 Quad, 2 Hexa, 3 Octa, 4 OctaQuad, 5 Y6, 6 Heli, 7 Tri, 8 Single, 9 Coax, 10 Bi, 11 HeliDual, 12 DodecaHexa, 14 Deca
type = 1        # ArduCopter FRAME_TYPE (e.g. 0 +, 1 X, 2 V, 3 H, 10 Y6B, 12 BF_X, 13 DJI_X, 14 CW_X)
size_m = 0.55   # Distance between opposite motors (matrix frames)
```

### Per-motor overrides (heterogeneous propulsion)

Combine `[frame]` (`size_m`) with `[[motors]]` overrides to give individual motors different propellers, KV, stator sizes, masses, or lag without specifying motor coordinates. Use 1-based `index` to override selected motors, or list all `N` motors in firmware order. Omitted fields (`motor_mass_kg`, `prop_mass_kg`, `resistance_ohm`, `no_load_current_a`, `pitch_in`) are estimated from each motor's own stator and propeller dimensions.

```toml
# Example: tricopter tiltrotor with two 10 in front motors and a larger 14 in rear motor
# (see examples/tricopter_tiltrotor.toml)
[frame]
class = 7
type = 0
size_m = 0.78

[[motors]]
index = 3
diameter_in = 14
pitch_in = 6.0
blades = 2
kv = 420
stator_diameter_mm = 35
stator_height_mm = 12
```

### Custom motor layouts

Omit `[frame]` and list `[[motors]]` with `position_m` for arbitrary asymmetric or canted frames (`FRAME_CLASS = 17` Lua mixer):

```toml
[[motors]]
position_m = [0.18, 0.18, 0.0]
spin = "ccw"                    # "cw" or "ccw" viewed from above
axis = [0.0, 0.0, -1.0]         # Optional unit thrust vector (default up)
# Optional per-motor overrides:
kv = 920
resistance_ohm = 0.12
no_load_current_a = 0.5
motor_mass_kg = 0.06            # Separate motor mass (mass_kg also accepted)
prop_mass_kg = 0.012            # Separate propeller mass
stator_diameter_mm = 22
stator_height_mm = 16
diameter_in = 10.0
pitch_in = 4.5
blades = 2
thrust_max_n = 12.0
tau_s = 0.04
```

## `[mass]`

```toml
[mass]
min_kg = 1.4
max_kg = 2.2                    # Optional; defaults to min_kg
arm_kg = 0.06                   # Optional mass per arm
body_size_m = [0.22, 0.14, 0.08]
payload_position_m = [0.0, 0.0, 0.05]
payload_size_m = [0.12, 0.12, 0.08]
inertia_kgm2 = [0.025, 0.030, 0.048]  # Optional measured diagonal [Ixx, Iyy, Izz]
bending_hz = 45.0               # Optional measured bending mode of the arms, 5 to 400 Hz; default: 15 / arm length in metres
```

## `calibrated`

`ardumorph calibrate` writes `calibrated = true` at the top of the file. The desktop app then knows that the inertia, the thrust and the motor lag come from a flight, and removes them when you change the airframe. Delete this line and these values when you change the airframe in a text editor.

## `[motor]`, `[prop]`, `[battery]`, `[esc]`

Omit `[motor]`, `[prop]`, and `[battery]` for pure fixed-wing planes (`[[surfaces]]` without `[[motors]]`) or helicopters (`[heli]`).

```toml
[motor]
kv = 920
stator_diameter_mm = 22
stator_height_mm = 16           # Optional when resistance_ohm, no_load_current_a, and mass_kg are given
resistance_ohm = 0.12
no_load_current_a = 0.5
mass_kg = 0.06
tau_s = 0.04                    # Optional measured motor lag (from `ardumorph calibrate`)

[prop]
diameter_in = 10
pitch_in = 4.5
blades = 2
mass_kg = 0.012                 # Optional
thrust_max_n = 12.5             # Optional measured static thrust at full battery
torque_scale = 1.0              # Optional measured over modelled propeller torque (0.5 to 2.0, from `ardumorph calibrate`)

[battery]
cells = 4
chemistry = "lipo"              # Optional: lipo, lihv, liion, semisolid or lifepo4 (default lipo); sets the defaults below
cell_v_max = 4.2                # Optional; default from the chemistry
cell_v_min = 3.3                # Optional cell voltage under the hover load when you land (MOT_BAT_VOLT_MIN); default from the chemistry
resistance_mohm = 9.0           # Optional internal resistance of the whole pack; default: an estimate from the cell mass and chemistry
capacity_mah = 5000             # Optional pack capacity for the hover time; default: an estimate from the cell mass and chemistry
c_rating = 30                   # Optional continuous discharge rate (C); a warning when the hover current is above c_rating x capacity
avionics_w = 15                 # Optional power for the electronics and the payload (W, default 0); it shortens the hover time
avionics_wh = 20                # Optional energy of a separate avionics battery (Wh): avionics_w then does not shorten the hover time
mass_kg = 0.35
position_m = [0.0, 0.0, -0.04]
size_m = [0.14, 0.05, 0.04]

[esc]
current_a = 40                  # Optional continuous rating of one ESC (A); a warning when a motor takes more at full throttle
telemetry = false               # true enables ESC RPM notch mode (INS_HNTCH_MODE = 3)
```

`battery.chemistry` sets these defaults. A value in the spec wins over the default.

| Chemistry | `cell_v_max` | `cell_v_min` | Resistance estimate (relative to LiPo) | Capacity estimate |
|---|---|---|---|---|
| `lipo` | 4.20 V | 3.30 V | 1x | 33 Ah per kg of cell |
| `lihv` | 4.35 V | 3.30 V | 1x | 35 Ah/kg |
| `liion` | 4.20 V | 2.80 V | 3.7x | 55 Ah/kg |
| `semisolid` | 4.20 V | 3.00 V | 2.6x (makers do not publish it) | 70 Ah/kg |
| `lifepo4` | 3.40 V (rested full cell; 3.60 V is the charge cutoff) | 2.80 V | 4x | 30 Ah/kg |

A Li-ion pack of the same mass sags more under load than a LiPo. Give `chemistry = "liion"` (or the measured `resistance_mohm`), or ArduMorph shows too much thrust at the end of the pack. Li-ion and semi-solid packs often have a low continuous rating: give `c_rating` to check the hover current.

## `[site]` (optional)

```toml
[site]
altitude_m = 2500               # Optional altitude above sea level (-400 to 6000, default 0)
temperature_c = 30              # Optional air temperature; default: the standard atmosphere (15 deg C at sea level, 6.5 deg C less for each 1000 m)
```

Give `[site]` for a vehicle with hover rotors that flies in high or hot places. The thrust to weight, the hover time, the currents, the lean limit and the level speed are then for the air at the site.
The tune stays that of sea level, because the firmware corrects the thrust for the density. A warning tells you when the correction leaves more than 1 dB of loop gain.
`prop.thrust_max_n` is always the thrust at sea level. For `ardumorph calibrate`, `[site]` must be the place of the logged flight.

## `[controller]`

Configures control loop timing and ArduCopter 4.7 fast rate loops:

```toml
[controller]
loop_hz = 1000                  # 50 to 4000 Hz (default 400 for rotorcraft/VTOL, 50 for rotorless fixed-wing planes)
fast_rate = true                # ArduCopter only (not ArduPlane/VTOL): exports FSTRATE_ENABLE = 1 and FSTRATE_DIV
gyro_rate_hz = 2000             # Gyro sample rate (INS_GYRO_RATE); gyro_rate_hz / loop_hz must match an integer FSTRATE_DIV in 1..10 (within 5%)
```

## Special rotorcraft sections

- The time constant (`tau_s`, `servo_tau_s`, `tilt_tau_s`) of each servo below must be from 0.01 to 0.25 s.
- **`[yaw_servo]`** (Tricopter, `frame.class = 7`): `max_deg`, `tau_s`, `motor_index` (`2` only: ArduPilot tilts the third motor).
- **`[vanes]`** (SingleCopter `8`, CoaxCopter `9`): `area_m2`, `arm_m`, `max_deg`, `tau_s`, `aspect`, `count` (4 only).
- **`[tilt]`** (Bicopter `10`; a bicopter tailsitter without this table has fixed motors): `max_deg`, `tau_s`, `cg_below_rotors_m` (vertical CG offset below tilt axis, m), `mask`. On a bicopter tiltrotor, `max_deg` is `Q_TILT_YAW_ANGLE` (at most 30 deg, default 30 deg; `docs/wing.md`).
- **`[heli]`** (Traditional `6` or Tandem `11` helicopter): `rotor_diameter_m`, `blades`, `blade_chord_m`, `blade_mass_kg`, `head_rpm`, `cyclic_max_deg`, `collective_max_deg`, `servo_tau_s`, `rotor_height_m`, optional `head_type` (`"fbl"` or `"teetering"`, default `"fbl"`), `tail_arm_m`, `tail_thrust_max_n`, `hub_stiffness_nm_rad`, `dual_separation_m`. For a traditional helicopter, the inertia without a payload comes from the mass and the rotor diameter. `mass.body_size_m` does not change it. Give `cyclic_max_deg` as the blade pitch at full cyclic after the swashplate setup, and `h_cyc_max` as the `H_CYC_MAX` value of that setup (1000 to 4500, default 2500). ArduPilot gives the full cyclic at a roll or pitch output of `H_CYC_MAX` / 4500, so these two values set the control authority. A tandem helicopter also needs these two values, because they set its pitch authority:
  - `h_dcp_scaler`: the `H_DCP_SCALER` parameter of the flight controller (0.05 to 1, default 0.25).
  - `collective_travel_deg`: the blade pitch change for a servo movement of 1000 us. Calculate `(H_COL_ANG_MAX - H_COL_ANG_MIN) * 1000 / (H_COL_MAX - H_COL_MIN)`. Without this value, ArduMorph uses the ratio of the cyclic and the report has a warning.

## `[aero]` (optional for multirotors)

A multirotor without wings can give `body_drag_area_m2` in `[aero]` to override the estimated frontal drag area used for the report's level speed and wind estimate:

```toml
[aero]
body_drag_area_m2 = 0.03        # Optional frontal drag area Cd*A (m^2); other [aero] keys require [[wings]]
```

A multirotor with a long body can also give its tail fins:

```toml
[aero]
fin_area_m2 = 0.006             # Area of the fins seen from one side (m^2): of four fins in a cross, the area of two
fin_position_m = [0.0, 0.0, 0.25]  # Centre of the fins (m), as a motor position; +z is down
```

The two keys go together, and `body_drag_area_m2` is not necessary with them. The fins act in the SITL plant only: the tune, the report and the Gazebo export do not have them. [Scope and limits](limits.md) tells what the plant does with a long body.

## Wings, control surfaces, and VTOLs

See [Wings, planes, and VTOLs](wing.md) for `[wing]`, `[[wings]]`, `[aero]`, `[[surfaces]]`, and `[vtol]`.
