# Wings, planes, and VTOLs

ArduMorph generates ArduPlane 4.7 parameters and scripts for four winged configurations:

1. **Fixed-wing planes and flying wings**: `[[wings]]` + `[aero]` + `[[surfaces]]`, without lift motors.
2. **Lift+cruise QuadPlanes**: Lift motors + `[[wings]]` + `[[surfaces]]` + `[vtol]` (`type = "quadplane"`).
3. **Tiltrotors**: Tilting motors (`tilt_mask`) + `[[wings]]` + `[[surfaces]]` + `[vtol]` (`type = "tiltrotor"`).
4. **Tailsitters**: Control-surface tailsitters (`[[surfaces]]` + `[vtol] type = "tailsitter"`) or motors-only tailsitters (`[[wings]]` with `incidence_deg` from `20` to `90` deg, no `[vtol]` or `[[surfaces]]`).

## Wing geometry (`[wing]` or `[[wings]]`)

### Two or more wings

Use `[wing]` for a single wing, or multiple `[[wings]]` blocks together with `[aero]`. The first wing sets the airspeed sensor and fixed-wing reference pitch.

```toml
[aero]
cruise_ms = 19.0
airspeed_min_ms = 13.0          # Optional; estimated from wing loading if omitted
airspeed_max_ms = 28.0          # Optional; defaults to 1.35 * cruise_ms
cd0 = 0.03
body_drag_area_m2 = 0.02

[[wings]]
span_m = 1.8
area_m2 = 0.42
incidence_deg = 2.0             # -10 to 90 deg with surfaces/VTOL; 20 to 90 deg for motors-only tailsitter
dihedral_deg = 0.0              # 90 deg for a vertical tail; +-35 deg for a V-tail
position_m = [0.02, 0.0, 0.0]
mass_kg = 0.45                  # Required: mass of this wing panel (kg)
```

## Control surfaces (`[[surfaces]]`)

Define ailerons, elevators, elevons, rudders, or V-tail ruddervators:

```toml
[[surfaces]]
type = "aileron"                # aileron, elevator, elevon, rudder, ruddervator
wing = 0                        # 0-based index into [[wings]]
span_fraction = [0.45, 0.90]    # Span interval along the wing [inner, outer]
chord_fraction = 0.25           # Surface chord / local wing chord
max_deg = 20.0
tau_s = 0.04
```

## Hybrid VTOL (`[vtol]`)

```toml
[vtol]
type = "tiltrotor"              # "quadplane", "tiltrotor", or "tailsitter"
tilt_mask = 3                   # Bitmask of tilting motors (bits 0 and 1 = motors 1 and 2)
tilt_type = 2                   # ArduPlane Q_TILT_TYPE
tilt_max_deg = 45
tilt_rate_dps = 60
assist_speed_ms = 11.0          # Q_ASSIST_SPEED (must be < airspeed_min_ms; defaults to ~2 m/s below airspeed_min_ms)
```

## Motors-only tailsitters

When `[[wings]]` is present without `[[surfaces]]` or `[vtol]`, ArduMorph tunes the coupled 6-DOF hover-through-cruise transition (`Q_TAILSIT_ENABLE = 2`) and schedules roll, pitch, and yaw gains continuously with airspeed in `ardumorph.lua`.

- Add `--first-flight` on `ardumorph predict` to reduce loop bandwidth when the airframe is uncalibrated.
- Run `ardumorph calibrate` on a calm hover `.bin` log to calibrate motor thrust, lag, and body inertia before forward-flight flights.
