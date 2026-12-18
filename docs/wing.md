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
body_drag_area_m2 = 0.02        # Also accepted alone in [aero] for multirotors without wings

[[wings]]
span_m = 1.8
area_m2 = 0.42
incidence_deg = 2.0             # -10 to 90 deg for planes, QuadPlanes and tiltrotors; 20 to 90 deg for all tailsitters
dihedral_deg = 0.0              # Symmetric V-dihedral on centered wings (|y| = 0, |deg| < 85); 90 deg vertical fin; +-35 deg offset V-tail halves
sweep_deg = 0.0                 # Optional wingtip sweepback angle (deg, positive aft; e.g. 15-30 deg on flying wings)
cm0 = 0.0                       # Optional zero-lift pitching moment coefficient (positive nose up; reflex airfoils 0.0 to 0.03, cambered -0.05 to -0.1)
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
tilt_mask = 5                   # Bitmask of tilting ArduPilot motor channels (Quad X front = 5 [M1+M3]; Tricopter front = 3 [M1+M2], all-3 Tricopter = 11 [M1+M2+M4])
tilt_type = 2                   # ArduPlane Q_TILT_TYPE (0 continuous, 1 binary, 2 vectored yaw)
tilt_max_deg = 45               # Q_TILT_MAX (10..80 deg)
tilt_rate_dps = 60              # Q_TILT_RATE_DN / Q_TILT_RATE_UP
tilt_tau_s = 0.05               # Optional tilt servo time constant (s)
tilt_yaw_angle_deg = 20         # Optional Q_TILT_YAW_ANGLE (0..30 deg, used with tilt_type = 2)
cruise_motor_thrust_n = 25.0     # Optional QuadPlane pusher static thrust at full throttle (N). The pusher propeller is taken as sized for cruise: zero thrust at 2 x cruise or more
assist_speed_ms = 11.0          # Q_ASSIST_SPEED (must be < airspeed_min_ms; defaults to ~2 m/s below airspeed_min_ms)
```

## Motors-only tailsitters

When `[[wings]]` is present without `[[surfaces]]` or `[vtol]`, ArduMorph tunes the coupled 6-DOF hover-through-cruise transition (`Q_TAILSIT_ENABLE = 2`) and schedules roll, pitch, and yaw gains continuously with airspeed in `ardumorph.lua`.

- Add `--first-flight` on `ardumorph predict` to reduce loop bandwidth when the airframe is uncalibrated. On a motor-only tailsitter the factor applies to the hover gains only: the first flights are hovers, and a lower rate P at airspeed brings back the updraft limit cycle. In SITL (`wing45`, 4 m/s updraft in QHOVER) the error falls from 3.0 to 1.5 deg RMS, and the rate peak of a hard stop rises from 113 to 166 deg/s, as in the full tune.
- Run `ardumorph calibrate` on a calm hover `.bin` log to calibrate motor thrust, lag, and body inertia before forward-flight flights.
- **GCS `Q_TRIM_PITCH` warning**: Tailsitters with wing `incidence_deg < 80` deg export `Q_TRIM_PITCH = incidence_deg - 90` (for example `-45` on `wing45`), which is outside ArduPlane's documented `[-10, 10]` deg metadata range. Accept the red range warning in Mission Planner or QGroundControl when loading `ardumorph.param`.
- **Large-disturbance check**: `predict` flies each tune through updrafts, gusts and a hard stop (`ardumorph/upset.py`). If no tune passes, the report and the app show a warning. Fly the first gusty flights with the oscillation guard on.
- **Tandem wings** (`examples/tandem.toml`, two 45 deg wings 0.25 m apart): this layout does not pass the check. Its hard stop has 6.8 deg RMS pitch error (limit 6 deg). In SITL, a 4 m/s updraft in FBWB trips the oscillation guard, and the back transition climbs 8.25 m (1.88 m on `wing45`). Fly a tandem tailsitter in calm air first, and stop in QHOVER from a low airspeed.
