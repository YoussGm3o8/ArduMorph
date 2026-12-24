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
airspeed_max_ms = 28.0          # Optional; see method.md for the default (1.35 * cruise_ms or more, below the max level speed)
cd0 = 0.03
body_drag_area_m2 = 0.02        # Also accepted alone in [aero] for multirotors without wings

[[wings]]
span_m = 1.8
area_m2 = 0.42
incidence_deg = 2.0             # -10 to 90 deg for planes, QuadPlanes and tiltrotors; 20 to 90 deg for all tailsitters
dihedral_deg = 0.0              # Symmetric V-dihedral on centered wings (|y| = 0, |deg| < 85); 90 deg vertical fin; +-35 deg offset V-tail halves
sweep_deg = 0.0                 # Optional wingtip sweepback angle (deg, positive aft; e.g. 15-30 deg on flying wings)
airfoil = "NACA 4412"           # Optional: NACA 4 or 5 digits. Gives the shape, the lift and the moment of the wing (see "Airfoil")
# cm0 = -0.05                   # Optional zero-lift pitching moment coefficient (positive nose up; reflex airfoils 0.0 to 0.03, cambered -0.05 to -0.1)
position_m = [0.02, 0.0, 0.0]    # Quarter chord at the root (the centre of the span). A swept wing goes aft from here.
mass_kg = 0.45                  # Required: mass of this wing panel (kg); spread evenly over the swept span
```

### Airfoil

Without an airfoil, a wing has a symmetrical one: no lift at 0 deg and no pitching moment. A cambered airfoil lifts more at the same angle, so the stall speed is lower and the plane flies at a lower pitch angle. It also turns the nose down.

- Give the number of a NACA airfoil: `airfoil = "NACA 4412"`. In the app, type it in **Airfoil** of the wing. The app shows the section and its values.
- 4 digits: camber 1 to 6 % at 20 to 60 % of the chord, or 00 for a symmetrical airfoil. 5 digits: a first digit of 1 to 4, a second digit of 1 to 5, and 0 or 1 (reflex, with a first digit of 2) as the third digit. The thickness is 6 to 24 %.
- The number gives the shape (the NACA formula). The 3D view and the Gazebo model show this shape.
- The zero-lift angle, the largest lift and the moment come from XFOIL results for these shapes, at the Reynolds number of the cruise airspeed. They change much below 100,000: for NACA 4412, the zero-lift angle is -4.2 deg at 200,000 and -2.1 deg at 50,000.
- For another airfoil, give the three values of its polar. A value that you give replaces the calculated one. The drawings then show NACA 0012.

```toml
zero_lift_deg = -3.0            # Angle of attack without lift (negative for a cambered airfoil)
cl_max = 1.35                   # Largest lift coefficient of the airfoil. The wing gets 90 % of it
cm0 = -0.05                     # Pitching moment of the wing: the airfoil value times AR / (AR + 2)
```

A motors-only tailsitter has no elevator. The motors hold the moment of a cambered airfoil, and the pitch becomes unstable in cruise. ArduMorph refuses `wing45` and `tandem` with NACA 2412 or NACA 4412. Use little camber or reflex: NACA 0012, NACA 1412 and NACA 23112 pass on the two vehicles.

The drag does not come from the airfoil: `cd0` stays the drag of the full airframe. The Gazebo export has the zero-lift angle and the stall angle, but not the pitching moment.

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
tilt_type = 2                   # ArduPlane Q_TILT_TYPE (0 continuous, 1 binary, 2 vectored yaw, 3 bicopter: frame.class 10 only, its default)
tilt_max_deg = 45               # Q_TILT_MAX (10..80 deg)
tilt_rate_dps = 60              # Q_TILT_RATE_DN / Q_TILT_RATE_UP
tilt_tau_s = 0.05               # Optional tilt servo time constant (s)
tilt_yaw_angle_deg = 20         # Optional Q_TILT_YAW_ANGLE (0..30 deg, used with tilt_type = 2)
cruise_motor_thrust_n = 25.0     # Optional QuadPlane pusher static thrust at full throttle (N). The pusher propeller is taken as sized for cruise: zero thrust at 2 x cruise or more
assist_speed_ms = 11.0          # Q_ASSIST_SPEED (must be < airspeed_min_ms; defaults to ~2 m/s below airspeed_min_ms)
```

## Bicopter tailsitters

A bicopter tailsitter uses `frame.class = 10` with `[vtol] type = "tailsitter"`.

- With a `[tilt]` table, each motor has one tilt servo (functions 75 and 76). ArduMorph sets `Q_TAILSIT_VHGAIN` to 1, so the hover uses the full `[tilt] max_deg`.
- Without a `[tilt]` table, the motors do not tilt. The elevons in the propeller wash give the hover pitch and yaw.
- No bicopter tailsitter has flown in SITL.

## Bicopter tiltrotors

A bicopter tiltrotor uses `frame.class = 10` with `[vtol] type = "tiltrotor"`. ArduPlane flies it with `Q_TILT_TYPE = 3` (`examples/bicopter_tiltrotor.toml`).

- In hover, the two motors give roll with differential thrust. Pitch and yaw come from the tilt servos, as on the Copter bicopter.
- Each motor has one tilt servo: `TiltMotorLeft` (75) and `TiltMotorRight` (76). The motors use `ThrottleLeft` (73) and `ThrottleRight` (74).
- `[tilt] max_deg` is the hover tilt range. ArduMorph exports it as `Q_TILT_YAW_ANGLE`. The limit is 30 deg, and the default is 30 deg.
- The specification refuses `vtol.tilt_yaw_angle_deg` and `vtol.tilt_tau_s` on this frame. Use `[tilt] max_deg` and `[tilt] tau_s`.
- `vtol.tilt_mask` must be 3 (both motors).

Set the tilt servos as follows. The hover gains are correct only for this range:

1. Set `SERVOx_MIN` so that the motor points forward (90 deg).
2. Set `SERVOx_TRIM` so that the motor points up.
3. Set `SERVOx_MAX` so that the motor tilts back by `Q_TILT_YAW_ANGLE`.

A linear servo over 1000 to 2000 us has its trim at 1000 + 1000 x 90 / (90 + `Q_TILT_YAW_ANGLE`) us. The report gives this value.

Put the CG under the rotor tilt axis. The tilt must hold the thrust line through the CG, and this trim uses part of the tilt range. The report warns when the trim needs more than a quarter of the range.

**Firmware limit:** ArduPlane 4.6 and later (4.7.3, and `master` on 2026-12-20) cut the forward thrust when the forward transition ends. In the state DONE, `SLT_Transition::update` shuts down the `AP_MotorsTailsitter` motors, and that sets the throttle output to zero. The vehicle then glides, falls below `AIRSPEED_MIN` and starts a new transition. ArduPlane 4.5 and earlier did not shut down the motors when the tiltrotor motors were active. ArduPilot PR 26249 (February 2024) removed that check to fix the motor ramp on back transition. A matrix tiltrotor still flies, because its forward thrust goes directly to the motor outputs after the shutdown. A bicopter has no matrix motors, so its forward thrust is lost. Hover, Q modes and the transition fly. Do not fly fixed-wing modes on stock firmware. The report gives this warning.

In ArduPlane SITL with a one-line fix (skip the motor shutdown in the state DONE for `Q_TILT_TYPE = 3`), `examples/bicopter_tiltrotor.toml` flies the full `ardumorph sitl` flight. Results:

- Hover error: 0.7 deg roll and 1.5 deg pitch RMS.
- Forward transition to FBWB: 3.4 m altitude loss.
- Cruise speed: 17.4 m/s.
- Back transition to QHOVER: 0.7 m altitude loss.
- Measured cruise margins: roll 66 deg and 29 dB, pitch 59 deg and 15 dB.

## Motors-only tailsitters

When `[[wings]]` is present without `[[surfaces]]` or `[vtol]`, ArduMorph tunes the coupled 6-DOF hover-through-cruise transition (`Q_TAILSIT_ENABLE = 2`) and schedules roll, pitch, and yaw gains continuously with airspeed in `ardumorph.lua`.

- Add `--first-flight` on `ardumorph predict` to reduce loop bandwidth when the airframe is uncalibrated. On a motor-only tailsitter the factor applies to the hover gains only: the first flights are hovers, and a lower rate P at airspeed brings back the updraft limit cycle. In SITL (`wing45`, 4 m/s updraft in QHOVER) the error falls from 3.0 to 1.5 deg RMS, and the rate peak of a hard stop rises from 113 to 166 deg/s, as in the full tune.
- Run `ardumorph calibrate` on a calm hover `.bin` log to calibrate motor thrust, lag, and body inertia before forward-flight flights.
- **GCS `Q_TRIM_PITCH` warning**: Tailsitters with wing `incidence_deg < 80` deg export `Q_TRIM_PITCH = incidence_deg - 90` (for example `-45` on `wing45`), which is outside ArduPlane's documented `[-10, 10]` deg metadata range. Accept the red range warning in Mission Planner or QGroundControl when loading `ardumorph.param`.
- **Large-disturbance check**: `predict` flies each tune through updrafts, gusts and a hard stop (`ardumorph/upset.py`). If no tune passes, the report and the app show a warning. Fly the first gusty flights with the oscillation guard on.
- **Tandem wings** (`examples/tandem.toml`): a biplane tailsitter with one wing between the front motors and one between the rear motors. It passes the check: 1.6 deg in the updrafts (limit 2.2 deg) and 3.3 deg in the hard stop (limit 6 deg). Its balance point is 0 to 2.4 % of the chord ahead of the quarter chord of the wings. The model does not include the effect of one wing on the lift of the other, so the real lift is lower.
