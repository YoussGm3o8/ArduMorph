# Scope and limits

## Stability and margin criteria

Every exported tune satisfies these frequency-domain margins over six plant variants: nominal, soft flexible mode, stiff flexible mode, +5 ms extra delay (or +1 loop below 200 Hz), slow motor or servo, and high authority with extra delay. On a fixed-wing plane the two flex modes stay below the Nyquist frequency of the loop.

The margins apply to the gains that ardumorph.lua flies at each mass. A helicopter flies one gain set at all masses, so that set meets the full limits at minimum, middle and maximum mass. A motor-only tailsitter tune that touches the ground in the large-disturbance check is an error: ArduMorph writes no files.

- The sport profile has its own limits: `35 deg` and `4.5 dB`.
- Minimum phase margin: `45 deg` (`25 deg` for cross-mass or cross-airspeed transition checks).
- Minimum gain margin: `6 dB` (`3 dB` for cross-mass or cross-airspeed transition checks).

## Airframe modeling scope

- Rigid body axes follow ArduPilot conventions (`+x` forward, `+y` right, `+z` down).
- Motor thrust and torque use static hover propulsion physics calibrated against 86 motors (`3.6` to `34` inch props). Provide `prop.thrust_max_n`, `motor.tau_s`, and `mass.inertia_kgm2` (or run `ardumorph calibrate`) to eliminate catalog estimation variance.
- Rotor dynamics model first-order motor electrical/mechanical lag plus blade flapping or yaw lead where applicable. High-advance-ratio rotor inflow above cruise in compound flight uses quasi-steady momentum theory.
- Long bodies: when `mass.body_size_m` is at least 4 times as long as wide, the SITL plant of a multirotor has the moment that turns the body sideways in fast flight: `q * volume * sin(2 * alpha)` (slender body theory, a little more than a real body). Tail fins act against it only when the specification has them (`aero.fin_area_m2`). The tuner, the margins of the report and the Gazebo export do not have this moment, so a good margin is no proof that a fast airframe does not need fins.
- Fixed-wing and control-surface dynamics use linear strip-theory lift/drag aerodynamics and Glauert flap effectiveness (`tau_f`). Longitudinal phugoid and nonlinear deep-stall recovery trajectories are outside the linear rate/attitude loop scope.

## Firmware parameter bounds

ArduMorph enforces all ArduPilot 4.7 parameter bounds in `ardumorph/params.py`:

- Rate P, I, and D lower bounds extend down to `0.002` / `2e-5` to tune high-authority airframes cleanly.
- Hover throttle `MOT_THST_HOVER` clips at the firmware range `[0.125, 0.6875]`.
- Loop rate `controller.loop_hz` supports `50 Hz` to `4000 Hz` (default `400 Hz` for rotorcraft/VTOL, `50 Hz` for rotorless fixed-wing planes). Rates above `400 Hz` require `fast_rate = true` (`FSTRATE_ENABLE = 1`, ArduCopter only — not supported on ArduPlane/VTOL) with `gyro_rate_hz / loop_hz` matching an integer `FSTRATE_DIV` in `1..10`.

## Hardware safety

- Remove all propellers before loading new parameters or running motor tests.
- Confirm frame class, frame type, motor numbering, and spin directions before the first hover.
- On vehicles with variable payload mass or dynamic custom mixers (`FRAME_CLASS = 17`), keep `AMRF_ENABLE = 1`.
