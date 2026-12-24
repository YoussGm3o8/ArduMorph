# ArduMorph

ArduMorph computes PID rate gains, angle gains, filter settings, and onboard Lua scripts for ArduPilot 4.7 vehicles directly from physical specifications.

## Workflow

1. Describe the airframe geometry, motors, propellers, battery, and optional wings or control surfaces in a TOML file.
2. Run `ardumorph predict` to optimize gains across nominal, flexible-frame, delay, and payload extremes.
3. Load `ardumorph.param` onto the flight controller and copy `ardumorph.lua` to `APM/scripts`.
4. After a short hover flight on rotorcraft or VTOLs, run `ardumorph calibrate` with the `.bin` log to refine thrust, lag, and inertia estimates, then re-run `ardumorph predict`.

## Supported ArduPilot 4.7 firmware modes

| Vehicle class | ArduPilot firmware | Output highlights |
|---|---|---|
| Standard and custom multirotors | ArduCopter 4.7 | `ATC_RAT_*`, `ATC_ANG_*`, `MOT_*`, `INS_HNTCH_*`, optional `FRAME_CLASS = 17` Lua mixer |
| Tricopter, SingleCopter, CoaxCopter, Bicopter | ArduCopter 4.7 | Servo/vane lag-aware rate P/I/D, `MOT_YAW_SV_ANGLE`, notch filters |
| Traditional and tandem helicopters | ArduCopter-Heli 4.7 (`arducopter-heli` build) | Cyclic flapping model, rate feedforward `ATC_RAT_*_FF`, blade-pass notch |
| Fixed-wing planes and flying wings | ArduPlane 4.7 | `RLL_RATE_*`, `PTCH_RATE_*`, `RLL2SRV_TCONST`, `PTCH2SRV_TCONST`, `YAW2SRV_DAMP`, airspeed bounds |
| QuadPlanes, tiltrotors, tailsitters | ArduPlane 4.7 | Hover Q-gains, forward-flight gains, `Q_TILT_*` or `Q_TAILSIT_*`, Lua airspeed scheduling |

## Next steps

- [Install ArduMorph](install.md)
- [Follow the user guide](guide.md)
- [Do the first flight](flight-test.md)
- [Write an airframe specification](spec.md)
- [Configure wings, planes, and VTOLs](wing.md)
