# User guide

## 1. Write the specification

Start from an example in `examples/` or create a new `.toml` file. See [Specification](spec.md) for all sections.

Examples included in the repository:

- `examples/tquad.toml`: Asymmetric quadcopter with custom motor positions.
- `examples/x8_coax.toml`: Coaxial X8 octocopter.
- `examples/y6.toml`: Coaxial Y6B hexacopter.
- `examples/tricopter.toml`: Tricopter with tail yaw servo.
- `examples/heli500.toml`: 500-class collective-pitch helicopter.
- `examples/plane.toml`: Conventional 3-axis fixed-wing plane.
- `examples/flying_wing.toml`: Tailless elevon flying wing.
- `examples/quadplane.toml`: Lift+cruise QuadPlane.
- `examples/tiltrotor.toml`: Dual-front tiltrotor with V-tail.
- `examples/wing45.toml`: Motors-only QuadPlane tailsitter.

## 2. Generate the first-flight tune

Run `predict` with `--first-flight` when motor lag, thrust, or inertia values come from estimates:

```sh
uv run ardumorph predict my_drone.toml --first-flight -o out/
```

Review `out/report.md` for warnings, estimated parameters, and stability margins.

## 3. Load parameters and script

1. Remove all propellers before bench testing.
2. In Mission Planner, open **Config > Full Parameter List**.
3. Load `out/ardumorph.param` and click **Write Params**.
4. For QuadPlanes or tailsitters, reboot the flight controller and write `ardumorph.param` a second time so `Q_` parameters apply. For helicopters (`FRAME_CLASS` 6 or 11), flash the `arducopter-heli` firmware build (standard `arducopter` rejects helicopter frames).
5. Copy `out/ardumorph.lua` to `APM/scripts` on the SD card (not needed for rotorless fixed-wing planes), then reboot.
6. Confirm `"ArduMorph"` messages appear in **Messages** and verify motor spin directions in **Motor Test**.

## 4. Calibrate from a flight log

For rotorcraft and VTOLs with lift rotors, hover **30 s (minimum 25 s airborne)** in AltHold or QLoiter without payload, applying four crisp roll, pitch, and yaw stick doublets. Download the `.bin` log and run:

```sh
uv run ardumorph calibrate my_drone.toml flight.bin
uv run ardumorph predict my_drone_calibrated.toml -o out/
```

Write the updated `out/ardumorph.param` and `out/ardumorph.lua` to the vehicle.

## 5. Onboard controls

`ardumorph.lua` registers three `AMRF_*` parameters on the flight controller and supports an optional RC feel dial:

- `AMRF_ENABLE` (default `1`): Set to `1` to schedule gains by mass and airspeed, or `0` to stop all parameter changes (the `FRAME_CLASS = 17` mixer stays loaded).
- `AMRF_OSC` (default `5`): Minimum slew-rate threshold (`SRate` in `PIDR/P/Y`) for the oscillation guard. The guard trips only when slew rate exceeds both `AMRF_OSC` and 3× the learned normal-flight level for 1.5 s. Set to `1000000` during SYSID chirps and restore immediately afterward.
- `AMRF_CG` (default `1`): Enable (`1`) or disable (`0`) continuous CG throttle-factor trim on custom `FRAME_CLASS = 17` mixers.
- **Feel dial (`RCx_OPTION = 300`)**: Assign a spare RC knob/switch to Scripting1 (`300`) to blend in flight between gentle (`0`) and full tuned (`1`) attitude response.
