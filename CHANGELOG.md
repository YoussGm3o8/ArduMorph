# Changelog

## 0.1.0b1 (beta)

First public beta. All results come from ArduPilot 4.7.3 SITL. No real vehicle has flown an ArduMorph tune yet.

### Tuning

- Tune from hardware data: physics model, trained start gains, optimizer, stability margins at minimum and maximum mass across all ArduPilot 4.7 vehicle classes.
- First-flight tune with extra robustness margin, then a final tune calibrated from one 30 s hover log (`ardumorph calibrate`).
- Standard ArduCopter frames (40 matrix frames), custom layouts with `FRAME_CLASS = 17` Lua mixer, heterogeneous per-motor overrides, non-matrix rotorcraft (Tricopter, SingleCopter, CoaxCopter, Bicopter), traditional and tandem helicopters (`arducopter-heli`), and fast rate loops (`FSTRATE_ENABLE`).
- Fixed-wing planes (conventional, flying wing, V-tail), lift+cruise QuadPlanes, tiltrotors, control-surface tailsitters, and motors-only tailsitters (single and tandem wings) on ArduPlane 4.7 with airspeed gain scheduling.
- Exact analytical gradient in NumPy checked against PyTorch. PyTorch (`--extra torch`) is required only for surrogate model training.

### Lua adapter

- Gain scheduling on mass (from hover throttle) and airspeed, safely pausing hover updates during fixed-wing cruise (`Q_ENABLE` / `quadplane:in_vtol_mode()`).
- Each flight starts with maximum-mass gains; calibrated tunes with a maiden factor below 1 fly roll and pitch at full bandwidth for 2 s after lift-off.
- On ArduPlane, lift-off counts at 1 m above home; nil `Q_*` parameters before `Q_ENABLE = 1` reboot are handled gracefully without crashing.
- Normalized CG trim on custom `FRAME_CLASS = 17` mixers and oscillation guard (`AMRF_ENABLE`, `AMRF_OSC`, `AMRF_CG`) with airborne warmup and `OscR/P/Y` logging.

### App

- Native Avalonia desktop app (Windows, Linux) and WebAssembly browser app (`app/App*.cs`), backed by headless round-trip xUnit tests.
- Live hover throttle, thrust-to-weight, and bandwidth-factor preview while editing; editors for multirotors, helicopters, fixed-wing planes, wings (`m²`, dihedral), and control surfaces.
- Custom motor table linked to the drawing, 3D view with wing dihedral, direct local `.bin` calibration on desktop, and one-click folder export.

### Project

- Continuous integration: ruff lint, pytest suite, Lua 5.3 runtime tests, .NET desktop/browser builds and headless UI tests, documentation site, and SITL flights.
- Documentation site on GitHub Pages, with the browser app.
