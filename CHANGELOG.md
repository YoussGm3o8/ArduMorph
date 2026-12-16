# Changelog

## Unreleased

- Tailsitters: `Q_TAILSIT_RAT_FW` is 10 to 20 deg/s (was 35 to 50). On motor-only tailsitters, `Q_TAILSIT_ANGLE` is the wing angle, up to 45 deg (was 0.7 times the wing angle). SITL cannot fly control-surface tailsitters, so their slower pitch-over is not flight-tested. The firmware ends the forward transition on the pitch angle alone. With the fast pitch-over the vehicle reached fixed-wing control at 0.5 m/s, the motors saturated and the oscillation guard cut the pitch gains to 0.7 on every transition. In SITL (`wing45`, `hwing`) the guard no longer trips. Before the change, the guard flew the rest of each run on 0.7 times the pitch gains, so part of the improvement comes from the full gains. The rate peak in a 4 m/s updraft at cruise in QHOVER falls from 144-160 to 51-70 deg/s.
- Motor-only tailsitters: `predict` exports `Q_TAILSIT_THR_VT`, the throttle for a quarter of hover thrust (was -1: hover or cruise throttle). In the back transition the firmware holds this throttle until the nose is up. In SITL from 17 m/s, the climb falls from 9.2 to 1.8 m (`wing45`) and from 6.7 to 2.5 m (`hwing`), with 0.3 m loss or less and no guard trip. The pitch rate peak at the end of the transition rises from 58-77 to 134-161 deg/s, the same as in a stop in QHOVER. At maximum payload (`wing45` + 0.5 kg) the climb falls from 5.2 to 1.8 m, with no loss and no guard trip (rate peak 171 deg/s). From 13 m/s the climb falls from 6.0 to 0.8 m (0.1 m loss, no guard trip). On `tandem` the forward transition no longer trips the guard, but a 4 m/s updraft in FBWB cruise now trips it (140 deg/s rate peak with Q assist; before the change the gains were already at 0.7 from the transition trip), and its back-transition climb falls only from 9.2 to 8.5 m.
- Fixed-wing tuner (planes, QuadPlanes, tiltrotors, control-surface tailsitters): rate gains stay inside the documented ArduPlane 4.7 ranges (`RATE_P` up to 0.35, `RATE_I` up to 0.6, `RATE_D` up to 0.03, `2SRV_TCONST` 0.4 to 1.0 s). It gave `RATE_I` 1.5 to 2.0 and `TCONST` 0.33 s before.
- Motor-only tailsitters: `predict` exports `Q_A_THR_MIX_MAN = 0.9`, as `Q_A_THR_MIX_MAX`. QSTABILIZE and QACRO use the manual mix (default 0.1), so the attitude now comes before the throttle there too.
- Breaking: every tailsitter needs a wing `incidence_deg` of 20 to 90 deg. Control-surface tailsitters accepted -10 deg before and exported `Q_TRIM_PITCH` below -90 deg. A spec with `[heli]` and a wing, and a motor-only tailsitter on a servo or vane frame (`frame.class` 7 to 10), now stop with a clear error in `parse_spec` (they failed later with a trim or stability error). Rotors with wings and `[[surfaces]]` need a `[vtol]` type: without one, the modules read the vehicle as a QuadPlane in one place and a tailsitter in another. The app drops the surfaces of a motor-only tailsitter.
- Fixed-wing export: `AIRSPEED_MIN` and `AIRSPEED_MAX` are integers (the firmware stores them as integers and cut 12.6 to 12). `predict` stops with an error when `vtol.assist_speed_ms` is not below the computed `AIRSPEED_MIN`.
- Tailsitters: `Q_TAILSIT_MOTMX` uses the motor outputs of the frame. A tricopter skips `MOT_3`, the tail servo (was 7, now 11). The report shows the `Q_TRIM_PITCH` range note for control-surface tailsitters too.
- Lua adapter: without GPS on ArduPlane, a throttle demand of zero in flight no longer resets the lift-off state and the oscillation guard.
- Calibration: per-motor `tau_s` values take the measured scale, and `motor.tau_s` applies to the motors without their own value.
- Motor-only tailsitters: the first-flight factor applies to the hover gains only. With all points at 0.7, the default first-flight `wing45` tune failed the large-disturbance check on every rung (worst 3.3 deg, hard stop 7.3 deg); it now passes with no rate P floor (1.8 deg, 4.6 deg). SITL, 4 m/s updraft in QHOVER: 3.0 to 1.5 deg RMS pitch error, and the slow 0.43 Hz cycle is gone; the hard-stop rate peak rises from 113 to 166 deg/s, as in the full tune. No guard trip in either run.
- Large-disturbance check: with a payload range, the hard stop is also flown at maximum mass with the maximum-mass gains (read at the airspeed of the heavier vehicle, as `ardumorph.lua`), and it counts against the 6 deg limit. It runs in a worker process while the other scenarios fly. `wing45`: 4.5 deg at maximum mass (4.3 deg at minimum mass).
- Large-disturbance check: the gyro filter keeps its cutoff at or below 0.4 times the loop rate, as the firmware does. At a 100 Hz loop it was unstable.
- App: a helicopter specification without `[frame]` opens as a helicopter (it opened as a custom layout and lost `[heli]`). The cross margins leave out the hover-gain warnings at airspeed. The 2D drawing and the 3D view scale down together in a small window. On a fixed-wing plane the VTOL fields are hidden, and on a helicopter the wing section is hidden. **Stop** takes the place of the tune button while a run is busy. **Stop** shows "Stopped." The minimum window width is 960 px. When no tune of a tailsitter passes the large-disturbance check, the summary shows a warning with the worst error and the margin line is amber. On a QuadPlane, tiltrotor or control-surface tailsitter the progress bar no longer goes back to zero between the fixed-wing tune and the VTOL tune. On the desktop, a check that a new edit replaces no longer restarts the Python worker. A change of VTOL type drops the values of the hidden VTOL fields (a hidden assist speed could stop the tune). A fixed-wing plane shows its cruise airspeed in place of a hover throttle and thrust/weight, and no empty rotor view. A specification without per-motor overrides opens with that section closed. An edit during a tune or a calibration no longer hides the message that the run ended. The result area shows one fact on each line in plain words ("Phase margin 49° (limit 45°), gain margin 9.4 dB (limit 6 dB)"), not fragments joined by dots. The headline of a motor-only tailsitter first-flight tune says "hover bandwidth".
- Speed: `predict` of a motor-only tailsitter with the large-disturbance check takes 44 s (was 63 s) and without it 4.6 s (was 7.2 s), with identical results. The command line and the desktop app fly the check in worker processes, one for each scenario (`ARDUMORPH_WORKERS` sets the count, 1 is serial). The hover and the cruise before the disturbances are flown once, and each worker flies only its disturbances from that state. On a Windows laptop with 16 logical CPUs `predict` of `hwing` takes 32 s with workers and 51 s without, with identical output (each upset check 4 s, each of the three tunes 6.5 s). The browser app stays serial. The test suite takes 143 s (was 257 s).
- App: sentence-case labels, spacing on a 4 px grid, no text below 12 px, and a larger result area. The app tests run on the Avalonia headless UI thread (4 of 30 failed at random before).
- Lua adapter: on ArduPlane the oscillation guard counts whenever the VTOL rate controller runs, whatever the throttle. A tailsitter at cruise in QHOVER whose throttle demand dropped to zero in an updraft reset the guard and never tripped. A drop out of VTOL flight shorter than 1 s keeps the guard state.
- Motor-only tailsitters: `predict` exports `Q_A_THR_MIX_MAX = 0.9` and flies each tune through large disturbances (`ardumorph/upset.py`: updrafts of 1 to 5 m/s at cruise, a side gust, hover gusts, a hard stop). A tune that fails is tuned again with a floor on the roll and pitch rate P at airspeed (`WING_LADDER`). In SITL the `hwing` tune at 18 m/s went from a 45 deg pitch limit cycle in a 4 m/s updraft to 1.9 deg RMS error, and from 11.1 to 2.0 deg RMS error in a hard stop. The report has a "Large disturbances" section.
- SITL plant: `Airframe.wind` sets a steady wind of the air mass for gust tests. The wind applies to the aerodynamic loads and to the body drag of a multirotor.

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
