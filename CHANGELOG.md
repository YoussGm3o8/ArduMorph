# Changelog

## 0.1.0b1 (beta)

First public beta. All results come from ArduPilot 4.7.3 SITL. No real vehicle has flown an ArduMorph tune yet.

### Tuning

- Tune from hardware data: physics model, trained start gains, optimizer, stability margins at the minimum and the maximum mass.
- First-flight tune with more margin, then a final tune from the log of one hover (`ardumorph calibrate`).
- Standard ArduCopter frames and custom layouts with the Lua motor mixer.
- Tailsitters with one wing on ArduPlane 4.7 (QuadPlane, motors only), with a gain schedule on the airspeed.
- The optimizer has an exact gradient in numpy, written by hand and checked against PyTorch. A multirotor tune takes about 1 s. A wing tune takes about 10 s in the desktop app and about 15 s in the browser app. PyTorch is necessary only for the training.

### Lua adapter

- Gain schedule on the mass, from the measured hover throttle.
- Each flight starts with the maximum-mass gains. A final tune with a bandwidth factor below 1 flies roll and pitch at the full bandwidth until 2 s after lift-off.
- On ArduPlane, lift-off counts at 1 m above home.
- Oscillation guard against its learned noise level. The ground station message is `ArduMorph: <axis> osc, factor <value>, land and disarm`.

### App

- Desktop app (Windows, Linux) and browser app, from one code file.
- Live check of the hover throttle and the thrust-to-weight ratio while you type.
- Custom motor table linked to the drawing. 3D view of a vehicle with a wing.
- Wing tune in the desktop app and the browser app. Model training in the desktop app. A **Stop** button.

### Project

- Continuous integration: lint, tests on Linux and Windows, package check, desktop and browser builds, documentation site, SITL flights.
- Documentation site on GitHub Pages, with the browser app.
