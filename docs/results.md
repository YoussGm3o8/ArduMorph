# Measured results

All flight numbers on this page come from ArduCopter 4.7.3 and ArduPlane 4.7.3 SITL with the ArduMorph physics plant (`ardumorph/sitl.py`, scripts in `ardumorph/validate.py`). SYSID mixer chirps measure open-loop margins using short-window spectral estimates at frequencies with coherence >= 0.6. Target limits: phase margin **>= 45 deg** and gain margin **>= 6 dB** on every axis at both mass extremes.

## 1. Comparison by tuning method

### Clean plant (nominal specification)

Standard test flight (`quad10`, `hexa15`, `deadcat7`): chirps and doublets at maximum mass, mid-flight payload drop, chirps and doublets at minimum mass.

| Vehicle | Method | Lowest PM (deg) | Lowest GM (dB) | Doublet rate error, max / min (%) | Drop settle (s) |
|---|---|---:|---:|---:|---:|
| quad10 | **ArduMorph (scheduled)** | **52.0** | **10.6** | 42 / 42 | **0.55** |
| quad10 | ArduMorph (fixed mid-mass) | 51.8 | 9.3 | 49 / 36 | 0.84 |
| quad10 | Prop-size rules (AMC) | 32.1 | 18.6 | 48 / 38 | 2.37 |
| quad10 | QuickTune (max mass) | 8.7 | 1.4 | 12 / 10 | 1.06 |
| hexa15 | **ArduMorph (scheduled)** | **50.3** | **10.3** | 61 / 54 | **0.00** |
| hexa15 | ArduMorph (fixed mid-mass) | 49.7 | 9.6 | 65 / 51 | 0.00 |
| hexa15 | Prop-size rules (AMC) | 18.0 | 13.3 | 102 / 93 | 0.00 |
| hexa15 | QuickTune (max mass) | 8.2 | 1.6 | 17 / 13 | 0.00 |
| deadcat7 | **ArduMorph (scheduled)** | **56.0** | **10.9** | 31 / 29 | 1.14 |
| deadcat7 | ArduMorph (fixed mid-mass) | 55.3 | 9.6 | 35 / 28 | **0.90** |
| deadcat7 | Prop-size rules (AMC) | 29.7 | 7.4 | 17 / 13 | 2.72 |
| deadcat7 | QuickTune (max mass) | 8.8 | 1.4 | 9 / 9 | 1.79 |

### Plant with noise, arm flex, and specification errors

Five example frames (`quad5`, `quad10`, `hexa15`, `x8_coax`, `deadcat7`) flown in two random perturbed plants each (10 flights per method). In-flight firmware tuners tune directly in the perturbed plant; AutoTune starts from QuickTune gains.

| Method | Completed | Both limits met | Lowest PM, worst / median (deg) | Lowest GM, worst / median (dB) | Doublet error, median (%) | Disturbance BW (ArduMorph = 1) | Drop settle (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| **ArduMorph (scheduled)** | **10 / 10** | **9 / 10** | **40.5 / 55.9** | **8.2 / 10.1** | 41 | 1.0 | **0.6** |
| ArduMorph (fixed mid-mass) | 10 / 10 | 8 / 10 | 39.8 / 53.3 | 7.7 / 9.4 | 41 | 1.0 | 0.6 |
| Prop-size rules (AMC) | 10 / 10 | 0 / 10 | 9.7 / 22.2 | 1.9 / 9.2 | 57 | 1.2 | 1.1 |
| QuickTune (max mass) | 10 / 10 | 0 / 10 | 10.1 / 21.7 | 1.6 / 8.3 | 38 | 1.9 | 1.5 |
| QuickTune (min mass) | 10 / 10 | 0 / 10 | 9.0 / 23.4 | 1.6 / 7.2 | 38 | 1.8 | 1.4 |
| AutoTune (max mass) | 7 / 10 | 0 / 10 | 18.9 / 26.2 | 6.1 / 7.6 | 33 | 2.0 | 1.9 |
| AutoTune (min mass) | 8 / 10 | 0 / 10 | 21.5 / 25.7 | 8.1 / 10.4 | 43 | 1.6 | 1.6 |

- QuickTune and AutoTune target tracking bandwidth rather than phase margin, giving 1.6 to 2.0x higher disturbance-rejection bandwidth at lower stability margins.
- AutoTune aborted 5 of 20 runs on `hexa15` and `x8_coax` (`Twitch Size Determination Failed` or level timeout).

### First-flight tune and one-hover calibration

46 random vehicles flown in perturbed plants with gyro noise, frame bending, and specification errors:

| Tune | Vehicles >= 45 deg & >= 6 dB | Lowest / median PM (deg) | Lowest / median GM (dB) |
|---|---:|---:|---:|
| Full tune from spec | 37 / 46 | 35.3 / 51.4 | 7.0 / 9.6 |
| First-flight tune (`--first-flight`) | **46 / 46** | **49.8 / 65.1** | **8.2 / 10.9** |
| Calibrated tune (`calibrate` from 1 hover) | **46 / 46** | **46.1 / 54.8** | **7.9 / 11.2** |

## 2. Comparison by frame and vehicle type

### Multirotor frames (ArduCopter 4.7.3 SITL)

| Frame / test set | Scope | Lowest PM (deg) | Lowest GM (dB) | Replica diff (gain / phase / step) | Drop climb (m) |
|---|---|---:|---:|---|---:|
| `quad5` (5 in Quad X) | 24% payload | >= 45 | >= 6 | 0.23 dB / 4.9 deg / 2.6% | 0.17 |
| `quad10` (10 in Quad X) | 48% payload | 51.9 | 10.5 | 0.13 dB / 1.6 deg / 1.7% | 0.30 |
| `hexa15` (15 in Hexa X) | 40% payload | 50.3 | 10.3 | 0.13 dB / 0.7 deg / 0.6% | 0.26 |
| `x8_coax` (Coaxial X8) | 35% payload | 63.2 | 11.7 | 0.14 dB / 0.6 deg / 0.4% | 0.24 |
| `deadcat7` (7 in Deadcat, custom mixer) | 28% payload | 56.0 | 10.9 | 0.32 dB / 3.1 deg / 2.2% | 0.20 |
| `tquad` (Asymmetric T-Quad, custom mixer) | 48% payload | 67.6 | 12.4 | 0.13 dB / 1.6 deg / 2.8% | 0.24 |
| **100 unseen random multirotors** | 2.4–50 in, 0.04–75.4 kg, 4–8 motors | **48.7** (med 56.6) | **8.4** (med 11.4) | 0.23 dB / 3.0 deg / 1.9% (median) | — |

All 100 unseen random multirotors met `>= 45 deg` PM and `>= 6 dB` GM on every axis at both masses.

### Winged and tandem-wing tailsitters (ArduPlane 4.7.3 SITL)

100 random winged vehicles (30–70 deg wing angle, 0.26–5.3 m span, 9.6–29.8 m/s cruise): `predict` accepted 34 and refused 66 (65 margin limits, 1 trim failure). All 34 accepted vehicles completed the five-point QHOVER flight (hover, above-stall, and cruise across both masses); **31 of 34** met every margin limit and tilt tolerance at all points (**33 of 34** excluding the above-stall point).

| Vehicle / flight point | Chirps | Lowest PM (deg) | Lowest GM (dB) | Mean phase diff, model − SITL (deg) |
|---|---:|---:|---:|---:|
| 34 random winged tailsitters: hover | 204 | 54.5 | 11.0 | -3.2 |
| 34 random winged tailsitters: above stall | 198 | 43.5 | 8.9 | -3.5 |
| 34 random winged tailsitters: cruise | 102 | 37.0 | 10.9 | -3.9 |
| `tandem` (two 45 deg wings, 0.25 m spacing): all 5 points | 15 | **48.9** | **11.0** | -1.8 |

### VTOL transitions: ArduMorph parameters vs ArduPlane defaults

`QHOVER -> FBWB` and `FBWB -> QHOVER` transitions in ArduPlane 4.7.3 SITL (`validate.fly_transitions`), comparing stock ArduPlane transition defaults against ArduMorph transition parameters (`Q_ASSIST_SPEED`, `Q_TRANSITION_MS`, `Q_TRANS_DECEL`, `Q_P_D_POS_P`, `Q_P_D_VEL_P`, `PTCH_TRIM_DEG`, `Q_TAILSIT_RAT_FW`, `Q_TAILSIT_RAT_VT`, `Q_TAILSIT_ANGLE`, `Q_TAILSIT_THR_VT`):

| Vehicle | Direction | ArduPlane defaults: loss / climb (m) | ArduMorph: loss / climb (m) | Firmware completion |
|---|---|---:|---:|---|
| `wing45` | QHOVER to FBWB | 4.78 / 1.79 | **2.97** / 2.94 (-38% loss) | Transition FW done |
| `wing45` | FBWB to QHOVER | 0.01 / 8.13 | 0.33 / **1.88** (-77% climb) | Transition VTOL done |
| `tandem` | QHOVER to FBWB | 4.86 / 1.91 | **2.90** / 3.03 (-40% loss) | Transition FW done |
| `tandem` | FBWB to QHOVER | 0.01 / 9.85 (timeout) | 0.10 / 8.25 | Transition VTOL done |

The ArduMorph column uses the current export: `Q_TAILSIT_RAT_FW` of 10 to 20 deg/s, `Q_TAILSIT_ANGLE` up to the wing angle, and `Q_TAILSIT_THR_VT` for a quarter of hover thrust (`ardumorph sitl`, 2026-12-16). The back transition of `tandem` still climbs 8.25 m: its quarter-hover throttle does not stop the climb as on `wing45`. See `CHANGELOG.md`.

### Other ArduPilot 4.7 vehicle classes (model-space verification)

Tricopters, SingleCopters, CoaxCopters, Bicopters, traditional and tandem helicopters, conventional/flying-wing/V-tail fixed-wing planes, lift+cruise QuadPlanes, tiltrotors, and heterogeneous per-motor frames (`examples/tricopter_tiltrotor.toml`) are verified across 31 deterministic randomized airframes in `tests/test_random_all_types.py` and `tests/test_vehicles.py` (all meeting `>= 45 deg` PM, `>= 6 dB` GM, and ArduPilot 4.7 parameter bounds).

## 3. Payload drop and oscillation guard

- **Payload drop**: Across the 100 random multirotors, median rate-error settle time (< 2 deg/s) is **0.41 s** (90th percentile **1.34 s**); median mass-schedule settle time is **2.2 s**. Motor thrust lag (30–130 ms) sets the physical recovery floor.
- **Oscillation guard**: When plant inertia drops by 10x in flight (+20 dB loop gain), the guard cuts gains and arrests the oscillation to `0.2–1.2 deg/s` on all five example frames. On a nominal vehicle, a forced cut to the minimum guard factor (`0.25`) retains `35.0–48.5 deg` PM and `>= 8.7 dB` GM.

## 4. Model accuracy against bench and wind-tunnel data

- **Propulsion model**: Fitted to 182 static bench tests across 86 motors (3.6–34 in propellers); median static thrust error is **10%** (smaller propellers <= 6 in read ~25% high unless `prop.thrust_max_n` is given).
- **Wing model (`aero.py`)**: Attached-flow Helmbold lift slope matches rectangular-wing wind-tunnel measurements (Ananda et al., 2015). Stall shape matches NACA 0012 (Sheldahl & Klimas, 1981) within 2–3 deg. Post-stall normal force overpredicts finite-span flat plates by 40–70% (Ortiz et al., 2015).

## 5. Not yet validated

- Hardware flight tests (see [flight-test.md](flight-test.md) for the flight-test procedure).
- Real-airframe wing aerodynamics and axial thrust drop (`ZERO_THRUST_ADVANCE` in `aero.py`).
- Real flight-controller Lua CPU load, battery voltage sag compensation (`BATT_MONITOR`/`MOT_BAT_IDX`), and ESC telemetry notch mode (`INS_HNTCH_MODE = 3`, absent in SITL JSON — bench-verify before flight).
- SITL flights for non-matrix rotorcraft (Tricopter, SingleCopter, CoaxCopter, Bicopter), helicopters, pure fixed-wing planes, lift+cruise QuadPlanes, tiltrotors, and control-surface tailsitters (currently verified in the physics/control model suite only).
