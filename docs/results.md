# Measured results

All flight numbers on this page come from ArduCopter 4.7.3 and ArduPlane 4.7.3 SITL with the ArduMorph physics plant (`ardumorph/sitl.py`, scripts in `ardumorph/validate.py`). SYSID mixer chirps measure open-loop margins using short-window spectral estimates at frequencies with coherence >= 0.6. Target limits: phase margin **>= 45 deg** and gain margin **>= 6 dB** on every axis at both mass extremes.

## 1. Comparison by tuning method

### Plant of 2026-12-17: battery sag, ESC delay and without active braking

Five example frames (`quad5`, `quad10`, `hexa15`, `x8_coax`, `deadcat7`) fly in two random perturbed plants each: gyro noise, vibration, a bending mode, errors in thrust, torque, inertia, rotor inertia and CG, 8 % battery sag at full duty, an ESC delay of 2 to 8 ms, and an ESC without full active braking (`sitl.Rough`). The air is calm (`gust = 0`): pilots run in-flight tuners in calm air. All methods fly the same plants (same seeds). The in-flight tuners start from the prop-size rules and tune in the perturbed plant. The disturbance bandwidth is relative to the specification-only tune with five robust variants. The calibrated tune is the first-flight tune, one hover with stick inputs, `calibrate`, and a final tune.

| Method | Completed | Both limits met | Lowest PM, worst / median (deg) | Lowest GM, worst / median (dB) | Doublet error, median (%) | Disturbance BW (ArduMorph = 1) | Drop settle, median (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| **ArduMorph, calibrated from one hover** | 7 / 10 | **6 / 7** | **46.1 / 48.4** | 5.4 / 6.8 | 43 | 0.99 | **0.43** |
| **ArduMorph, specification only** | **9 / 10** | **9 / 9** | 45.6 / 48.8 | **6.6 / 9.2** | 42 | 0.97 | 0.64 |
| ArduMorph, specification only, five robust variants | 9 / 10 | 6 / 9 | 43.4 / 46.2 | 5.2 / 8.2 | 42 | 1.00 | 0.69 |
| QuickTune (max mass) | 8 / 10 | 0 / 8 | 9.3 / 10.6 | 1.0 / 4.3 | 67 | 1.92 | 1.53 |
| QuickTune (min mass) | 9 / 10 | 0 / 9 | 9.2 / 15.6 | 1.1 / 5.6 | 78 | 1.55 | 1.65 |
| QuickTune, then AutoTune (max mass) | 4 / 10 | 0 / 4 | 23.1 / 25.9 | 4.8 / 6.6 | **37** | 1.54 | 1.65 |
| QuickTune, then AutoTune (min mass) | 5 / 10 | 0 / 5 | 28.7 / 30.8 | 9.5 / 10.3 | 50 | 1.00 | 3.20 |

- The calibrated row was flown with the five-variant tuner.
- One plant (`x8_coax`, seed 1) cannot lift its maximum mass: thrust to weight 0.94 after the thrust error and the sag. No method flies it.
- The calibration refused 3 airframes (since 2026-12-22 it gives a smaller maximum mass and a warning): the measured thrust puts the maximum-mass hover throttle above the firmware limit (0.73 to 0.98 against 0.69). This is correct: these airframes cannot carry their maximum payload in this plant.
- The prop-size start gains of the in-flight tuners cannot lift `hexa15` (seed 0) off the ground. AutoTune stopped on 8 of 20 runs (no progress in the twitch tests).
- The in-flight tuners reach up to 1.9 times the disturbance-rejection bandwidth, at a worst phase margin of 9 to 29 deg. In the loop model, a tune that keeps 45 deg cannot reach that bandwidth on `quad5` (1.0 times), `deadcat7` (1.1 times) or `quad10` (1.3 times), also with no motor-noise penalty (`local/perf/jitter_sweep.py`).
- With a random gust moment (`gust = 0.05`, flown again on 2026-12-17 after the plant ESC fix): the specification-only tune completed 8 of 10 runs and met both limits on 3 of 8 (lowest PM 34.7 / 50.2 deg, lowest GM 5.4 / 6.9 dB). QuickTune (maximum mass) completed 8 of 10 and met 0 of 8 (8.4 / 12.1 deg, 1.4 / 5.8 dB). QuickTune then AutoTune completed 1 of 10 at maximum mass and 3 of 10 at minimum mass, and met 0. The gust also biases the chirp margin estimate low for every method.
- AutoTune stops itself when a twitch test makes no progress. In these flights it stopped in "Roll Rate D Up" on 8 of 17 calm runs and 10 of 18 gust runs. When it finishes, it gives the highest disturbance rejection (1.5 to 2.1 times ArduMorph), but at 23 to 31 deg phase margin: its target is a fast response, not a margin.

Changes behind these numbers (2026-12-16 and 2026-12-17): a slow-motor robust variant in the tuner (motor time constant times 1.35), a high-authority variant (authority times 1.2 with the extra delay; the specification-only row, the row below it is without), the maiden factor only for inputs outside the training range, `prop.torque_scale` in the calibration, and a fix of the plant ESC model. Before these changes, the specification-only tune met both limits on 1 of 8 of these flights (median PM 39 deg).

#### 100 random multirotors in the same plant, calm air (2026-12-18)

The 100 random vehicles of section 2 fly in this plant (`gust = 0`), with one random plant each. "Noise" has the gyro noise, vibration, bending mode, sag and ESC delay. "Noise and errors" also has errors in thrust, torque, inertia, rotor inertia and CG. The first-flight tunes fly the first 50 vehicles in the noise-and-errors plant. The calibrated tunes fly all 100 in it (2026-12-23): a first hover with the first-flight tune, the calibration from its log, then the margin flight.

| Tune | Plant | Flown | Both limits met | Lowest PM, worst / median (deg) | Lowest GM, worst / median (dB) |
|---|---|---:|---:|---:|---:|
| Specification only | Correct (no noise, no errors) | 94 | **94 / 94** | 53.4 / 58.7 | 9.9 / 12.4 |
| Specification only | Noise | 94 | **91 / 94** | 44.5 / 51.0 | 3.8 / 9.4 |
| Specification only | Noise and errors | 91 | 57 / 91 | 26.7 / 47.9 | 5.2 / 8.5 |
| First-flight tune | Noise and errors, first 50 | 48 | **46 / 48** | 39.2 / 58.4 | 6.5 / 9.6 |
| **Calibrated from one hover** | Noise and errors | 98 | **98 / 98** | **48.0 / 54.8** | **6.1 / 9.6** |

- **Use the calibration.** One hover with stick inputs raises the share of vehicles that meet both limits from 57 of 91 to 98 of 98, in the same plants. No vehicle fell in its first hover, and the guard made no cut. Command: `python bench/flights.py --set random100 --plant calm --method calibrated --out runs/calibrated`. Data: `docs/data/calibrated-flights-2026-12-23.csv`.
- The specification-only misses come from errors that no specification can show. The lowest phase margin goes down with slow motors (rotor inertia, correlation -0.45), a heavy body (up to -0.39) and a long ESC delay (-0.25).
- `predict` refuses 6 of the 100 vehicles: no tune meets the margin limits for them at all masses. The calibration gives no tune for 2 of the 100. Vehicle 86 cannot lift its lowest mass inside the firmware limit (hover throttle 0.77 against 0.69). The log of vehicle 85 does not agree with a model with any motor lag. For 9 vehicles, the measured thrust does not carry the maximum mass. The calibration gives them a smaller maximum mass, and they fly with it. For 8 vehicles, `predict` lowers the bandwidth to stay inside the limits.
- Three vehicles did not fly in the noise-and-errors plant. With the drawn thrust error and the sag, the thrust to weight at maximum mass is 0.98, 1.09 and 1.13.
- The two first-flight misses are yaw at maximum mass on 2.9 in and 3.5 in frames.
- The gain-margin estimate changes by several dB between flights of the same plant, with low outliers. The 3.8 dB value (vehicle 58) was 10.7 dB when the same plant flew again. The phase margin repeats within about 2 deg. Do not read one low gain margin as a bad tune.
- In the gusty plant (`gust = 0.05`, rerun of 2026-12-17, with the shorter chirp), the specification-only tune met both limits on 33 of 89 vehicles (noise) and 19 of 88 (noise and errors). The gust adds random attitude motion near the crossover, which biases the chirp margins low.

#### 100 first flights in gusts (2026-12-22)

Each of the 100 random multirotors flies the maiden hover of [flight-test.md](flight-test.md) with its first-flight tune: takeoff to 10 m without payload, 30 s of hover, quick sticks on roll, pitch and yaw. The plant has noise, vibration, gusts and errors in thrust, torque, inertia and CG. The oscillation guard is on. A vehicle fell or lost control if it went below 1 m, or if the roll or pitch error was more than 45 deg.

| Guard | Flown | Fell or lost control | Vehicles with a gain cut | Largest attitude error, median / worst (deg) |
|---|---:|---:|---:|---:|
| Before 2026-12-22 | 96 | 38 | 51 | 16.8 / 180 |
| Now | 100 | **0** | **0** | **6.1 / 17.8** |

- The guard caused the falls. It took the motion in a gust for an oscillation and cut the gains to 0.25. No vehicle without a cut fell. [method.md](method.md), Layer 3, gives the new rule.
- The earlier test flights did not show it: they measure the margins with chirps, and a chirp needs the guard off.
- The other vehicle classes fly the same flight in the same plant (`--set frames`): Tricopter, Y6, a mixed quad, SingleCopter, CoaxCopter, Bicopter, helicopter, QuadPlane, three tiltrotors and two motor-only tailsitters. None of the 13 fell or lost control, and none got a cut. The largest attitude error in gusts is 9.2 deg. Data: `docs/data/first-flights-other-classes-2026-12-22.csv`.
- Command: `python bench/flights.py --set random100 --plant gust --method maiden --out runs/first`. Data: `docs/data/first-flights-2026-12-22.csv`.

#### Cruise flights of the vehicles with a wing (2026-12-23)

Seven examples flew three seeds each, in calm air and in gusts. Each VTOL flew a hover first, and the tune was calibrated with its log. Then it changed to forward flight, flew for 30 s, and got quick stick inputs. It then went back to the hover. The guard was on. A vehicle fell if it was below 15 m or had an attitude error of more than 45 deg at the end. The attitude error is the largest roll or pitch error in the last 8 s: in the cruise for the two planes, and in the hover after the cruise for the others. The two planes flew the tune of their specification.

| Vehicle | Flights | Reached cruise | Fell | Gain cuts in cruise | Lowest altitude (m) | Largest attitude error at the end (deg) |
|---|---:|---:|---:|---:|---:|---:|
| plane | 6 | 6 | 0 | 0 | 40.6 | 0.7 |
| flying_wing | 6 | 6 | 0 | 0 | 40.5 | 0.9 |
| tiltrotor | 6 | 6 | 0 | 0 | 38.5 | 0.9 |
| tricopter_tiltrotor | 6 | 6 | 0 | 0 | 32.4 | 1.1 |
| wing45 | 6 | 6 | 0 | 0 | 35.8 | 1.1 |
| tandem | 6 | 4 | 0 | 0 | 37.6 | 0.9 |
| quadplane | 6 | 3 | 0 | 0 | 36.7 | 0.9 |
| **All** | **42** | **37** | **0** | **0** | **32.4** | **1.1** |

- Five flights did not get to the cruise. Two `quadplane` flights (seed 0) did not take off: the errors of that plant leave too little thrust.
- The calibration refused the hover log of one `quadplane` flight in gusts (seed 1).
- Two `tandem` vehicles (seed 0) flew the hover only. Their CG was 18 mm to the left, and the calibration told the user not to change to forward flight.
- The cruise starts at approximately 40 m. The lowest altitude includes the two transitions.
- The set does not have `bicopter_tiltrotor`: ArduPlane 4.7 stops its motors in cruise ([wing.md](wing.md), "Bicopter tiltrotors").
- `plane` with the airfoil NACA 4412 flew one seed in each plant. The largest attitude error at the end was 0.6 deg. These two flights are in the data file (`plane_naca4412`), but not in the table.
- Command, at commit `cf29f74`: `python bench/flights.py --set wings --vehicles plane,flying_wing,quadplane,tiltrotor,tricopter_tiltrotor,wing45,tandem --method cruise --plant calm,gust --seeds 0,1,2 --out runs/cruise`. Data: `docs/data/winged-cruise-flights-2026-12-23.csv`.

#### All tunes in gusts (2026-12-23)

The five frames flew four seeds each in the gust plant, with the 60 s chirp. The plant has a random gust moment, noise, vibration, sag, an ESC delay and errors in the airframe. "Calibrated" is the first-flight tune, one hover in the gust, `calibrate`, and a final tune. "Sport" is the same calibration with `--profile sport`. The limits are 45 deg and 6 dB. The limits of the sport profile are 35 deg and 4.5 dB.

| Tune | Completed | Inside its limits | Below a limit | Lowest PM, worst / median (deg) | Lowest GM, worst / median (dB) | Attitude error, median / largest (deg RMS) |
|---|---:|---:|---:|---:|---:|---:|
| Specification only | 18 / 20 | 16 | 2 | 38.2 / 49.9 | 6.7 / 8.4 | 0.50 / 0.86 |
| **Calibrated from one hover** | **20 / 20** | **20** | **0** | **52.0 / 54.5** | **7.5 / 9.9** | 0.45 / 0.81 |
| **Calibrated, sport** | **20 / 20** | **20** | **0** | 40.3 / 46.2 | 5.7 / 9.5 | **0.26 / 0.37** |
| QuickTune (max mass) | 16 / 20 | 0 | 16 | 14.2 / 18.1 | 2.3 / 5.0 | 0.36 / 1.02 |
| QuickTune, then AutoTune (max mass) | 7 / 20 | 0 | 7 | 25.5 / 27.9 | 6.2 / 8.4 | 0.28 / 0.43 |

- The attitude error is the RMS of roll and pitch in 30 s of hover in the gust, at both masses. It shows directly how well a tune holds the vehicle in a gust.
- **Sport has 0.6 times the attitude error of the calibrated tune** on the same vehicle (0.43 to 0.78 in 20 pairs). AutoTune completed only 7 flights. In the 6 of them with the same payload for both tunes, the error of AutoTune was 0.94 times that of sport (median). Thus sport comes near AutoTune in gusts, with more margin: the lowest phase margin was 40 deg for sport and 25 deg for AutoTune.
- In 10 ArduMorph flights and 2 QuickTune flights, the gust hid the yaw axis at one mass. The margin columns have only the axes that the gust flight measured. The 10 ArduMorph tunes flew again in quiet air with the same airframe errors, and each margin was inside its limits. For the calibrated tunes, the hover before the calibration was in the gust again (`--plant reread`).
- The two flights below a limit are `quad10` seed 2 (38.2 deg, 40.3 deg in quiet air) and `quad5` seed 2 (44.9 deg). Both have only the specification. After one hover, both are above 54 deg.
- Two flights with only the specification did not complete. `x8_coax` seed 1 cannot lift its maximum mass, and seed 2 came to the ground in a chirp.
- The calibration gave 6 vehicles a smaller maximum mass, because the measured thrust was too low. They flew with this mass. The other methods flew the full payload, so the rows are not the same test for these 6. Two of them are the `x8_coax` plants (seeds 1 and 2) that the specification-only tune did not complete: the calibrated tunes flew them without payload.
- AutoTune and QuickTune are made for calm air. In gusts, 13 of the 20 flights with AutoTune did not complete: most stopped in AutoTune, and `hexa15` seeds 0 and 3 stopped in QuickTune.
- The first flights showed two errors in `calibrate`: it refused its own result for `quad5` seed 2 and `quad10` seed 3. The table has the flights after the correction.
- Command, at commit `ad0eaae` (`c82311c` for the in-flight tuners and some calibrated flights, `49b887c` for the flights in quiet air): `python bench/flights.py --set scorecard --plant gust --method ardumorph,calibrated,sport,quicktune,qt_at --seeds 0,1,2,3 --out runs/gust`. Data, with the commit of each flight: `docs/data/gust-flights-2026-12-23.csv`.

#### Gust plant: margin loss or measurement error (2026-12-21)

This is the analysis that led to the longer chirp. The table above has the newer flights.

The five frames flew four seeds each with the specification-only tune. The baseline ran at commit `d5bcb50`: `python bench/flights.py --set scorecard --plant calm,gust --method ardumorph --seeds 0,1,2,3`. The quiet plant ran at commit `88bb8f1` (`--plant quiet`). It has the same airframe errors, but no gust, gyro noise or vibration. Its chirps read the true margins. Each cell is the lowest phase margin (deg) and the lowest gain margin (dB) of the axes that were measured.

| Flight in the gust below a limit or not measured | Gust | Axes not measured | Calm, same seed | Quiet, same seed | Verdict |
|---|---:|---:|---:|---:|---|
| quad5 1 | 45.3 / 7.7 | 2 | 45.6 / 8.5 | 45.9 / 9.4 | Not measured, the loop is good |
| quad5 2 | 42.0 / 6.8 | 0 | 45.1 / 8.5 | 45.3 / 8.8 | Measurement error |
| quad10 0 | 50.5 / 7.5 | 3 | 48.9 / 7.7 | 50.0 / 7.4 | Not measured, the loop is good |
| **quad10 2** | 28.8 / 8.7 | 0 | 40.0 / 7.9 | 40.4 / 8.0 | **Margin loss**, and 12 deg of measurement error |
| quad10 3 | 48.4 / 6.6 | 1 | 48.3 / 8.4 | 48.0 / 8.4 | Not measured, the loop is good |
| hexa15 0 | 46.0 / 8.1 | 2 | 48.6 / 9.3 | 49.7 / 9.3 | Not measured, the loop is good |
| hexa15 1 | 39.8 / 9.5 | 0 | 45.4 / 10.4 | 46.4 / 10.4 | Measurement error |
| hexa15 2 | 50.3 / 10.4 | 1 | 50.3 / 10.0 | 50.0 / 10.8 | Not measured, the loop is good |
| **hexa15 3** | 49.5 / 5.8 | 1 | 45.0 / 7.7 | 44.2 / 7.7 | **Margin loss** (roll at maximum mass) |
| x8_coax 0 | 52.3 / 7.0 | 2 | 50.4 / 6.6 | 50.3 / 6.9 | Not measured, the loop is good |
| x8_coax 3 | 58.5 / 12.5 | 4 | 54.4 / 9.6 | 55.4 / 9.6 | Not measured, the loop is good |
| deadcat7 1 | 51.2 / 7.1 | 3 | 48.7 / 9.5 | 49.5 / 8.7 | Not measured, the loop is good |
| deadcat7 2 | 47.7 / 8.3 | 1 | 45.0 / 9.0 | 46.3 / 8.4 | Not measured, the loop is good |

- The gust plant had 20 flights: 18 completed, and 5 met both limits. Ten had an axis that the gust hid. Three read below a limit.
- **The true number of margin failures is 2 of 18.** The two are the same in calm air. The gust does not lower the margin: errors in the airframe do.
- Two flights did not complete. `x8_coax` seed 1 cannot lift its maximum mass (thrust to weight 0.94). `x8_coax` seed 2 touched the ground after the yaw chirp. Its true margin is 43.7 deg: a third margin loss.
- The chirp was too small for the gust. With a larger and longer chirp (60 s), the same estimator reads a known loop within 3 deg and 1 dB (`tests/test_validate.py`).

### Plant before 2026-12-14 (no sag, ESC delay or braking model)

#### Clean plant (nominal specification)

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

#### Plant with noise, arm flex, and specification errors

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

All 100 unseen random multirotors met `>= 45 deg` PM and `>= 6 dB` GM on every axis at both masses with the tuner before 2026-12-10. With the tuner of 2026-12-17 (six plant variants), all 94 vehicles that `predict` accepts meet both limits (lowest 53.4 deg and 9.9 dB); it refuses 6. Section 1 has the same vehicles in the perturbed plant.

### Winged and tandem-wing tailsitters (ArduPlane 4.7.3 SITL)

100 random winged vehicles (30–70 deg wing angle, 0.26–5.3 m span, 9.6–29.8 m/s cruise): `predict` accepted 34 and refused 66 (65 margin limits, 1 trim failure). All 34 accepted vehicles completed the five-point QHOVER flight (hover, above-stall, and cruise across both masses); **31 of 34** met every margin limit and tilt tolerance at all points (**33 of 34** excluding the above-stall point).

| Vehicle / flight point | Chirps | Lowest PM (deg) | Lowest GM (dB) | Mean phase diff, model − SITL (deg) |
|---|---:|---:|---:|---:|
| 34 random winged tailsitters: hover | 204 | 54.5 | 11.0 | -3.2 |
| 34 random winged tailsitters: above stall | 198 | 43.5 | 8.9 | -3.5 |
| 34 random winged tailsitters: cruise | 102 | 37.0 | 10.9 | -3.9 |
| `tandem` (biplane, a wing between each pair of motors): all 5 points | 15 | **56.7** | **9.4** | -1.6 |

### VTOL transitions: ArduMorph parameters vs ArduPlane defaults

`QHOVER -> FBWB` and `FBWB -> QHOVER` transitions in ArduPlane 4.7.3 SITL (`validate.fly_transitions`), comparing stock ArduPlane transition defaults against ArduMorph transition parameters (`Q_ASSIST_SPEED`, `Q_TRANSITION_MS`, `Q_TRANS_DECEL`, `Q_P_D_POS_P`, `Q_P_D_VEL_P`, `PTCH_TRIM_DEG`, `Q_TAILSIT_RAT_FW`, `Q_TAILSIT_RAT_VT`, `Q_TAILSIT_ANGLE`, `Q_TAILSIT_THR_VT`):

| Vehicle | Direction | ArduPlane defaults on the older plant: loss / climb (m) | ArduMorph: loss / climb (m) | Firmware completion |
|---|---|---:|---:|---|
| `wing45` | QHOVER to FBWB | 4.78 / 1.79 | 1.40 / 0.14 | Transition FW done |
| `wing45` | FBWB to QHOVER | 0.01 / 8.13 | 0.44 / 3.86 | Transition VTOL done |
| `tandem` | QHOVER to FBWB | not flown | 1.37 / 6.67 | Transition FW done |
| `tandem` | FBWB to QHOVER | not flown | 0.01 / 3.51 | Transition VTOL done |

The ArduMorph column uses the current export: `Q_TAILSIT_RAT_FW` of 10 to 20 deg/s, `Q_TAILSIT_ANGLE` up to the wing angle, and `Q_TAILSIT_THR_VT` for a quarter of hover thrust (`ardumorph sitl`, 2026-12-22, at commit `15c05c8`). The defaults column is from 2026-12-16, with the older propeller model: do not compare the two columns. The lowest margins of these flights: `wing45` 59.8 deg and 12.5 dB from hover to 18 m/s, `tandem` 56.7 deg and 9.4 dB from hover to 11.8 m/s. `tandem` cruises at 84 deg of lean, and QHOVER stops at 80 deg, so its margins at the 16 m/s cruise are from the model only. In Gazebo, `tandem` lost 3.0 m in the forward transition and climbed 6.1 m in the back transition (2026-12-22). The Gazebo wing has less lift than a real wing at 20 to 60 deg. See `CHANGELOG.md`.

### Other ArduPilot 4.7 vehicle classes

Tricopters, SingleCopters, CoaxCopters, Bicopters, traditional and tandem helicopters, conventional/flying-wing/V-tail fixed-wing planes, lift+cruise QuadPlanes, tiltrotors, and heterogeneous per-motor frames (`examples/tricopter_tiltrotor.toml`) pass the model-space checks across 31 deterministic randomized airframes in `tests/test_random_all_types.py` and `tests/test_vehicles.py` (all meeting `>= 45 deg` PM, `>= 6 dB` GM, and ArduPilot 4.7 parameter bounds).

The extended SITL JSON plant flies `tricopter` (full `validate.run`: 58.1–63.4 deg PM, 12.6–18.2 dB GM, 0.31–0.34 deg doublet RMS), `plane` (40.2 m cruise at 19.7 m/s), `quadplane` (hover + forward/back transition + cruise, no crash), `tiltrotor` (vectored yaw + V-tail hover, transition, and cruise, no crash), and `tricopter_tiltrotor` (heterogeneous tricopter vectored tiltrotor hover, transition, and cruise, no crash) against ArduCopter/ArduPlane 4.7 SITL.

Full test flight (chirps at both masses, doublets, payload drop) in the SITL plant, 2026-12-17:

| Example | Firmware | Measured PM | Measured GM | Model against SITL near crossover |
|---|---|---:|---:|---:|
| `heli500` | ArduCopter-Heli 4.7.3 | 51.4 to 62.1 deg | 12.2 to 16.0 dB | model conservative (4.4 dB) |
| `single` (SingleCopter) | ArduCopter 4.7.3 | 61.4 to 61.8 deg | 13.4 to 13.6 dB | 0.2 dB |
| `coax` (CoaxCopter) | ArduCopter 4.7.3 | 61.2 to 62.1 deg | 13.3 to 25.3 dB | 0.1 dB |
| `bicopter` | ArduCopter 4.7.3 | 60.9 to 63.6 deg | 12.6 to 12.9 dB | 0.7 dB |

The `heli500` row counts the feed-forward (FF) as controller output. Before this log fix, the SYSID input held the FF of the helicopter tune.
Before the three model fixes of 2026-12-17 (blade flapping, vane throttle division, Bicopter rotor height), `heli500` flew 23.7 to 48.6 deg and 2.9 to 5.9 dB, `single` and `coax` flew 40 to 42 deg, and `bicopter` could not hold its pitch.

### Tandem helicopters and tailsitters with elevons (2026-12-23)

The plant gets the servo pulses only, so the firmware does the mixing. The table gives the lowest measured margin of all the chirps.

| Vehicle | Flight | Phase margin | Gain margin |
|---|---|---:|---:|
| `heli_tandem`, tune before this fix | both masses, calm | **19.5 deg** | **3.1 dB** |
| `heli_tandem`, new tune, calibrated from one hover | both masses, gusts, 4 seeds | 55.4 deg | 10.4 dB |
| `heli500`, calibrated from one hover | both masses, gusts, 2 seeds | 58.6 deg | 9.2 dB |
| `tailsitter`, hover | maximum mass, calm | 66.4 deg | 15.9 dB |
| `tailsitter`, hover | maximum mass, gusts, 3 seeds | 53.2 deg | 8.5 dB |
| `tailsitter`, cruise at 18 m/s | maximum mass, calm | 63.3 deg | 19.3 dB |
| `tailsitter`, cruise at 18 m/s, roll only | maximum mass, gusts, 3 seeds | 62.2 deg | 15.6 dB |

In gusts, the noise hid the pitch chirp of the cruise on all three seeds. The pitch margin in cruise is thus from calm air only.

- **Tandem helicopter.** The old model had three faults. The pitch authority did not follow `H_DCP_SCALER` and the travel of the collective. The blade flap was not in the yaw lag. The roll had one lag in place of a servo and a flap.
- **Elevons in the propeller wash.** ArduPlane moves the elevons with the hover pitch and yaw outputs. On the biplane of `tandem.toml` with elevons, the wash increases the yaw authority 2.7 times. A tune without the wash had 34.6 deg of yaw phase margin in SITL. With the wash, and a D gain for the lag of the elevons, `tailsitter` has 64 to 67 deg.
- **Transitions of `tailsitter`.** The forward transition loses 1.5 m in calm air and 2.6 to 4.8 m in gusts. The back transition climbs 1.6 m in calm air and 2.5 m or less in gusts. Before the new `Q_TAILSIT_THR_VT`, it climbed 4.0 m. The firmware ends the back transition on its time limit ("Transition VTOL done, timeout").
- **Pitch trim.** A test vehicle with its CG too far forward held its elevons at the stop. The trim check gave 62 % of the travel, because it did not include the lift that raised elevons take away. The new check finds that the wing stalls before the elevons can hold the trim, and the report has a warning.
- **Climb damping of the helicopter plant.** It was approximately 30 times too high: the inflow factor was not in the formula. The margins of `heli500` stay above the limits with the correct value.
- **Limits of this test.** The rear rotor does not fly in the wash of the front rotor. The random plants of the helicopters have errors in the inertia, but not in the thrust. The wash adds force on the control surfaces only, not on the wing.
- Commands: `python bench/flights.py --set frames --vehicles heli_tandem,heli500 --method calibrated --plant gust --seeds 0,1,2,3 --out runs/heli`, `python bench/flights.py --set wings --vehicles tailsitter --method cruise --plant calm,gust --seeds 0,1 --out runs/ts` and `ardumorph sitl examples/tailsitter.toml`. Data: `docs/data/tandem-tailsitter-flights-2026-12-23.csv`.

Forward flight in the SITL plant, ArduPlane 4.7.3, 2026-12-18. Chirps on the roll and pitch surface commands in CRUISE (0.1 to 20 Hz, 3 deg), calm air.
Each cell gives minimum / maximum mass. "Before" is the tune before the pitch model fix of the same day, on the same vehicle. The roll gains did not change.

| Example | Airspeed | Roll PM, GM | Pitch PM, GM before | Pitch PM, GM | Pitch error RMS before | Pitch error RMS |
|---|---:|---:|---:|---:|---:|---:|
| `plane` | 19.7 m/s | 65 / 65 deg, 19.4 / 19.8 dB | 50 / 49 deg, 15.2 / 12.7 dB | 52 / 55 deg, 18.0 / 15.2 dB | 0.96 / 1.12 deg | 0.85 / 0.90 deg |
| `flying_wing` | 20.3 m/s | 61 / 61 deg, 16.3 / 20.2 dB | 13 / 18 deg, 3.1 / 4.2 dB | 64 / 66 deg, 16.9 / 20.8 dB | 9.12 / 3.06 deg | 1.51 / 1.98 deg |
| `quadplane` | 20.3 m/s | 75 / 75 deg, 27.6 / 27.8 dB | 86 / 83 deg, 19.4 / 17.5 dB | 73 / 76 deg, 20.9 / 19.1 dB | 1.55 / 1.73 deg | 1.30 / 1.39 deg |
| `tiltrotor` | 15.0 m/s | 70 / 70 deg, 28.8 / 13.9 dB | 95 / 90 deg, 20.4 / 20.7 dB | 54 / 60 deg, 20.7 / 30.5 dB | 3.10 / 3.49 deg | 2.78 / 2.89 deg |
| `tricopter_tiltrotor` | 20.3 m/s | 80 / 79 deg, 25.3 / 25.4 dB | 77 / 74 deg, 20.3 / 17.7 dB | 67 / 70 deg, 22.1 / 19.1 dB | 1.63 / 1.82 deg | 1.47 / 1.57 deg |

Every margin of the new tune is above 45 deg and 6 dB. The model phase margin is 3 to 5 deg above the measured one in roll, and 14 to 19 deg above it in pitch. The pitch difference is the speed and altitude loop of CRUISE (TECS): it moves the pitch demand during the chirp, and the model has no TECS. Without the part of TECS in the log, the measured pitch phase margin is 91 deg for `quadplane` (model 90) and 73 deg for `tiltrotor` (model 73) at minimum mass.

Hover calibration in the SITL plant, 2026-12-17. The plant is the example. The specification has the inertia times 1.3, 0.8 and 1.2 (roll, pitch, yaw). The hover has 35 s of stick inputs. The table gives the calibrated inertia over the true inertia (1.0 is correct).

| Example | Roll | Pitch | Yaw |
|---|---:|---:|---:|
| `heli500` | 0.94 | 0.96 | 0.90 |
| `single` | 1.00 | 0.99 | 0.99 |
| `coax` | 1.04 | 1.04 | 1.14 |
| `bicopter` | 0.98 | 0.94 | 0.94 |

Without the calibration, the error is 1.3, 0.8 and 1.2.

## 3. Payload drop and oscillation guard

- **Payload drop**: Across the 100 random multirotors, median rate-error settle time (< 2 deg/s) is **0.41 s** (90th percentile **1.34 s**); median mass-schedule settle time is **2.2 s**. Motor thrust lag (30–130 ms) sets the physical recovery floor.
- **Oscillation guard**: On a nominal vehicle, a forced cut to the minimum guard factor (`0.25`) retains `35.0–48.5 deg` PM and `>= 8.7 dB` GM.
- **Guard bench**: 324 flights in ArduCopter SITL (2026-12-22), with `python bench/guard.py --out runs/guard --plant calm,rough,gust --vehicles quad5,quad10,hexa15,x8_coax,deadcat7,tquad,v000,v004,v007,v012,v017,v023`. Each vehicle flies each case on three plants: calm, rough (noise, vibration and airframe errors) and gust (rough with a gust). The random vehicles are six that the earlier guard cut in gusts, 100 g to 1.7 kg. Data: `docs/data/guard-bench-2026-12-22.csv`.

  | Case | Six examples: with a cut / fell / settled, of 18 | Six random vehicles: with a cut / fell / settled, of 18 | First cut, median (examples, random) |
  |---|---|---|---|
  | First flight: hover and quick sticks | 0 / 0 / 18 | 0 / 0 / 18 | |
  | Full-stick reversals, punch-out, chop and flip | 0 / 0 / 18 | 0 / 0 / 18 | |
  | Smooth S-turns | 0 / 0 / 18 | 0 / 0 / 18 | |
  | Loop gain +6 dB | 0 / 0 / 18 | 0 / 0 / 18 | |
  | Loop gain +12 dB | 10 / 0 / 18 | 8 / 0 / 17 | 2.7 s, 1.3 s |
  | Loop gain +20 dB | 18 / 0 / 12 | 18 / 3 / 13 | 1.9 s, 1.0 s |
  | Arm bending mode at 15 Hz | 1 / 0 / 18 | 14 / 0 / 15 | 4.2 s, 2.9 s |
  | Arm bending mode at 25 Hz | 0 / 0 / 18 | 0 / 0 / 18 | |
  | Arm bending mode at 40 Hz | 0 / 0 / 18 | 0 / 0 / 18 | |

  A cut in one of the first three cases is a false cut: there were none in 108 flights. With 10 times the loop gain, the guard does not save each quad of 100 to 200 g: they reach 5000 deg/s before the first cut. The guard before this date lost them too (2 of 16 flights, now 1 of 15).

## 4. Model accuracy against bench and wind-tunnel data

- **Propulsion model**: Fitted to 182 static bench tests across 86 motors (3.6–34 in propellers); median static thrust error is **10%** (smaller propellers <= 6 in read ~25% high unless `prop.thrust_max_n` is given).
- **Propulsion model against data that it was not fitted to**: 218 thrust-stand tables of 136 MAD Components motors (3,285 rows at 30 % throttle or more, 11 to 63 in propellers, up to 24 cells, from the MAD 2026 brochure), with the motor data of the app catalog. `tests/test_bench.py` checks these numbers.

  | Model over measured | Median | Median error | 90th percentile error |
  |---|---|---|---|
  | Rotor speed at the throttle and voltage | 1.002 | 4.1 % | 10.2 % |
  | Thrust at the throttle and voltage | 1.031 | 9.5 % | 21.3 % |
  | Thrust at the measured rotor speed | 1.046 | 8.1 % | 16.2 % |
  | Battery current for the measured thrust (hover current) | 0.967 | 6.4 % | 14.7 % |

  The hover current of the model is about 3 % low, so the hover time is about 3 % high. At 100 % throttle, the thrust is 1.034 times the measured value (median), with a 9 % median error.
- **Wing model (`aero.py`)**: Attached-flow Helmbold lift slope matches rectangular-wing wind-tunnel measurements (Ananda et al., 2015). Stall shape matches NACA 0012 (Sheldahl & Klimas, 1981) within 2–3 deg. Post-stall normal force overpredicts finite-span flat plates by 40–70% (Ortiz et al., 2015).

### Gazebo Harmonic: a second physics engine (2026-12-17)

The SITL plant of section 2 shares its equations with the tuner. Gazebo Harmonic does not: it integrates the rigid bodies, the joints and the `LiftDrag` rotor blades of the `gazebo-export` model with its own solver, through `ardupilot_gazebo`. The same ArduCopter 4.7.3 firmware, the same ArduMorph tune and the same SYSID chirps fly in both plants, at minimum mass (`local/dev/gz_chirp.py`).

| Vehicle | SITL plant PM roll, pitch, yaw (deg) | Gazebo PM roll, pitch, yaw (deg) | SITL plant lowest GM (dB) | Gazebo lowest GM (dB) |
|---|---|---|---|---|
| `quad5` | 63.1, 63.0, 65.3 | 65.4, 64.0, 64.1 | 12.1 | 12.7 |
| `quad10` | 60.0, 59.9, 55.2 | 62.7, 62.3, 54.6 | 13.7 | 12.8 |
| `hexa15` | 56.5, 57.6, 54.9 | 64.0, 63.8, 55.1 | 13.2 | 13.5 |
| `deadcat7` | 59.4, 60.5, 63.3 | 61.8, 61.1, 62.0 | 14.1 | 14.2 |
| `x8_coax` | 57.0, 56.8, 55.6 | 63.6, 63.3, 55.3 | 12.0 | 11.5 |
| `y6` | 58.0, 58.0, 62.7 | 61.4, 61.6, 61.9 | 11.3 | 12.5 |
| `tricopter` | 63.1, 63.6, 58.0 | 69.5, 71.6, 56.7 | 13.4 | 13.6 |
| `tquad` | 74.8, 74.4, 71.9 | 79.9, 80.7, 71.8 | 15.3 | none |
| `bicopter` (2026-12-18) | 63.5, 61.2, 61.0 | 73.3, 57.0, 61.2 | 12.7 | 7.5 |

- On all 9 vehicles, every margin is above 45 deg and 6 dB in both plants. The two plants agree within 10 deg of phase margin and 1.3 dB of gain margin on 8 vehicles. On the `bicopter`, the pitch gain margin is 5.3 dB lower in Gazebo (7.5 against 12.8 dB). A bicopter pitches by tilting the motors, so the servo model is the probable cause. "none": no phase crossover in the chirp band.
- The first `tricopter` export had a 20 to 23 Hz roll mode in Gazebo (roll gain margin 2.2 dB). The tail servo turns about the roll axis, and a heavy servo link on a stiff joint put its reaction torque into roll. The export now makes the joint the first-order servo lag of the specification, on a light link: 14.1 dB, as in the table.
- Both plants use the same mass, inertia, motor and propeller numbers. Gazebo shows that the result does not depend on the equations of the SITL plant. It does not show errors in these numbers: the perturbed plants and the calibration flights of section 1 are for that.

## 5. Not yet validated

- Hardware flight tests (see [flight-test.md](flight-test.md) for the flight-test procedure).
- Real-airframe wing aerodynamics and axial thrust drop (`ZERO_THRUST_ADVANCE` in `aero.py`).
- Real flight-controller Lua CPU load, battery voltage sag compensation (`BATT_MONITOR`/`MOT_BAT_IDX`), and ESC telemetry notch mode (`INS_HNTCH_MODE = 3`, absent in SITL JSON — bench-verify before flight).
- Tandem helicopters in fast forward flight, where the rear rotor is in the wash of the front rotor.
- Measured forward-flight margins at the lowest and highest airspeed, in gusts, and with specification errors: the chirps of section 2 are at cruise in calm air.

## 6. Sport profile and AutoTune after ArduMorph (2026-12-17)

Five frames (`quad5`, `quad10`, `hexa15`, `x8_coax`, `deadcat7`), two seeds each, in the perturbed plant without gusts (the plant of the calm rows of section 1).
`x8_coax` seed 1 cannot lift its maximum mass in this plant with any tune. The bandwidth ratio is against the standard ArduMorph tune of the same frame and seed.

| Tune | Flown | Worst PM / GM | Disturbance-rejection bandwidth | Payload-drop settle | Motor slew | Doublet error |
|---|---:|---:|---:|---:|---:|---:|
| ArduMorph standard | 9 | 45.3 deg / 6.6 dB | 1.00 | 0.69 s | 1.00 | 42 % |
| ArduMorph sport | 9 | 37.3 deg / 5.3 dB | 1.15 (1.09 to 1.33) | 0.42 s | 1.51 | 40 % |
| ArduMorph, then AutoTune (max mass) | 6 of 9 | 17.0 deg / 5.6 dB | 1.69 (1.33 to 2.04) | 2.04 s | 1.14 | 37 % |
| QuickTune, then AutoTune (max mass) | 4 of 8 | 23.1 deg / 4.8 dB | 1.42 | 1.65 s | 0.85 | 37 % |

- The sport tune was faster on every flight and stayed above its own floor. The oscillation guard is off in the test flight (`AMRF_OSC` = 1e6), so the margins are those of the full gains.
- AutoTune completed on every frame that lifted when it started from the ArduMorph gains. From the QuickTune gains it stopped on 4 of 8 runs.
- The AutoTune result has the highest rejection bandwidth but the lowest phase margin. It tunes one mass only: the settle time after a payload drop is 3 times longer. In 3 of 9 test flights the vehicle touched the ground in a chirp.
- A lower margin floor alone gave 0.8 to 1.15 times the bandwidth in the model. A lower noise weight alone gave nothing. Together they give the sport result.

The raw data of this section is not in the repository.

## 7. Scorecard against existing tools (2026-12-17)

Scores are 0 to 10 for each axis. A score comes from the SITL flights of section 1 where the tool runs in ArduPilot SITL, and from the documentation of the tool where it does not. PX4 autotune, Betaflight tools and eCalc do not run in this SITL: their scores come from their documentation only. ArduMorph has no flight on real hardware, and that limits its Trust score and the evidence for axes 1, 2 and 4.

| Tool | 1. Time and risk | 2. Tune quality | 3. Airframes | 4. Spec errors | 5. Pre-build insight | 6. Ease of use | 7. Trust |
|---|---:|---:|---:|---:|---:|---:|---:|
| **ArduMorph** | 7 | 7 | 9 | 7 | 8 | 7 | 4 |
| ArduPilot AutoTune | 4 | 6 | 6 | 8 | 0 | 7 | 9 |
| ArduPilot QuickTune | 6 | 3 | 5 | 7 | 0 | 7 | 8 |
| Methodic Configurator | 6 | 7 | 4 | 7 | 2 | 7 | 8 |
| Mission Planner initial parameters | 5 | 2 | 3 | 2 | 1 | 9 | 7 |
| PX4 autotune | 6 | 7 | 6 | 8 | 0 | 8 | 8 |
| Betaflight presets and log tools | 5 | 7 | 3 | 6 | 0 | 7 | 9 |
| eCalc xcopterCalc | 0 | 0 | 5 | 3 | 9 | 8 | 7 |

Evidence for each tool:

- **ArduMorph.** No flight before the maiden, and one hover for the calibrated tune. Calm plant: 9 of 9 met 45 deg and 6 dB (section 1); on 100 random multirotors with noise and specification errors, 57 of 91 from the specification and 98 of 98 after one calibration hover. Gust plant, four seeds: 16 of 18 flights inside both limits from the specification, 20 of 20 after one calibration hover (section 1). Disturbance rejection of the standard tune 0.5 to 0.7 times the in-flight tuners. The sport tune comes near AutoTune in gusts: AutoTune had 0.94 times its attitude error in 6 flights with the same payload. All ArduPilot 4.7 vehicle classes; SITL flights for matrix multirotors, tricopters, SingleCopters, CoaxCopters, Bicopters, tailsitters, planes, QuadPlanes, tiltrotors and helicopters (section 2). Chirps measure the margins of the rotorcraft and the tailsitters in hover; 31 of 34 random tailsitters met every limit. Chirps at cruise measure the roll and pitch margins of planes, QuadPlanes and tiltrotors in forward flight: all above both limits (section 2). Pre-build: hover throttle, thrust to weight with battery sag, lean limit, level speed, stall speed, pitch trim, hover current, hover time, full-throttle current and motor heat in hover. Ease: desktop and browser app, and `ardumorph upload` loads the parameters and the script over MAVLink; a catalog of 285 motors fills the motor data. A sport profile for calibrated multirotors gives 1.09 to 1.33 times the disturbance rejection (section 6). Trust: automated Python and app tests, a CI check of every parameter name against the firmware, no real flight.
- **AutoTune.** The vehicle must already fly in AltHold, and the documentation warns that it can make gains that crash the vehicle ([Copter AutoTune](https://ardupilot.org/copter/docs/autotune.html)). Twitch test on each axis; no published margins. In section 1 it stopped itself on about half of the runs; the finished tunes had 23 to 31 deg PM and the highest disturbance rejection. Copter, Plane and QuadPlane ([Plane AutoTune](https://ardupilot.org/plane/docs/automatic-tuning-with-autotune.html)).
- **QuickTune.** Raises each rate gain until it sees an oscillation, then cuts it by 60 % ([applet documentation](https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_Scripting/applets/VTOL-quicktune.md)). Needs a steady hover first ([Copter QuikTune](https://ardupilot.org/copter/docs/quiktune.html)). Section 1: PM about 10 deg, 0 of 8 met the limits. Multicopters and QuadPlanes in hover only.
- **Methodic Configurator.** A guided parameter sequence: notch, QuickTune, AutoTune and optional system identification. ArduCopter is complete; Plane and Heli are "still very incomplete" ([repository](https://github.com/ArduPilot/MethodicConfigurator)). No pre-build physics.
- **Mission Planner initial parameters.** Rules from propeller size and cells: thrust expo, gyro filter, hover throttle start ([setting up for tuning](https://ardupilot.org/copter/docs/setting-up-for-tuning.html)). The rate gains stay at the defaults. The same rules flown in section 1 ("amc" in `local/`) met 0 of 10 (worst PM 9.7 deg). Copter only.
- **PX4 autotune.** About 40 s of system identification in flight and pole placement. The vehicle must be stable before the start; the model has no coupling, delay or saturation ([multicopter](https://docs.px4.io/main/en/config/autotune_mc.html), [fixed wing](https://docs.px4.io/main/en/config/autotune_fw.html)). No published margins.
- **Betaflight.** Presets and manual tuning from logs. Since 2026.6, an experimental Autotune tab of the Configurator reads a log with a chirp, calculates the phase margin and recommends slider values ([release notes](https://betaflight.com/docs/wiki/release/Betaflight-2026-6-Release-Notes), [PID tuning guide](https://betaflight.com/docs/wiki/guides/current/PID-Tuning-Guide), [Blackbox Explorer](https://github.com/betaflight/blackbox-log-viewer), [PID-Analyzer](https://github.com/Plasmatree/PID-Analyzer)). FPV multirotors only.
- **eCalc.** Flight time, current, throttle, top speed and T/W before the build, with a stated accuracy of 15 %; no controller tuning ([xcopterCalc](https://www.ecalc.ch/xcoptercalc.php)).

Axes where ArduMorph is below 10, largest gap first:

1. **Trust (4).** No flight on real hardware. The SITL plant shares the physics of the tuner; Gazebo, a second physics engine, gives margins above the limits on 9 of 9 vehicles (section 4), but both use the same airframe numbers. Closing step: the flights of [flight-test.md](flight-test.md) on three airframes, with chirp margins against the model.
2. **Ease of use (7).** The motor catalog has 285 motors (226 MAD Components). The propeller and battery catalogs are mostly for FPV sizes. The upload is tested in SITL only.
3. **Tune quality (7).** The score is from before the gust flights of 2026-12-23 (section 1). The standard tune rejects disturbances less than the in-flight tuners: this is the margin against performance trade. The sport profile closes most of this gap in gusts, but its motors run hotter (section 6), and it is for matrix multirotors and Tricopters only.
4. **Pre-build insight (8).** No ESC or motor temperature. Against 218 MAD thrust-stand tables, the hover current has a 6.4 % median error (section 4). The hover rotors of tailsitters and tiltrotors keep the static rotor speed in the top-speed estimate.
5. **Spec errors (7).** Motor lag and inertia errors give the largest margin loss: 57 of 91 random vehicles meet both limits from the specification, 98 of 98 after one calibration hover (section 1). No calibration from forward flight.
6. **Time and risk (7).** The maiden risk is not measured on real hardware.
7. **Airframes (9).** The score is from before the flights of tandem helicopters and tailsitters with elevons (section 2). A hover log does not calibrate the pitch inertia of a tandem helicopter.

The raw data of this section is not in the repository.
