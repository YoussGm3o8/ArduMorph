# Measured results

All numbers on this page come from ArduCopter 4.7.3 SITL with the ArduMorph physics plant (`ardumorph/sitl.py`).
No real flight is in these results. `docs/flight-test.md` gives the procedure for real flights.
The scripts that made the numbers are in `ardumorph/validate.py`. The margins are measured with SYSID mixer chirps.
No log lost rows in a chirp.

## Summary against the research plan

| Phase | Target in the plan | Measured | Result |
|---|---|---|---|
| 1 | Mixer thrust error < 2% on six frame geometries | Cross-axis error < 2% and hover thrust within 2% on six geometries (`tests/test_physics.py`) | Met |
| 2 | Step response and Bode curves match SITL within 5% on three frames | Five example frames, both mass cases. Largest gain difference near crossover: 0.40 dB. Largest phase difference: 5.1 deg. Largest step response difference: 2.6% | See section 2 |
| 3 | 100 unseen vehicles have >= 45 deg phase margin in SITL | 100 vehicles. 100 flew the full test. 100 of 100 have >= 45 deg on all axes at both masses. Lowest: 49.2 deg | See section 3 |
| 4 | Recovery within 0.2 s after a 50% payload drop | Median 0.41 s, 90th percentile 1.34 s for the rate error to go below 2 deg/s | Not met |
| 5 | Zero-shot hover on two real airframes | Not done. The tool and the procedure are ready | Open |

## 2. Replica against firmware

`sim.py` and the firmware fly the same gains. The table shows the largest difference for each example, over both mass cases.
Frequency: open-loop response within 6 dB of crossover, roll, pitch and yaw. Time: gyro rate in the roll and pitch doublets.

| Vehicle | Gain difference (dB) | Phase difference (deg) | Step response difference (% of RMS rate) |
|---|---|---|---|
| quad5 | 0.25 | 5.1 | 2.6 |
| quad10 | 0.16 | 1.9 | 1.6 |
| hexa15 | 0.18 | 1.6 | 0.6 |
| x8_coax | 0.20 | 1.6 | 0.4 |
| deadcat7 | 0.40 | 3.2 | 2.2 |

The same check on the 100 random vehicles of section 3: median gain difference 0.24 dB (90th percentile 0.47 dB), median phase difference 3.2 deg (90th percentile 7.2 deg), median step response difference 1.9% (90th percentile 4.5%).
A gain difference of 0.42 dB is 5%.

## 3. Unseen vehicles

100 random vehicles from the sampler with a seed that is not the training seed. Propellers from 2.4 inch to 50.0 inch, mass from 0.04 kg to 75.4 kg, 4 to 8 motors.
Each vehicle: `predict`, then the standard test flight with the Lua adapter: chirps and doublets at maximum mass, payload drop, chirps and doublets at minimum mass.

| Quantity | Lowest | 5th percentile | Median |
|---|---|---|---|
| Measured phase margin, worst axis and mass (deg) | 49.2 | 49.9 | 56.7 |
| Measured gain margin, worst axis and mass (dB) | 8.7 | 9.6 | 11.1 |

- Vehicles with all phase margins >= 45 deg: 100 of 100.
- Vehicles with all gain margins >= 6 dB: 100 of 100.
- Vehicles with the maiden factor: 1 of 100.
- Vehicles with an axis that has no measured margin (crossover below the chirp band): 0.
- Vehicles that did not finish: 0.

Repeatability: 51 of these vehicles also flew one time before the last code corrections (306 chirps).
The two flights give phase margins that agree within 0.9 deg.
The gain margins agree within 0.4 dB for 95% of the chirps. 3 chirps differ by more than 1 dB. The largest difference is 6.4 dB.
Chirps with a -180 deg crossing in one flight only: 1. There, the phase stays near -180 deg over a wide band.
All these chirps have gain margins above 11 dB in the two flights.

## 4. Payload drop and the Lua adapter

The payload drops in hover. The table shows the examples; the payload is from 24% to 48% of the takeoff mass.
Settle time: the time until the rate error stays below 2 deg/s (or 1.5 times its value before the drop).

| Vehicle | Payload (% of mass) | Peak rate error (deg/s) | Settle time (s) | Climb (m) | Mass factor before drop | Schedule settle time (s) |
|---|---|---|---|---|---|---|
| quad5 | 24 | 42.2 | 0.49 | 0.17 | 1.00 | 2.1 |
| quad10 | 48 | 27.2 | 0.55 | 0.30 | 1.00 | 2.7 |
| hexa15 | 40 | 0.1 | 0.00 | 0.26 | 1.00 | 2.5 |
| x8_coax | 35 | 0.1 | 0.00 | 0.23 | 1.00 | 2.6 |
| deadcat7 | 28 | 94.1 | 1.14 | 0.20 | 0.94 | 2.2 |

Random vehicles of section 3: settle time median 0.41 s, 90th percentile 1.34 s, longest 5.60 s. Schedule settle time median 2.2 s.
The settle time does not repeat well: one late error above the 2 deg/s band sets it. Of the 51 vehicles that flew two times, 4 changed by more than 0.1 s.
The 0.2 s target of the plan is not met. The thrust time constant of the motors (30 ms to 130 ms in the examples) sets the limit.
A payload at the centre of gravity gives no attitude disturbance (hexa15, x8_coax).

Adapter functions on quad10:

- Feel dial at the gentle end: angle P x 0.75, acceleration limit x 0.50, input time constant x 2.00.
- Oscillation guard: the plant inertia is divided by 10 in flight (20 dB more loop gain). The roll rate reaches 130 deg/s. The guard cuts rate P, I and D to x 0.40. The rate is 0.7 deg/s at the end.
- The same guard test on deadcat7 (Lua mixer): peak 172 deg/s, end 0.6 deg/s, gain factor 0.40.

## 5. Baselines

The same test flight with four parameter sets.

- ArduMorph: scheduled gains with the Lua adapter.
- Fixed: the ArduMorph middle-mass set, adapter off (Baseline 3 of the plan).
- Prop-size rules: ArduCopter default gains with the Methodic Configurator rules (Baseline 1).
- Quicktune: the prop-size rules, then the firmware `VTOL-quicktune.lua` applet at maximum mass (Baseline 2).

| Vehicle | Set | Lowest phase margin (deg) | Lowest gain margin (dB) | Rate error in doublets (% of RMS target), max / min mass | Drop settle time (s) |
|---|---|---|---|---|---|
| quad10 | ArduMorph | 52.0 | 9.8 | 42 / 42 | 0.55 |
| quad10 | Fixed | 52.0 | 8.8 | 49 / 36 | 0.84 |
| quad10 | Prop-size rules | 31.9 | 18.7 | 48 / 38 | 2.37 |
| quad10 | Quicktune | 7.5 | 1.2 | 12 / 10 | 1.06 |
| hexa15 | ArduMorph | 50.3 | 9.7 | 61 / 54 | 0.00 |
| hexa15 | Fixed | 49.9 | 9.1 | 65 / 51 | 0.00 |
| hexa15 | Prop-size rules | 18.0 | 8.8 | 102 / 93 | 0.00 |
| hexa15 | Quicktune | 6.9 | 1.3 | 17 / 13 | 0.00 |
| deadcat7 | ArduMorph | 56.1 | 10.1 | 31 / 29 | 1.14 |
| deadcat7 | Fixed | 55.7 | 8.8 | 35 / 28 | 0.90 |
| deadcat7 | Prop-size rules | 29.5 | 7.4 | 17 / 13 | 2.72 |
| deadcat7 | Quicktune | 7.6 | 1.3 | 9 / 9 | 1.79 |

hexa15, Prop-size rules: no measured margin on min mass, yaw (the loop crossover is below the chirp band, 0.3 Hz).

The SITL plant has no gyro noise and no arm bending mode. Quicktune raises the gains until the output oscillates, so in this plant it goes to high gains.

## 6. Surrogate model

Training: 4999 random vehicles inside the margin limits, 1 dropped. held-out error: median 0.077, 95th percentile 0.443 (log units).
Test: 504 unseen vehicles.

| Quantity | Value |
|---|---|
| Surrogate output alone inside all margin limits | 89.9% of vehicles |
| Phase margin of the surrogate output, 5th percentile / median | 49.0 / 51.5 deg |
| Cost of the surrogate output over the refined cost, median / 95th percentile | 1.09 / 1.47 |
| Vehicles with the maiden factor | 0.6% |
| Refinement from the surrogate, 25 iterations: cost over final, median / 95th percentile | 1.01 / 1.22 |
| Refinement from the analytic start, 25 iterations | 2.95 / 9.76 |
| Refinement from the analytic start, 100 iterations | 1.25 / 2.53 |

`predict` always refines the surrogate output and then checks the margins.

## 7. Propulsion model

The three constants of the propulsion model are a fit to 182 published static tests (86 motors, propellers from 3.6 inch to 34 inch).
Median thrust error at full throttle: 10%. 90th percentile: 25%. Median speed error: 4%.
Propellers of 6 inch and less read approximately 25% high. `prop.thrust_max_n` in the spec removes this error.

## 8. Not validated

- Real flights (Phase 5).
- Gyro noise and frame bending modes in flight. The tuner uses them in its cost and robust cases; the SITL plant of these results has none.
- Lua script processor load on a flight controller.
- ESC telemetry notch mode. The SITL JSON interface has no ESC telemetry, so SITL uses the throttle notch mode.
