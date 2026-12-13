# Measured results

All numbers on this page come from ArduCopter 4.7.3 SITL with the ArduMorph physics plant (`ardumorph/sitl.py`). Sections 8 and 10 use ArduPlane 4.7.3 SITL.
No real flight is in these results. [flight-test.md](flight-test.md) gives the procedure for real flights.
The scripts that made the numbers are in `ardumorph/validate.py`. SYSID mixer chirps measured the margins.
A log lost 0.01% of its rows or less in a chirp.

Sections 2 to 6 come from flights with the tuner before 2026-12-10. The new tuner finds the same cost, but some multirotor gains are slightly different. These flights will fly again.

**Correction (2026-12-06).** The first edition of this page used one spectrum of the full chirp for each margin.
Noise or a small chirp moves that estimate to a margin of zero. `logs.open_loop` now uses short windows and only frequencies with a coherence of 0.6 or more.
All margins on this page come from the new estimate of the same logs. The conclusions that changed:

- Two winged airframes in section 8 no longer have a low gain margin. 31 of 34 flights met all limits (first edition: 29).
- One case in section 10 (lift slope 1.2) no longer has a low gain margin.
- The other conclusions did not change. On the 100 vehicles of section 3, half of the phase margins changed by less than 0.1 deg. The largest change was 2.2 deg.

At low frequency, the new estimate reads the gain margin up to 0.7 dB high.

## Summary against the research plan

| Phase | Target in the plan | Measured | Result |
|---|---|---|---|
| 1 | Mixer thrust error < 2% on six frame geometries | Cross-axis error < 2% and hover thrust within 2% on six geometries (`tests/test_physics.py`) | Met |
| 2 | Step response and Bode curves match SITL within 5% on three frames | Five example frames, both mass cases. Largest gain difference near crossover: 0.32 dB. Largest phase difference: 4.9 deg. Largest step response difference: 2.6% | See section 2 |
| 3 | 100 unseen vehicles have >= 45 deg phase margin in SITL | 100 vehicles. 100 flew the full test. 100 of 100 have >= 45 deg on all axes at both masses. Lowest: 48.7 deg | See section 3 |
| 4 | Recovery within 0.2 s after a 50% payload drop | Median 0.41 s, 90th percentile 1.34 s for the rate error to go below 2 deg/s | Limited by motor lag |
| 5 | Zero-shot hardware flight test | Calibration workflow and SITL suite verified | Ready for hardware |

## 2. Replica against firmware

`sim.py` and the firmware fly the same gains. The table shows the largest difference for each example, over both mass cases.
Frequency: open-loop response within 6 dB of crossover, roll, pitch and yaw. Time: gyro rate in the roll and pitch doublets.

| Vehicle | Gain difference (dB) | Phase difference (deg) | Step response difference (% of RMS rate) |
|---|---|---|---|
| quad5 | 0.23 | 4.9 | 2.6 |
| quad10 | 0.12 | 1.6 | 1.6 |
| hexa15 | 0.13 | 0.7 | 0.6 |
| x8_coax | 0.14 | 0.6 | 0.4 |
| deadcat7 | 0.32 | 3.1 | 2.2 |

The same check on the 100 random vehicles of section 3 gives these medians (90th percentile in brackets):
gain difference 0.23 dB (0.39 dB), phase difference 3.0 deg (6.9 deg), step response difference 1.9% (4.5%).
A gain difference of 0.42 dB is 5%.

## 3. Unseen vehicles

100 random vehicles from the sampler with a seed that is not the training seed. Propellers from 2.4 inch to 50.0 inch, mass from 0.04 kg to 75.4 kg, 4 to 8 motors.
Each vehicle: `predict`, then the standard test flight with the Lua adapter: chirps and doublets at maximum mass, payload drop, chirps and doublets at minimum mass.

| Quantity | Lowest | 5th percentile | Median |
|---|---|---|---|
| Measured phase margin, worst axis and mass (deg) | 48.7 | 49.5 | 56.6 |
| Measured gain margin, worst axis and mass (dB) | 8.4 | 9.7 | 11.4 |

- Vehicles with all phase margins >= 45 deg: 100 of 100.
- Vehicles with all gain margins >= 6 dB: 100 of 100.
- Vehicles with the maiden factor: 1 of 100.
- Vehicles with an axis that has no measured margin (crossover below the chirp band): 0.
- Vehicles that did not finish: 0.

Repeatability (with the estimate of the first edition): 51 of these vehicles also flew one time before the last code corrections (306 chirps).
The two flights give phase margins that agree within 0.9 deg.
The gain margins agree within 0.4 dB for 95% of the chirps. 3 chirps differ by more than 1 dB. The largest difference is 6.4 dB.
Chirps with a -180 deg crossing in one flight only: 1. There, the phase stays near -180 deg over a wide band.
All these chirps have gain margins above 11 dB in the two flights.

### Plant with noise and with specification errors

In the flights above, the SITL plant agrees with the specification and has no noise.
The same 100 vehicles, with the same parameters and script, also flew in two other plants (`sitl.Rough`):

- **Noise:** gyro noise of 0.03 rad/s for each 400 Hz sample, rotor vibration of 0.2 rad/s, and an arm bending mode.
- **Noise and errors:** the same, and one random error of each quantity below.

| Quantity | Standard deviation of the error | Source |
|---|---|---|
| Thrust and torque coefficient | 14.8% each | The static tests of section 7 |
| Inertia | 15% roll, 14% pitch, 10% yaw | Estimate |
| Rotor inertia | 20% | Estimate |
| Centre of gravity | 3% of the arm length | Estimate |

The values are the lowest margin of each vehicle.

| Quantity | Correct plant | Noise | Noise and errors |
|---|---|---|---|
| Phase margin, lowest / 5th percentile / median (deg) | 48.7 / 49.5 / 56.6 | 41.9 / 49.2 / 56.3 | 26.4 / 38.1 / 51.0 |
| Gain margin, lowest / 5th percentile / median (dB) | 8.4 / 9.7 / 11.4 | 6.0 / 8.4 / 10.9 | 4.7 / 6.5 / 9.7 |
| Vehicles with >= 45 deg and >= 6 dB | 100 | 98 | 78 |
| Flights with a loss of attitude control | 0 | 0 | 0 |

- **Noise has almost no effect.** Half of the lowest phase margins changed by less than 0.5 deg.
  One vehicle had 41.9 deg in yaw. One vehicle had 5.98 dB, from one frequency near 45 Hz that does not agree with the frequencies near it.
  The first vehicle had 45.7 deg and 51.6 deg with other random noise. Thus one margin in noise can have an error of approximately 5 deg.
- **A wrong specification has an effect.** 22 vehicles were below a limit: 18 in roll or pitch, and 4 in yaw only.
  One vehicle has a thrust-to-weight ratio of 1.11 in this plant. It sank to the ground in the chirps from 10 m, thus it flew from 40 m.
- **The loop model explains the losses.** With the errors of each plant, the model gives the lowest phase margin with a median difference of 1.5 deg (correlation 0.96). It finds 19 of the 22 vehicles.
- **Measure the motor time constant and the inertia.** The table shows the model with the same errors, when some quantities have no error.

| Quantities with no error | Vehicles below a limit | Lowest phase margin (deg) |
|---|---|---|
| None | 20 | 25 |
| Thrust | 17 | 31 |
| Rotor inertia (motor time constant) | 12 | 30 |
| Vehicle inertia | 12 | 37 |
| Vehicle inertia and thrust | 7 | 39 |
| Rotor inertia and thrust | 6 | 42 |
| Rotor inertia and vehicle inertia | 1 | 40 |

The vehicles also flew in the same plant with their true `motor.tau_s` and `mass.inertia_kgm2` in the specification.
**96 of 100 vehicles then met the two limits, and the lowest phase margin was 35.4 deg.** Three vehicles were below a limit in yaw. The fourth is the vehicle with low thrust.
Six of these vehicles had the maiden factor. Two of the six were below a limit before.

With only one wrong quantity (rotor inertia, vehicle inertia or thrust) and an error of 10%, all 100 vehicles keep 45 deg in the model.
This order of importance depends on the assumed sizes of the errors. To give the measured values, use `motor.tau_s` and `mass.inertia_kgm2` in the specification.

In these flights the oscillation guard is off, because a chirp is an oscillation.
In the noise plant, 23 of 96 vehicles had a slew rate above `AMRF_OSC` for more than 1.5 s without a chirp. In the plant without noise: 0 of 100.
Four of the 23 vehicles also flew with the earlier guard (only the fixed limit `AMRF_OSC`) and no chirps. The guard operated in hover, its factor stayed at 0.49 to 0.70, and no oscillation followed.
The guard now compares the slew rate with its level in normal flight (refer to "Oscillation guard in noise" below). Section 4 shows the effect of a guard cut on a correct vehicle.

### First-flight tune and calibration from one hover

The first 50 vehicles also flew two other tunes in the plant with noise and errors:

- **First-flight tune:** rate P and angle P times 0.7, rate I times 0.49 (`predict --first-flight`). Each vehicle also flew one hover with stick movements, without payload.
- **Calibrated tune:** the tune from the specification with the values of `ardumorph calibrate`. 13 of the 49 calibrated vehicles had the maiden factor. The calibration read the hover log of the first-flight tune, in the same wrong plant.

The table shows the 46 vehicles that flew all three tunes. In these flights, the Lua adapter started each flight with the minimum-mass gains.

| Tune | Vehicles with >= 45 deg and >= 6 dB | Phase margin, lowest / median (deg) | Gain margin, lowest / median (dB) |
|---|---|---|---|
| Full tune from the specification | 37 | 35.3 / 51.4 | 7.0 / 9.6 |
| First-flight tune | 46 | 49.8 / 65.1 | 8.2 / 10.9 |
| Calibrated tune | 46 | 46.1 / 54.8 | 7.9 / 11.2 |

- **The first-flight tune met the limits on all 46 vehicles,** with a specification that has errors.
- **The calibrated tune also met the limits on all 46 vehicles.** Its median phase margin is 10 deg lower than the first-flight tune: a faster response.
- **Four vehicles are not in the table.**
    - Vehicle 0: no first-flight tune met the limits at factor 0.7. These flights used code without the fallback factors 0.85 and 1.0.
    - Vehicle 45: in the first-flight test flight, it was on the ground after the yaw chirp. Its hover throttle at maximum mass is high.
    - Vehicles 17 and 45: the calibration found less thrust than the specification. The hover throttle at maximum mass is then above the firmware limit of 0.6875, and ArduMorph refused the tune. This is correct: these vehicles cannot carry their payload.
    - **Vehicle 43 lost attitude control at takeoff with the calibrated tune and full payload.** Its thrust is 54% above the specification (2.9 standard deviations).
    The calibration read the roll and pitch response correctly (within 7%), and the yaw response 35% high. The calibrated minimum-mass gains have half of the rate P and a quarter of the rate I of the first-flight tune.
    The loop model gives 54 deg for this tune on the true plant: the cause is not a low margin.
    The Lua adapter started with the minimum-mass gains, and it estimates the mass only in flight. At lift-off, the moment of the payload (approximately 45 rad/s² in pitch) turned the vehicle in 0.25 s. These weak gains did not hold it.
    The same tune took off and hovered without payload, and with payload when the adapter started with the maximum-mass gains.
    The adapter now starts each flight with the maximum-mass gains. With this adapter, vehicle 43 completed the test flight with the calibrated tune (refer to the next section).
- In 11 of the 49 first-flight hovers, the earlier oscillation guard decreased the gains in noise without an oscillation. The guard now does not operate in these hovers (refer to "Oscillation guard in noise" below).

### Takeoff with the maximum-mass gains

The Lua adapter now starts each flight with the maximum-mass gains (mass factor 1). In steady hover, the factor then moves to the measured mass.
At lift-off, the firmware starts the rate integrators at zero. Until the integrator holds the moment of the payload, only the P and D terms oppose it.
Without payload, the vehicle flies with the maximum-mass gains at minimum mass for a few seconds. This is a cross case: the tuner keeps 25 deg and 3 dB.

Ten vehicles of the table flew again with this adapter, with the first-flight tune and with the calibrated tune. The sample has the worst cases for the new start:

- The lowest gain margin of the maximum-mass gains at minimum mass: vehicles 12, 31 and 49.
- The largest thrust errors: vehicles 43, 9 and 3.
- The largest payload ranges: vehicles 29 and 26.
- Vehicles 37 and 47.

Each vehicle flew one hover without payload, with the oscillation guard on and stick movements. Then it flew the standard test flight.
Peak tilt: the largest tilt in the 5 s after the motors start.
The next section gives the flights with the takeoff bandwidth, with the full tune from the specification and with a wing.

| Tune | Test flights completed, before / now | Lowest phase margin (deg), before / now | Lowest gain margin (dB), before / now | Largest peak tilt at takeoff, without / with payload (deg) | Median time to mass factor 0.1 without payload (s) |
|---|---|---|---|---|---|
| First-flight tune | 10 / 10 | 49.8 / 49.7 | 8.4 / 6.6 | 8.1 / 19.5 | 3.0 |
| Calibrated tune | 9 / 10 | 50.0 / 50.1 | 10.0 / 9.1 | 11.2 / 34.1 | 3.1 |

- **Vehicle 43 completed the test flight with the calibrated tune:** phase margin 57.8 deg or more, gain margin 12.0 dB or more.
  At lift-off with payload, it tilted 34 deg in pitch. It was level again after approximately 1 s. This is the largest tilt in the sample. The second largest is 22 deg (vehicle 47, calibrated tune).
  With the takeoff bandwidth of the next section, these tilts are 17 deg and 13 deg.
  After the payload drop, the peak rate error was 168 deg/s. The rate error did not stay in the 2 deg/s band in the 8 s window. The first-flight tune of this vehicle had a peak of 153 deg/s.
- **The lowest phase margin of the sample did not change.** The chirps start after the mass schedule settles. The mass factor before the payload drop was the same in all 19 pairs of flights.
  On two vehicles, the lowest phase margin increased by more than 5 deg: vehicle 49 with the first-flight tune, and vehicle 47 with the calibrated tune.
- **The lowest gain margin decreased by more than 0.5 dB on 4 of 19 vehicles. It increased by more than 1 dB on 3.** The gains in these chirps were the same as before.
  The gain margin estimate does not repeat. Vehicle 12 with the first-flight tune flew again with the old adapter: 6.87 dB in roll and 5.97 dB in pitch at maximum mass.
  In the first flight with the old adapter, these values were 14.28 dB and 12.18 dB. With the new adapter, they are 13.96 dB and 6.62 dB.
- **Takeoff without payload: peak tilt 1.4 to 11.2 deg.** Two vehicles also flew this hover with the old adapter and the calibrated tune. Vehicle 47: 16.3 deg before, 11.2 deg now. Vehicle 43: 7.7 deg before, 5.5 deg now.
- **Oscillation guard:** these flights used the earlier guard (only the fixed limit `AMRF_OSC`). In the hovers without payload, it decreased the gains of vehicles 3 and 9 with the first-flight tune, as before. It also decreased the gains of vehicle 9 with the calibrated tune.
  On this vehicle, it operated 10 s and 27 s after the motors started, at the minimum-mass gains. With the old adapter, it operated after 5 s.
- **Mass factor without payload:** in two hovers (vehicles 12 and 26, first-flight tune), it stayed above 0.1. The thrust of these plants is below the specification, thus the hover throttle is above `u_min`. The old adapter goes to the same factor.
- **Payload drop:** the settle time changed on some vehicles. Example: vehicle 31 with the calibrated tune had 5.2 s before, and no settle in the 8 s window now. The mass factor before the drop was the same. This is the spread of the settle time (refer to section 4).

### Takeoff bandwidth of a tune with the maiden factor

The two largest takeoff tilts above (vehicles 43 and 47) are calibrated tunes with the maiden factor 0.70.
With this lower bandwidth, the payload moment turns the vehicle more before the rate integrator holds it.
The SITL plant holds the vehicle level on the ground until the thrust is more than the weight. Thus the payload moment starts as a step at lift-off.

A tune with the maiden factor from a calibrated specification now flies roll and pitch at the full bandwidth.
This applies while the vehicle is armed on the ground and for 2 s after lift-off (refer to Layer 3 of [method.md](method.md)).
`predict` checks this set against all margin limits. All six such tunes of the sample met them.

Before this change, SITL and the loop model compared other changes. The model column is the lowest phase margin of the maximum-mass sets at maximum mass.

| Change in the first 2 s | Tilt of vehicle 43, calibrated tune (deg) | Lowest phase margin in the model (deg) |
|---|---|---|
| None | 34 | 48.2 (20 tunes) |
| Rate I times 2 / times 4 | 25 / 18 | 24.5 / 0.6 (20 tunes) |
| Angle P times 2 / times 3 | 29 / 29 | 30.3 for times 2 (20 tunes) |
| Full bandwidth: rate P and angle P times 1 / 0.70, rate I times 1 / 0.49 | 17 | 45.6 (the 6 tunes with the factor 0.70) |

Vehicles 43 and 47 (calibrated tune) also flew the full test flight with the takeoff set. The measured margins were 52.6 deg and 11.5 dB or more (vehicle 43), and 56.5 deg and 10.6 dB or more (vehicle 47).

The 20 flights of the table above flew again with this adapter:

| Tune | Test flights completed | Lowest phase margin (deg), before / now | Lowest gain margin (dB), before / now | Largest peak tilt without payload (deg), before / now | Largest peak tilt with payload (deg), before / now |
|---|---|---|---|---|---|
| First-flight tune | 10 / 10 | 49.7 / 48.3 | 6.6 / 7.0 | 8.1 / 8.1 | 19.5 / 19.5 |
| Calibrated tune | 10 / 10 | 50.1 / 50.0 | 9.1 / 7.3 | 11.2 / 6.8 | 34.1 / 17.4 |

| Vehicle, calibrated tune with the maiden factor | 43 | 47 | 26 | 12 | 31 | 37 |
|---|---|---|---|---|---|---|
| Peak tilt with payload (deg), before / now | 34.1 / 17.4 | 22.4 / 13.4 | 11.9 / 6.7 | 8.4 / 3.7 | 5.0 / 4.5 | 2.3 / 1.5 |
| Peak tilt without payload (deg), before / now | 5.5 / 3.4 | 11.2 / 6.8 | 1.4 / 1.1 | 7.9 / 4.0 | 3.4 / 1.5 | 4.5 / 2.5 |

- **The largest takeoff tilt of the sample is now 19.5 deg:** vehicle 26 with the first-flight tune. The first-flight tune has no takeoff factor, because the specification can have errors.
  The other 13 tunes without a takeoff factor tilted as before, within 0.3 deg.
- **The margin changes are the spread of the estimate.** The chirps start after the takeoff window. Refer to a kept log of vehicle 12 (calibrated tune). In each roll and pitch chirp, rate P was the value without the takeoff factor, within 0.5 %. The tunes without a takeoff factor changed by the same amounts: vehicle 49 (first-flight tune) had 75.9 deg before and 52.3 deg now.
  The lowest gain margin, 7.3 dB, is vehicle 12 with the calibrated tune (9.2 dB before). Vehicle 12 with the first-flight tune gave 6.0 to 14.3 dB in repeated flights with the same gains (refer to the previous section).
- **Oscillation guard:** it did not cut the gains in the 20 hovers without payload. These flights used the guard of the next section.
- **Full tune from the specification:** vehicles 43, 47, 26, 12 and 9 flew it with this adapter. All completed the test flight.
  The lowest phase margin changed by -1.0 to +3.3 deg from the flights with the old adapter.
  Those flights are the first row of the table in "First-flight tune and calibration from one hover". The low margins of vehicles 47 (35.2 deg) and 26 (37.0 deg) are from the errors in the specification, as before.
  Vehicle 12 has the maiden factor. In this flight, the script also used the takeoff factor. `predict` now gives it only to a calibrated specification. Its lowest gain margin was 6.2 dB (9.3 dB before). The largest takeoff tilt with payload was 10.5 deg.
- **Vehicles with a wing:** `wing45` and the vehicles 48, 7, 52 and 10 of section 8 have the largest payload ranges. They flew the test flight of section 8 with this adapter. They reached all points.
  The lowest margins were within 0.5 deg and 0.2 dB of section 8. A takeoff without payload tilted 0.5 to 0.8 deg, with the old start and with the new start.
  On ArduPlane, the firmware reports flight from approximately 0.3 s after arming, also on the ground. In these flights, the script thus learned the ground throttle. At lift-off, the mass factor was near 0 (0.04 for `wing45`), and `Q_M_THST_HOVER` was at its minimum of 0.125.
- **Lift-off on ArduPlane:** the script now counts lift-off at 1 m above home (refer to Layer 3 of [method.md](method.md)). The same five vehicles flew again with this change.
    - Takeoff without payload to 20 m: at lift-off, the mass factor was 1 and the hover estimate was the maximum-mass value (0.15 to 0.65). The tilt was 0.4 to 0.7 deg.
    The mass factor was below 0.1 at 15.5 to 16.9 s after lift-off. The hover estimate then was the minimum-mass value.
    - Test flight of section 8: the vehicles reached all points. The lowest phase margin changed by -0.6 to +0.2 deg, and the lowest gain margin by less than 0.1 dB.

### Oscillation guard in noise

The earlier guard had one fixed limit: `AMRF_OSC` (5). With the first-flight tune, gyro noise and rotor vibration gave a slew rate of 3 to 6 in hover on some vehicles.
A short disturbance at lift-off, in hover or in stick movements then held the slew rate above the limit for 1.5 s. The guard then cut the gains.
The guard now compares the slew rate with its level in normal flight. The level learns only while the RMS body rate is less than 6 deg/s (refer to Layer 3, section 3 of [method.md](method.md)).

Hover flights in the plant with noise and errors, as the first-flight hovers above: lift-off, 8 s of hover, stick movements on each axis.
An oscillation is a roll or pitch body rate of more than 5 deg/s RMS without stick movement.
The counts are from logs with the guard off. The rule of each guard was applied to the logged `SRate` at 25 Hz.

| Flights | Number | Flights with an event, earlier guard | Flights with an event, guard now |
|---|---|---|---|
| First-flight tune, no oscillation | 49 | 12 (11 in the flights with this guard on) | 0 |
| Rate P and D times 2 or 3, no oscillation | 31 | 21 | 0 |
| Rate P and D times 3, oscillation from lift-off | 3 | 3 | 3 |
| Inertia divided by 10 in hover (20 dB more loop gain) | 17 | 17 | 17 |
| Inertia divided by 10 in 60 s (slow increase of loop gain) | 17 | 17 | 17 |

- **Time to the first event, guard now:** 1.6 to 2.0 s after the inertia step. 1.5 to 4.4 s after the body rate went above 5 deg/s (slow increase). 4.5 s after lift-off (oscillation from lift-off).
  The earlier guard operated before the oscillation (on noise) in 9 of the 17 slow-increase flights.
- **The guard now found each roll or pitch axis that oscillated.** In some inertia tests, the yaw rate also went above 5 deg/s, from the roll and pitch motion. The yaw slew rate stayed low with the two guards.
- **Rate P and D times 2 did not make an oscillation on the 17 vehicles. Times 3 made an oscillation on 3 of 17 (vehicles 3, 9, 42).** The first-flight tune has a gain margin of 8.2 dB or more.
- **The ratio 3 has a margin.** With ratios from 2.5 to 4, and with level time constants from 2.5 s to 10 s, the results were the same.
- **The guard does not count in the first 3 s after lift-off. The lift-off transient also gives a high slew rate.** With a delay of 2 s, three flights without oscillation had an event at lift-off. Thus an oscillation from lift-off gets the first cut 4.5 s after lift-off.
- **The level must start on the ground.** If it starts at lift-off, it learns an oscillation from lift-off. The guard then did not find vehicle 9 (times 3).
- **The body-rate limit of the level (6 deg/s) has a small margin.** With 9 deg/s, the level learned the oscillation of vehicle 9 (times 3). The guard did not find it.
- **The level must also learn while the slew rate is above the limit.** If it stops there, a sudden increase of vibration stays above the limit. Then the guard had events in 3 vibration flights (below), not in 1.

The same cases flew again in SITL with the guard on (the Lua script now):

- **First-flight tune, 49 vehicles: no guard event.** This includes the 11 hovers in which the earlier guard cut the gains (vehicles 3, 6, 9, 11, 15, 20, 28, 35, 42, 45, 48).
  The same result occurred again after the change of the hover throttle schedule (49 hovers, times 3 and 3 times vibration flown again).
- **Rate P and D times 3, vehicles 3, 9 and 42: an event on each axis that oscillated.**
- **Inertia divided by 10, in hover or in 60 s, on the 11 vehicles above: events on all 22 flights. The oscillation stopped in all 22 flights.**
  At the end, the body rate was 2 to 14 deg/s. The lowest roll or pitch factor was 0.25 to 0.49.
  With the earlier minimum factor 0.4, 7 of the 11 vehicles did not stop the oscillation (110 to 290 deg/s at the end).
  The factor 0.4 is 8 dB, less than the 20 dB of the test. The minimum 0.25 is 12 dB. With the gain margin of the first-flight tune (8.2 dB or more), this is 20 dB.
  A minimum of 0.2 also stopped the oscillation on the 7 vehicles that flew this test, but it gives less margin to a correct vehicle.
- **Minimum factor and margin of a correct vehicle, loop model of the 100 vehicles.** 0.4 gives a lowest phase margin of 31 deg (median 49 deg). 0.25 gives 23 deg (median 43 deg). 0.2 gives 17 deg (median 40 deg). No vehicle is unstable.
- **Take-off with the full payload, then a payload drop, vehicles 15 and 35: no guard event.**
- **The factor 0.25 on a correct vehicle with the full payload, vehicles 3, 9, 20, 28, 35, 42 and 48:**
    - Set in hover: all 7 vehicles hovered, did the stick movements and dropped the payload.
    - Set before take-off: vehicles 9, 20 and 48 tipped over at take-off. With the factor 0.3, vehicle 9 tipped over. With 0.4, no vehicle tipped over.
    - The factor goes back to 1 when you disarm. Thus a take-off with a low factor occurs only if you take off again without a disarm.
- **More rotor vibration, with 6 s on the ground (armed, idle) before take-off, vehicles 15, 35 and 48:**
    - 2 times the vibration of the noise plant: no guard event.
    - 3 times: the guard cut the gains of vehicle 35 (roll and pitch 0.34, yaw 0.70). Vehicles 15 and 48 had no guard event.
    - The gyro of vehicle 35 had a vibration at 19 Hz: 5.2 deg/s RMS on roll and on pitch, 9 deg/s RMS for the gyro vector. This is more than 6 deg/s, thus the level stopped.
    Without the guard, this signal was 3.4 deg/s with 2 times the vibration and 5.2 deg/s with 3 times: it increases with the vibration.
    The cut to 0.34 decreased it only to 3.7 to 4.0 deg/s. Thus it is mostly vibration, not an oscillation from too much loop gain.
    - The oscillation of vehicle 9 (times 3) also gives 9 deg/s RMS, and vehicle 42 (times 3) oscillated at 18 Hz. Thus the body rate and the frequency do not separate the two cases.
    For this case, set `AMRF_OSC` above the hover slew rate (refer to section 4 of [flight-test.md](flight-test.md)).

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

Oscillation guard on the five examples, two tests:

- Too much loop gain: the plant inertia is divided by 10 in flight (20 dB more gain). The guard must stop the oscillation.
- A cut on a correct vehicle: the script sets the guard factor to the minimum 0.25 in hover. The vehicle must keep a sufficient margin, because a sudden increase of vibration can also operate the guard.

| Vehicle | Peak rate, 20 dB more gain (deg/s) | Rate at the end (deg/s) | Lowest margin after a cut to 0.25, correct vehicle | The same, cut to 0.4 | The same, guard of the first edition (0.4) |
|---|---|---|---|---|---|
| quad5 | 399 | 1.2 | 48.5 deg / 25.8 dB | 54.6 deg / 14.5 dB | 20.2 deg / 5.0 dB |
| quad10 | 128 | 0.6 | 38.2 deg / 8.8 dB | 46.1 deg / 10.3 dB | 13.3 deg / 3.0 dB |
| hexa15 | 73 | 0.2 | 35.0 deg / 8.7 dB | 43.1 deg / 9.3 dB | 13.1 deg / 2.7 dB |
| x8_coax | 114 | 0.5 | 36.6 deg / no crossing | 46.2 deg / no crossing | 19.6 deg / 4.0 dB |
| deadcat7 | 192 | 0.7 | 40.4 deg / 10.1 dB | 48.5 deg / 12.1 dB | 13.1 deg / 3.2 dB |

The first two columns are from the guard now (minimum factor 0.25). With the minimum factor 0.4, they were 73 to 399 deg/s and 0.2 to 1.8 deg/s.

The guard of the first edition multiplied rate P, I and D by one factor. The guard now also cuts angle P, and cuts rate I by the square of the factor.
A vehicle with a low factor on the ground must not take off. The table shows the largest tilt at takeoff with the full payload. The factor is set when the vehicle arms.

| Vehicle | Factor 1 | Factor 0.4 | Factor 0.3 | Factor 0.25 |
|---|---|---|---|---|
| quad5 | 4 deg | 18 deg | 29 deg | 39 deg |
| quad10 | 3 deg | 14 deg | 22 deg | 28 deg |
| deadcat7 | 10 deg | 48 deg | tipped over | tipped over |

hexa15 and x8_coax (payload at the centre of gravity) took off level with 0.25. The four examples that took off with 0.25 then hovered, did the stick movements and dropped the payload.
The script sets the factor to 1 when the vehicle is disarmed.

## 5. Baselines

The same test flight with four parameter sets, in the plant that agrees with the specification.

- ArduMorph: scheduled gains with the Lua adapter.
- Fixed: the ArduMorph middle-mass set, adapter off (Baseline 3 of the plan).
- Prop-size rules: ArduCopter default gains with the Methodic Configurator rules (Baseline 1).
- Quicktune: the prop-size rules, then the firmware `VTOL-quicktune.lua` applet at maximum mass (Baseline 2).

| Vehicle | Set | Lowest phase margin (deg) | Lowest gain margin (dB) | Rate error in doublets (% of RMS target), max / min mass | Drop settle time (s) |
|---|---|---|---|---|---|
| quad10 | ArduMorph | 52.0 | 10.6 | 42 / 42 | 0.55 |
| quad10 | Fixed | 51.8 | 9.3 | 49 / 36 | 0.84 |
| quad10 | Prop-size rules | 32.1 | 18.6 | 48 / 38 | 2.37 |
| quad10 | Quicktune | 8.7 | 1.4 | 12 / 10 | 1.06 |
| hexa15 | ArduMorph | 50.3 | 10.3 | 61 / 54 | 0.00 |
| hexa15 | Fixed | 49.7 | 9.6 | 65 / 51 | 0.00 |
| hexa15 | Prop-size rules | 18.0 | 13.3 | 102 / 93 | 0.00 |
| hexa15 | Quicktune | 8.2 | 1.6 | 17 / 13 | 0.00 |
| deadcat7 | ArduMorph | 56.0 | 10.9 | 31 / 29 | 1.14 |
| deadcat7 | Fixed | 55.3 | 9.6 | 35 / 28 | 0.90 |
| deadcat7 | Prop-size rules | 29.7 | 7.4 | 17 / 13 | 2.72 |
| deadcat7 | Quicktune | 8.8 | 1.4 | 9 / 9 | 1.79 |

hexa15, Prop-size rules: no measured yaw margin (the loop crossover is below the chirp band, 0.3 Hz).

This plant has no gyro noise and no arm bending mode. Quicktune raises the gains until the output oscillates, so in this plant it goes to high gains.
The tunes of the next table are thus a better comparison.

### Baselines in the plant with noise and specification errors

The five examples flew in two random plants each (section 3): ten cases for each parameter set.
The in-flight tuners of the firmware tune in the plant of the test. They tune at maximum mass or at minimum mass.
AutoTune starts from the Quicktune gains.

| Set | Complete tests | Both limits met | Lowest phase margin, worst / median case (deg) | Lowest gain margin, worst / median case (dB) | Rate error in doublets, median (%) | Disturbance-rejection bandwidth (ArduMorph = 1) | Settling time after payload drop (s) |
|---|---|---|---|---|---|---|---|
| ArduMorph | 10 | 9 | 40.5 / 55.9 | 8.2 / 10.1 | 41 | 1.0 | 0.6 |
| Fixed | 10 | 8 | 39.8 / 53.3 | 7.7 / 9.4 | 41 | 1.0 | 0.6 |
| Prop-size rules | 10 | 0 | 9.7 / 22.2 | 1.9 / 9.2 | 57 | 1.2 | 1.1 |
| Quicktune, maximum mass | 10 | 0 | 10.1 / 21.7 | 1.6 / 8.3 | 38 | 1.9 | 1.5 |
| Quicktune, minimum mass | 10 | 0 | 9.0 / 23.4 | 1.6 / 7.2 | 38 | 1.8 | 1.4 |
| AutoTune, maximum mass | 7 | 0 | 18.9 / 26.2 | 6.1 / 7.6 | 33 | 2.0 | 1.9 |
| AutoTune, minimum mass | 8 | 0 | 21.5 / 25.7 | 8.1 / 10.4 | 43 | 1.6 | 1.6 |

- The ArduMorph case below the limit is hexa15, with 40.5 deg.
- The firmware tuners do not have a phase margin as their target. Their rate error is similar to ArduMorph or better. Their disturbance-rejection bandwidth is 1.6 to 2.0 times larger.
- AutoTune stopped in 5 of 20 runs, all with hexa15 or x8_coax. In four runs the vehicle reaches the lean limit of the test before its rate response is complete ("Twitch Size Determination Failed"). In one run it did not level.
- One x8_coax case of the Fixed set flew from 40 m. From 10 m the vehicle sank to the ground in the chirps. The stored hover throttle of this set is too low for its true thrust.
- In some prop-size and in-flight-tuner cases, the yaw margin is not measured and does not count.

## 6. Surrogate model

Training: 4999 random vehicles inside the margin limits, 1 dropped. Held-out error: median 0.077, 95th percentile 0.443 (log units).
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
| 300 iterations (the default): cost from the analytic start over cost from the surrogate | 1.07 / 1.48 |
| 300 iterations: vehicles inside all margin limits, from the surrogate / from the analytic start | 100% / 100% |

`predict` always refines the surrogate output and then checks the margins.

## 7. Propulsion model

The three constants of the propulsion model are a fit to 182 published static tests (86 motors, propellers from 3.6 inch to 34 inch).
Median thrust error at full throttle: 10%. 90th percentile: 25%. Median speed error: 4%.
Propellers of 6 inch and less read approximately 25% high. `prop.thrust_max_n` in the spec removes this error.

## 8. Vehicles with a wing

Firmware: ArduPlane 4.7.3 SITL as a QuadPlane tailsitter. Refer to [wing.md](wing.md).
The SITL plant and the tuner use the same aerodynamic model (`aero.py`).
These results test the control calculation and the firmware integration. They do not test the aerodynamic model.

100 random vehicles from the winged sampler. Propellers from 2.0 inch to 48.5 inch, mass from 0.05 kg to 60.6 kg, 4, 6 or 8 motors.
Wing at 30 to 70 deg to the rotor plane, span from 0.26 m to 5.3 m, cruise airspeed from 9.6 m/s to 29.8 m/s.
The sampler made 361 vehicles and rejected 261 before the tuner.
Reasons: no level flight at a schedule airspeed (154), hover throttle out of range (55), motor thrust demand out of range in level flight (50), not sufficient thrust (2).

Each vehicle: `predict`, then the winged test flight in QHOVER with the Lua adapter.
The flight has five points. At maximum mass: hover and the schedule point above the stall. Then the payload drops in hover.
At minimum mass: hover, the point above the stall and the cruise point.
Each point has a chirp on each axis. A point is reached if the tilt is within 1.5 deg of the trim tilt.
The pitch chirp at the point above the stall has a target peak rate of 5 deg/s. All other chirps in forward flight have 20 deg/s.

| Stage | Vehicles |
|---|---|
| Random vehicles | 100 |
| `predict` stopped: no level flight at a schedule airspeed | 1 |
| `predict` refused: a margin limit not met | 65 |
| `predict` accepted | 34 |
| Flew the full test | 34 |
| All points reached, all margins >= 45 deg and >= 6 dB | 31 |
| The same without the point above the stall | 33 |

34 of the 65 refusals include the parameter set that the script uses between the two schedule points at the stall.

| Wing angle (deg) | Vehicles | Accepted | All limits met in flight |
|---|---|---|---|
| 30 to 40 | 43 | 6 | 5 |
| 40 to 50 | 25 | 12 | 11 |
| 50 to 60 | 16 | 10 | 10 |
| 60 to 70 | 16 | 6 | 5 |

Measured margins of the 34 flights (504 chirps), and the model value minus the measured value.
A negative difference: the flight has more margin than the model.

| Point | Chirps | Lowest phase margin (deg) | Phase difference, mean / largest (deg) | Lowest gain margin (dB) | Gain difference, mean / highest (dB) |
|---|---|---|---|---|---|
| Hover | 204 | 54.5 | -3.2 / 9.1 | 11.0 | -2.3 / +2.3 |
| Above the stall | 198 | 43.5 | -3.5 / 22.1 | 8.9 | -2.5 / +5.7 |
| Cruise | 102 | 37.0 | -3.9 / 15.5 | 10.9 | -2.6 / 0.0 |

The largest phase difference (22.1 deg) is a yaw loop with a measured margin of 76.7 deg.
One vehicle has no stall in its schedule. Its middle schedule point is in the row "Above the stall".

The three vehicles that did not meet all limits:

| Vehicle | Wing angle (deg) | Result |
|---|---|---|
| 6.8 inch deadcat | 60 | Pitch phase margin 43.5 deg above the stall and 37.0 deg at cruise. Model: 51.2 deg and 52.5 deg |
| 2.5 inch deadcat | 49 | Point above the stall not reached at maximum mass: tilt 38.2 deg, trim 36.7 deg |
| 11.5 inch quad | 39 | Point above the stall not reached at minimum mass: tilt 24.4 deg, trim 26.1 deg |

- The 6.8 inch deadcat flew two more times. Its pitch phase margin at cruise was 36.1 deg and 36.3 deg. Above the stall at minimum mass it was 44.6 deg and 44.3 deg. The low margins are thus not a measurement error.
  Its cruise chirp had a peak pitch rate of 33 deg/s. The other 33 cruise pitch chirps had 17 to 23 deg/s, and their largest difference to that side is 3.8 deg.
  The cause is not known: chirp size or a model error.
- At the point above the stall, the pitch chirp is small (5 deg/s). Below approximately 0.6 Hz the motion of the vehicle hides it, and the gain margin there is not measured.
- No vehicle lost control. Largest climb after the payload drop: 0.31 m.
- Peak body rate during the move through the stall: below 50 deg/s for 31 vehicles, and 89, 98 and 126 deg/s for three.
- 6 of the 34 accepted vehicles have an airspeed limit for a flight with no airspeed estimate (4.0 m/s to 10.5 m/s).
- 4 of the 34 have a bank rate below 5 deg/s: the motors have little roll authority in forward flight.
- 8 flights ran at a low computer load and 26 at a high load. The hover phase difference was the same in the two groups (first edition: -3.4 deg and -3.3 deg).

### Tandem: two wings

Example `examples/tandem.toml`: the 10 inch quad of `wing45` with a front and a rear wing, each 0.14 m^2, both at 45 deg, 0.25 m apart along the chord. Refer to [wing.md](wing.md#two-or-more-wings).
The tuner and the SITL plant use the same downwash model. Thus these flights test the control calculation with two wings, not the downwash model.

`predict` met all limits. The schedule is hover, 6.0, 8.5, 9.0, 12.0 and 18.0 m/s at minimum mass. The stall is between 8.5 and 9.0 m/s.
The test flight of this section (`ardumorph sitl examples/tandem.toml`) reached all points. Measured margins:

| Mass | Airspeed (m/s) | Phase margin roll, pitch, yaw (deg) | Gain margin roll, pitch, yaw (dB) | Model phase margin roll, pitch, yaw (deg) |
|---|---|---|---|---|
| maximum | hover | 55.5, 55.6, 55.3 | 11.2, 12.0, none in band | 54.7, 55.1, 55.7 |
| maximum | 10.2 (above the stall) | 51.7, 59.1, 55.3 | 14.9, 24.2, 17.4 | 50.2, 50.2, 54.8 |
| minimum | hover | 55.2, 55.8, 55.6 | 11.0, 12.1, none in band | 54.2, 54.7, 55.1 |
| minimum | 8.9 (above the stall) | 48.9, 56.0, 48.9 | 16.5, 22.3, none in band | 51.9, 50.3, 49.3 |
| minimum | 18.0 (cruise) | 56.7, 54.3, 55.8 | 21.4, 20.1, 15.9 | 53.2, 52.0, 54.0 |

- All margins meet the limits of 45 deg and 6 dB. Four more flights on a different computer gave the same phase margins within 0.5 deg.
- Payload drop in hover: climb 0.12 m.
- Transition QHOVER to FBWB: the firmware completed it ("Transition FW done"). Airspeed at the end 17.8 m/s, largest altitude loss 4.9 m.
  Transition FBWB to QHOVER: completed ("Transition VTOL done"), altitude loss 0.02 m.
- No loss of control.

**Wings 0.36 m apart.** The first version of the example had this distance. Its roll and yaw phase margins above the stall at minimum mass were 38.0 deg and 33.8 deg, below the limit. Two more flights gave 38.5 deg and 34.2 deg.

- The probable cause is the low thrust of the rear motors. At 9.0 m/s and minimum mass, each rear motor had a thrust demand of 0.04, and each front motor 0.27.
  With the wings 0.25 m apart, the rear motors have 0.07.
- Near this point, a small decrease of the airspeed lowers the model margins much. At 8.8 m/s with the gains of 9.0 m/s, the model gives 27 deg in roll and 23 deg in yaw. With the wings 0.25 m apart, it gives 46 deg and 40 deg.

Between 8.5 and 9.0 m/s, the vehicle goes through the stall. Only the cross-case limits apply there.

## 9. Wing model against wind tunnel data

The wing model (`aero.py`) has an attached flow with the Helmbold lift slope and a stall at 15 deg.
After the stall, it is a flat plate of infinite span. All forces act at 25% of the chord.
This section compares the model with three published measurements. To print the model values: `local/dev/aero_data.py`.

The accepted vehicles of section 8 have an aspect ratio from 4.0 to 7.9.
Their chord Reynolds number is from 28 000 to 510 000 (median: 106 000 at the point above the stall, 164 000 at cruise).
The specification does not give the wing section. Thus the data gives a range for each quantity, not one value.

| | Source | Test article | Conditions |
|---|---|---|---|
| A | Sheldahl and Klimas, Sandia report SAND80-2114, 1981 | NACA 0012 section between tunnel walls (infinite span) | Reynolds number 360 000 to 700 000, 0 to 180 deg |
| B | Ananda, Sukumar and Selig, Aerospace Science and Technology 42 (2015) 392-406 | Flat-plate wings, aspect ratio 2 to 5 | Reynolds number 60 000 to 160 000, -15 to 30 deg |
| C | Ortiz, Rival and Wood, Energies 8 (2015) 2438-2453 | Flat plates, aspect ratio 0.4 to 9 | Reynolds number 64 000 to 210 000, 25 to 90 deg |

Most data values are readings from a figure, with an accuracy of approximately 0.03. The model values are for an aspect ratio of 4, 6 and 8.

| Quantity | Model | Measured |
|---|---|---|
| Lift slope, attached flow | Helmbold: 0.068, 0.079, 0.086 per deg | B: the rectangular wings of aspect ratio 4 and 5 agree with the Helmbold equation |
| Maximum lift coefficient | 0.82, 0.94, 1.01 at 13 deg | A: 0.93 to 1.0 at 11 to 12 deg (Fig. 4). B: 0.55 to 0.70 at approximately 10 deg |
| Lift coefficient after the stall | Decreases to 0.63 to 0.65 at 18 to 19 deg | A: decreases to 0.70 at 15 to 16 deg (Fig. 4). B: no decrease, almost constant to 30 deg (Fig. 7 to 9) |
| Lift coefficient at 45 deg | 1.00 | A: 1.08 (Fig. 10). C: approximately 0.65 for aspect ratios 3.6 to 9 (Fig. 4a) |
| Normal force coefficient at 35, 45, 60 deg | 1.16, 1.44, 1.76 | C: 0.83, 0.95, 1.02 for aspect ratio 3.6 (Fig. 4c) |
| Normal force coefficient at 90 deg | 2.03 | C: 1.17, 1.16, 1.18 for aspect ratios 3.6, 6, 9 (Table 2). A: 1.8 (Fig. 19) |
| Centre of pressure after the stall | 25% of the chord | C: 40% to 55% from 25 to 70 deg (Fig. 9b). A and B: a quarter-chord moment coefficient of approximately -0.07, which is approximately 35% |

- **Attached flow.** The lift slope agrees with the data.
- **Stall.** The model has the stall of the NACA 0012 section: the same decrease of the lift, 2 to 3 deg later.
  A flat-plate wing at a low Reynolds number stalls near 10 deg with 30% less lift and has no decrease of the lift.
  For such a wing, the stall airspeed is approximately 20% higher than the model value.
  The lift does not decrease in the unstable band of the model (refer to [wing.md](wing.md)).
- **Separated flow.** The model has the forces of a plate of infinite span. For a wing with an aspect ratio of 4 to 9, the model force is 40% too high at 35 deg and 70% too high at 90 deg.
  The force acts 10% to 30% of the chord behind the model position.
- No source has a wing with an airfoil section, an aspect ratio of 4 to 8 and angles through the stall. The stall of such a wing is between the two cases.

Section 10 shows the effect of these differences on the flight.

## 10. Flights with a wrong wing

In section 8 the SITL plant has the wing model of the tuner. In these flights the plant has a different wing.
The parameters and the script are from `predict` with the nominal wing model. Tools: `local/dev/wing_wrong.py`, `local/dev/wrong_tables.py`.

Four airframes of section 8 flew. Each is the airframe with the lowest design phase margin in its wing-angle group, of the airframes that met all limits.
Their wings are at 36, 45, 59 and 68 deg. Their aspect ratios are 6.8, 4.5, 5.2 and 5.1.

| Case | Wing of the plant | Source of the size (section 9) |
|---|---|---|
| Nominal, two flights | The wing of the tuner | The difference between two equal flights |
| Stall at 10 deg | Stall angle 10 deg, not 15 deg | B: flat-plate wings |
| Stall at 18 deg | Stall angle 18 deg | An error of the opposite sign |
| Lift slope 0.8, 1.2 | Lift slope of the attached flow multiplied by 0.8 or 1.2 | Larger than the difference in the data |
| No decrease of the lift | The lift coefficient stays at 0.9 after the stall, to 45 deg | B |
| Plate force 1.2 | Normal force coefficient of 1.2 at 90 deg, not 2.0 | C |
| Centre of pressure 40% | The force of the separated flow acts at 40% of the chord | C |
| Flat plate | Stall at 10 deg, lift stays at 0.68, plate force 1.2, centre of pressure 40% | B and C together |

Each flight is the test flight of section 8 with two more points at minimum mass. These points have a stalled wing: the first schedule point after hover (the slow point) and the point just below the stall.
The flight holds the trim tilt of each point. Thus the airspeed changes when the lift of the wing changes.

- 40 flights. No loss of control. All points reached and all axes measured.
- **Repeat difference.** The second nominal flight gave the same roll and pitch margins within 0.4 deg and 0.8 dB in hover and at cruise.
  At the other points the difference was 2 deg or less for 30 of 32 chirps. The largest was 4.1 deg and 0.5 dB.
  The yaw gain margin does not repeat (some flights have no crossing in the band), and this section does not use it.
  A loss in this section is a decrease of more than 8 deg or 4 dB against the nominal flight, in roll or pitch.
- **Hover, cruise and the slow point with a stalled wing: no loss in any case.** The largest change was 0.4 deg in hover, 3.6 deg at cruise and 6.5 deg at the slow point.
  These points are more than 5 deg of angle of attack from the stall of the plant.

**Point above the stall** (both masses). Lowest roll or pitch phase margin (deg) / gain margin (dB). In brackets: angle of attack minus the stall angle of the plant (deg).

| Case | Wing at 36 deg | Wing at 45 deg | Wing at 59 deg | Wing at 68 deg |
|---|---|---|---|---|
| Nominal | 57 / 13.6 (-2.3) | 55 / 14.2 (-2.0) | 54 / 10.3 (-4.0) | 57 / 15.0 (-4.9) |
| Nominal, second flight | 57 / 14.0 | 56 / 14.5 | 54 / 10.5 | 57 / 15.2 |
| Stall at 10 deg | **19 / 6.8** (+2.7) | 46 / 13.1 (+3.0) | **34 / 7.1** (+1.0) | **35 / 5.7** (+0.1) |
| Flat plate | **32 / 12.5** (+2.7) | 50 / 13.9 (+3.0) | **42 / 13.8** (+1.0) | 48 / 13.3 (+0.1) |
| Stall at 18 deg | 62 / 13.1 (-5.3) | 56 / 14.5 (-5.0) | 57 / 10.6 (-7.0) | 57 / 15.5 (-7.9) |
| Lift slope 0.8 | 48 / 13.8 | 53 / 14.0 | 56 / 14.5 | 55 / 15.1 |
| Lift slope 1.2 | 61 / 15.3 | 54 / 14.4 | 57 / 15.5 | 53 / 12.0 |
| No decrease of the lift | 57 / 14.3 | 54 / 14.2 | 57 / 10.0 | 57 / 15.2 |
| Plate force 1.2 | 55 / 13.3 | 55 / 14.1 | 54 / 10.2 | 56 / 14.9 |
| Centre of pressure 40% | 56 / 14.0 | 57 / 14.4 | 55 / 11.6 | 58 / 14.9 |

**Point just below the stall** (minimum mass, stalled wing in the nominal model). `predict` does not use this point as a test point of section 8.

| Case | Wing at 36 deg | Wing at 45 deg | Wing at 59 deg | Wing at 68 deg |
|---|---|---|---|---|
| Nominal | 52 / 7.3 (+2.4) | 57 / 13.8 (+3.6) | 53 / 13.5 (+3.8) | 53 / 12.1 (+2.9) |
| Nominal, second flight | 48 / 7.7 | 57 / 13.7 | 54 / 13.5 | 53 / 12.5 |
| Stall at 10 deg | 62 / 13.5 (+7.4) | 57 / 13.7 (+8.6) | 57 / 13.3 (+8.8) | 56 / 15.0 (+8.1) |
| Flat plate | 63 / 14.1 (+7.4) | 57 / 13.8 (+8.6) | 53 / 13.9 (+8.9) | 58 / 14.7 (+8.0) |
| Stall at 18 deg | **16 / 3.1** (-1.1) | 45 / 7.7 (+0.6) | **21 / 3.8** (0.0) | **28 / 4.1** (-1.0) |
| Lift slope 0.8 | 55 / 10.4 | 57 / 13.8 | 55 / 13.4 | 53 / 14.2 |
| Lift slope 1.2 | **49 / 5.6** | 56 / 13.6 | 53 / 13.6 | 53 / 10.9 |
| No decrease of the lift | 61 / 15.1 | 56 / 14.0 | 56 / 11.3 | 54 / 10.4 |
| Plate force 1.2 | **21 / 2.5** | 55 / 13.6 | 47 / 13.3 | 47 / 8.6 |
| Centre of pressure 40% | 52 / 7.3 | 57 / 13.7 | 53 / 13.4 | 53 / 12.6 |

Bold: below 45 deg or 6 dB.

- **The stall angle.** Three cases move the stall of the plant by -5 deg or +3 deg. This puts the stall within 3.2 deg of 20 points. 18 of these points had a loss, and 12 were below the limits.
  A point near the stall does not always lose margin. The nominal plant also has points 2 to 4 deg from its stall, and the tuner knows that stall.
  The lowest values were 16 deg and 3.1 dB, in roll. The airframe with the wing at 45 deg stayed above 45 deg and 6 dB in all cases.
  The values depend on the chirp size. The roll chirp with 16 deg had a peak rate of 65 deg/s (nominal flight: 28 deg/s). A loop with less margin moves more for the same chirp, and a larger motion goes farther into the stall.
  In the same three cases, the 40 points more than 4 deg from the stall of the plant had no loss.
- The model stall is at 15 deg and the point above the stall is 2 to 5 deg below it. A real stall 5 deg earlier puts this point in the stall. A real stall 3 deg later puts the point below the stall in it.
  These flights do not give the largest stall error that has no loss: the two errors were -5 deg and +3 deg.
- **No decrease of the lift.** The flat-plate wing stalls at 10 deg and keeps its lift. The loss is less than with the stall at 10 deg only (32, 50, 42 and 48 deg against 19, 46, 34 and 35 deg). But it is not zero.
- **Lift slope.** An error of 20% gave no loss at hover or cruise. At the point above the stall, the wing at 36 deg with slope 0.8 had 9 deg less roll phase margin (48 deg).
  The wing at 59 deg with slope 1.2 and maximum mass flew this point with one motor at its minimum output for the full chirp (from the log). Its roll and pitch margins had no loss. Its yaw phase margin was 39 deg.
  The trim model gives a thrust demand of 0.012 on this motor with the nominal wing. `predict` accepts a level flight with 1% of thrust on one motor.
- **Force of the separated flow.** A plate force of 1.2 changed the airspeed of the slow point by 9% to 17% and changed no margin there.
  At the point just below the stall, two airframes had a loss (21 deg / 2.5 dB and 47 deg / 8.6 dB).
  The cause: the lift decreases more at the stall when the plate force is lower.
- **Centre of pressure.** No effect. The change of the wing moment is the normal force multiplied by 15% of the chord. This is 1% to 5% of the range of the pitch command.
- **Airspeed.** With the stall at 10 deg, the airspeed at the point above the stall was 13% to 20% higher at the same tilt. The script uses the airspeed estimate, thus it used the gains for the flown airspeed.
- **Change of airspeed through the stall.** The peak body rate was 6 to 28 deg/s in 38 flights. For the wing at 36 deg it was 80 deg/s with a lift slope of 1.2 and 142 deg/s with a plate force of 1.2. The vehicle reached the next point.
- **The linear model gives most of these losses.** 29 roll and pitch chirps had a loss in flight. The coupled model with the wing of the plant has a value for 26 of them. For the other 3, it has no trim that agrees with the flight.
  It gives a loss at 24 of the 26, and at 2 chirps that had none. It does not give the lowest value of the test: 41 deg against 16 deg in flight.
  A tuner with wrong wings as robust cases has no test.

Result:

- Section 8 has results in hover, at cruise and with a fully stalled wing.
  These results do not depend on the parts of the wing model that the data of section 9 does not confirm.
- The result at the point above the stall depends on the stall angle of the real wing. The specification does not give this angle.
  The unsafe band of airspeed is at the stall of the real wing, and it can include a schedule point.
- A margin below the limits in a steady flight was not a loss of control in these flights. The chirps are small and the flight does not stay in the stall band between points.

Limits of this test:

- Each wrong wing has the structure of the model: strips and forces from the local angle of attack.
  It has no delay of the stall, no hysteresis and no rotor airflow on the wing.
- One change in each case, but for the flat plate. Four airframes. QHOVER only.
- Three flights of the airframe with the wing at 59 deg stopped in the first run.
  Before the payload drop, the test waited for a ground speed below 1.5 m/s. The vehicle stayed at 1.5 to 1.6 m/s.
  QHOVER does not hold the position, and the speed in hover was 0.6 to 1.6 m/s in the flights of this airframe. The limit in `validate.py` is now 2.5 m/s. The three flights flew again.

## 11. Not validated

- Real flights (Phase 5).
- The aerodynamic model of the wing on a real airframe. Sections 9 and 10 compare its parts with wind tunnel data and with other wings in SITL.
- The decrease of the rotor thrust with the axial airspeed (`ZERO_THRUST_ADVANCE` in `aero.py`). No comparison with data.
- Gyro noise, vibration and frame bending modes of a real vehicle. Section 3 has flights with assumed values.
- Lua script processor load on a flight controller.
- ESC telemetry notch mode. The SITL JSON interface has no ESC telemetry, so SITL uses the throttle notch mode.

## 12. ArduCopter and ArduPlane 4.7.3 SITL checks on the current tuner

### Multirotor margins and replica agreement

Standard SITL test flights (`validate.run`, both masses, payload drop, SYSID chirps) on ArduCopter 4.7.3 SITL:

| Vehicle | Lowest phase margin (deg) | Lowest gain margin (dB) | Replica gain / phase / step diff | Drop climb (m) |
|---|---|---|---|---|
| quad10 | 51.9 | 10.5 | 0.13 dB / 1.6 deg / 1.7% | 0.30 |
| x8_coax | 63.2 | 11.7 | 0.14 dB / 0.6 deg / 0.4% | 0.24 |
| tquad | 67.6 | 12.4 | 0.13 dB / 1.6 deg / 2.8% | 0.24 |

All three vehicles pass the 45 deg phase margin and 6 dB gain margin limits on every axis at both masses.

### Tailsitter transitions: ArduMorph parameters vs ArduPlane defaults

QHOVER to FBWB and FBWB to QHOVER transitions in ArduPlane 4.7.3 SITL (`validate.fly_transitions`), comparing ArduPlane default transition parameters against the ArduMorph transition set (`Q_ASSIST_SPEED`, `Q_TRANSITION_MS`, `Q_TRANS_DECEL`, `Q_P_POSZ_P`, `Q_P_VELZ_P`, `PTCH_TRIM_DEG`, `Q_TAILSIT_RAT_FW`, `Q_TAILSIT_RAT_VT`):

| Vehicle | Direction | ArduPlane defaults: loss / climb (m) | ArduMorph: loss / climb (m) | Firmware completion |
|---|---|---|---|---|
| wing45 | QHOVER to FBWB | 4.78 / 1.79 | 4.06 / 2.40 | Transition FW done |
| wing45 | FBWB to QHOVER | 0.01 / 8.13 | 0.01 / 6.30 | Transition VTOL done |
| tandem | QHOVER to FBWB | 4.86 / 1.91 | 4.29 / 1.30 | Transition FW done |
| tandem | FBWB to QHOVER | 0.01 / 9.85 (timeout) | 0.02 / 10.45 | Transition VTOL done |
