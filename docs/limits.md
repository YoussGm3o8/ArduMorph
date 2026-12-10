# Limits

## Validation

- All results come from ArduPilot 4.7.3 SITL with the ArduMorph physics model. No real vehicle has flown an ArduMorph tune yet.
- The recovery after a 50% payload drop takes 0.41 s (median). The target of 0.2 s is not met. Refer to [Measured results](results.md).

## Firmware

- ArduCopter 4.7 and ArduPlane 4.7 parameter names only.
- 400 Hz main loop only (`FSTRATE_ENABLE` = 0). Fast rate loops are planned.

## Frames

- Standard frames in the `[frame]` section: quad plus and X, hexa plus and X, octa plus and X, octa-quad X.
- Quad X with the Betaflight motor order is also a standard frame.
- Other layouts use the Lua script as the motor mixer (`FRAME_CLASS` 17).

## Vehicles with a wing

- Simulation only. Motors only: no control surfaces.
- Two or more wings: the downwash of a front wing on a rear wing is an approximation. Refer to [Two or more wings](wing.md#two-or-more-wings).
- No first-flight tune and no calibration from a flight log.

Refer to [Vehicles with a wing](wing.md).

## Takeoff with payload

At lift-off, the firmware starts the rate integrators at zero. Until they hold the moment of an off-centre payload, the vehicle tilts.

- The Lua adapter starts each flight with the maximum-mass gains to keep this tilt small.
- A final tune with a bandwidth factor below 1 flies roll and pitch at the full bandwidth until 2 s after lift-off.
- In SITL, the largest tilt at a takeoff with payload was 19.5 deg (first-flight tune). The vehicle was level again in less than 1 s.
- Put the payload near the centre of gravity.

Without payload, the first seconds of each flight also use the maximum-mass gains (3 s to 10 s in SITL).
At the minimum mass, these gains meet only the cross-case limits of 25 deg and 3 dB.

On ArduPlane, the script counts lift-off only at 1 m above home. Thus a vehicle with a wing also takes off with the maximum-mass gains.

## Oscillation guard

- After a guard message, land and disarm. The gain factor goes back to 1 only when you disarm.
- With the minimum factor of 0.25, some vehicles tip over if they take off again with the full payload.
- Very strong rotor vibration (6 deg/s RMS or more in the gyro signal) can cause a guard event on a correct vehicle. Set `AMRF_OSC` above the hover slew rate for such a vehicle. Refer to [Flight test](flight-test.md).

## Specification and measurement

- Without `prop.thrust_max_n`, the median thrust error is 10% (182 published static tests). Propellers of 6 inch and less read approximately 25% high. Give the measured thrust when you have it.
- `ardumorph analyze` reads one SYSID chirp for each axis in a log. The loop crossover must be in the chirp band.

## Apps

- The browser app does not tune vehicles with a wing and does not train the model.
- The browser app needs an internet connection to load Python (Pyodide) at the first start.
- The browser app has no **Stop** button. To stop a tune, reload the page.
