# Vehicles with a wing

ArduMorph can tune a multirotor that has a fixed wing and no control surfaces.
The motors control the attitude in hover and in forward flight.
Examples: a tailsitter, and a vehicle with the wing at 45 deg to the rotor plane that cruises tilted forward.

This function is new. All results are from simulation. Read [Status and limits](#status-and-limits) before you use it.

## Firmware

The firmware is ArduPlane 4.7 as a QuadPlane tailsitter, not ArduCopter.
`ardumorph predict` writes the ArduPlane parameter names (`Q_A_...`, `Q_M_...`, `Q_P_...`, `Q_FRAME_...`) and these setup parameters:

| Parameter | Value | Function |
|---|---|---|
| `Q_ENABLE` | 1 | Enables the QuadPlane code. |
| `Q_TAILSIT_ENABLE` | 2 | The motors control the attitude in all flight modes. |
| `Q_TAILSIT_MOTMX` | all motors | All motors stay active in fixed-wing modes. |
| `Q_TRIM_PITCH` | `incidence_deg` - 90 | Tells the firmware the angle between the hover attitude and the fixed-wing attitude. |
| `Q_TAILSIT_ANGLE`, `Q_TAILSIT_ANG_VT` | 0.7 x `incidence_deg`, maximum 45 | Tilt that completes a transition. |
| `Q_A_ANGLE_MAX` | cruise tilt | Largest forward tilt in Q modes. |
| `Q_OPTIONS` | 16384 | The tilt limit in Q modes is `Q_A_ANGLE_MAX` only. |
| `SCHED_LOOP_RATE` | 400 | The tune is for a 400 Hz loop. |

`Q_TRIM_PITCH` has a documented range of -10 to 10 deg.
A wing at 45 deg needs -45. The firmware accepts this value: hover, forward flight in QHOVER, FBWA and the two transitions fly in SITL.
The value is outside the range that the ArduPilot developers support.

Mount the flight controller so that its level attitude is the cruise attitude: the wing chord is horizontal.

ArduMorph does not write the fixed-wing parameters. Set these parameters for your vehicle:

| Parameter | Value |
|---|---|
| `AIRSPEED_MIN` | Above the stall airspeed at maximum mass. `report.md` shows the two schedule points near the stall. |
| `AIRSPEED_CRUISE`, `AIRSPEED_MAX` | Not more than the highest schedule airspeed. |
| `PTCH_LIM_MAX_DEG`, `PTCH_LIM_MIN_DEG` | Pitch limits of the fixed-wing modes. |
| `RLL2SRV_TCONST`, `PTCH2SRV_TCONST` | Time constants of the fixed-wing attitude loops. The SITL tests use the default, 0.25 s. |

## Specification

Add a `[wing]` section to the specification. Refer to [spec.md](spec.md).
The other sections describe the vehicle in its hover attitude, as for a multirotor.

## Method

1. **Aerodynamic model** (`aero.py`). The wing is a row of strips. Each strip has lift and drag for an angle of attack from -180 to 180 deg: attached flow below the stall, a flat plate above it. An airflow along the rotor axis decreases the rotor thrust.
2. **Trim** (`flight.py`). For each airspeed, ArduMorph calculates the tilt, the throttle and the motor commands of level flight. If the motors cannot hold level flight, `predict` stops with an error.
3. **Linear model.** At each trim, ArduMorph calculates how the body rates change with the motor commands, the rates, the velocity and the attitude.
   The tuner uses this model with a fixed throttle. The checks add the altitude hold of the firmware (QHOVER, QLOITER): the throttle then acts against a climb or sink motion.
4. **Coupled loops** (`coupled.py`). The wing connects the roll and yaw loops. ArduMorph tunes the three loops of a flight condition together. A stability margin is for one loop with the two other loops closed: this is the quantity that a SYSID chirp on one axis measures.
5. **Schedule.** The tuner makes one parameter set for each of six airspeeds from hover to cruise, at minimum and at maximum mass. Two of the airspeeds are near the wing stall, one on each side: the trim changes much there.
6. **Lua adapter.** The script interpolates the parameters on airspeed and on mass. A heavier vehicle is at the same schedule point at a higher airspeed (factor: square root of the mass ratio), because the wing then has the same angle of attack.

`predict` checks the margins of each parameter set that can fly:

- the tuned sets, and the gentle end of the feel dial;
- the sets between two airspeeds and between the two masses.

`predict` also checks the hover set at each airspeed. The script uses the hover set if it has no airspeed estimate.
If the hover set does not meet its limits at a high airspeed, `predict` does not stop. `report.md` then gives an airspeed limit for a flight with no airspeed estimate, and the script sends this limit to the ground station.

The script estimates the mass only below 3 m/s. At a higher airspeed the wing carries a part of the weight, and the hover throttle does not show the mass.
Release a payload in hover. After a release at a higher airspeed, the script uses the old mass until the vehicle is in hover again, and `predict` does not check this condition.

`report.md` shows a bank rate for each airspeed: the largest steady roll rate about the wing chord that the motors can hold.

## Airspeed

The schedule uses the airspeed estimate of the firmware (`ahrs:airspeed_estimate()`).
Install an airspeed sensor that points along the wing chord.
The schedule points in `report.md` include the airspeed that such a sensor shows.

## Status and limits

Measured in ArduPlane 4.7.3 SITL with the ArduMorph physics model, example `wing45` at minimum mass:

- **Hover on ArduPlane.** `quad10` (no wing) flown as a QuadPlane tailsitter: the phase margins are within 0.8 deg of the ArduCopter flight with the same gains.
- **Flight envelope.** With the parameters and the script from `predict`: hover, forward flight in QHOVER, FBWA at 17 m/s with a banked turn, and the two transitions. Airspeed, tilt and throttle agree with the trim model.
- **Margins with the airspeed schedule.** Schedule points in QHOVER, SYSID mixer chirp on each axis, script active:

  | Mass | Airspeed (m/s) | Phase margin roll, pitch, yaw (deg) | Gain margin roll, pitch, yaw (dB) |
  |---|---|---|---|
  | minimum | 0 | 55.2, 56.7, 55.1 | 10.6, 11.0, none in band |
  | minimum | 6.1 | 57.0, 56.5, 55.7 | 16.9, 13.4, 17.9 |
  | minimum | 9.5 (above the stall) | 55.7, 45.1, 60.8 | 18.8, 16.5, 17.6 |
  | minimum | 11.9 | 59.0, 53.3, 54.3 | 21.5, 17.5, 15.9 |
  | minimum | 17.5 | 55.1, 56.5, 57.1 | 23.3, 16.9, 17.4 |
  | maximum | 0 | 55.4, 56.9, 55.4 | 10.5, 10.9, none in band |
  | maximum | 13.7 | 54.5, 50.6, 56.6 | 21.9, 15.9, 16.4 |

  The limit is 45 deg and 6 dB. The coupled model gives the measured phase margin within 6 deg, but for pitch at 9.5 m/s (model 53.1 deg).
- **Pitch near the stall depends on the chirp magnitude.** At 9.5 m/s, a chirp of 0.038 gives 44.5 deg, 0.019 gives 51.2 deg and 0.009 gives 53.5 deg. The model gives 53.4 deg.
  A large pitch motion moves the wing into the stall, and the loop then has less margin. A chirp of 0.117 at 12 m/s gives 44.3 deg; 0.063 gives 52.8 deg.
  For a pitch chirp in forward flight, use a magnitude that keeps the pitch rate below approximately 20 deg/s.
- **Mass schedule at airspeed.** At maximum mass the script holds a mass factor of 1.00 at 13.7 m/s and uses the schedule point for that mass.
- Not measured: the payload drop at airspeed, margins in fixed-wing modes.

### The wing stall

The aerodynamic model has a stall at an angle of attack of 15 deg. Between approximately 12 and 18 deg, more angle of attack gives less lift.
In this band the wing pushes the vehicle away from its attitude in pitch and in roll, and the loops have less margin.
Some airframes hold a steady attitude there with a low margin (refer to "A wrong wing" below). Others do not: refer to the refusals below.

- **Wing angle.** A wing at 45 deg or more to the rotor plane goes through the band in one step of airspeed: the trim changes from a stalled wing to an attached flow.
  A wing at 30 to 40 deg has airspeeds with a steady flight inside the band. `predict` refuses most of these airframes: it accepted 6 of 43 in the batch below.
- **Refusals flown in SITL.** Two airframes that `predict` refused flew with the refused parameters:

  | Airframe | Reason of the refusal | Flight |
  |---|---|---|
  | 20 inch quad, wing ahead of the centre of gravity | Unstable in pitch and altitude at airspeed | No control above 8 m/s: tilt changes of 20 deg, throttle from 0 to 1 |
  | 2.5 inch quad, wing at 38 deg | Roll unstable in the stall band | Roll rate above 400 deg/s in the band. Above it, a pitch gain margin of 2.3 dB |

- **Chirp size at the point above the stall.** One loop of one airframe (6 inch quad, wing at 70 deg, maximum mass) gave these phase margins: 16 deg at a peak pitch rate of 65 deg/s, 39 deg at 26 deg/s, 45 deg at 7 deg/s. The model gives 54 deg.
  A smaller chirp was not larger than the motion of the vehicle without a chirp. The model value has no confirmation at this point.
  The test flight uses a pitch chirp with a peak rate of 5 deg/s there.
- Do not hold an airspeed near the stall. `report.md` shows the two schedule points on the two sides of the stall.

### Random airframes

100 random winged airframes went through `predict`, and the accepted airframes flew in SITL. Refer to [results.md](results.md), section 8.

- `predict` accepted 34 and refused 65. One had no level flight at a schedule airspeed.
- All 34 flew the full test with no loss of control. 29 reached all points and met 45 deg and 6 dB at all points.
- 4 of the 5 others failed only at the point above the stall: two had a pitch gain margin of 4.2 dB and 5.7 dB there, and two did not reach the point.
  The model gave approximately 15 dB for the two gain margins.
- One airframe had a pitch phase margin of 37 deg at cruise. The model gave 52 deg.
- `predict` accepted 6 of 43 airframes with a wing at 30 to 40 deg, and 28 of 57 with a wing at 40 to 70 deg.

### A wrong wing

Four of these airframes flew in SITL with a wing in the plant that is not the wing of the tuner. Refer to [results.md](results.md), sections 9 and 10.

- Published wind tunnel data agrees with the lift slope of the model. It does not confirm the stall angle, the lift after the stall and the force of a stalled wing.
- Hover, cruise and flight with a fully stalled wing: no margin changed by more than 7 deg in any case.
- Stall angle: a point of steady flight less than 3 deg from the stall of the plant lost margin. The lowest values were 15 deg and 2.5 dB. They depend on the chirp size.
  With a stall at 10 deg in the plant, the schedule point above the stall is in the stall. Three of four airframes were below the limits there.
- No flight had a loss of control.

The specification does not give the stall angle of the wing. Thus the stall airspeed of a real airframe is not known before its first flight.

Put the wing behind the centre of gravity at all payloads. With the wing ahead of it, the airframe is unstable in pitch in forward flight, and `predict` refuses it.

Limits:

- No real flight. The aerodynamic model has no comparison with a real airframe.
- The stall angle of the model is 15 deg for all wings. A real stall 5 deg earlier or 3 deg later puts a schedule point in the stall band.
- `predict` does not refuse a level flight with a motor near zero thrust. One airframe had a thrust demand of 0.012 on one motor at the point above the stall. With 20% more lift slope in the plant, its pitch gain margin there was 2.4 dB. The thrust demand is a value of the trim model.
- At the point above the stall, the measured pitch gain margin was approximately 10 dB below the model value for 2 of 34 random airframes.
- The rotors do not blow on the wing in the model. A tailsitter with rotors ahead of the wing has this effect.
- A rotor in an airflow across its disc has no side force and no flapping moment in the model.
- The margins in fixed-wing modes (FBWA and others) have no measurement. In these modes the rate targets come from the ArduPlane roll and pitch controllers. The validation flights use QHOVER.
- Yaw authority is low for rotors in one plane. In the FBWA test, the yaw output was at its limit for 10% of a banked turn. Rotors with a cant angle (`axis` in `[[motors]]`) increase the yaw authority.
- A tailsitter (`incidence_deg = 90`) with rotors in one plane has almost no roll control in forward flight: only the rotor reaction torque acts against the roll damping of the wing. The bank rate in `report.md` shows this (approximately 9 deg/s for a 10 inch quad tailsitter at 16 m/s). Such a vehicle needs rotors with a cant angle.
- No surrogate model for winged vehicles. `predict` takes 2 to 5 minutes.
- The model of the altitude hold has the default vertical controller parameters of ArduPlane (`Q_P_D_POS_P`, `Q_P_D_VEL_P`, filters). Keep these parameters at their default values.
- Near the stall airspeed, the pitch loop has less margin for large motions than the linear model shows (see the results above). The pitch loop has a mode near 1.4 Hz with low damping at 12 m/s; the linear model shows a smaller peak.
