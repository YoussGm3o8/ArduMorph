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
4. **Coupled loops** (`coupled.py`). The wing connects the roll and yaw loops. ArduMorph tunes the three loops of a flight condition together. A stability margin is for one loop with the two other loops closed: this is the quantity that a SYSID chirp on one axis measures.
5. **Schedule.** The tuner makes one parameter set for each of six airspeeds from hover to cruise, at minimum and at maximum mass. Two of the airspeeds are near the wing stall, one on each side: the trim changes much there.
6. **Lua adapter.** The script interpolates the parameters on airspeed and on mass. A heavier vehicle is at the same schedule point at a higher airspeed (factor: square root of the mass ratio), because the wing then has the same angle of attack.

`predict` checks the margins of each parameter set that can fly:

- the tuned sets, and the gentle end of the feel dial;
- the sets between two airspeeds and between the two masses;
- the hover set at each airspeed. The script uses the hover set if it has no airspeed estimate.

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
- Not measured: the payload drop at airspeed, margins in fixed-wing modes, other airframes.

Limits:

- No real flight. The aerodynamic model has no comparison with a real airframe.
- The rotors do not blow on the wing in the model. A tailsitter with rotors ahead of the wing has this effect.
- A rotor in an airflow across its disc has no side force and no flapping moment in the model.
- The margins in fixed-wing modes (FBWA and others) have no measurement. In these modes the rate targets come from the ArduPlane roll and pitch controllers. The validation flights use QHOVER.
- Yaw authority is low for rotors in one plane. In the FBWA test, the yaw output was at its limit for 10% of a banked turn. Rotors with a cant angle (`axis` in `[[motors]]`) increase the yaw authority.
- A tailsitter (`incidence_deg = 90`) with rotors in one plane has almost no roll control in forward flight: only the rotor reaction torque acts against the roll damping of the wing. The bank rate in `report.md` shows this (approximately 9 deg/s for a 10 inch quad tailsitter at 16 m/s). Such a vehicle needs rotors with a cant angle.
- No surrogate model for winged vehicles. `predict` takes approximately 90 seconds.
- Near the stall airspeed, the pitch loop has less margin for large motions than the linear model shows (see the results above). The pitch loop has a mode near 1.4 Hz with low damping at 12 m/s; the linear model shows a smaller peak.
