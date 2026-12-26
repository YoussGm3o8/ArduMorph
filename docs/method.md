# Method

ArduMorph has three layers.
Layer 1 makes a physical model of the airframe.
Layer 2 calculates the control parameters for that model.
Layer 3 is a Lua script that adjusts the parameters in flight.

Terms:

- **Mass case:** the vehicle at one takeoff mass. There are two: minimum mass and maximum mass.
- **Axis:** roll, pitch or yaw. ArduMorph tunes each axis as a separate loop.
- **Authority (`ka`):** angular acceleration for one unit of mixer command, in rad/s^2.
- **Cross case:** the gains of one mass case on the vehicle at the other mass case.

## Layer 1: physics engine

Source: `ardumorph/physics.py`.

### Mass and inertia

The model has these parts:

| Part | Shape | Position |
|---|---|---|
| Motor and propeller | Point mass | Rotor position |
| Arm | Thin rod | From the origin to the rotor |
| Battery | Box | `battery.position_m` |
| Payload | Box | `mass.payload_position_m` |
| Body | Box | Origin |

The body has the mass that remains: `min_kg` minus motors, propellers, arms and battery.

```
box:            I = m/12 * diag(b^2 + c^2, a^2 + c^2, a^2 + b^2)
rod (vector l): I = m/12 * (|l|^2 * E - l l^T), centre at l/2
parallel axis:  I_cg = I + m * (|r|^2 * E - r r^T),   r = part centre - CG
```

The tuning uses the diagonal terms `Ixx`, `Iyy`, `Izz`.

A traditional helicopter without `mass.inertia_kgm2` does not use the boxes for its inertia. A box has no tail boom, and it gave 0.6 of the pitch inertia of a real helicopter.
Its radii of gyration are 0.096, 0.131 and 0.119 of the rotor diameter (roll, pitch, yaw). These are the values of one measured helicopter, the X-Cell .60 ([arXiv 0804.3895](https://arxiv.org/pdf/0804.3895)).

### Effectiveness matrix and mixer factors

`B` is a 4 x N matrix. Column `i` gives the roll, pitch and yaw moment and the vertical force for 1 N of thrust from rotor `i`.

```
B[:, i] = [ derate_i * (r_i - CG) x a_i  -  s_i * kappa * a_i ;  -derate_i * a_i.z ]
kappa   = k_q / k_t          (reaction torque for 1 N of thrust)
s_i     = +1 for ccw, -1 for cw
derate  = 0.70 for a rotor directly below another rotor, else 1
```

The derate changes thrust only. A rotor in a wake takes the same shaft torque, so the reaction torque does not change.

Mixer factors:

- **No `[frame]` section:** `F = pinv(B)`. ArduMorph scales each of the roll, pitch and yaw columns to a maximum of 0.5, and the throttle column to a maximum of 1.
- **Standard frame:** the factors are those of the firmware table. ArduMorph makes sure that each motor in the specification agrees with them.

The factors use the centre of gravity at minimum mass.

### Propulsion

```
C_T = 0.22 * (pitch / diameter) * (blades / 2)^0.8
C_P = C_T^1.5 / (0.75 * sqrt(pi / 2))
k_t = C_T * rho * D^4 / (2 pi)^2          thrust = k_t * w^2
k_q = C_P * rho * D^5 / (2 pi)^3          torque = k_q * w^2
R   = 3.0 * resistance_ohm
V   = cells * cell_v_max
```

The three constants are the thrust coefficient factor (0.22), the figure of merit (0.75) and the resistance factor (3.0).
They are a fit to 182 published static tests of 86 motors with propellers from 3.6 inch to 34 inch.
The median thrust error is 10%. Propellers of 6 inch and less read approximately 25% high.
The resistance factor (3.0) accounts for hot motor windings, ESC on-resistance, and wiring losses measured on a bench power supply; dynamic battery voltage sag under load is compensated separately in flight by ArduPilot's `MOT_BAT_VOLT_MAX`/`MIN` voltage compensation.

Rotor speed `w` at ESC duty `u` is the solution of:

```
u * V = R * (Kv * k_q * w^2 + I0) + w / Kv        (Kv in rad/s per V)
```

If you give `prop.thrust_max_n`, ArduMorph multiplies `k_t` by a scale. Thrust at full duty is then equal to the measured value.
`k_q` does not change, so the rotor speed stays as modelled.
A scale below 0.5 or above 2 is an error.

If you give `prop.torque_scale` (default 1, range 0.5 to 2), ArduMorph multiplies `k_q` by that factor.
Per-motor propulsion overrides inherit `prop.torque_scale`.
In hover log calibration (`ardumorph calibrate`), roll and pitch response errors scale `Ixx` and `Iyy`.
The air on the rotors and the wings damps the roll and the pitch of a QuadPlane or a tiltrotor in hover. The damping increases with the airspeed, and the aero model gives it. The fit finds the airspeed (0 to 8 m/s) together with the motor lag, from the stick movement above 1 Hz. In 8 SITL hovers in calm air, the fitted lag is 0.84 to 1.15 of the true lag. Without the damping it was 0.52 to 0.78 (`docs/data/hover-motor-lag-2026-12-23.csv`). Above 5 m/s the calibration gives a warning. Almost equal fits have a small lag with a low airspeed or a large lag with a high one, so the fit prefers the lag of the specification by a small amount.
For each axis, the fit uses only the part of the hover where its stick moves, from 2 s before to 2 s after. A movement counts above 30 % of the largest one. If that part has too few clear frequencies, the fit uses the whole hover. When the log has ATT below 25 Hz, the reference is the rate target. Without stick movement, that is only the answer of the angle controller to the wind. In 10 SITL hovers of `quad10` (6 in gusts, 4 in calm air), the mean error of the roll and pitch authority is 6 % (largest: 19 %). With the whole hover it was 12 % (largest: 32 %).

The airfoil of a wing comes from its NACA number. The NACA formula gives the shape. A table gives the zero-lift angle, the largest lift coefficient and the moment: XFOIL results for 210 shapes at 9 Reynolds numbers from 50,000 to 3,000,000 (nCrit 7). XFOIL did not converge at about 1 of 7 points. These points take the values of their neighbours.
For 10 airfoils between the points of the table at 4 Reynolds numbers, the median difference from XFOIL is 0.02 deg for the zero-lift angle and 0.012 for the largest lift (largest: 0.14 deg and 0.06). XFOIL itself often gives more lift at the stall than a wind tunnel. A wing gets 90 % of the largest lift of its airfoil.

The hover also gives the balance. In a level hover the moments about the CG are zero, so the CG is at the centre of the thrust of the rotors. The mean motor outputs and the thrust curve of each motor give this point without the inertia or the weight. The CG trim of the script is included. In 10 SITL hovers of 4 vehicles, the error to the side was 3 mm at most.
In cruise, only the torque of the propellers controls the roll of a motors-only tailsitter. The side limit is the yaw torque that is free at the cruise throttle, divided by the weight: 17 mm on `tandem` and `wing45`. The calibration gives a warning when the CG is more than half of the limit from the centre line. Tricopters, vane frames, bicopters, canted rotors and helicopters get no balance value.
`Izz` takes the geometric mean of the roll and pitch inertia scales, and the remaining yaw response error goes into `prop.torque_scale`.
Calibration then runs the model again, adjusts `Izz` once to match the measured yaw authority, and limits `Izz` to `Ixx + Iyy`.

The firmware changes a thrust demand `x` (0 to 1) to a duty:

```
duty = 0.15 + 0.80 * ((e - 1) + sqrt((1 - e)^2 + 4 e x)) / (2 e)
```

`MOT_THST_EXPO` is the value of `e` (0 to 0.95) that makes thrust most linear in `x`.

### Hover and dynamics

```
hover throttle x_h:  sum_i  up_i * thrust(x_h * throttle_factor_i) = m * g
rotor inertia  J_r = 0.6 * m_prop * D^2 / 12 + 0.4 * m_motor * (d_stator / 2 + 0.003)^2
thrust time constant  tau_m = J_r / (1 / (Kv^2 * R) + 2 * k_q * w_h)
yaw torque lead       tau_z = J_r / (2 * k_q * w_h)
authority   ka_axis = sum_i B[axis, i] * (dT/dx)_i * factor[i, axis] / I_axis
saturation  sat_axis = min_i  min(x_i, 1 - x_i) / |factor[i, axis]|      (maximum 1)
```

`w_h` is the rotor speed in hover. `motor.tau_s` replaces `tau_m` if you give it.
`sat` is the mixer command that is available in hover before a motor saturates.

### Battery: full and empty pack

The tune uses the full pack (`cell_v_max` per cell). The firmware keeps the loop gain about constant as the pack drains: it scales the motor output with the measured voltage (`MOT_BAT_VOLT_MAX`, `MOT_BAT_VOLT_MIN`). This needs a battery voltage monitor (`BATT_MONITOR`).

The thrust margin does not stay constant. The report gives, for each mass case:

- **Hover demand of each motor.** The demands of a level hover carry the weight without a moment about the CG. Thus an off-centre payload gives one motor more thrust. The thrust to weight, the control room, the currents and the lean limit are for the moment when the first motor gets to its full thrust.
- **Thrust to weight with battery sag, full and empty pack.** Full throttle draws a large current. The internal resistance of the pack lowers the bus voltage: `V = V_open - R * I`. The empty pack is `cell_v_min` per cell under the load of hover, the voltage at which you land.
- **Hover ESC duty, full and empty pack.**
- **Lean limit that holds altitude, full and empty pack:** `acos(1 / (0.8 * thrust to weight))` with the sag of the pack, and not more than the firmware limit `acos(hover throttle / 0.8)`.

`battery.resistance_mohm` gives the internal resistance of the whole pack. Without it, ArduMorph estimates it from the cell mass: `R_cell = 0.27 mohm kg / m_cell` (6 mohm for a 45 g cell of 1300 mAh).
The report warns if the vehicle cannot hover at the end of the pack at maximum mass, or if it holds less than 30 deg of lean there.
The motor current is `(duty * V - omega / kv) / R_drive`; the battery current is the sum of `duty * I` over the motors.

- **Hover current, full and empty pack.** The battery current in hover. At the empty pack, the same power needs more current.
- **Hover time:** `60 * 0.8 * C / I_mean` (min). `C` is `battery.capacity_mah`, or 33 Ah per kg of cell mass. `I_mean` is the mean of the two hover currents, which include `battery.avionics_w / V`. The time is for a still-air hover.
- **Battery and largest motor current at full throttle (full pack).** The ESC must carry the motor current.
- **Heat in the hottest motor in hover:** `I^2 * R_drive + I_0 * (V_motor - I * R_drive)` (W). `R_drive` includes the ESC and the wiring. The no-load loss uses the back-EMF, not the terminal voltage.

**Design from requirements.** `ardumorph design` tries each combination of rotor count, stator size, KV, propeller, cell count and capacity. It uses the propulsion model above in closed form, and then checks the best designs with the full model.

- **Motors that exist:** a motor in the search has a catalog motor within 30 % of its mass, 20 % of its stator diameter and 20 % of its KV, with a rating for the cell count.
- **Motor load:** the full-throttle power is at most 8 W per g of motor, and up to 26 W per g for motors below 0.25 kg. This is the upper edge of published static tests.
- **Battery:** the full-throttle current, with the avionics, is at most 30 C (LiPo) or 5 C (Li-ion), and at most 30 A for each cell in series. At the end of the pack, the vehicle still holds altitude with a lean of 30 deg.
- **Separate avionics battery:** it lasts 5 % longer than the hover without payload.
- **Frame mass (estimate):** `1.3 * size^1.5 * sqrt(rotors / 4)` kg, and at least 12 % of the takeoff weight. **Electronics (estimate):** 0.06 kg and 5 % of the takeoff weight. For the Holybro X650 kit, these give 1.13 kg. The kit has approximately 1.25 kg.
- **Hover time:** the model must give 1.2 times the time that you ask. The model gives 36 min for the X650 kit with a 10 Ah pack, and Holybro publishes 30 min.
- **No design:** the search changes one requirement at a time, and gives the nearest value for which the full model accepts a design.
- **Top speed:** steady level flight with a lean of at most 55 deg. Above 30 deg, increase `ATC_ANGLE_MAX`.

**Design a plane from requirements.** `ardumorph design --plane` tries each combination of wing area, aspect ratio (6 to 12), motor, propeller and battery. A closed form of the cruise and climb model sorts the combinations. The full model then checks the best designs: `cruise.py` for the flight time, the range and the climb, and `aero.py` for the stall speed and the top speed.

- **Shape:** the tail volumes (0.53 and 0.035), the tail arm (36 % of the span) and the control surfaces are those of `examples/plane.toml`. The static margin is 15 % of the chord. The payload is at the CG.
- **Drag (estimate):** `cd0` is 0.02 on the wing and the tail. The drag area of the fuselage is `0.0022 * takeoff^(2/3)` m2. These two values are not a fit to flights.
- **Airframe mass (estimate):** `2.8 * area^1.5 * sqrt(aspect / 8) + 0.07 * takeoff * max(1, takeoff / 7)` kg. The electronics are as for a multirotor.
- **Limits:** the mean chord is at least 0.15 m, because a smaller wing has more drag than the model. The static thrust is at least 0.5 times the weight. The pack has at most 3 cells and one more for each kg, if you do not give the cell count. The motor load at full throttle is at most half of that in the multirotor search, because a climb takes 20 to 30 s. The battery current has the same limits.
- **Speeds:** `cruise_ms` is the speed of the best range, and at least 1.4 times the stall speed. The flight time and the range are for this speed. With `--cruise-ms`, they are for the speed that you give. `airspeed_min_ms` is 1.25 times the stall speed. The firmware has `AIRSPEED_MIN` and `AIRSPEED_MAX` in whole numbers, so the cruise speed of a slow plane can be a little higher.
- **Top speed:** `airspeed_max_ms` is at most 95 % of the top speed of the model, and not below the top speed that you ask for.
- **Reserve:** the flight time and the range of the model must be 1.2 times the values that you ask.
- **Air at the site:** the altitude changes the flight time, the range and the climb. The specification of a plane has no `[site]`, so the figures after you load the design are for sea level.

The airframe mass is a fit to seven published planes. The published weight less the battery, the motor, the propeller and the electronics gives the real mass. The motor masses and the batteries of the two small gliders are estimates.

| Plane | Span | Wing area | Published weight | Airframe | Model error |
|---|---|---|---|---|---|
| [Multiplex EasyStar II](https://www.skyraccoon.com/aircraft/Multiplex_EasyStar-2_1130) | 1.37 m | 0.28 m2 | 0.70 kg | 0.43 kg | -1 % |
| [HobbyKing Bixler 1.1](https://www.skyraccoon.com/aircraft/HobbyKing_Bixler-11_9306000385-0) | 1.40 m | 0.26 m2 | 0.65 kg | 0.38 kg | +6 % |
| [Multiplex EasyGlider 4](https://gliders.uk.com/products/multiplex-kit-easy-glider-4) | 1.80 m | 0.40 m2 | 1.10 kg | 0.71 kg | +11 % |
| [E-flite Apprentice STS](https://www.skyraccoon.com/aircraft/E-flite_Apprentice-STS_EFL3700) | 1.50 m | 0.33 m2 | 1.39 kg | 0.82 kg | -28 % |
| [Skywalker 1900](https://druav.com/products/skywalker-1900-glider) | 1.90 m | 0.46 m2 | 1.05 kg (frame) | 1.05 kg | -1 % |
| [E-flite Radian XL](https://www.horizonhobby.com/product/radian-xl-2.6m-bnf-basic/EFL5550.html) | 2.60 m | 0.61 m2 | 2.25 kg | 1.62 kg | +7 % |
| [UAV Factory Penguin B](https://www.unmannedsystemstechnology.com/wp-content/uploads/2014/11/Penguin-B-Datasheet.pdf) | 3.30 m | 0.79 m2 | 10 kg (no fuel) | 6.9 kg | +5 % |

Two planes that are not in this fit: the frame of the [Believer](https://discuss.ardupilot.org/t/benchmark-test-of-the-twin-engine-mapping-planes/25820?page=2) has 1.47 kg (model: 1.42 kg), and that of the EVE-2000 has 1.69 kg (model: 1.41 kg). The Penguin BE has an airframe of approximately 8.4 kg, and the model gives 5.7 kg. Do not trust the weight of a composite plane. The search tells you when a design is below 0.65 kg or above 7 kg, where the estimate is weak.

The flight time of the model, without the reserve, against five planes that are not in a fit. The model has the wing, the battery and the weight of the plane. "Speed of the tune" is the cruise speed that the search uses.

| Plane | Published | Model at the published speed | Error | Model at the speed of the tune | Error | Error with the reserve |
|---|---|---|---|---|---|---|
| [MakeFlyEasy Believer](https://discuss.ardupilot.org/t/benchmark-test-of-the-twin-engine-mapping-planes/25820?page=2), 6S Li-ion, 33.5 Ah used | 282 min at 18 m/s | 226 min | -20 % | 200 min at 19.3 m/s | -29 % | -41 % |
| [Skywalker EVE-2000](https://discuss.ardupilot.org/t/benchmark-test-of-the-twin-engine-mapping-planes), 6S 16 Ah | 120 min at 16 m/s | 120 min | 0 % | 111 min at 16.6 m/s | -7 % | -23 % |
| [senseFly eBee Plus](https://www.scribd.com/document/372077596/EBee-Plus-Drone-User-Manual), 3S 4.9 Ah | 59 min, no speed | | | 87 min at 11.5 m/s | +48 % | +23 % |
| [Penguin BE](https://www.unmannedsystemstechnology.com/wp-content/uploads/2014/11/Penguin-BE-Datasheet.pdf), 640 Wh, 2.8 kg payload | 110 min at 22 m/s | 65 min | -41 % | 49 min at 25.1 m/s | -55 % | -63 % |
| [Volantex Ranger 2000](https://journals.plos.org/plosone/article?id=10.1371/journal.pone.0255559), 4S 5 Ah | 65 min at 15 m/s | 59 min | -10 % | 80 min at 12.6 m/s | +24 % | +3 % |

These errors are large. Use the flight time of a design to compare options, not as a promise:

- The model has too much drag for a slender composite wing. For the heavy planes, it also stalls at a higher speed, so the speed of the tune is higher than the published speed.
- Some inputs are estimates, because they are not published: the takeoff weight of the Believer (6.1 kg), the EVE-2000 (4.6 kg) and the Ranger (1.9 kg), the wing area of the Ranger (0.36 m2), the motors and propellers of the eBee Plus and the Penguin BE, and the motor of the Ranger.
- The takeoff weight of the Penguin BE is 17.7 kg: the empty weight of 14.9 kg with a battery of approximately 4.4 kg in it, and the payload. We did not find a clear statement that the empty weight includes the battery.
- The Skywalker X8, the eBee X and the Parrot Disco are not in the table. We found no source with the wing area, the battery and the flight time of one setup.

**Air density.** `[site]` gives the density ratio `s` from the standard atmosphere and the temperature. `k_t` and `k_q` are proportional to `s`.
ArduPilot divides the thrust demand by its own ratio `f` (limits 0.5 and 1.25), so the tune uses `s = 1`. The correction is not exact, for two reasons. ArduPilot does not measure `s`: most H7 boards use the standard atmosphere at the altitude, and the other boards use the pressure and the ground temperature. ArduMorph takes the smaller of these two ratios as `f`. Also, at the same duty, the rotor turns faster in thin air, and the thrust falls less than `s`.
The rest of the loop gain is `ka(s) / (f * ka(1))`. For `quad10` it is +0.6 dB at 1500 m, +1.1 dB at 3000 m and 25 deg C, and +1.3 dB at 1500 m and -35 deg C.
`MOT_THST_HOVER` is the hover throttle before the correction. The report and the app show this value.
The yaw servo of a tricopter gets the full `1 / f`, because its torque is a part of the hover lift, which does not change. ArduPilot does not correct the tilt servos of a bicopter and of a vectored-yaw tiltrotor, so those axes do not change.

For `quad10` (1.1 kg, 4S), the battery gives 8.4 g of thrust per watt in hover. The figure of merit at the battery is 0.38: the ideal induced power is 38 % of the battery power.

### Level speed and wind (multirotors)

ArduMorph calculates the maximum steady level speed of a multirotor. Three forces set the speed:

- Body drag: `D = 0.5 * rho * (CdA + A_top * sin(theta)) * V^2`. `theta` is the lean. `A_top` is the top area of the body box (`body_x * body_y`): the airflow meets it when the vehicle leans.
- Rotor drag (H-force): the drag `H` of each rotor in the plane of its disc. The next paragraph gives the equation.
- Rotor thrust: `T = m * g * cos(theta) + D * sin(theta)`. The rotors give at most 0.8 of the full thrust, as in the firmware lean limit. The full thrust falls with the inflow `V * sin(theta)` through the tilted rotors. It is zero at `1.1 * pitch * rotation frequency`, as in `aero.py`.

The lean solves `m * g * sin(theta) = D * cos(theta) + sum(H)`.
The speed is the highest `V` where `T` is not more than the available thrust and `theta` is not more than the lean limit.

The rotor drag is that of a rigid rotor from blade element theory: `C_H = mu * (sigma * C_d / 4 + lambda * (1.5 * C_T + 0.375 * sigma * a * lambda))`.
`mu` is the airspeed along the disc and `lambda` is the airspeed through the disc, both divided by the tip speed.
The propeller data gives the profile part: `sigma * C_d / 8 = C_Q - 1.15 * lambda_hover * C_T`.
The specification has no blade width, so the solidity `sigma` uses a mean blade width of 0.17 times the rotor radius.
This speed is also the strongest steady wind that the vehicle can hold.
The report gives two values for each mass case:

- **Default lean:** a lean of at most `min(30 deg, acos(hover throttle / 0.8))`. This is the firmware limit with the default `ATC_ANGLE_MAX` (30 deg).
- **Any lean:** only the thrust limits the speed. A higher `ATC_ANGLE_MAX` allows this speed.

If you give `[aero] body_drag_area_m2`, ArduMorph uses that value as `CdA` at all lean angles (`A_top = 0`).
Otherwise, ArduMorph estimates `CdA` with `Cd = 1`:

```
CdA = body_y * body_z + battery_y * battery_z + sum_motors(0.5 * d_stator^2) + sum_arms(|y_arm| * 0.05 * d_prop)
```

The arm term is the arm length seen from the front times an arm depth of 0.05 times the propeller diameter.

Check against DJI data sheets (maximum speed at a given tilt), with the estimated body:

| Vehicle | Tilt (deg) | Data sheet (m/s) | Model (m/s) |
|---|---:|---:|---:|
| Mavic 2 Pro | 35 | 20.0 | 21.5 |
| Phantom 4 Pro | 25 | 13.9 | 21.9 |
| Phantom 4 Pro | 35 | 16.1 | 22.2 |
| Phantom 4 Pro | 42 | 20.0 | 22.2 |

The estimated body box of the Phantom 4 Pro is smaller than its shell, camera and landing gear, so the model is too fast. Measure your vehicle or give `body_drag_area_m2` for a better value.
If the default-lean speed is below the ArduCopter 4.7 `WP_SPD` default (10 m/s), the report adds a warning with a safe `WP_SPD` value.

### Range and endurance

`ardumorph/cruise.py` calculates the electric power in level flight at 60 speeds.

**Rotors.** The lean and the thrust come from the level-flight balance above. For each rotor:

```
P_shaft = 1.15 T v_i + T V sin(lean) + P_profile (1 + mu^2)
v_i = v_h + 0.7 (v_glauert - v_h)
```

- `v_h` is the induced speed in hover, and `v_glauert` is the induced speed of an ideal rotor in the airflow.
- `P_profile` is the rest of the hover power, scaled with the third power of the rotor speed.
- The factor 0.7 is a fit to published flights of 7 DJI drones (0.25 to 4 kg, 11 values): hover time, and flight time or distance at a stated speed. The RMS error is 10 %. The ideal inflow (factor 1) gives 16 %.
- The two rotors of a coaxial pair share the air of one disc in forward flight.
- The power at zero speed is the hover power, so the flight time starts at the hover time.

**Wings.** The drag of the body and the wings gives the thrust, and the propeller model of the SITL plant gives the torque. A pusher with only `vtol.cruise_motor_thrust_n` has no motor data: its propeller efficiency is at most 0.80. The slowest speed is 1.2 times the stall speed, or `airspeed_min_ms`. The speeds are true airspeeds at `[site]`.

One published wing (0.69 kg, 0.96 m, 50 min) agrees to 6 % at 12.5 m/s. The figures are for no wind and 80 % of the pack.

The 10 % is the error of the change with speed. The error of the hover time comes on top: it depends on the motor and propeller data. On an estimated motor, the hover time can be 40 % too long. Calibrate the model with a log, or compare the hover current with your power module.

### Filter seeds

| Parameter | Value |
|---|---|
| `INS_GYRO_FILTER` | Half of the hover rotor frequency at minimum mass, as an integer. 20 to 256 Hz. |
| `ATC_RAT_x_FLTT` | Half of `INS_GYRO_FILTER`. Maximum 100 Hz for roll and pitch, 50 Hz for yaw. |
| `INS_HNTCH_ENABLE` | 1. |
| `INS_HNTCH_MODE` | 3 with ESC telemetry, 1 without. |
| `INS_HNTCH_FREQ` | Mode 1: hover rotor frequency at minimum mass. Mode 3: half of it. 10 to 495 Hz. |
| `INS_HNTCH_REF` | Mode 1: hover throttle at minimum mass. Mode 3: 1. |
| `INS_HNTCH_BW` | Half of `INS_HNTCH_FREQ`. |
| `INS_HNTCH_ATT` | 40 dB. |
| `INS_HNTCH_HMNCS` | Rotation frequency and blade-pass frequency. |
| `INS_HNTCH_OPTS` | 0: one notch. An old value, such as a notch for each motor, adds delay that the model does not have. |

In mode 1 the firmware moves the notch with the square root of throttle divided by `INS_HNTCH_REF`.
The SITL physics model has no ESC telemetry. SITL flights always use the mode 1 values.

### Position and altitude loops

`ardumorph/outer.py` calculates the margins of the horizontal speed, horizontal position, vertical speed and altitude loops of ArduCopter 4.7 around the tune. It uses the firmware gains, the shaping of the lean target (`ATC_INPUT_TC`), the rate loop, the motor lag, the firmware filters and 12 to 32 ms of delay.

This is a check. The report shows the margins, and names a loop with less than 45 deg or 6 dB. The parameter file keeps the firmware gains. Lower `PSC_NE_VEL_*` gains are not a repair: with the same `PSC_NE_POS_P`, they take margin from the position loop.

SITL chirps of the horizontal speed loop, against the model:

| Vehicle | Measured | Model |
|---|---|---|
| `quad10`, minimum mass | 64 deg, 13.1 dB | 61 deg, 11.9 dB |
| `x8_coax`, maximum mass | 64 deg, 8.0 dB | 54 deg, 10.1 dB |
| `hexa15` with a motor lag of 0.25 s | 64 deg, 9.3 dB | 49 deg, 4.2 dB |

The altitude loop has no chirp yet. Vehicles with a wing and helicopters do not have this check.

### Direct parameters

| Parameter | Value |
|---|---|
| `MOT_THST_HOVER` | `x_h`, limited to 0.125 to 0.6875 as in the firmware. The report tells you when the value is at the minimum. |
| `MOT_THST_EXPO` | Refer to Propulsion. |
| `MOT_HOVER_LEARN` | 2 for a fixed mass (multirotor, QuadPlane, tiltrotor or control-surface tailsitter): the firmware learns the hover throttle. 0 for a payload range or a motor-only tailsitter: the Lua adapter sets the hover throttle. |
| `MOT_SPIN_MIN`, `MOT_SPIN_MAX` | 0.15, 0.95. |
| `MOT_BAT_VOLT_MAX`, `MOT_BAT_VOLT_MIN` | `cells * cell_v_max`, `cells * cell_v_min`. |
| `PSC_D_ACC_P`, `PSC_D_ACC_I` | 0.1 and 0.2 times `MOT_THST_HOVER`. |
| `ATC_ACC_R_MAX`, `ATC_ACC_P_MAX`, `ATC_ACC_Y_MAX` | `0.5 * ka * sat`. Maximum 1800, 1800 and 720 deg/s^2. |
| `ATC_INPUT_TC` | 0.15 s. |
| `SCR_ENABLE`, `SCR_HEAP_SIZE` | 1, 139264 (172032 for a motor-only tailsitter, because its script is larger). The script needs 107 KB (134 KB) in SITL. A 32-bit flight controller needs about 70 KB (85 KB, calculated). Boards with 256 KB of RAM, for example fmuv3, may not have 128 KB free: the vehicle then does not arm (`Scripting: out of memory`). Set `SCR_HEAP_SIZE` to 98304 on such a board. Omitted on rotorless fixed-wing planes. |
| `FRAME_CLASS`, `FRAME_TYPE` | From `[frame]`. Without `[frame]`: `FRAME_CLASS` = 17. |

Values in the parameter file have 4 significant digits and a maximum of 9 decimal places.

### Morphology invariants

Seven dimensionless values describe one mass case:

```
g1, g2, g3 = ka_roll * tau_m^2,  ka_pitch * tau_m^2,  ka_yaw * tau_m^2
g4 = Ixx / Iyy
g5 = Izz / sqrt(Ixx * Iyy)
g6 = maximum thrust / (m * g)
g7 = (tau_m + tau_loop + tau_filt) / tau_m
     tau_loop = 1.5 / loop_hz,   tau_filt = sqrt(2) / (2 pi * INS_GYRO_FILTER)
```

The morphology encoding `mu` maps each value to the range -1 to 1:

```
mu_j = clip( 2 * (ln g_j - ln lo_j) / (ln hi_j - ln lo_j) - 1,  -1,  1 )
```

`lo_j` and `hi_j` are the smallest and largest values in the training data.

### Non-matrix rotorcraft

The firmware does not mix these frames with a factor table on all three axes. A servo, a vane or a tilt gives one or more axes:

| Frame | Roll | Pitch | Yaw |
|---|---|---|---|
| Tricopter (`FRAME_CLASS` 7) | motors | motors | tail servo |
| SingleCopter (8) | vanes | vanes | vanes |
| CoaxCopter (9) | vanes | vanes | motor torque difference |
| Bicopter (10) | motors | motor tilt | motor tilt |

```
tail servo (tricopter)  ka_y = T_tail * sin(servo_max) * |x_tail - x_cg| / I_z
vane force              f_v  = 0.5 * rho * v_s^2 * A_v * a_v * vane_max,   v_s = sqrt(T_hover / (rho * pi * (D/2)^2))
vane lift slope         a_v  = 2 * pi * AR / (2 + sqrt(4 + AR^2))
vane roll and pitch     ka   = 2 * f_v * arm_v / (I_axis * u_act),   u_act = constrain(hover throttle, 0.5, 1)
bicopter tilt           ka_p = T_hover * tilt_max * h_cg / I_y,   ka_y = T_hover * tilt_max * y_arm / I_z   (tilt_max in rad: the servo angle is proportional to the command)
```

The SingleCopter and CoaxCopter mixers of the firmware (`AP_MotorsSingle`, `AP_MotorsCoax`) divide the vane commands by `u_act`.
A command of `u_act` gives the full vane angle: this is also the command limit of these axes.
A Bicopter has its rotors `tilt.cg_below_rotors_m` above the CG at minimum mass (default 0.08 m, with a warning). `h_cg` comes from this geometry.

`v_s` is the slipstream speed below the rotor disk. Without a `[vanes]`, `[yaw_servo]` or `[tilt]` section, ArduMorph uses
30 deg (35 deg for a tilt), a 0.04 s servo lag and vane sizes from the propeller diameter.

**Tailsitters with control surfaces.** In hover, ArduPlane also sends the pitch, yaw and roll outputs to the elevator, the ailerons and the rudder.
A strip of a surface gets the pressure `thrust / disk area` when it is behind a propeller, within 0.75 of its radius and within 15 deg of its axis.
The authority of these strips adds to that of the motors. The lag of the axis is the mean of the two lags, weighted with the authority:

```
ka = ka_motors + ka_wash
tau = (ka_motors * tau_motors + ka_wash * tau_servo) / ka
yaw torque lead = tau_z * (ka_motors / ka) * min(tau / tau_motors, 1)
```

When the elevons give most of the yaw, the lead is less than 0.75 of the lag. The yaw then gets a D gain at both masses, as on a yaw servo.

An axis on a servo uses the servo lag as its actuator lag (`tau_axes`). The other axes use the motor lag.
These frames get no surrogate start: the tuner starts from the analytic gains (`tune.initial_guess`).
A tricopter sends the same throttle to all three motors. If the hover needs more than 0.35 of pitch trim on the mixer,
`predict` stops with an error. Remove `[frame]` to use the Lua mixer (`FRAME_CLASS` 17) for such a layout.

### Traditional helicopters

A helicopter (`[heli]`, `FRAME_CLASS` 6 or 11) has no rotor table. Its model comes from blade-element and flapping terms:

```
Lock number         gamma     = rho * c * 5.73 * R^4 / I_b,      I_b = m_b * R^2 / 3
flapping lag        tau_flap  = 16 / (gamma * Omega)
cyclic lag          tau_c     = tau_servo + tau_flap
maximum thrust      T_max     = rho * pi * R^2 * (Omega * R)^2 * 2 * lambda^2,   lambda from  2 * lambda^2 = sigma * a / 2 * (collective_max / 3 - lambda / 2)
hub moment          M / beta  = T * h_rotor + K_hub
roll and pitch      ka        = (M / beta) * cyclic_max / I_axis,   damping = (M / beta) * tau_flap / I_axis
rate / command      ka / ((tau_servo s + 1) * (tau_flap s^2 + s + damping))   (single rotor)
tail rotor yaw      ka_y      = T_tail * l_tail / I_z,   T_tail = 3 * Q_main / l_tail   (Q_main from the induced power)
```

`K_hub` is `heli.hub_stiffness_nm_rad` if you give it. Otherwise ArduMorph estimates it from the head type
(teetering: 0.05 * T * R; flybarless: 0.05 * N_b * I_b * Omega^2). The report then has a warning.
On a single rotor, the tip-path plane follows the servo with the flapping lag, and the body rate drives it back.
The tuner plant has one state for the servo and one for the flap (`sim.Plant.tau_flap`).
The flap and the hub make a resonance: about 7 Hz with a damping ratio of 0.5 on `heli500`. A single lumped lag does not have it.
A tandem helicopter (`dual_separation_m`) uses differential collective for pitch and differential cyclic for yaw (`AP_MotorsHeli_Dual::mix_tandem`):

```
collective change of each rotor   d_theta = 0.45 * H_DCP_SCALER * collective_travel    (for a pitch output of 1)
pitch                             ka_p    = (T_max / collective_max) * d_theta * (separation / 2) / I_y
yaw                               ka_y    = T * (separation / 2) * cyclic_max * 4500 / H_CYC_MAX / I_z
climb damping of one rotor        dT/dw   = 2 a s rho (Omega R) A lambda / (16 lambda + a s)
```

Roll and yaw tilt the rotor disks, so they have the servo lag and the flapping lag. Pitch has the servo lag only.
The yaw has almost no damping. The tuner gives it a D gain, as the ArduPilot defaults for a dual helicopter do.
The tuner uses the bounds of `AC_AttitudeControl_Heli` (`tune.heli_bounds`) and no surrogate start: it starts from the analytic gains.
The feed-forward is damping / ka, between 0.05 and 0.5 (from 0 on a tandem helicopter). The tail rotor has zero yaw FF, as the firmware default.
The calibration from a hover log fits one inertia scale per axis on a single rotor. The scale moves the authority and the rotor damping together, because both are moments over the inertia.
Below the flap frequency, the rate response is ka / damping and does not show the inertia. A fit of ka only found 1.06 for a roll inertia error of 1.3 in SITL. The joint fit finds 1.38 (calibrated inertia 0.94 of the true value).
The tail has no flap: its fit is the gain error only. On a tandem helicopter, the fit corrects the roll and the yaw. The pitch stays as in the specification, because its response in a hover does not show the inertia.
The Lua script does not schedule the mass on a helicopter (it stays at lambda = 0). So the tuner finds one gain set, and that set meets the full margin limits at minimum, middle and maximum mass.

## Layer 2: meta-tuner

Sources: `ardumorph/sim.py`, `tune.py`, `surrogate.py`, `predict.py`.

### Loop model

The model is one axis of the ArduCopter 4.7 attitude controller at the loop rate of the vehicle (`controller.loop_hz`, 400 Hz by default):

- Rate loop: `AC_PID` with target filter (FLTT), error filter (FLTE), D filter (FLTD) and integrator limit 0.5.
- Angle loop: angle P with the square-root controller.
- Input shaping of stabilize mode with `ATC_INPUT_TC`.

Note on ArduCopter 4.7 input shaping: ArduCopter 4.7 replaces the 4.6 `sqrt_controller` pilot attitude shaper with a Real-Time S-Curve shaper during large step commands. Because open-loop stability margins (`L`) and closed-loop disturbance rejection depend on the inner feedback loop after the input shaper, the frequency-domain stability margins remain unchanged while large-angle pilot step shapes differ slightly from the 4.6 `sqrt_controller` rollout.

The plant is:

```
command -> delay 2 ms -> thrust lag 1 / (tau_m s + 1) -> ka -> rate -> angle
yaw only: torque lead (1 + tau_z s)
gyro = rate + arm bending mode -> harmonic notch -> 2-pole low-pass (INS_GYRO_FILTER)
```

The plant is linear between loop steps. Thus the discrete model is exact.

### Robust plant variants

ArduMorph checks each axis with six plant variants:

| Variant | Change |
|---|---|
| Nominal | None. |
| Soft arm mode | Bending mode at `15 / arm length` Hz, or at `mass.bending_hz`. |
| Stiff arm mode | Bending mode at two times the soft frequency. |
| More delay | Extra output delay of `max(dt, 5 ms)` (5 ms at 400 Hz and above; one loop below 200 Hz). |
| Slow motor | Motor time constant times 1.35: an error in the rotor inertia, battery sag, or a slow ESC. |
| High authority and delay | Control authority times 1.2 and the extra output delay together: thrust, torque and inertia errors of about 15 % with a slow ESC. |

Arm length is in metres. The bending mode has a damping ratio of 0.03.
Its peak is 3 times the rigid response, out of phase.

The slow-motor variant was added on 2026-12-16. Without it, a rotor inertia 40 % above the specification cost `hexa15` 14 deg of phase margin in the model. With it, the tuner lowers the integrator and raises D. This also damps the low-frequency hump of the sensitivity, so the disturbance-rejection bandwidth rises on `quad10` (6 %) and `hexa15` (26 %).

The high-authority variant was added on 2026-12-17. The perturbed SITL plant draws each error alone, so one airframe can have a low inertia and a long ESC delay together. The variants before it checked each error alone. In the perturbed plant, `quad5` (seed 0: pitch inertia 21 % low, 6.1 ms delay) measured a 5.2 dB gain margin and `deadcat7` (seed 1: yaw torque 15 % high) a 43.4 deg phase margin. With the variant, all 9 airframes that fly meet both limits: worst phase margin 45.6 deg, worst gain margin 6.6 dB. The disturbance-rejection bandwidth falls by about 3 %. An authority factor alone (1.2 to 1.4) did not change the `quad5` tune.

### Tuned parameters and bounds

| Parameter | Roll and pitch | Yaw |
|---|---|---|
| Rate P | 0.002 to 0.5 | 0.002 to 2.5 |
| Rate I | 0.002 to 2.0 | 0.002 to 1.0 |
| Rate D | 0.00002 to 0.05 | 0 (fixed) |
| FLTD (Hz) | 5 to 100 | Not tuned |
| FLTE (Hz) | 0 (fixed) | 1 to 20 |
| Angle P | 3 to 12 | 3 to 12 |

The lower limits of rate P, I and D are below the documented ArduCopter ranges.
Small airframes with high authority need these low gains.

### Cost

The cost uses two scenarios:

1. An angle step of 20 deg from 0.05 s to 1.0 s, through the input shaping.
2. A torque step from 0.05 s to 2.5 s. Its size is 0.3 times `sat`.

The two scenarios have gyro noise of 0.03 rad/s for each sample.

```
cost = 1.0 * mean( (angle error / 20 deg)^2 )
     + 0.1 * mean( (rate error * 0.15 s / 20 deg)^2 )
     + 500 * mean( (command step)^2 )
```

The command step is the change of the mixer command in 2.5 ms (one loop step at 400 Hz). At another loop rate, the cost scales the step to this time.
ArduMorph calculates the cost from the frequency response of the closed loop (Parseval).
It is equal to the cost of a time simulation of the same loop.

### Stability margins

The margins use the open-loop response `L`. The loop opens at the mixer input, and the angle loop stays closed.
A SYSID mixer chirp (`SID_AXIS` 10, 11, 12) measures the same response.

- **Phase margin:** the phase distance of `L` from -180 deg where `|L|` = 1.
- **Gain margin:** the gain distance of `L` from 1 where the phase is -180 deg, in the two directions.
- **Stability:** a Nyquist count on `1 + L`.

ArduMorph calculates `L` at 384 frequencies from 0.01 Hz to 200 Hz.
The margin of an axis is the smallest margin of the six plant variants (`tune.robust_cases`).

| | Phase margin | Gain margin |
|---|---|---|
| Optimizer target | 50 deg | 7 dB |
| Acceptance limit | 45 deg | 6 dB |
| Optimizer target, cross case | 30 deg | 4 dB |
| Acceptance limit, cross case | 25 deg | 3 dB |

The sport profile (`--profile sport`, calibrated multirotors only) sets the acceptance limit to 35 deg and 4.5 dB and the targets to 40 deg and 5.5 dB.
It multiplies the motor-noise weight `W_JITTER` by 0.1. A lower floor alone gives little bandwidth: the noise weight then holds the gains.
A lower noise weight alone gives nothing: the margin floor then holds the gains.

### Joint tuning and cross cases

The optimizer tunes the two mass cases of a vehicle together.
The vehicle is in a cross case in these conditions:

- For some seconds after a payload change, until the mass schedule follows.
- At takeoff without payload. Each flight starts with the maximum-mass gains.
- At all times if the Lua adapter is off.

Each gain set must thus be stable on the vehicle at the other mass.
The cross-case margins use the six plant variants of the other mass case.

The margin penalty in the optimizer is:

```
penalty = 100 * ( relu((50 - PM) / 50)^2 + relu((7 - GM) / 7)^2
                + relu((30 - PMx) / 30)^2 + relu((4 - GMx) / 4)^2 )
```

`PM` and `GM` are the margins of the mass case. `PMx` and `GMx` are the cross-case margins.
The margins in the penalty are soft minimums (LogSumExp, temperature 2).

### Optimizer

- Variables: the logarithm of each parameter.
- Adam, learning rate 0.1 with cosine decay to 0.005.
- 400 iterations for the dataset. 300 iterations in `predict`.
- After each step, the optimizer moves the variables back inside the bounds.
- A parameter set is inside the limits if it is stable and meets all acceptance limits.
- The result is the iteration inside the limits that has the lowest cost. An iteration inside the limits always replaces one outside.
- If no iteration is inside the limits, the result is the last iteration. `predict` then stops and shows its margins.

Start point for the dataset:

```
D = P * tau_m                      (roll, pitch: the D term cancels the thrust lag)
crossover wc = 0.2 / lag
P = wc / ka,   I = P * wc / 5,   angle P = wc / 5
FLTD = min(INS_GYRO_FILTER / 2, 100 Hz),   FLTE = 10 Hz
```

This start point has integral gain. The optimizer then stays in the solution with integral gain.

### Surrogate model

The dataset has random airframes: propellers from 2 to 50 inch, quad, hexa, octa, coaxial X8 and asymmetric quad layouts.
The sampler uses the propulsion constants of Layer 1.
It selects the motor resistance so that 15% to 45% of the battery voltage is lost at full current.
Each airframe goes through Layer 1 and the joint optimizer. The dataset does not keep airframes that are not inside the limits.

The model learns the logarithm of these dimensionless groups:

```
P * ka * tau_m,   (I / P) * tau_m,   D / (P * tau_m),   FLTD * tau_m,   FLTE * tau_m,   angle P * tau_m
```

The model is an ensemble of 5 networks (7 inputs, two hidden layers of 64, 14 outputs).
Each network learns from a bootstrap sample. The output is the mean of the 5 networks.

### Out-of-distribution rule and maiden factor

A vehicle is out of distribution if a morphology invariant is outside the range of the training data.

A large spread of the 5 networks does not make a vehicle out of distribution. It gives a poor start only. The optimizer refines the gains in the physics model, and `predict` also tries the analytic start when a refinement fails. Before this rule, the spread alone gave `y6` and `x8_coax` the maiden factor (64 to 68 deg phase margin in the model).

Then the **maiden factor** applies. It tries the bandwidth factors 0.70, 0.85 and 1.0 in order. It uses the first factor that meets the margin limits (0.70 on most airframes).
The table shows the factor 0.70:

| Parameter | Factor |
|---|---|
| Rate P | 0.70 |
| Rate I | 0.49 |
| Rate D | 1 |
| Angle P | 0.70 |

No value goes below its lower limit.
This scaling moves the full loop down in frequency and keeps its shape.
A cut of rate P, I and D by the same factor decreases the phase margin. Thus ArduMorph does not use this cut.
The report shows when the maiden factor is active.

A full tune can be just outside a margin limit, most often at middle mass with a large payload range. Then `predict` tries the factors 0.95, 0.90, 0.85 and 0.70 and keeps the first that meets all the limits. The report shows **Reduced bandwidth**. If no factor meets the limits, `predict` stops with an error.

### The `predict` sequence

1. Layer 1 makes the model of the two mass cases.
2. The surrogate model gives start parameters.
3. The joint optimizer refines them.
4. If the vehicle is out of distribution, `predict` applies the maiden factor.
5. `predict` makes seven margin checks:

   | Check | Plant | Parameters | Limits |
   |---|---|---|---|
   | Minimum mass | Minimum mass | Tuned | 45 deg, 6 dB |
   | Maximum mass | Maximum mass | Tuned | 45 deg, 6 dB |
   | Middle mass | Mass case at half payload | Mean of the two sets | 45 deg, 6 dB |
   | Minimum mass, gentle | Minimum mass | Angle P times 0.6, minimum 3 | 45 deg, 6 dB |
   | Maximum mass, gentle | Maximum mass | Angle P times 0.6, minimum 3 | 45 deg, 6 dB |
   | Maximum-mass gains at minimum mass | Minimum mass | Maximum-mass set | 25 deg, 3 dB |
   | Minimum-mass gains at maximum mass | Maximum mass | Minimum-mass set | 25 deg, 3 dB |

   The gentle sets must also meet the cross-case limits.

6. If a check fails, `predict` stops with an error. It writes no files.
   The error shows all margins. A smaller payload range (`mass.max_kg`) makes the two mass cases closer.
7. The parameter file gets the minimum-mass set. The Lua script gets the two sets.

### Slew limit of the rate controller

The firmware measures the slew rate of the P and D output of each rate controller.
When this rate stays above `ATC_RAT_x_SMAX`, the firmware lowers P and D by the factor `Dmod`.
It does not change I or FF.
On a QuadPlane the name is `Q_A_RAT_x_SMAX`, and the firmware default is 50.

`predict` sets `SMAX` for each axis (`ardumorph/slew.py`).
The time-domain model flies a 30 deg full-stick reversal with a gust and gyro noise.
The firmware law gives the slew rate of the controller output: 25 Hz low-pass, 0.3 s peak hold, 1 s decay.
`SMAX` is 2.5 times the highest rate of the two mass cases. With an airspeed schedule, it is higher by the ratio of the highest rate P or D to the hover value.
The model uses the clipped mixer command. The firmware measures the P and D output before the clip, which can be higher.
A factor of 3.3 or 4.2 gives 3 times between the worst aggressive flight and `SMAX`. But on `x8_coax` with 20 dB of extra loop gain on the rough plant, the vehicle then crashed. `Dmod` is part of the protection against an oscillation, so the factor stays at 2.5.
It stays between 10 and 200 per second.
Heli and fixed-wing planes keep the firmware value.

In SITL, aggressive flights on 6 vehicles and 3 plants reach 0.55 of `SMAX` or less, and `Dmod` stays 1.
An oscillation from 20 dB of extra loop gain exceeds `SMAX` and lowers `Dmod` to 0.2 to 0.8.
In normal flight `Dmod` is 1, so the margins are those of the tune.
When `Dmod` is active, P and D fall and I stays.
At a `Dmod` of 0.4 to 0.6, the roll and pitch loops of most examples then have a phase margin below 12 deg.
At 0.25 or lower, the gain margin of most examples is above 6 dB again.
The tune does not change for this.

### Fixed-wing planes and hybrid VTOLs

`fixedwing.py` tunes the ArduPlane rate loops of every vehicle with control surfaces: planes, QuadPlanes, tiltrotors and control-surface tailsitters.
For a tailsitter, the axes turn by the wing incidence into the fixed-wing body frame of ArduPlane.

1. **Trim points.** Six points: minimum and maximum mass at `AIRSPEED_MIN`, cruise and `AIRSPEED_MAX`.
   At each point a bisection finds the angle of attack where the wing lift (`aero.wing_loads`) holds the weight.
   Without `airspeed_min_ms`, `AIRSPEED_MIN` is 1.2 times the stall speed at maximum mass, between 0.5 and 0.85 times cruise. The stall speed comes from the wing model: each wing gives its largest lift coefficient from `aero.coefficients` (about 1.0), and a wing with dihedral gives the vertical part of its area. A tail gives no lift: a wing with an elevator or a ruddervator and less than half the area of the largest wing. At the stall, the trimmed tail has a down load. `Q_ASSIST_SPEED` uses the same stall speed.

   ArduMorph also checks the pitch trim. It finds the share of the pitch control travel that holds the wing pitch moment at `AIRSPEED_MIN`, at maximum mass, in a 45 deg level turn. If this share is more than 60 %, little travel is left for control. A flying wing with a large static margin has this problem. Without `airspeed_min_ms`, ArduMorph then increases `AIRSPEED_MIN` in 0.5 m/s steps until the share is 60 % or less, up to 0.85 times cruise. If the share stays more than 60 %, the report gives a warning: move the CG aft, give the wing reflex or a larger elevator, or set a higher `airspeed_min_ms`.
   Without `airspeed_max_ms`, `AIRSPEED_MAX` uses the lower of `max(1.35 * cruise, cruise + 4)` and 0.95 times the model max level speed (`aero.max_level_speed`), at least `cruise + 1`. `aero.max_level_speed` solves for the upper speed where full-throttle forward thrust equals total drag at maximum mass. Thrust drops linearly to zero at `ZERO_THRUST_ADVANCE * pitch * n_max`. If the max level speed is at or below `1.02 * cruise`, the report shows a warning.
2. **Surface authority.** For each surface strip: lift change `q * S_strip * cl_alpha * tau_f * delta_max` and the quarter-chord moment `q * S_strip * c * Cm_delta * delta_max`.
   `tau_f` and `Cm_delta` are the thin-airfoil Glauert flap terms of the surface chord fraction. `cl_alpha` is the finite-span lift slope.
   Elevons and ruddervators use `MIXING_GAIN`. The servo lag of an axis is the authority-weighted mean of its surfaces.
3. **Damping and stiffness.** Central differences of the wing moments give the rate damping (per body rate)
   and the static stiffness in pitch (per angle of attack) and yaw (per sideslip). A negative pitch stiffness (CG behind the neutral point)
   or a negative yaw stiffness with a fin stops `predict` with an error.
   The stiffness acts on the angle to the airflow, not on the attitude. After a pitch change, the lift turns the flight path to the new attitude,
   and the stiffness moment goes back to its trim value. The rate is `lift slope / (mass * airspeed)`, about 15 1/s for `plane` (side force for yaw).
4. **Plant.** One roll and one pitch plant at cruise. ArduPlane multiplies P, I and D by the square of `SCALING_SPEED / airspeed`
   and FF by that ratio, so each point has `ka * scaler^2`. The FF is (damping + stiffness / path rate) / ka at cruise, so the FF alone holds a steady rate in still air.
   Each point also has the six robust variants of the multirotor tuner: nominal, soft flex, stiff flex, extra delay, slow servo, and high authority with extra delay.
   The flex modes are at `min(50, 0.4 / dt)` and `min(100, 0.45 / dt)` Hz. They stay below the Nyquist frequency of the loop, so the loop sees them.
5. **Tune.** The tuner of Layer 2 tunes P, I, D, the filters and `1 / TCONST` on all points, inside `FW_MAX` (P up to 0.35, I up to 0.6, D up to 0.03) and
   `TCONST` 0.4 to 1.0 s. For a first flight it tries 0.70, 0.85 and 1.0 times the bandwidth and keeps the first that meets 45 deg and 6 dB.
6. **Yaw damper.** The ArduPlane yaw damper is a rate-only loop. `YAW2SRV_DAMP` is the largest of 0.5, 0.35, 0.25, 0.15 and 0.05 that meets the limits on all points.

A hybrid VTOL then gets the hover tune of the multirotor sequence for its rotors (`Q_A_*`), the transition values of `transition.py`
and the setup of its type (`Q_TILT_*` or `Q_TAILSIT_*`). The progress bar shows the fixed-wing tune as the first half and the hover tune as the second half.

### Large disturbances of a motor-only tailsitter

The margin checks are linear, at trim points. A motor-only tailsitter at cruise in QHOVER also meets a nonlinear case: the wing carries the weight, so an updraft or a pull-up takes the throttle demand to zero. In SITL (ArduPlane 4.7.3, `hwing`: `wing45` at 1.7 kg with the wing at 50 deg, 18 m/s) the tune that met every margin held a pitch limit cycle in a 4 m/s updraft: a 45 deg swing at 1.4 Hz, 114 deg/s RMS pitch rate. Two causes, two changes:

- **Throttle mix.** With `Q_A_THR_MIX_MAX` at its default 0.5 the mixer keeps little room for the attitude when the throttle demand is zero. `predict` exports 0.9 for a motor-only tailsitter: the attitude comes before the altitude. QSTABILIZE and QACRO use `Q_A_THR_MIX_MAN` instead (default 0.1), so `predict` exports 0.9 for it too. In SITL the same tune then holds the 4 m/s updraft at 1.9 deg RMS pitch error. The vehicle rises with the air (about 20 m in 7 s at 4 m/s): in forward flight the throttle cannot push it down.
- **Rate P at airspeed.** In a weak updraft (1 to 1.5 m/s) the throttle demand sits at the edge of zero and the loop changes from one side to the other. A rate integrator corner (rate I / rate P) near the crossover then holds a slow cycle (SITL, 1 m/s: 5.6 deg RMS error, 69 deg/s RMS rate). A floor on the roll and pitch rate P at airspeed, as a factor on the start rate P of the tuner, ends it: the tuner keeps the margins by lowering the corner (15 to 10 rad/s at 18 m/s) and the angle P (7 to 3). A cap on the corner alone, with or without a cap on the angle P, does worse: it slows the pull-up of a hard stop (6 to 14 deg RMS error against 3).

`predict` checks each tailsitter tune with `upset.py`: the 6-DoF plant of the SITL backend flown in time with a model of the QHOVER control (input shaping, the sqrt angle controller and its rate limits, the rate PIDs with IMAX and the limit flags, the mixer with the throttle mix, angle boost, the vertical position controller, the airspeed schedule of the script on a pitot along the wing chord with the SITL pitot model). The scenarios, at minimum mass (lowest throttle): updrafts of 1, 1.5, 2, 3, 4 and 5 m/s at cruise, a 6 m/s side gust at cruise, 6 m/s gusts in hover and a hard stop from cruise (full back stick for 4 s). With a payload range, the hard stop is also flown at maximum mass with the maximum-mass gains (the Lua adapter at full payload): the most inertia for the pull-up. The attitude error is the body-frame error to the shaped target, so a pitch near 90 deg does not distort it. The limits: 2.2 deg RMS attitude error in a disturbance, 6 deg RMS pitch error in the hard stop, 5 m lowest altitude (each scenario starts at 40 m; the plant stops on the ground, so a crash can look calm). A tune that fails is tuned again with the next rate P floor of `WING_LADDER` (no floor, 1.6 times the start rate P, then 2.2 times). A tune that misses the margin limits is not flown; the report shows it as "margins fail". The first tune that meets the margins and the check is the result. A first-flight tune of a motor-only tailsitter scales the hover gains only, so the check flies the full gains at airspeed. If none meets the check, `predict` keeps the best and says so in the report. The app then shows a warning, and the disturbance rows on the Tune tab are red. The report has a "Large disturbances" section with each scenario. The check adds 10 to 15 s per tune.

SITL check of the `hwing` result (rate P floor 2.2, guard on, no guard event): updrafts of 1 to 5 m/s at 1.7 to 2.3 deg RMS pitch error and 9 to 28 deg/s RMS rate; hard stop 2.0 deg (the tune with no floor: 11.1, stock gains: 24.9); side gust and hover gusts under 0.1 deg. The model reads about 1.5 deg low at a 1 m/s updraft, the edge of the cycle, so the limit is below the SITL level of a clean flight.

### Transitions of a motor-only tailsitter

`transition.py` sets the transition parameters. Each value below was flown in ArduPlane 4.7.3 SITL with `wing45`, `hwing` and `tandem`: transitions, and updrafts and gusts in FBWB and QHOVER. `ardumorph sitl` flies the transitions of a specification.

- **Forward transition.** The firmware ends the forward transition on the pitch angle (`Q_TAILSIT_ANGLE`) alone. It does not check the airspeed. A fast pitch-over gave the vehicle to fixed-wing control while it still hovered. TECS then demanded full throttle, the motors saturated, and the oscillation guard cut the pitch gains. `Q_TAILSIT_RAT_FW` is 10 to 20 deg/s, and `Q_TAILSIT_ANGLE` is the wing angle, up to 45 deg.
- **Back transition.** Until the nose is up, the firmware holds `Q_TAILSIT_THR_VT`, or hover or cruise throttle when it is -1. With hover throttle, the vehicle changes its speed into height. `predict` exports the actuator level for a quarter of hover thrust (`Propulsion.duty`, as `thrust_to_actuator` in the firmware). From 17 m/s the climb fell from 9.2 to 1.8 m (`wing45`) and from 6.7 to 2.5 m (`hwing`), with 0.3 m loss or less. The pitch rate peak at the end of the transition rose to 134 to 171 deg/s.
- **Throttle mix.** `Q_A_THR_MIX_MAX` (QHOVER, QLOITER) and `Q_A_THR_MIX_MAN` (QSTABILIZE, QACRO) are 0.9. See "Large disturbances of a motor-only tailsitter".

QuadPlane, tiltrotor and control-surface tailsitter transitions use the same module. The SITL JSON plant (`ardumorph/sitl.py`) reads servo channels from the exported `SERVOx_FUNCTION` mapping and models each servo as a rate-limited first-order actuator. It rotates rotor thrust and reaction-torque vectors for tricopter yaw servos, bicopter tilts, and tiltrotor nacelles. It computes prop-wash vane loads for SingleCopter and CoaxCopter frames. For fixed-wing surfaces (ailerons, elevator, rudder, elevons, ruddervators), it applies Glauert strip lift and pitching-moment changes with hinge-line drag. A single-rotor helicopter flies on `arducopter-heli` with an H1 swashplate (`SERVO1` roll, `SERVO2` pitch, `SERVO3` collective), a tail pitch servo and a governed head speed. The plant has first-order blade flapping behind the body rate, hub stiffness, thrust tilt above the CG, heave damping and a tail rotor. Tandem helicopters are not in the SITL plant.

### The parameter file without the Lua adapter

The parameter file has the minimum-mass set only.
Without the Lua adapter, the vehicle keeps this set at all masses.
At minimum mass, the margins meet the 45 deg and 6 dB limits.
At maximum mass, only the cross-case limits of 25 deg and 3 dB apply.
Use the Lua adapter when the vehicle carries payload.

## Layer 3: Lua adapter

Source: `ardumorph/lua/ardumorph.lua`. The script runs at 25 Hz.
All parameter changes are in RAM. A restart sets the parameter file values again.

When the vehicle is disarmed, the script sets the mass factor to 1 and the hover estimate to `u_max`. It also resets the oscillation guard and the CG trim.
Each flight thus starts with the maximum-mass gains.
The script estimates the mass only in flight. At lift-off with payload, the minimum-mass gains can be too weak to hold the moment of the payload.
Without payload, the maximum-mass gains are a cross case: they meet the cross-case limits of 25 deg and 3 dB.

A tune with the maiden factor from a calibrated specification also has a takeoff factor (`takeoff` in the DATA table).
The takeoff factor is 1 / (bandwidth factor), for example 1 / 0.70.
A calibrated specification has the three fields `prop.thrust_max_n`, `motor.tau_s` and `mass.inertia_kgm2` (`ardumorph calibrate` also writes `prop.torque_scale`).
The script uses this factor while the vehicle is armed on the ground and for 2 s after lift-off.
It multiplies roll and pitch rate P and angle P by this factor, and rate I by its square.
The loop thus has its full bandwidth at lift-off. The rate integrators start at zero.
With the maiden factor only, the P and D terms let an off-centre payload tilt the vehicle by up to 34 deg in SITL.
`predict` checks this set against all the margin limits. If it does not meet them, the takeoff factor is 1.
The first-flight tune, a specification without the three fields and vehicles with a wing have a takeoff factor of 1.
If you set `AMRF_ENABLE` to 1 in flight, the script did not see the lift-off. It then does not use the takeoff factor.

On ArduPlane, the firmware reports flight from approximately 0.3 s after arming, also on the ground.
Thus, on ArduPlane, the script counts lift-off when the vehicle is 1 m above home.
After that, the vehicle is in flight for the script while it is above 1 m or the firmware reports flight.
The mass estimate, the takeoff window, the CG trim and the 3 s delay of the oscillation guard use this lift-off.

### 1. Mixer

With `FRAME_CLASS` = 17, the script loads the mixer factors of Layer 1.

### 2. Mass schedule

The script estimates the hover throttle when the vehicle is armed, flying and in steady flight.
Steady flight: vertical acceleration less than 0.5 m/s^2 and tilt less than 10 deg.

```
hover   = low-pass (0.5 s) of  throttle * cos(tilt)
target  = clip( (hover - u_min) / (u_max - u_min), 0, 1 )
lambda  moves to target at a maximum rate of 0.5 per second
value   = low + lambda * (high - low)
```

`lambda` is the mass factor: 0 at minimum mass, 1 at maximum mass.
`u_min` and `u_max` are the hover throttles of the two mass cases.
`low` and `high` are the parameter values of the two mass cases.

Scheduled parameters: rate P, I, D, FLTD, FLTE and angle P of each axis, and `ATC_ACC_x_MAX`.
For a payload range or a wing, three more parameters follow the measured hover throttle directly:

- `MOT_THST_HOVER`: the hover throttle, limited to 0.125 to 0.6875.
- `PSC_D_ACC_P`: 0.1 times the hover throttle.
- `PSC_D_ACC_I`: 0.2 times the hover throttle.

For a fixed-mass multirotor, the script does not change these three parameters. The firmware learns `MOT_THST_HOVER` with `MOT_HOVER_LEARN` = 2.

### 3. Oscillation guard

The firmware calculates the slew rate of each rate controller output.
For each axis, the script keeps a level of the slew rate: a low-pass value with a time constant of 5 s. The level initializes after 1.0 s airborne (`OSC_WARMUP = 1.0 s`), avoiding ground-idle zero bias. The first value is 2 times `AMRF_OSC` at most, because it can be a spike of the lift-off.
The limit is 3 times the level, or `AMRF_OSC` if `AMRF_OSC` is higher.
The level updates only while the 1 s RMS body rate is below 6 deg/s. After a takeoff into wind there is no such time. Until the first quiet flight, the level comes from the slew rate while the axis moves slower than about 5 Hz (a gust). It is 0.6 of `AMRF_OSC` at most, so the limit is 9 at most.
A leaky timer (`osc_time`) counts up while the slew rate exceeds the limit and decays at `-dt` otherwise (so beating oscillations still trip the guard). When it reaches 1.5 s, the script cuts the gains of that axis. Past the 1.0 s airborne warmup, during severe divergence (0.2 s RMS body rate 45 deg/s or more and slew rate above 5 times the limit), the guard fast-trips in 0.4 s instead of 1.5 s. In the first 3 s after lift-off, the normal 1.5 s path does not count time. The normal path also counts only while the vehicle moves: 0.2 s RMS body rate above 6 deg/s. After one sharp gust the firmware slew-rate signal holds its peak for 0.3 s and decays with a 1 s time constant. In SITL (`tandem`, a 4 m/s updraft that stops in one step) it stayed above the limit for 1.55 s after the vehicle was calm, and the guard cut the pitch gains. With the motion check the guard does not trip in that flight. With 20 dB of extra loop gain it still trips on `quad5`, `quad10`, `hexa15` and `deadcat7`.
On ArduPlane the guard counts while the VTOL rate controller runs: a VTOL mode or Q assist (`quadplane:in_vtol_mode()` or `in_assisted_flight()`), whatever the throttle. At cruise in a VTOL mode, an updraft can take the throttle demand to zero while the rate controller still flies the vehicle. After 1 s of fixed-wing flight the guard restarts its warmup timer and its 3 s delay, so a back transition gets the same blanking as a lift-off. It keeps the slew-rate level of each axis. A shorter gap keeps the guard state.
A motors-only tailsitter has one more rule above half of its cruise airspeed: the slew rate alone does not count. The axis must also oscillate: its AC rate changes sign three times as in the fast trip, or its motion is faster than about 2.5 Hz. A commanded bank keeps the slew rate high for some seconds, because the propeller torque that rolls the vehicle is then at its limit. In this case the guard does not see a small oscillation from 23 to 27 Hz. Other vehicles do not have this rule.
The count of the gyro alone has three limits. The AC power must exceed the floor of 3 deg/s RMS, which grows with `AMRF_OSC` above its default 5. Raise `AMRF_OSC` before a SYSID chirp. The change of the AC rate between two updates must be 1.5 times the AC power or more, so only an oscillation above about 5 Hz counts. A gust moves the vehicle at 1 to 3 Hz, below the crossover of the loop, and gives 0.4 to 0.8. A cut then takes away the control that holds the vehicle. The earlier limit was 0.13 (1.4 Hz): in gusts, it cut the gains of 51 of 96 random vehicles on their first flight, and 38 fell or lost control. No vehicle without a cut did. A slower oscillation needs a high slew rate to count. Before the first quiet flight, the floor is 6 deg/s RMS: propeller vibration in wind is no oscillation. The level of the AC power starts after 0.5 s of continuous calm, so hover vibration of 3 to 6 deg/s RMS gives a level and no trip.
The fast trip tests each axis. The AC rate of that axis must reach 45 deg/s RMS, and its sign must change three times. The last change must be within 0.6 s, the change before it within 1.2 s and the first change within 1.8 s. A sign change counts only if the AC rate was above 22.5 deg/s on both sides, with 0.6 s or less between them. Hover vibration and small moves do not count. The slew rate must be above 5 times the limit. An oscillation of 1 Hz or more trips it. Below about 0.7 Hz, the sign changes are too far apart. One hard stick reversal has two sign changes: at the reversal and at the stop. A flip or one stick reversal does not fast-trip any axis. An oscillation of constant size trips after about 1.5 cycles plus 0.4 s. Two or more full-stick reversals without a pause can fast-trip an axis if the slew rate also stays above 5 times the limit.
The script samples at 25 Hz. An oscillation from 20 to 30 Hz looks like a slow motion in the gyro samples, so the gyro count does not see it. It needs a high slew rate to count. In SITL this delayed the first cut by up to 1.2 s. One vehicle at +12 dB (29 Hz, 34 deg/s at most) got no cut. An oscillation very near 25 Hz looks like a steady turn: the slew rate count then does not see movement.
The guard cuts in steps. The first trip of an axis sets the factor of that axis to 0.80. A fast trip as the first trip skips this step and sets 0.65. The second trip sets it to 0.65. Each later trip multiplies it by 0.7. The minimum is 0.25.
A cut stays until the disarm. The script has no recovery in flight. A recovery fixed none of the oscillations in the bench, and a false trip does not happen there.
The cut is the same for all causes. A cut of D alone for high-frequency noise was not added.
The tuner floor of angle P (3.0) applies to the value before the guard factor. The guard then multiplies angle P by the same factor as rate P, down to 0.5. Angle P does not stay at 3.0, and the angle loop stays below the rate crossover.
The script multiplies rate P, rate D, rate FF, and angle P by the factor, and rate I by the square of the factor.
The script sends the message `ArduMorph: <axis> osc, factor <value>, land and disarm` for each trip. `<axis>` is `RLL`, `PIT` or `YAW`.
The `AMRF` log message does not change. The `AMRG` log message has one row for each trip: `Axis` (`RLL`, `PIT` or `YAW`), `Why` and `Fac` (the new factor). `Why` is `slew` (the slew rate count), `ac` (the gyro count, with a low slew rate) or `fast` (the fast trip).

The guard is for a vehicle that has more loop gain than the model, for example from wrong specification data.
Gyro noise and rotor vibration give a high slew rate, but the body rate stays low. Thus they go into the level, and the guard does not operate.
An oscillation from too much loop gain moves the vehicle. Thus the level stops and the slew rate goes above the limit. Stick movements also stop the level.
The 1.0 s airborne warmup seeds the baseline from real hover vibration instead of ground-idle zeros, while the 3 s delay protects normal lift-off transients and the 0.4 s severe-divergence path catches runaway gain errors early.
The level does not learn from a slew rate above the limit. Such a slew rate does not count while the vehicle does not move.
Limit: if the vibration in the gyro signal is 6 deg/s RMS or more, the level stops, and the guard operates.
In SITL, this occurred on 1 of 3 vehicles with 3 times the vibration of the noise plant.
Set `AMRF_OSC` above the hover slew rate for such a vehicle.
The body rate cannot separate this vibration from an oscillation: an oscillation from too much loop gain gave the same RMS body rate.
The earlier guard had only the fixed limit `AMRF_OSC`. It operated on correct vehicles with much gyro noise or vibration.
The guard can still operate on a correct vehicle if the vibration increases suddenly. Thus the cut must not make a correct vehicle oscillate.
One factor on P, I and D does not obey this rule: it leaves 10 to 20 deg of phase margin.
The cut above moves the full loop down in frequency.
Refer to the 100 vehicles of [results.md](results.md). After a full cut to 0.25, their lowest model phase margin is 23 deg (31 deg after a cut to 0.4).
The minimum 0.25 (12 dB) and the gain margin of the first-flight tune (8.2 dB or more) are together 20 dB.
With the minimum 0.4, the oscillation from an inertia error of 10 times did not stop on 7 of 11 vehicles.
A vehicle with the minimum factor can hover and drop its payload. Some vehicles tip over if they take off with the full payload and this factor.
Thus the factor goes back to 1 when you disarm.

The hold time is 1.5 s because the firmware slew-rate signal stays high for approximately 1 s after one large step.

A SYSID chirp is an oscillation. Set `AMRF_OSC` to a very high value before a chirp flight.

### 4. CG trim

CG trim operates with `FRAME_CLASS` = 17, `AMRF_CG` = 1, in steady flight.
It moves the throttle factors until the steady roll and pitch demand is zero.

```
demand_lp = low-pass (2 s) of the roll or pitch mixer demand
c        += dt * demand_lp / (2 * throttle * 5 s)          limit: -0.3 to 0.3
raw_i     = max(0, T_i + 2 * c_roll * R_i + 2 * c_pitch * P_i)
norm      = (sum T_i / sum raw_i), capped so max_i(raw_i * norm) <= 1.0
th_scale  = (sum raw_i * norm) / sum T_i
throttle_factor_i = raw_i * norm
```

`T_i`, `R_i`, `P_i` are the throttle, roll and pitch factors of motor `i`.
When clamping `max_i(raw_i * norm) <= 1.0` shrinks collective authority (`th_scale < 1`), the script scales the measured throttle by `th_scale` when updating `hover` and `lambda` (so mass estimation stays unbiased), while writing `hover / max(th_scale, 0.5)` to `MOT_THST_HOVER` and `PSC_D_ACC_P/I` so they track the actual collective hover throttle.
The script loads new factors when `c_roll` or `c_pitch` is 0.001 or more away from the loaded value.

### 5. Feel dial

The feel dial is an RC channel with `RCx_OPTION` = 300.
At the low end the response is gentle. At the high end the response is the tuned response.

```
dial = (channel input + 1) / 2            0 = gentle, 1 = tuned
angle P       = tuned * (0.6 + 0.4 * dial)     minimum 3
ATC_ACC_x_MAX = tuned * (0.5 + 0.5 * dial)
ATC_INPUT_TC  = 0.15 * (2 - dial)
```

Without this channel, the dial is 1. Without RC input, the dial keeps its last value. If QuickTune is on and uses option 300 too, the channel is its switch, and the dial is 1.

### Script parameters

| Parameter | Default | Meaning |
|---|---|---|
| `AMRF_ENABLE` | 1 | 0 stops all parameter changes. The mixer stays loaded. A change to 1 in flight gives no takeoff factor. The script saves 0 when armed in AUTOTUNE or QAUTOTUNE. |
| `AMRF_OSC` | 5 (helicopter: 2) | Lowest slew rate limit of the oscillation guard. The limit is also 3 times the slew rate level in normal flight. Compare with `SRate` in the PID log messages. |
| `AMRF_CG` | 1 | 1 enables CG trim. |

The script writes the log message `AMRF` at 5 Hz: `Lam`, `Hov`, `GR`, `GP`, `GY`, `CgR`, `CgP`, `Dial`, `Spd`, `OscR`, `OscP`, `OscY`.
`Spd` is the airspeed of the schedule (0 for a vehicle without a wing) and `OscR/P/Y` are the learned oscillation-guard baseline slew rates.

## Differences from the research plan

| Research plan | ArduMorph |
|---|---|
| Loss from backpropagation through time rollouts. | The same loss, calculated in the frequency domain. A test compares it with the time simulation. |
| Each mass case tuned separately. | The two mass cases are tuned together, with cross-case limits of 25 deg and 3 dB. |
| Maiden factor of 0.70 on the gains. | A bandwidth factor of 0.70: rate P and angle P times 0.70, rate I times 0.49, rate D unchanged. |
| Oscillation guard from high-pass gyro energy, reaction in 100 ms. | The guard counts a high slew rate of the firmware, relative to its level in normal flight. It also counts a high AC body rate (the gyro minus its 1 Hz low-pass) that is an oscillation: the power of the change between two updates is 1.5 times the AC power or more (about 5 Hz). The script samples at 25 Hz. It holds for 1.5 s, then cuts the rate gains and angle P in steps. A cut stays until the disarm. |
| Frame stiffness class in the specification. | Not in the specification. Each tune is checked with a soft and a stiff arm mode. |
| Slew limit `ATC_RAT_x_SMAX` not set. | `predict` sets it from the tuned loop (section Slew limit of the rate controller). |
| Numbered Methodic Configurator files. | One parameter file in the same line format. |
| No rule for the gyro filter. | Half of the hover rotor frequency, minimum 20 Hz. |
| Integral gain not specified. | The optimizer starts with integral gain. This gives the solution with the lower cost. |
| `PSC` and acceleration limits from the surrogate model. | Direct formulas from hover throttle and authority. |
