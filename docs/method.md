# Method

ArduMorph has three layers.
Layer 1 makes a physical model of the airframe.
Layer 2 calculates the control parameters for that model.
Layer 3 is a Lua script that adjusts the parameters in flight.

Terms:

- **Mass case:** the vehicle at one takeoff mass. There are two: minimum mass and maximum mass.
- **Axis:** roll, pitch or yaw. Each axis is tuned as a separate loop.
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

- **No `[frame]` section:** `F = pinv(B)`. Each of the roll, pitch and yaw columns is scaled to a maximum of 0.5. The throttle column is scaled to a maximum of 1.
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
The resistance factor is a bench value. It does not include battery voltage sag.
The resistance factor includes the hot winding, the ESC and the battery.

Rotor speed `w` at ESC duty `u` is the solution of:

```
u * V = R * (Kv * k_q * w^2 + I0) + w / Kv        (Kv in rad/s per V)
```

If `prop.thrust_max_n` is given, `k_t` is multiplied by a scale. Thrust at full duty is then equal to the measured value.
`k_q` does not change, so the rotor speed stays as modelled.
A scale below 0.5 or above 2 is an error.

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

`w_h` is the rotor speed in hover. `motor.tau_s` replaces `tau_m` if it is given.
`sat` is the mixer command that is available in hover before a motor saturates.

### Filter seeds

| Parameter | Value |
|---|---|
| `INS_GYRO_FILTER` | Half of the hover rotor frequency at minimum mass, as an integer. Minimum 20 Hz. |
| `ATC_RAT_x_FLTT` | Half of `INS_GYRO_FILTER`. Maximum 100 Hz for roll and pitch, 50 Hz for yaw. |
| `INS_HNTCH_ENABLE` | 1. |
| `INS_HNTCH_MODE` | 3 with ESC telemetry, 1 without. |
| `INS_HNTCH_FREQ` | Mode 1: hover rotor frequency at minimum mass. Mode 3: half of it, minimum 10 Hz. |
| `INS_HNTCH_REF` | Mode 1: hover throttle at minimum mass. Mode 3: 1. |
| `INS_HNTCH_BW` | Half of `INS_HNTCH_FREQ`. |
| `INS_HNTCH_ATT` | 40 dB. |
| `INS_HNTCH_HMNCS` | Rotation frequency and blade-pass frequency. |

In mode 1 the firmware moves the notch with the square root of throttle divided by `INS_HNTCH_REF`.
The SITL physics model has no ESC telemetry. SITL flights always use the mode 1 values.

### Direct parameters

| Parameter | Value |
|---|---|
| `MOT_THST_HOVER` | `x_h`, limited to 0.125 to 0.6875 as in the firmware. The report tells you when the value is at the minimum. |
| `MOT_THST_EXPO` | See Propulsion. |
| `MOT_HOVER_LEARN` | 0. The Lua adapter sets the hover throttle. |
| `MOT_SPIN_MIN`, `MOT_SPIN_MAX` | 0.15, 0.95. |
| `MOT_BAT_VOLT_MAX`, `MOT_BAT_VOLT_MIN` | `cells * cell_v_max`, `cells * cell_v_min`. |
| `PSC_D_ACC_P`, `PSC_D_ACC_I` | 0.1 and 0.2 times `MOT_THST_HOVER`. |
| `ATC_ACC_R_MAX`, `ATC_ACC_P_MAX`, `ATC_ACC_Y_MAX` | `0.5 * ka * sat`. Maximum 1800, 1800 and 720 deg/s^2. |
| `ATC_INPUT_TC` | 0.15 s. |
| `SCR_ENABLE`, `SCR_HEAP_SIZE` | 1, 204800. |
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
     tau_loop = 1.5 / 400 s,   tau_filt = sqrt(2) / (2 pi * INS_GYRO_FILTER)
```

The morphology encoding `mu` maps each value to the range -1 to 1:

```
mu_j = clip( 2 * (ln g_j - ln lo_j) / (ln hi_j - ln lo_j) - 1,  -1,  1 )
```

`lo_j` and `hi_j` are the smallest and largest values in the training data.

## Layer 2: meta-tuner

Sources: `ardumorph/sim.py`, `tune.py`, `surrogate.py`, `predict.py`.

### Loop model

The model is one axis of the ArduCopter 4.7 attitude controller at 400 Hz:

- Rate loop: `AC_PID` with target filter (FLTT), error filter (FLTE), D filter (FLTD) and integrator limit 0.5.
- Angle loop: angle P with the square-root controller.
- Input shaping of stabilize mode with `ATC_INPUT_TC`.

The plant is:

```
command -> delay 2 ms -> thrust lag 1 / (tau_m s + 1) -> ka -> rate -> angle
yaw only: torque lead (1 + tau_z s)
gyro = rate + arm bending mode -> harmonic notch -> 2-pole low-pass (INS_GYRO_FILTER)
```

The plant is linear between loop steps. The discrete model is exact.

### Robust plant variants

Each axis is checked with four plant variants:

| Variant | Change |
|---|---|
| Nominal | None. |
| Soft arm mode | Bending mode at `15 / arm length` Hz. |
| Stiff arm mode | Bending mode at two times the soft frequency. |
| More delay | One more loop of delay (2.5 ms). |

Arm length is in metres. The bending mode has a damping ratio of 0.03.
Its peak is 3 times the rigid response, out of phase.

### Tuned parameters and bounds

| Parameter | Roll and pitch | Yaw |
|---|---|---|
| Rate P | 0.002 to 0.5 | 0.02 to 2.5 |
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

The command step is the change of the mixer command in one loop step.
The cost is calculated from the frequency response of the closed loop (Parseval).
It is equal to the cost of a time simulation of the same loop.

### Stability margins

The margins use the open-loop response `L`. The loop is broken at the mixer input, and the angle loop is closed.
A SYSID mixer chirp (`SID_AXIS` 10, 11, 12) measures the same response.

- **Phase margin:** the phase distance of `L` from -180 deg where `|L|` = 1.
- **Gain margin:** the gain distance of `L` from 1 where the phase is -180 deg, in the two directions.
- **Stability:** a Nyquist count on `1 + L`.

`L` is calculated at 384 frequencies from 0.05 Hz to 200 Hz.
The margin of an axis is the smallest margin of the four plant variants.

| | Phase margin | Gain margin |
|---|---|---|
| Optimizer target | 50 deg | 7 dB |
| Acceptance limit | 45 deg | 6 dB |
| Optimizer target, cross case | 30 deg | 4 dB |
| Acceptance limit, cross case | 25 deg | 3 dB |

### Joint tuning and cross cases

The two mass cases of a vehicle are tuned together.
The vehicle is in a cross case in these conditions:

- For some seconds after a payload change, until the mass schedule follows.
- At takeoff with payload. Each flight starts with the minimum-mass gains.
- At all times if the Lua adapter is off.

Each gain set must thus be stable on the vehicle at the other mass.
The cross-case margins use the four plant variants of the other mass case.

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
- After each step, the variables are set back inside the bounds.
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
Each airframe goes through Layer 1 and the joint optimizer. Airframes that are not inside the limits are removed.

The model learns the logarithm of these dimensionless groups:

```
P * ka * tau_m,   (I / P) * tau_m,   D / (P * tau_m),   FLTD * tau_m,   FLTE * tau_m,   angle P * tau_m
```

The model is an ensemble of 5 networks (7 inputs, two hidden layers of 64, 14 outputs).
Each network is trained on a bootstrap sample. The output is the mean of the 5 networks.

### Out-of-distribution rule and maiden factor

A vehicle is out of distribution if one of these is true:

- A morphology invariant is outside the range of the training data.
- The spread of the 5 networks is more than the 99th percentile of the spread on held-out data.

Then the **maiden factor** applies. It is a bandwidth factor of 0.70:

| Parameter | Factor |
|---|---|
| Rate P | 0.70 |
| Rate I | 0.49 |
| Rate D | 1 |
| Angle P | 0.70 |

No value goes below its lower limit.
This scaling moves the full loop down in frequency and keeps its shape.
A cut of rate P, I and D by the same factor decreases the phase margin. Thus ArduMorph does not use it.
The report shows when the maiden factor is active.

### The `predict` sequence

1. Layer 1 makes the model of the two mass cases.
2. The surrogate model gives start parameters.
3. The joint optimizer refines them.
4. The maiden factor is applied if the vehicle is out of distribution.
5. Seven margin checks are made:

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

6. If a check fails, `predict` stops with an error. No files are written.
   The error shows all margins. A smaller payload range (`mass.max_kg`) makes the two mass cases closer.
7. The parameter file gets the minimum-mass set. The Lua script gets the two sets.

### The parameter file without the Lua adapter

The parameter file has the minimum-mass set only.
Without the Lua adapter, the vehicle keeps this set at all masses.
At minimum mass, the margins meet the 45 deg and 6 dB limits.
At maximum mass, only the cross-case limits of 25 deg and 3 dB apply.
Use the Lua adapter when the vehicle carries payload.

## Layer 3: Lua adapter

Source: `ardumorph/lua/ardumorph.lua`. The script runs at 25 Hz.
All parameter changes are in RAM. A restart sets the parameter file values again.

When the vehicle is disarmed, the script resets the mass factor, the hover estimate, the oscillation guard and the CG trim.
Each flight thus starts with the minimum-mass gains.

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

Scheduled parameters: rate P, I, D, FLTD, FLTE and angle P of each axis, `ATC_ACC_x_MAX`, `MOT_THST_HOVER`, `PSC_D_ACC_P`, `PSC_D_ACC_I`.

### 3. Oscillation guard

The firmware calculates the slew rate of each rate controller output.
If the slew rate of an axis is more than `AMRF_OSC` for 1.5 s, the script cuts the gains of that axis.
The guard factor is 0.7 after the first event. Each new event multiplies it by 0.7 again. The minimum is 0.4.
The script multiplies rate P, rate D and angle P by the factor, and rate I by the square of the factor. Angle P stays at 3 or more.
The script sends a message for each event. The factor stays until disarm.

The guard is for a vehicle that has more loop gain than the model, for example from wrong specification data.
The guard can also operate on a correct vehicle with much gyro noise or vibration (refer to sections 3 and 4 of [results.md](results.md)).
Thus the cut must not make a correct vehicle oscillate. One factor on P, I and D does not agree with this: it leaves 10 to 20 deg of phase margin.
The cut above moves the full loop down in frequency. On the 100 vehicles of results.md, the lowest model phase margin after a full cut is 31 deg.

The hold time is 1.5 s because the firmware slew-rate signal stays high for approximately 1 s after one large step.

A SYSID chirp is an oscillation. Set `AMRF_OSC` to a very high value before a chirp flight.

### 4. CG trim

CG trim operates with `FRAME_CLASS` = 17, `AMRF_CG` = 1, in steady flight.
It moves the throttle factors until the steady roll and pitch demand is zero.

```
demand_lp = low-pass (2 s) of the roll or pitch mixer demand
c        += dt * demand_lp / (2 * throttle * 5 s)          limit: -0.3 to 0.3
throttle_factor_i = T_i * (1 + 2 * c_roll * R_i + 2 * c_pitch * P_i)
```

`T_i`, `R_i`, `P_i` are the throttle, roll and pitch factors of motor `i`.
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

Without this channel, the dial is 1.

### Script parameters

| Parameter | Default | Meaning |
|---|---|---|
| `AMRF_ENABLE` | 1 | 0 stops all parameter changes. The mixer stays loaded. |
| `AMRF_OSC` | 5 | Slew rate limit of the oscillation guard. Compare with `SRate` in the PID log messages. |
| `AMRF_CG` | 1 | 1 enables CG trim. |

The script writes the log message `AMRF` at 5 Hz: `Lam`, `Hov`, `GR`, `GP`, `GY`, `CgR`, `CgP`, `Dial`.

## Differences from the research plan

| Research plan | ArduMorph |
|---|---|
| Loss from backpropagation through time rollouts. | The same loss, calculated in the frequency domain. A test compares it with the time simulation. |
| Each mass case tuned separately. | The two mass cases are tuned together, with cross-case limits of 25 deg and 3 dB. |
| Maiden factor of 0.70 on the gains. | A bandwidth factor of 0.70: rate P and angle P times 0.70, rate I times 0.49, rate D unchanged. |
| Oscillation guard from high-pass gyro energy, reaction in 100 ms. | The guard uses the firmware slew-rate signal. A 25 Hz script cannot measure fast oscillation. It holds for 1.5 s, then cuts the rate gains and angle P. The cut stays until disarm. |
| Frame stiffness class in the specification. | Not in the specification. Each tune is checked with a soft and a stiff arm mode. |
| Slew limit `ATC_RAT_x_SMAX` set. | Stays at 0, the firmware default. |
| Numbered Methodic Configurator files. | One parameter file in the same line format. |
| No rule for the gyro filter. | Half of the hover rotor frequency, minimum 20 Hz. |
| Integral gain not specified. | The optimizer starts with integral gain. This gives the solution with the lower cost. |
| `PSC` and acceleration limits from the surrogate model. | Direct formulas from hover throttle and authority. |
