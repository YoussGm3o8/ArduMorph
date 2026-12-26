# Flight test

This procedure is for the first flight of a vehicle with ArduMorph parameters.
It also gives the validation flight that measures the stability margins.
For a vehicle with a wing, refer to [wing.md](wing.md). Winged vehicles also support `--first-flight` for uncalibrated maiden flights.

> **WARNING: Remove the propellers before all bench work. A motor can start at any time.**

> **WARNING: Fly in an open area. Keep people away from the vehicle. Obey the local flight rules.**

> **WARNING: ArduMorph calculates the gains from your specification file. Wrong data gives wrong gains. Check each value before the first flight.**

## 1. Prepare

1. Do the usual ArduCopter (or `arducopter-heli` for helicopters, or ArduPlane for winged/VTOL vehicles) setup: frame, accelerometer, compass, radio, ESC calibration, battery monitor, failsafes.
2. Run `ardumorph predict <spec> --first-flight -o out`. This makes the first-flight tune. In the app, click **First-flight tune** (refer to [guide.md](guide.md)).
3. Read `out/report.md`.
4. Make sure that the mass, hover throttle and thrust-to-weight values agree with the vehicle.
5. Read the stability margin table. The last two rows are the cross cases: the gains of one mass case at the other mass.
6. Read the bandwidth factor in the report: 0.70, 0.85 or 1.0. The tune multiplies rate P and angle P by this factor, and rate I by its square. The report shows no factor when it is 1.0.
7. If the report shows **Maiden factor active**, the vehicle is outside the training data. Be more careful in section 4.

## 2. Bench checks

1. Remove the propellers.
2. Load `out/ardumorph.param` with the ground station.
3. Copy `out/ardumorph.lua` to the `APM/scripts` folder on the SD card. The command `ardumorph upload` does steps 2 to 4, and you can undo it (refer to [guide.md](guide.md)).
4. Restart the flight controller.
5. Make sure that the message `ArduMorph adapter loaded` shows.
6. Do the motor test of the ground station (for helicopters on `arducopter-heli`, skip Motor Test and bench-verify swashplate cyclic/collective directions, pitch range, tail rotor direction, and head-speed governor blades-off).
7. Make sure that each motor number is at the position given in the specification file.
8. Make sure that each motor turns in the direction given in the specification file.
9. Verify battery voltage compensation: confirm `BATT_MONITOR` is configured, live pack voltage matches a multimeter, and `MOT_BAT_IDX` points to the flight battery so `MOT_BAT_VOLT_MAX`/`MIN` compensate for in-flight voltage sag.
10. If `esc.telemetry = true` (`INS_HNTCH_MODE = 3`), spin motors briefly props-off and confirm valid per-motor RPM telemetry (`ESC[x].RPM` or `RPM` in MAVLink Inspector) before flight—`INS_HNTCH_MODE = 3` is not exercised by SITL's JSON backend.

> **WARNING: With `FRAME_CLASS` = 17, the Lua script is the motor mixer. Do not fly if the message `ArduMorph adapter loaded` does not show.**

## 3. Logging

1. Make sure that `LOG_BITMASK` is 180223 on ArduCopter (bit 0, fast attitude, and bit 12, PID, added to the default 176126) or 1114111 on ArduPlane (all bits and bit 20, QuadPlane PID). The parameter file sets this value.
2. Make sure that the SD card has free space.

## 4. Maiden hover

Fly the first hover at minimum mass, without payload, with the first-flight tune of section 1.
This tune has more margin than the final tune. Thus small errors in the specification do no harm.

1. Install the propellers.
2. Select ALT_HOLD.
3. Arm the vehicle and take off to 5 m or higher. The calibration refuses a hover below 3 m: the ground changes the thrust.
4. Hover for **30 seconds (minimum 25 seconds airborne)**. The Lua script starts with the maximum-mass gains. After approximately 3 seconds of steady hover, it uses the minimum-mass gains.
   Fly in calm air: a wind that moves the vehicle more than the sticks do hides its response. If you feel more than a light breeze, wait.
5. Move the roll stick quickly from side to side, approximately half way, four times. Do the same with pitch, then with yaw.
6. Hover for a few seconds, then land.

Then make the final tune from the log of this flight:

```
ardumorph calibrate my-drone.toml 00000001.BIN
ardumorph predict my-drone_calibrated.toml
```

In the app, click **Calibrate from log…**, then **Final tune**.
Read the warnings. If one tells you to move the battery, move it and fly the hover again. Do this before the first forward flight of a tailsitter.
The log must have the RATE messages at the loop rate. The `LOG_BITMASK` value of section 3 gives them.
If the log has `BAT` messages and the current changes enough in the hover, `calibrate` also writes `battery.resistance_mohm` (it keeps a value that you gave). The report then shows the pack sag from your pack. The gains do not change.

Hover-log calibration supports multirotors, VTOLs, tailsitters and helicopters. On a tandem helicopter it corrects the roll and the yaw, but not the pitch inertia: measure that value or take it from CAD. On vane, tilt-servo, and helicopter frames, `motor.tau_s` stays unchanged. When yaw does not come from motor torque, the yaw error updates `Izz` instead of `prop.torque_scale`. Helicopters calibrate `mass.inertia_kgm2` only.
The calibration stops with a message if the log is too short or has too little stick movement, or if the wind hides the response of the roll or the pitch.
It uses only the part of the hover where the stick of each axis moves, so wind before and after the stick movements does no harm. If one large movement hides the others, it uses the whole hover.
It also stops if the log does not agree with the specification.

If the vehicle oscillates:

1. Land immediately and disarm.
2. Read the ground station messages. The oscillation guard sends `ArduMorph: <axis> osc, factor <value>, land and disarm` when it decreases the gains of an axis. `<axis>` is `RLL`, `PIT` or `YAW`.
3. Check the specification file. If you can, measure `motor.tau_s`, `mass.inertia_kgm2` and `prop.thrust_max_n`. Then run `predict` again.

The oscillation guard has three counts for each axis. [method.md](method.md), Layer 3, gives the details.

- **Slew rate.** The slew rate of the rate controller output (`SRate` in the PID messages) is above 3 times its level in normal flight, and above `AMRF_OSC`. The body rate is above 6 deg/s RMS. This count trips after 1.5 s.
- **Gyro.** The body rate of the axis oscillates above 5 Hz and 3 deg/s RMS, and above 3 times its level in calm flight. A gust moves the vehicle more slowly and does not trip the guard. This count also trips after 1.5 s.
- **Severe oscillation.** The slew rate is above 5 times the limit and the axis oscillates at 45 deg/s RMS or more. This count trips after 0.4 s.

Gyro noise and rotor vibration give a high slew rate, but the vehicle does not move. Thus they do not trip the guard.
The first two counts wait for 3 s after lift-off, and for 0.5 s after a stick movement or a fast turn.

The first trip sets the gain factor of the axis to 0.80, and the second trip sets it to 0.65. A severe oscillation goes directly to 0.65.
Each later trip multiplies the factor by 0.7. The minimum factor is 0.25.
The factor applies to rate P, rate D, rate FF and angle P. Rate I gets the square of the factor.
A cut stays until you disarm.

> **WARNING: Do not take off again before you disarm. With the minimum factor, some vehicles tip over at takeoff with a payload.**

Do not fly again before you find the cause of a guard message:

- The body rate oscillated with a large amplitude, or the amplitude increased. The vehicle has more loop gain than the model.
  This is also the cause if the oscillation continued with the minimum factor. Correct the specification file. Do not increase `AMRF_OSC`.
- The body rate had only a small, steady signal at high frequency (some deg/s), and the gain cut changed it only a little. The cause is vibration in the gyro signal.
  Balance or replace the propellers and check the notch filter. If the vibration does not decrease, set `AMRF_OSC` to 1.5 times the hover value of `SRate` in the PID messages.

To stop all parameter changes of the Lua script, set `AMRF_ENABLE` to 0.
The parameters then stay at their last values. A restart sets the parameter file values again.
If you set `AMRF_ENABLE` to 1 in flight, the script does not use the takeoff gains of section 5.

AutoTune after ArduMorph: when you are armed in `AUTOTUNE` (or `QAUTOTUNE`), the script saves `AMRF_ENABLE = 0` and stops all parameter changes.
AutoTune then tunes one mass only, and there is no mass schedule and no oscillation guard.
In SITL, AutoTune from the ArduMorph gains gave 1.3 to 2.0 times the disturbance-rejection bandwidth, but a phase margin of 17 to 31 deg.
The settle time after a payload drop increased from 0.3 to 0.8 s to 1.0 to 2.5 s. In three of nine test flights, the vehicle touched the ground in a chirp.
To use the ArduMorph gains again, set `AMRF_ENABLE` to 1 and restart.

QuickTune (the applet `VTOL-quicktune.lua` with `QUIK_ENABLE`, or the `QWIK_ENABLE` of ArduPlane) also writes the rate gains, and its save stores them. The script saves `AMRF_ENABLE = 0` when you are armed and flying, `QUIK_ENABLE` or `QWIK_ENABLE` is 1 or more, and its RC switch is at the tune or save position. Switch low gives no change. The gains that QuickTune saved then stay. To use the ArduMorph gains again, set `AMRF_ENABLE` to 1. The script then writes all of its gains again. Set `QUIK_RC_FUNC` to an option other than 300: the feel dial uses 300, and a dial that is not low looks like the tune switch.

## 5. Payload flight

1. Attach the payload.
2. Take off and hover for 30 seconds.
3. Give small roll, pitch and yaw inputs.
4. Land.
5. Open the log. The `AMRF` message shows the mass factor `Lam`: 0 at minimum mass, 1 at maximum mass.

Each flight starts with the maximum-mass gains. The Lua script sets the mass factor to 1 when you disarm.
In steady hover, the mass schedule moves to the gains for the measured mass in approximately 3 seconds.
Keep the first seconds of each flight smooth.

The report of a calibrated tune can show **Maiden factor active**. Then the takeoff gains apply to roll and pitch: the full loop bandwidth.
The script uses them while the vehicle is armed on the ground and for 2 seconds after lift-off. The report then gives this in a line.

> **WARNING: Do not fly with payload if the Lua script does not run. The parameter file has the minimum-mass gains only. At maximum mass, their margins can be as low as 25 deg and 3 dB. At takeoff, these gains can be too weak to hold the moment of the payload.**

Optional: assign `RCx_OPTION` = 300 to a spare RC channel. This channel is the feel dial.
Low is the gentle response. High is the tuned response.

## 6. Validation flight (SYSID chirp)

This flight measures the open-loop response of each axis.
Do it only after sections 4 and 5 show stable flight.
Do the chirps for each mass case. A log must not have two chirps on the same axis.

### Settings

Get rate P, authority and hover throttle from `report.md`, for the mass case and the axis.

```
crossover (Hz) = rate P * authority / (2 * pi)
```

| Parameter | Value |
|---|---|
| `SID_AXIS` | 10 for roll, 11 for pitch, 12 for yaw (mixer axes). |
| `SID_MAGNITUDE` | The smaller of these two values: 0.3 times the hover throttle (if the hover throttle is more than 0.5, 0.3 times (1 - hover throttle)), and 0.15 times rate P times angle P of the axis. The second value keeps the lean angle below approximately 9 deg. |
| `SID_F_START_HZ` | 0.15 times the crossover. Minimum 0.2. |
| `SID_F_STOP_HZ` | 12 times the crossover. Maximum 100. |
| `SID_T_REC` | 12 divided by `SID_F_START_HZ`. Minimum 20 s, maximum 40 s. |
| `SID_T_FADE_IN` | 2 |
| `SID_T_FADE_OUT` | 1 |

### Procedure

1. Record the value of `AMRF_OSC`. The default is 5 (helicopters: 2).
2. Set `AMRF_OSC` to 1000000. A chirp is an oscillation. Without this value, the oscillation guard decreases the gains during the measurement.
3. Set the `SID` parameters for the first axis.
4. Take off in STABILIZE and hover at 5 m or more.
5. Hover for 10 seconds. The mass schedule must be steady before the chirp.
6. Switch to System ID (mode 25). The firmware accepts this mode only from a manual-throttle mode in flight.
7. Hold the altitude with the throttle stick. Do not move the other sticks.
8. Wait until the chirp is complete.
9. Switch back to STABILIZE.
10. Land and disarm. Set `SID_AXIS` for the next axis and do steps 4 to 9 again.
11. After the last chirp flight, set `AMRF_OSC` back to the recorded value.

> **WARNING: The oscillation guard is off while `AMRF_OSC` is 1000000. Set it back before the next normal flight.**

> **WARNING: The chirp shakes the vehicle. If the motion increases, switch to STABILIZE immediately and land.**

### Plane in forward flight

This flight measures the roll and pitch loops of the control surfaces. It needs no Lua script change.

The standard ArduPlane 4.7 firmware does not have system identification: `AP_PLANE_SYSTEMID_ENABLED` is on in SITL only.
Build a firmware for your board with **Enable systemID support** (Plane) on the [ArduPilot custom build server](https://custom.ardupilot.org). The option needs QuadPlane support.
Without it, the `SID_AXIS` parameters do not exist.

1. Set `SID_AXIS` to 22 (roll) or 23 (pitch), `SID_MAGNITUDE` to 3 (degrees), `SID_F_START_HZ` to 0.1, `SID_F_STOP_HZ` to 20 (8 for a 50 Hz loop) and `SID_T_REC` to 120.
2. Set `RCx_OPTION` to 184 for a two-position switch.
3. Fly level in CRUISE at 100 m or more, in calm air, with 3 km of free space ahead.
4. Set the switch to high. Do not move the sticks. The chirp stops after 120 s.
5. Set the switch to low. Land and set the other axis.

> **WARNING: The chirp moves the nose and the wings. If the motion increases, set the switch to low and fly in MANUAL or FBWA.**

## 7. Analyze the log

1. Copy the dataflash log (`.BIN`) from the SD card.
2. Run:

    ```
    ardumorph analyze <log.BIN>
    ```

3. Read the line for each axis. It shows the rate error, the command noise and the measured margins.

The analysis reads the chirp settings from the log (`SIDS` message). It uses the band from 1.5 times `SID_F_START_HZ` to 0.9 times `SID_F_STOP_HZ`.
If the lean angle goes above the limit, the firmware stops the chirp (`SystemID Stopped` message). Decrease `SID_MAGNITUDE` and fly again.

| Output | Meaning |
|---|---|
| `no SYSID chirp` | The log has no mixer chirp on this axis. |
| `gain margin inf dB` | The response does not go through -180 deg in the band. The gain margin is larger than the band can show. |
| `error: the measured band has no gain crossover` | The loop crossover is outside the band. The log cannot give the margins. |
| `error: the log lost N% of the rows in the chirp` | The logger was too slow and lost more than 1% of the rows. Use a faster SD card and fly the chirp again. |
| `error: the log has N chirps on <axis>` | The log has more than one chirp on an axis. Use one chirp for each axis in a log. |

The analysis accepts a log that lost 1% or less of the rows in a chirp. Lost rows can change a margin by approximately 4 deg and 1 dB.

Pass limits:

| Value | Limit |
|---|---|
| Phase margin | 45 deg or more |
| Gain margin | 6 dB or more |

If an axis does not pass, correct the specification file with measured data and run `predict` again.
Do not fly the payload mission with a margin below the limit.
