# ArduMorph

ArduMorph calculates the tuning parameters of an ArduPilot vehicle from its hardware data.
You give the frame, the weight, the motors, the propellers and the battery.
ArduMorph gives a parameter file and an onboard Lua script.
You do not need tuning flights before the first hover.

- **Multirotors** on ArduCopter 4.7: quad, hexa, octa, coaxial and custom layouts.
- **Tailsitters with a wing** on ArduPlane 4.7 (QuadPlane, motors only).
- **Payload changes in flight**: the Lua script changes the gains when the mass changes.

ArduMorph keeps the standard ArduPilot control loops. It sets their parameters only.

[Open the browser app](https://youssgm3o8.github.io/ArduMorph/app/){ .md-button .md-button--primary }
[Install](install.md){ .md-button }

![The ArduMorph app with a first-flight tune](images/app-tune.png)

!!! warning "Beta"
    All results come from simulation (ArduPilot SITL). No real vehicle has flown an ArduMorph tune yet.
    Do the first flight as the [flight test](flight-test.md) page tells you. A wrong value in the specification gives wrong gains.

## How it works

| Layer | Name | Function |
|---|---|---|
| 1 | Physics model | Calculates the inertia, the mixer, the hover throttle, the motor lag and the filters from the specification. |
| 2 | Tuner | A trained model gives the start gains. An optimizer refines them for the vehicle. It checks the stability margins at the minimum and the maximum mass. |
| 3 | Lua adapter | Runs on the flight controller. It changes the gains with the mass and the airspeed, stops an oscillation, and trims the centre of gravity. |

## The procedure

1. Describe the vehicle in [the app](guide.md) or in a [specification file](spec.md).
2. Make the first-flight tune. Load the parameter file and the Lua script.
3. Fly one hover with stick movements. Refer to [Flight test](flight-test.md).
4. Give the log of that hover to ArduMorph. It corrects the specification with the measured values.
5. Make the final tune and load it.

A vehicle with a wing has no first-flight tune and no calibration. Refer to [Vehicles with a wing](wing.md).

## Results in simulation

| Test | Result |
|---|---|
| 100 unseen multirotors, phase margin of 45 deg or more on all axes at both masses | 100 of 100. Lowest: 48.7 deg. |
| Random vehicles with a wing: accepted, flown, and all margin limits met | 31 of 34 flights. |
| Model against firmware, five example frames | Gain within 0.32 dB, phase within 4.9 deg near crossover. |
| Recovery after a 50% payload drop, target 0.2 s | Median 0.41 s. Target not met. |

The details are in [Measured results](results.md).
