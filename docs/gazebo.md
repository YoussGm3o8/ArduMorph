# Watch a test flight in Gazebo

The `ardumorph view` command shows an ArduMorph SITL flight in Gazebo.
You see the vehicle fly, the roll and pitch doublets, and the payload drop.

Gazebo is a viewer only.
The ArduMorph plant (`ardumorph/sitl.py`) calculates the physics.
ArduCopter SITL flies the vehicle with the predicted parameters and the Lua script.

## Requirements

- Linux or WSL2 with a display (WSLg on Windows 11).
- Gazebo Harmonic with its Python bindings:

    ```sh
    sudo apt install gz-harmonic python3-gz-transport13 python3-gz-msgs10
    ```

- Python SITL dependencies (`pymavlink`): run `uv sync --extra sitl`.
- The ArduCopter SITL binary. Set `ARDUMORPH_SITL_BIN` to its path.
- A free GPU. The Gazebo window does not open correctly when another job uses all GPU memory.

## Run the demo

```sh
ardumorph view examples/quad10.toml
```

In WSL2, the command selects the D3D12 graphics driver and an NVIDIA GPU (`GALLIUM_DRIVER`, `MESA_D3D12_DEFAULT_ADAPTER_NAME`).
Without these variables, Gazebo draws in software and the window is slow.
If you set the variables before the command, the command keeps your values.

The command does these steps:

1. It makes the parameters and the Lua script for the airframe.
2. It starts Gazebo with a model of the airframe and a payload box.
3. It starts SITL. The first 45 seconds on the ground run at 10 times speed.
4. It flies the demo at real-time speed.

## What you see

| Part | Looks like |
|---|---|
| Body | Grey box with a yellow block at the front |
| Rotors | Discs. Red turns counter-clockwise. Blue turns clockwise. |
| Battery | Black box |
| Payload | Green box |

The flight sequence is:

1. Takeoff to 10 m with the payload.
2. Hover for 10 seconds. The Lua script measures the payload mass.
3. Roll doublet, then pitch doublet.
4. Payload drop. The green box falls to the ground.
5. Hover for 10 seconds. The Lua script goes back to the low-mass gains.
6. Roll doublet, then pitch doublet.
7. Descent and landing.

The camera is free: move it with the mouse. It starts with a view of the full scene.
With `--follow`, the camera follows the vehicle.

## Compare ArduMorph with a baseline

```sh
ardumorph view examples/quad10.toml --compare amc
```

The command shows two vehicles of the same airframe, side by side:

| Colour | Parameter set |
|---|---|
| Green | ArduMorph, with the Lua adapter. |
| Orange | The baseline. |

| Baseline | Meaning |
|---|---|
| `amc` | ArduCopter default gains with the propeller-size rules of ArduPilot Methodic Configurator. |
| `quicktune` | As `amc`, then the gains from the ArduPilot quicktune script at maximum mass. The tune flight has no window and takes some minutes. |
| `fixed` | The ArduMorph gains for the middle mass, with no script. |

The two vehicles follow the same course in GUIDED mode and start at the same time. A blue line on the ground shows the course.

1. Takeoff to 12 m with the payload.
2. A straight part at 8 m/s, then a slalom.
3. A half turn. The payload drops at speed at the start of the straight part to the south.
4. The slalom again without the payload, and a stop.
5. Descent and landing.

The command then prints a comparison from the flight data.

| Option | Function |
|---|---|
| `--follow` | The camera follows the first vehicle. |
| `--flex` | The two airframes have an arm bending mode. The plain simulation has a rigid airframe. |
| `--stock-frame CLASS,TYPE` | With `amc`: the baseline uses this standard ArduPilot mixer and no script. Use it for an airframe that has no standard frame. |

Examples (ArduMorph / baseline):

| Quantity | `hexa15`, `amc` | `quad10`, `amc` | `quad5`, `amc` | `tquad`, `amc`, stock plus mixer |
|---|---|---|---|---|
| Rate error with payload (deg/s RMS) | 2.5 / 6.8 | 1.5 / 2.0 | 0.7 / 0.5 | 3.4 / 6.2 |
| Rate error without payload (deg/s RMS) | 1.6 / 2.9 | 0.9 / 1.1 | 0.5 / 0.3 | 2.7 / 2.9 |
| Body rate after the drop, peak (deg/s) | 35 / 62 | 39 / 44 | 53 / 39 | 38 / 62 |
| Altitude change after the drop (m) | 0.28 / 0.91 | 0.31 / 0.84 | 0.19 / 0.09 | 0.26 / 0.72 |

The two vehicles fly the same path: the position controller of the firmware is the same for the two.
The differences are in the attitude control and at the payload drop.
The default gains are good for a 10 inch quad. In this simulation they give lower numbers than ArduMorph on a 5 inch quad.
The reason: the plant is rigid and has no gyro noise, so high gains fly well.
ArduMorph is better on the large vehicle and on the airframe with no standard frame.
`tquad` is a plus quad with a long rear arm. Its baseline flies with the standard plus mixer (`--stock-frame 1,0`).

The numbers are from ArduCopter 4.7.3, one flight each (2026-12-26). They come from the flight simulation and not from Gazebo, which only shows the vehicles. Run the command for the numbers of your vehicle.

The comparison is for vehicles without a wing.

## Use the viewer in your own flight script

Start the viewer before the SITL:

```python
from ardumorph import gazebo, sitl

with gazebo.Viewer(vehicle, run_dir) as viewer:
    with sitl.Sitl(vehicle, run_dir, values, script, speedup=1) as s:
        viewer.follow(s.airframe)
        s.takeoff(10)
```

## Limits

- Gazebo does not calculate forces. Objects in the Gazebo world do not touch the vehicle.
- The model is made from the specification: boxes, arms and discs. The rotor discs do not turn.
- The payload falls without drag and without rotation.
- The pose update rate is 50 Hz of wall time. At a simulation speed above 1, motion looks coarse.
- The flight data is in the SITL dataflash log, not in Gazebo. The log is in `local/sitl/gazebo/logs`, or in `local/sitl/gazebo_compare` with `--compare`.
