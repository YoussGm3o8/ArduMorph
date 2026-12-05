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

- The ArduCopter SITL binary. Set `ARDUMORPH_SITL_BIN` to its path.
- A GPU that is free. The Gazebo window does not open correctly when another job uses all GPU memory.

## Run the demo

```sh
ardumorph view examples/quad10.toml
```

`python -m ardumorph.gazebo examples/quad10.toml` does the same.

In WSL2, Gazebo uses software rendering by default.
To render on an NVIDIA GPU, set these two variables before the command:

```sh
export GALLIUM_DRIVER=d3d12
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
```

`glxinfo -B` then shows `D3D12 (NVIDIA ...)` as the renderer.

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

The camera follows the vehicle.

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
- The flight data is in the SITL dataflash log (`local/sitl/gazebo/logs`), not in Gazebo.
