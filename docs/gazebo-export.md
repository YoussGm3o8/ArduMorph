# Export to Gazebo

The `ardumorph gazebo-export` command creates a self-contained Gazebo Harmonic model from an airframe specification.
Gazebo calculates the physics from the airframe model.
ArduPilot SITL (`arducopter` or `arduplane`) flies the model through `ardupilot_gazebo`.

The export does not include ArduMorph rate or angle gains.
It writes a frame and servo setup file only.
You can fly with stock ArduPilot gains first, then load `ardumorph.param` on top to compare.

## Requirements

- Linux or WSL2 with Gazebo Harmonic (`gz sim` 8).
- The `ardupilot_gazebo` plugin built as `libArduPilotPlugin.so`.
- The ArduPilot SITL binary (`arducopter` or `arduplane`).

## Export a model

Run the command with a specification file and an output folder:

```sh
ardumorph gazebo-export examples/quad10.toml out/quad10
```

Add `--payload KG` to include a payload mass:

```sh
ardumorph gazebo-export examples/quad10.toml out/quad10_loaded --payload 0.5
```

The command writes these files:

| File | Content |
|---|---|
| `<name>/model.sdf` | Gazebo Harmonic model with matched mass, inertia, rotors, wings, surfaces, and tilt joints. |
| `<name>/meshes`, `<name>/materials` | The look of the model: carbon frame, motors, propellers, battery and wings. |
| `<name>/model.config` | Gazebo model metadata. |
| `<name>_world.sdf` | Runway world with the model and sun light. |
| `<name>.param` | Frame, motor, servo, and battery setup parameters. Contains no rate or angle gains. |
| `README.txt` | Exact commands to run Gazebo and SITL. |

In the desktop app, click **Export to Gazebo…** in the **Airframe** tab. This model has no payload.

The export draws the airframe as one connected structure, and the body is its root:

- A boom goes from the body to a tail that is behind it.
- Each wing joins the nearest part of the structure. If they do not touch, two tubes hold the wing.
- Each motor is on an arm from the nearest main wing or from the body. The arm does not go through the propeller disc.
- The body of a tailsitter with upright wings has its nose up.

The look has no effect on the physics. The colour at each propeller tip and motor gives the spin direction: red is counterclockwise, blue is clockwise. Orange marks the nose.

## Use the shape of your vehicle

A STEP file of the whole multirotor, tiltrotor or QuadPlane can replace the standard look. It needs the extra `cad` (`uv sync --extra cad`).

1. Put the geometry of the STEP file into the specification:

    ```sh
    ardumorph step drone.step --spec examples/quad10.toml -o drone.toml
    ```

2. Set the weight, the motor, the propeller pitch and the battery in `drone.toml`.
3. Export the model with the same STEP file. If you used `--front-deg` or `--propellers` in step 1, use the same values here:

    ```sh
    ardumorph gazebo-export drone.toml out/drone --step drone.step
    ```

In the desktop app, click **Import STEP file…**, then **Export to Gazebo…**. **Turn the nose 90°** corrects the front. It also reads the file again after an import that failed.

The STEP file gives the look and the height above the ground. The mass, the inertia and the thrust come from the specification. The contact with the ground is a box, not the exact shape.

The motors of a tiltrotor tilt with their mounts in Gazebo. The control surfaces and the cruise propeller of a QuadPlane do not move on the screen. The import does not support helicopters, tailsitters and planes without hover motors.

## Fly the exported model

1. Open a Linux or WSL2 terminal in the output folder.
2. Set the Gazebo plugin and resource paths:

    ```sh
    export GZ_SIM_SYSTEM_PLUGIN_PATH=~/gz_ws/src/ardupilot_gazebo/build:$GZ_SIM_SYSTEM_PLUGIN_PATH
    export GZ_SIM_RESOURCE_PATH=$(pwd):$GZ_SIM_RESOURCE_PATH
    ```

3. Start Gazebo Harmonic:

    ```sh
    gz sim -r quad10_world.sdf
    ```

    Use `gz sim -s -r quad10_world.sdf` to run without a window.

4. Start ArduCopter SITL in a second terminal:

    ```sh
    ~/ardumorph-sitl/ardupilot/build/sitl/bin/arducopter \
      --model JSON --speedup 1 -I0 --home -35.363262,149.165237,0,0 \
      --defaults ~/ardumorph-sitl/ardupilot/Tools/autotest/default_params/copter.parm,quad10.param
    ```

    For a plane, QuadPlane, or tiltrotor, run `arduplane` with `--defaults <name>.param`.

5. To test an ArduMorph tune on the same model, append `ardumorph.param` to `--defaults`:

    ```sh
    ~/ardumorph-sitl/ardupilot/build/sitl/bin/arducopter \
      --model JSON --speedup 1 -I0 --home -35.363262,149.165237,0,0 \
      --defaults ~/ardumorph-sitl/ardupilot/Tools/autotest/default_params/copter.parm,quad10.param,quad10_ardumorph/ardumorph.param
    ```

## Physics match

- **Mass and inertia:** Total mass, centre of gravity, and inertia tensor equal `physics.mass_properties` at the selected payload mass.
- **Rotors:** Each rotor link has `izz` equal to `rotor_inertia` and two `LiftDrag` blades calibrated to static thrust `k_t * omega^2` and reaction torque `k_q * omega^2`. The blade angle comes from the propeller pitch: the thrust is zero at the same airspeed as in `ardumorph sitl` for a vehicle with a wing. For a vehicle without a wing, `ardumorph sitl` has no such loss, so Gazebo has less thrust in a fast climb. The `ArduPilotPlugin` velocity controller uses the motor resistance, `kv`, battery voltage, and no-load current to match steady speed and rotor lag.
- **Wings and control surfaces:** Each wing uses a `LiftDrag` system with the Helmbold lift slope, 15 deg stall angle, and induced drag. Two plates at 45 deg to the flight direction have the drag of the body and `cd0` of the wings. This drag is correct to an angle of attack of 45 deg. In sideslip and in backward flight it is too low. After the stall, the lift decreases in a straight line to zero at 90 deg. This is less lift than a real wing has at 45 deg (0.4 against about 1 for `tandem`). Control surfaces use position-controlled joints linked to `LiftDrag`. Planes use 3-point tricycle landing gear with a 5 deg nose-up static pitch attitude. Flying wings (elevons, no tail) use taildragger gear with an 8 deg nose-up static pitch attitude.
- **Tiltrotors and non-matrix rotorcraft:** Tilted rotors and tricopter tail yaw servos mount on revolute joints. Each joint is the first-order servo lag of the specification (damping = P x tau_s), on a light link.
- **Control surfaces:** Each hinge is the first-order servo lag of the specification.
- **Helicopters:** The export uses H1 non-CCPM swashplate mixing (`H_SW_TYPE = 1`) with an effective-height two-axis cyclic gimbal, a variable-pitch collective main rotor, and a variable-pitch tail rotor. This is a physics approximation of blade flapping and hub stiffness. The main rotor has the drag torque of the hover, and a damping moment is the lag of the disk behind the body. In a check flight, `heli500` with its ArduMorph tune held its attitude within 0.3 deg.
- **Tailsitters:** The model spawns in hover attitude with its rotors vertical. The IMU and `modelXYZToAirplaneXForwardZDown` rotate by the wing incidence so ArduPlane sees the fixed-wing frame.

## Supported vehicle kinds

| Vehicle kind | Status |
|---|---|
| Matrix multirotors (standard and custom `FRAME_CLASS = 17`) | Supported. Custom frames require `ardumorph.lua` for the mixer. |
| Tricopters (`FRAME_CLASS = 7`), Bicopters (`10`) | Supported. Each yaw or tilt joint is the first-order servo lag of the specification, on a light link. |
| Bicopter tailsitters without tilt servos (`Q_FRAME_CLASS = 10`) | Not supported: the elevons have no propeller wash in Gazebo, and only they pitch the vehicle in hover. Use `ardumorph sitl`. |
| SingleCopters (`FRAME_CLASS = 8`), CoaxCopters (`9`) | Not supported: the Gazebo `LiftDrag` system has no rotor downwash, so the vanes give no force in hover. Use `ardumorph sitl`. |
| Single-rotor helicopters (`FRAME_CLASS = 6`) | Supported with `arducopter-heli` (H1 swashplate and cyclic-gimbal approximation). |
| Tandem helicopters (`FRAME_CLASS = 11`) | Not supported: the export has one rotor head. |
| Fixed-wing planes (conventional, flying wing, V-tail) | Supported. |
| QuadPlanes and Tiltrotors (matrix and tricopter lift frames) | Supported. |
| Tailsitters (motor-only and control-surface) | Supported. |
