"""Gazebo viewer for an ArduMorph SITL flight.

Gazebo only shows the flight. The physics is the ArduMorph plant (sitl.Airframe):
a thread copies its pose to a Gazebo model. The payload box follows the vehicle
and falls after the drop.

Frames: the plant uses a NED world and an FRD body (x forward, y right, z down).
Gazebo uses an ENU world, and the models here use an FLU body (x forward, y left, z up).
"""

import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

WORLD = "ardumorph"
RATE_HZ = 50  # pose updates per second of wall time
_APT_PACKAGES = "/usr/lib/python3/dist-packages"  # the Gazebo bindings are apt packages, not on PyPI

try:
    import gz.transport13  # noqa: F401
except ImportError:
    sys.path.append(_APT_PACKAGES)
try:
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.stringmsg_pb2 import StringMsg
    from gz.transport13 import Node
except ImportError as error:
    raise RuntimeError("the Gazebo Harmonic Python bindings are missing: install python3-gz-transport13 and python3-gz-msgs10") from error

_S = math.sqrt(0.5)
_NED_TO_ENU = np.array([0.0, _S, _S, 0.0])  # half turn about the north-east diagonal
_FLU_TO_FRD = np.array([0.0, 1.0, 0.0, 0.0])  # half turn about the forward axis


def _multiply(a, b):
    w1, v1, w2, v2 = a[0], a[1:], b[0], b[1:]
    return np.concatenate([[w1 * w2 - v1 @ v2], w1 * v2 + w2 * v1 + np.cross(v1, v2)])


def to_gazebo(pos_ned, quat_ned_frd):
    """Plant pose (NED position, body-to-NED quaternion w, x, y, z) -> Gazebo pose (ENU position, FLU-to-ENU quaternion)."""
    position = np.array([pos_ned[1], pos_ned[0], -pos_ned[2]])
    return position, _multiply(_multiply(_NED_TO_ENU, np.asarray(quat_ned_frd)), _FLU_TO_FRD)


def _flu(point):
    return np.array([point[0], -point[1], -point[2]])


def _visual(name, geometry, position, rpy=(0, 0, 0), colour="0.3 0.3 0.3"):
    pose = " ".join(f"{x:.4f}" for x in (*position, *rpy))
    return (f'<visual name="{name}"><pose>{pose}</pose><geometry>{geometry}</geometry>'
            f"<material><ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse></material></visual>")


def _box(size):
    return f"<box><size>{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}</size></box>"


def _model(name, visuals):
    return f'<model name="{name}"><static>true</static><link name="link">{"".join(visuals)}</link></model>'


def model_sdf(vehicle) -> str:
    """The vehicle as a static model: body, battery, arms, rotor discs (red = CCW, blue = CW), yellow front marker."""
    spec = vehicle.spec
    arm_radius = 0.04 * spec.prop_diameter
    visuals = [
        _visual("body", _box(spec.body_size), (0, 0, 0)),
        _visual("battery", _box(spec.battery_size), _flu(spec.battery_position), colour="0.1 0.1 0.1"),
        _visual("front", _box((0.2 * spec.body_size[0], 0.5 * spec.body_size[1], 1.2 * spec.body_size[2])),
                (0.5 * spec.body_size[0], 0, 0), colour="1 0.8 0"),
    ]
    for i, rotor in enumerate(spec.rotors):
        p = _flu(rotor.position)
        length = float(np.linalg.norm(p))
        rpy = (0, math.atan2(math.hypot(p[0], p[1]), p[2]), math.atan2(p[1], p[0]))  # cylinder axis along the arm
        visuals.append(_visual(f"arm{i}", f"<cylinder><radius>{arm_radius:.4f}</radius><length>{length:.4f}</length></cylinder>", p / 2, rpy))
        disc = f"<cylinder><radius>{spec.prop_diameter / 2:.4f}</radius><length>0.005</length></cylinder>"
        visuals.append(_visual(f"rotor{i}", disc, p + [0, 0, 2 * arm_radius], colour="0.9 0.2 0.2" if rotor.spin > 0 else "0.2 0.3 0.9"))
    return _model("vehicle", visuals)


def payload_sdf(vehicle) -> str:
    """The payload box. Its model frame is the vehicle frame, so it takes the vehicle pose until the drop."""
    spec = vehicle.spec
    return _model("payload", [_visual("box", _box(spec.payload_size), _flu(spec.payload_position), colour="0.2 0.7 0.3")])


def world_sdf(vehicle) -> str:
    plugins = "".join(f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}"/>' for f, n in
                      (("physics", "Physics"), ("user-commands", "UserCommands"), ("scene-broadcaster", "SceneBroadcaster")))
    ground = ('<model name="ground"><static>true</static><link name="link"><visual name="plane"><geometry><plane><normal>0 0 1</normal>'
              "<size>400 400</size></plane></geometry><material><ambient>0.7 0.7 0.7 1</ambient><diffuse>0.7 0.7 0.7 1</diffuse></material>"
              "</visual></link></model>")
    sun = '<light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose><direction>-0.5 0.1 -0.9</direction></light>'
    return f'<?xml version="1.0"?><sdf version="1.9"><world name="{WORLD}">{plugins}{sun}{ground}{model_sdf(vehicle)}{payload_sdf(vehicle)}</world></sdf>'


class Viewer:
    """Run Gazebo and copy the plant pose to it. Use as a context manager; start it before the SITL.

    A Gazebo request blocks every Python thread until the answer comes, the plant thread too.
    So the wait for the server is done here, before the flight, and requests in flight have a short timeout.
    """

    def __init__(self, vehicle, run_dir, gui=True):
        self.vehicle, self.gui = vehicle, gui
        self.world_file = Path(run_dir) / "world.sdf"
        spec = vehicle.spec
        # the plant is on the ground at height 0: lift the models so their lowest part touches the ground
        self.payload_rest = spec.payload_position[2] + spec.payload_size[2] / 2  # model height when the box is on the ground
        self.lift = max(self.payload_rest, spec.body_size[2] / 2)
        self.dropped = None  # (time, position, velocity, quaternion) in Gazebo frames at the drop
        self.service = f"/world/{WORLD}/set_pose_vector"

    def __enter__(self):
        os.environ["GZ_PARTITION"] = WORLD  # separate from other Gazebo sessions on this machine
        self.world_file.parent.mkdir(parents=True, exist_ok=True)
        self.world_file.write_text(world_sdf(self.vehicle))
        commands = [["gz", "sim", "-s", "-r", str(self.world_file)]] + ([["gz", "sim", "-g"]] if self.gui else [])
        self.processes = [subprocess.Popen(c, start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) for c in commands]
        self.node = Node()
        self._stop = threading.Event()
        self._thread = None
        deadline = time.time() + 30
        while self.service not in self.node.service_list():
            if time.time() > deadline:
                self.__exit__()
                raise RuntimeError(f"the Gazebo server did not offer {self.service} in 30 s")
            time.sleep(0.2)
        if self.gui:
            self.node.request("/gui/follow", StringMsg(data="vehicle"), StringMsg, Boolean, 15000)  # camera follows the vehicle
        return self

    def follow(self, airframe):
        """Start to copy the pose of a sitl.Airframe."""
        self.airframe, self._mass = airframe, airframe.mass
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def __exit__(self, *exc):
        self._stop.set()
        if self._thread:
            self._thread.join()
        for process in self.processes:
            os.killpg(process.pid, signal.SIGTERM)  # `gz sim` starts child processes

    def _poses(self):
        a = self.airframe
        position, quat = to_gazebo(a.pos, a.quat)
        position[2] += self.lift
        if self.dropped is None and a.mass < self._mass:
            velocity = np.array([a.vel[1], a.vel[0], -a.vel[2]])
            self.dropped = (a.time, position.copy(), velocity, quat)
        self._mass = a.mass
        if self.dropped is None:
            return (position, quat), (position, quat)
        # ponytail: free fall without drag and without tumble
        start, p0, v0, q0 = self.dropped
        t = a.time - start
        fall = p0 + v0 * t + np.array([0, 0, -0.5 * 9.80665 * t * t])
        if fall[2] < self.payload_rest:
            t_ground = (v0[2] + math.sqrt(v0[2] ** 2 + 2 * 9.80665 * (p0[2] - self.payload_rest))) / 9.80665
            fall = np.array([p0[0] + v0[0] * t_ground, p0[1] + v0[1] * t_ground, self.payload_rest])
        return (position, quat), (fall, q0)

    def _run(self):
        while not self._stop.wait(1 / RATE_HZ):
            request = Pose_V()
            for name, (position, quat) in zip(("vehicle", "payload"), self._poses()):
                pose = request.pose.add()
                pose.name = name
                pose.position.x, pose.position.y, pose.position.z = position
                pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = quat
            self.node.request(self.service, request, Pose_V, Boolean, 100)


def demo(spec_path):
    """Take off with the payload, fly doublets, drop the payload, fly doublets again, land. Real time."""
    from . import sitl
    from .predict import predict
    from .spec import load_spec

    prediction = predict(load_spec(spec_path))
    run_dir = Path("local/sitl/gazebo")
    with Viewer(prediction.vehicle, run_dir) as viewer:
        with sitl.Sitl(prediction.vehicle, run_dir, prediction.values, prediction.script, speedup=10, instance=6) as s:
            viewer.follow(s.airframe)
            # the estimator needs about 45 s on the ground: do this part fast
            s.wait_ready()
            s.set_params({"SIM_SPEEDUP": 1})

            s.takeoff(10)
            s.pump(10)
            s.doublets()
            s.pump(3)
            print("payload drop")
            s.airframe.set_payload(0.0)
            s.pump(10)
            s.doublets()
            s.rc[2] = 1350  # descend
            s.pump(until=lambda: s.alt < 0.3, timeout=60)
            s.land()
            s.pump(3)


def _self_check():
    forward = lambda quat: _rotate(to_gazebo(np.zeros(3), quat)[1], np.array([1.0, 0, 0]))
    half = lambda angle, axis: np.concatenate([[math.cos(angle / 2)], math.sin(angle / 2) * np.array(axis, dtype=float)])
    assert np.allclose(forward(half(0, [0, 0, 1])), [0, 1, 0])  # level, heading north: nose to +y (north) in ENU
    assert np.allclose(forward(half(math.pi / 2, [0, 0, 1])), [1, 0, 0])  # NED yaw +90 deg: nose east (clockwise from above)
    assert forward(half(math.radians(20), [0, 1, 0]))[2] > 0.3  # NED pitch up: nose up
    left = _rotate(to_gazebo(np.zeros(3), half(math.radians(20), [1, 0, 0]))[1], np.array([0, 1.0, 0]))
    assert left[2] > 0.3  # NED roll right: left side up
    assert np.allclose(to_gazebo([1, 2, -3], half(0, [0, 0, 1]))[0], [2, 1, 3])  # 3 m above ground


def _rotate(q, v):
    return _multiply(_multiply(q, np.concatenate([[0.0], v])), q * [1, -1, -1, -1])[1:]


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        sys.exit("usage: python -m ardumorph.gazebo <spec.toml>")
    _self_check()
    demo(argv[0])


if __name__ == "__main__":
    main()
