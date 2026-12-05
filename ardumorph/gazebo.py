"""Gazebo viewer for ArduMorph SITL flights.

Gazebo only shows the flight. The physics is the ArduMorph plant (sitl.Airframe):
a thread copies its pose to a Gazebo model. The payload box follows the vehicle
and falls after the drop. `compare` shows two flights of one airframe side by side.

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
    from gz.msgs10.gui_camera_pb2 import GUICamera
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.stringmsg_pb2 import StringMsg
    from gz.msgs10.vector3d_pb2 import Vector3d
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


BODY_COLOURS = ("0.3 0.3 0.3", "0.95 0.45 0.1")  # one vehicle: grey. Two vehicles: the second is orange.
COMPARE_COLOURS = ("0.15 0.65 0.3", "0.95 0.45 0.1")  # ArduMorph green, baseline orange


def model_sdf(vehicle, name="vehicle0", colour=BODY_COLOURS[0]) -> str:
    """The vehicle as a static model: body, battery, arms, rotor discs (red = CCW, blue = CW), yellow front marker."""
    spec = vehicle.spec
    arm_radius = 0.04 * spec.prop_diameter
    visuals = [
        _visual("body", _box(spec.body_size), (0, 0, 0), colour=colour),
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
    return _model(name, visuals)


def payload_sdf(vehicle, name="payload0") -> str:
    """The payload box. Its model frame is the vehicle frame, so it takes the vehicle pose until the drop."""
    spec = vehicle.spec
    return _model(name, [_visual("box", _box(spec.payload_size), _flu(spec.payload_position), colour="0.2 0.7 0.3")])


def course_sdf(lines) -> str:
    """Flat strips on the ground along lines of ENU points [[x, y], ...]."""
    visuals = []
    for k, line in enumerate(lines):
        for i, (a, b) in enumerate(zip(line, line[1:])):
            a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
            length = float(np.linalg.norm(b - a))
            if length > 0:
                centre = (*(0.5 * (a + b)), 0.01)
                visuals.append(_visual(f"line{k}_{i}", _box((length, 0.15, 0.01)), centre, (0, 0, math.atan2(b[1] - a[1], b[0] - a[0])), "0.1 0.2 0.6"))
    return _model("course", visuals) if visuals else ""


def world_sdf(vehicle, colours=BODY_COLOURS[:1], lines=()) -> str:
    plugins = "".join(f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}"/>' for f, n in
                      (("physics", "Physics"), ("user-commands", "UserCommands"), ("scene-broadcaster", "SceneBroadcaster")))
    ground = ('<model name="ground"><static>true</static><link name="link"><visual name="plane"><geometry><plane><normal>0 0 1</normal>'
              "<size>400 400</size></plane></geometry><material><ambient>0.7 0.7 0.7 1</ambient><diffuse>0.7 0.7 0.7 1</diffuse></material>"
              "</visual></link></model>")
    sun = '<light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose><direction>-0.5 0.1 -0.9</direction></light>'
    models = "".join(model_sdf(vehicle, f"vehicle{i}", colour) + payload_sdf(vehicle, f"payload{i}") for i, colour in enumerate(colours))
    return f'<?xml version="1.0"?><sdf version="1.9"><world name="{WORLD}">{plugins}{sun}{ground}{course_sdf(lines)}{models}</world></sdf>'


class Viewer:
    """Run Gazebo and copy plant poses to it. Use as a context manager; start it before the SITL.

    A Gazebo request blocks every Python thread until the answer comes, the plant thread too.
    So the wait for the server is done here, before the flight, and requests in flight have a short timeout.
    """

    def __init__(self, vehicle, run_dir, gui=True, colours=BODY_COLOURS[:1], course=(), follow=False):
        """colours: one body colour for each vehicle in the world. The vehicles fly the same airframe, side by side.

        course: NED points [[north, east], ...] of a line on the ground, drawn below each vehicle.
        follow: the camera follows the first vehicle. The default is a free camera that starts with a view of the full course.
        """
        self.vehicle, self.gui, self.colours, self.camera_follows = vehicle, gui, colours, follow
        self.world_file = Path(run_dir) / "world.sdf"
        spec = vehicle.spec
        # the plant is on the ground at height 0: lift the models so their lowest part touches the ground
        self.payload_rest = spec.payload_position[2] + spec.payload_size[2] / 2  # model height when the box is on the ground
        self.lift = max(self.payload_rest, spec.body_size[2] / 2)
        size = 2 * max(float(np.linalg.norm(r.position[:2])) for r in spec.rotors) + spec.prop_diameter
        self.spacing = max(3 * size, 2.0)  # m to the east, between two vehicles
        self.lines = [[(e + i * self.spacing, n) for n, e in course] for i in range(len(colours))] if len(course) else []
        self.service = f"/world/{WORLD}/set_pose_vector"

    def __enter__(self):
        os.environ["GZ_PARTITION"] = WORLD  # separate from other Gazebo sessions on this machine
        if Path("/dev/dxg").exists():
            # WSL2: Mesa draws in software unless the D3D12 driver is selected. Without an NVIDIA adapter, Mesa takes another GPU.
            os.environ.setdefault("GALLIUM_DRIVER", "d3d12")
            os.environ.setdefault("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA")
        self.world_file.parent.mkdir(parents=True, exist_ok=True)
        self.world_file.write_text(world_sdf(self.vehicle, self.colours, self.lines))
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
        if self.gui and self.camera_follows:
            self.node.request("/gui/follow", StringMsg(data="vehicle0"), StringMsg, Boolean, 15000)
            if len(self.colours) > 1:  # camera behind and above the middle of the row
                offset = Vector3d(x=0.5 * self.spacing * (len(self.colours) - 1), y=-4 * self.spacing, z=1.5 * self.spacing)
                self.node.request("/gui/follow/offset", offset, Vector3d, Boolean, 5000)
        elif self.gui:
            # free camera: start south of the scene and above it, with a view to the north
            points = np.array([q for line in self.lines for q in line] + [(0.0, 0.0), ((len(self.colours) - 1) * self.spacing, 0.0)])
            centre = 0.5 * (points.min(0) + points.max(0))
            radius = max(float(np.linalg.norm(points.max(0) - points.min(0))) / 2, 6.0)
            down = math.atan2(0.9, 1.6)
            quat = _multiply(np.array([_S, 0, 0, _S]), np.array([math.cos(down / 2), 0, math.sin(down / 2), 0]))  # yaw to the north, then pitch down
            camera = GUICamera()
            camera.pose.position.x, camera.pose.position.y, camera.pose.position.z = centre[0], centre[1] - 1.6 * radius, 0.9 * radius
            camera.pose.orientation.w, camera.pose.orientation.x, camera.pose.orientation.y, camera.pose.orientation.z = quat
            self.node.request("/gui/move_to/pose", camera, GUICamera, Boolean, 15000)
        return self

    def follow(self, *airframes):
        """Start to copy the pose of one sitl.Airframe for each vehicle in the world."""
        self.tracks = [{"airframe": a, "mass": a.mass, "dropped": None} for a in airframes]  # dropped: (time, position, velocity, quaternion)
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def __exit__(self, *exc):
        self._stop.set()
        if self._thread:
            self._thread.join()
        for process in self.processes:
            os.killpg(process.pid, signal.SIGTERM)  # `gz sim` starts child processes

    def _poses(self, track, east):
        a = track["airframe"]
        position, quat = to_gazebo(a.pos, a.quat)
        position += [east, 0, self.lift]
        if track["dropped"] is None and a.mass < track["mass"]:
            velocity = np.array([a.vel[1], a.vel[0], -a.vel[2]])
            track["dropped"] = (a.time, position.copy(), velocity, quat)
        track["mass"] = a.mass
        if track["dropped"] is None:
            return (position, quat), (position, quat)
        # ponytail: free fall without drag and without tumble
        start, p0, v0, q0 = track["dropped"]
        t = a.time - start
        fall = p0 + v0 * t + np.array([0, 0, -0.5 * 9.80665 * t * t])
        if fall[2] < self.payload_rest:
            t_ground = (v0[2] + math.sqrt(v0[2] ** 2 + 2 * 9.80665 * (p0[2] - self.payload_rest))) / 9.80665
            fall = np.array([p0[0] + v0[0] * t_ground, p0[1] + v0[1] * t_ground, self.payload_rest])
        return (position, quat), (fall, q0)

    def _run(self):
        while not self._stop.wait(1 / RATE_HZ):
            request = Pose_V()
            for i, track in enumerate(self.tracks):
                for name, (position, quat) in zip((f"vehicle{i}", f"payload{i}"), self._poses(track, i * self.spacing)):
                    pose = request.pose.add()
                    pose.name = name
                    pose.position.x, pose.position.y, pose.position.z = position
                    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = quat
            self.node.request(self.service, request, Pose_V, Boolean, 100)


def demo(spec_path, follow=False):
    """Take off with the payload, fly doublets, drop the payload, fly doublets again, land. Real time."""
    from . import sitl
    from .predict import predict
    from .spec import load_spec

    prediction = predict(load_spec(spec_path))
    run_dir = Path("local/sitl/gazebo")
    with Viewer(prediction.vehicle, run_dir, follow=follow) as viewer:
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


# The course of `compare`: a path that the vehicle can follow at SPEED inside its lean angle limits.
SPEED = 8.0  # m/s
ACCEL = 2.0  # m/s^2 along the path, at the start and at the end
SLALOM = (80.0, 6.0, 2)  # wavelength (m), amplitude (m), number of waves: 2.4 m/s^2 at SPEED, slow enough for the guided-mode shaping
GUIDED_ACCEL = 4.0  # m/s^2, WP_ACC for the two vehicles: the default 2.5 is less than the course needs
TURN_RADIUS = 20.0  # m: 3.2 m/s^2 at SPEED
ALTITUDE = 12.0
BASELINES = {"amc": "ArduCopter default gains with the propeller-size rules", "quicktune": "the firmware quicktune applet at maximum mass",
             "fixed": "the ArduMorph gains for the middle mass, no script"}


def course(dt=0.05):
    """The course as a function of time: time [N], position north-east [N, 2], velocity [N, 2], acceleration [N, 2], heading [N] (rad), drop time.

    Start to the north, slalom, half turn to the right, payload drop, slalom to the south, stop.
    """
    wave, amplitude, count = SLALOM
    peak = amplitude * (2 * math.pi / wave) ** 2  # largest curvature of the slalom
    half_turn = math.pi * TURN_RADIUS
    slalom = lambda x: peak * math.cos(2 * math.pi * x / wave)  # curvature; the heading is the same before and after a full wave
    pieces = [(30.0, lambda x: 0.0), (count * wave, slalom), (half_turn, lambda x: 1 / TURN_RADIUS),
              (60.0, lambda x: 0.0), (count * wave, slalom), (30.0, lambda x: 0.0)]  # the payload drops on the 60 m straight part
    length = sum(p[0] for p in pieces)
    drop_at = 30.0 + count * wave + half_turn  # the start of the straight part after the turn
    time_s, position, velocity, heading = [], [], [], []
    t = along = psi = 0.0
    at, drop_time = np.zeros(2), None
    while True:
        speed = min(SPEED, math.sqrt(2 * ACCEL * max(along, 0.02)), math.sqrt(2 * ACCEL * max(length - along, 0.0)))
        direction = np.array([math.cos(psi), math.sin(psi)])
        time_s.append(t), position.append(at.copy()), velocity.append(speed * direction), heading.append(psi)
        if along >= length:
            break
        if drop_time is None and along >= drop_at:
            drop_time = t
        start = 0.0
        for size, curvature in pieces:  # the piece at this place on the path
            if along < start + size:
                psi += curvature(along - start) * speed * dt
                break
            start += size
        at = at + speed * direction * dt
        along += speed * dt
        t += dt
    velocity = np.array(velocity)
    return np.array(time_s), np.array(position), velocity, np.gradient(velocity, dt, axis=0), np.array(heading), drop_time


class _Together:
    """Start times that the flight threads share, so that the vehicles do each phase at the same moment."""

    def __init__(self, count):
        self.count, self.lock, self.ready, self.times, self.failed = count, threading.Lock(), {}, {}, False

    def go(self, phase, me) -> bool:
        """Vehicle `me` is ready for a phase. True from the moment that all vehicles start it."""
        if self.failed:
            raise RuntimeError("the other vehicle did not finish")
        with self.lock:
            self.ready.setdefault(phase, set()).add(me)
            if len(self.ready[phase]) == self.count:
                self.times.setdefault(phase, time.time() + 0.5)
            return phase in self.times and time.time() >= self.times[phase]


def _fly_course(s, together, me, out):
    """One vehicle: take off in GUIDED, fly the course with position and velocity targets, drop the payload, land. Fills `out`."""
    from pymavlink import mavutil

    mav, link = s.mav, s.mav.mav
    command = lambda number, *p: link.command_long_send(mav.target_system, mav.target_component, number, 0, *p)
    time_s, position, velocity, accel, heading, drop_time = course()
    s.wait_ready()
    s.set_params({"SIM_SPEEDUP": 1})
    s.mode("GUIDED")
    s.pump(until=lambda: together.go("arm", me), timeout=180)
    command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1, 21196, 0, 0, 0, 0, 0)
    s.pump(until=mav.motors_armed, timeout=20)
    s.pump(until=lambda: together.go("takeoff", me), timeout=60)
    command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, ALTITUDE)
    s.pump(until=lambda: s.alt > ALTITUDE - 0.5, timeout=40)
    s.rc[2] = 1500
    # Time is the plant time. The telemetry time (s.sim_time) can be late: two simulations and the viewer share this process.
    clock = lambda: s.airframe.time
    link.request_data_stream_send(mav.target_system, mav.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)  # less telemetry to read
    step = time_s[1] - time_s[0]
    state = {"start": None, "hover": False, "down": 0.0, "descend": False, "last": clock()}
    rows = []  # time, altitude, body rate (deg/s), distance to the side of the course line (m), tilt (deg)
    out["marks"], out["clock"] = {}, -math.inf

    def tick():
        now = clock()
        out["clock"] = max(out["clock"], s.sim_time - now)  # log time minus plant time; a late telemetry sample gives less
        if state["start"] is None and state["hover"] and together.go("course", me):
            state["start"] = out["marks"]["start"] = now
        k = 0 if state["start"] is None else min(int((now - state["start"]) / step), len(time_s) - 1)
        if state["start"] is not None and now - state["start"] >= drop_time and "drop" not in out["marks"]:
            s.airframe.set_payload(0.0)
            out["marks"]["drop"] = now
        if state["descend"]:
            state["down"] = min(state["down"] + 1.5 * (now - state["last"]), ALTITUDE)
        state["last"] = now
        # position, velocity, acceleration and heading; no yaw rate
        link.set_position_target_local_ned_send(0, mav.target_system, mav.target_component, mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0x0800,
                                                *position[k], -ALTITUDE + state["down"], *velocity[k], 0.0, *accel[k], 0.0, heading[k], 0)
        a = s.airframe
        near = position[max(k - 80, 0):k + 20]  # the course in the 4 s before now and 1 s after
        w, x, y, z = a.quat
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))
        rows.append((now, s.alt, float(np.degrees(np.linalg.norm(a.omega))), float(np.linalg.norm(near - a.pos[:2], axis=1).min()), tilt))

    # The targets go out from their own thread at 20 Hz. The telemetry thread can be late for seconds,
    # and the firmware flies straight on when it gets no new target.
    stop = threading.Event()

    def send():
        while not stop.wait(0.05):
            tick()

    sender = threading.Thread(target=send, daemon=True)
    sender.start()

    def wait(seconds):
        end = clock() + seconds
        s.pump(until=lambda: clock() >= end, timeout=seconds + 60)

    try:
        wait(4)
        name = "ATC_RAT_RLL_P"
        out["gain"] = [s.get_param(name)]
        state["hover"] = True  # the course starts when the other vehicle is in hover too
        s.pump(until=lambda: state["start"] is not None, timeout=60)
        wait(time_s[-1] + 4)
        out["marks"]["end"] = clock()
        out["gain"].append(s.get_param(name))
        state["descend"] = True
        s.pump(until=lambda: s.alt < 0.4, timeout=60)
    finally:
        stop.set()
        sender.join()
    s.land()
    out["rows"], out["log"] = np.array(rows), str(s.log_path())


def compare(spec_path, baseline="amc", follow=False, flex=False, stock_frame=None):
    """Two flights of one airframe side by side in Gazebo: ArduMorph (green) and a baseline parameter set (orange).

    The two vehicles follow the same course (`course`): a straight part, a slalom, a half turn, the payload drop at speed,
    the slalom again without payload. The function then prints a comparison from the flight data.

    flex: the two airframes get an arm bending mode (the soft frame of the tuner, physics.FLEX_HZ_M / arm length).
    The plain plant is rigid, so a parameter set with small stability margins flies well in it.
    stock_frame: (FRAME_CLASS, FRAME_TYPE). The baseline then uses this standard ArduPilot mixer and no script, as a user
    without ArduMorph sets up an airframe that has no standard frame. Only with the `amc` baseline.
    """
    import contextlib

    import dataclasses

    from . import baselines, export, logs, sitl, validate
    from .physics import FLEX_HZ_M, analyze
    from .predict import predict
    from .spec import load_spec

    if baseline not in BASELINES:
        raise ValueError(f"the baseline must be one of {tuple(BASELINES)}")
    prediction = predict(load_spec(spec_path))
    vehicle = prediction.vehicle
    if vehicle.spec.wing:
        raise RuntimeError("the comparison is for vehicles without a wing: the baselines are ArduCopter parameter sets")
    run_dir = Path("local/sitl/gazebo_compare")
    if baseline == "quicktune":
        print("The quicktune applet tunes the baseline in a SITL flight without a window. This takes some minutes.")
    other, label = vehicle, BASELINES[baseline]
    if stock_frame is None:
        values, script, _ = validate.parameter_set(prediction, baseline, run_dir / "baseline", instance=7)
    elif baseline != "amc":
        raise ValueError("a stock frame is for the amc baseline only")
    else:  # the same airframe with the standard mixer: the firmware does not know the real geometry
        other = analyze(dataclasses.replace(vehicle.spec, frame_class=stock_frame[0], frame_type=stock_frame[1]))
        values = {k: v for k, v in (prediction.values | export.fixed(other) | baselines.amc(other)).items() if not k.startswith("SCR_")}
        script, label = None, f"{label}, standard mixer of frame class {stock_frame[0]} type {stock_frame[1]}"
    limits = {"WP_ACC": GUIDED_ACCEL}  # the same guided-mode limit for the two vehicles
    sets = [("ArduMorph", vehicle, prediction.values | limits, prediction.script), (baseline, other, values | limits, script)]
    print(f"Green: ArduMorph, with the Lua adapter. Orange: {label}.")

    points = course()[1][::8]  # the line on the ground: the course from the take-off point
    results = [{}, {}]
    with Viewer(vehicle, run_dir, colours=COMPARE_COLOURS, course=points, follow=follow) as viewer, contextlib.ExitStack() as stack:
        flex_hz = FLEX_HZ_M / vehicle.arm_length if flex else 0.0
        if flex:
            print(f"The two airframes have an arm bending mode at {flex_hz:.0f} Hz.")
        sims = [stack.enter_context(sitl.Sitl(model, run_dir / name, v, sc, flex_hz=flex_hz, speedup=10, instance=6 + i))
                for i, (name, model, v, sc) in enumerate(sets)]
        viewer.follow(*(s.airframe for s in sims))
        together = _Together(len(sims))
        errors = []

        def fly(i, s, out):
            try:
                _fly_course(s, together, i, out)
            except Exception as error:  # the other thread must not wait for a vehicle that failed
                errors.append(error)
                together.failed = True

        threads = [threading.Thread(target=fly, args=(i, s, out)) for i, (s, out) in enumerate(zip(sims, results))]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        if errors:
            raise errors[0]

    def numbers(r):
        m, rows = r["marks"], r["rows"]
        window = lambda a, b: (rows[:, 0] >= a) & (rows[:, 0] < b)
        loaded, empty = (m["start"], m["drop"]), (m["drop"] + 3, m["end"])
        in_log = lambda t: t + r["clock"]  # the marks are plant times
        rate = lambda span: max(logs.tracking(logs.axis_data(r["log"], axis, (in_log(span[0]), in_log(span[1]))))["rate_error_rms_deg_s"] for axis in ("roll", "pitch"))
        after = window(m["drop"], m["drop"] + 5)
        return {
            "Rate error with payload (deg/s RMS)": rate(loaded),
            "Rate error without payload (deg/s RMS)": rate(empty),
            "Body rate after the drop, peak (deg/s)": rows[after, 2].max(),
            "Altitude change after the drop (m)": np.abs(rows[after, 1] - rows[after, 1][0]).max(),
            "Rate error in the 3 s after the drop (deg/s RMS)": rate((m["drop"], m["drop"] + 3)),
            "Largest tilt (deg)": float(rows[window(m["start"], m["end"]), 4].max()),
            "Distance from the course line (m RMS)": float(np.sqrt(np.mean(rows[window(m["start"], m["end"]), 3] ** 2))),
            "Distance from the course line, largest (m)": float(rows[window(m["start"], m["end"]), 3].max()),
            "Roll rate P before / after the drop": r["gain"],
        }

    table = [numbers(r) for r in results]
    print(f"\n{'':45s} {'ArduMorph':>16s} {baseline:>16s}")
    for key in table[0]:
        cell = lambda x: f"{x[0]:.4g} / {x[1]:.4g}" if isinstance(x, list) else f"{x:.2f}"
        print(f"{key:45s} {cell(table[0][key]):>16s} {cell(table[1][key]):>16s}")
    return table


def _self_check():
    forward = lambda quat: _rotate(to_gazebo(np.zeros(3), quat)[1], np.array([1.0, 0, 0]))
    half = lambda angle, axis: np.concatenate([[math.cos(angle / 2)], math.sin(angle / 2) * np.array(axis, dtype=float)])
    assert np.allclose(forward(half(0, [0, 0, 1])), [0, 1, 0])  # level, heading north: nose to +y (north) in ENU
    assert np.allclose(forward(half(math.pi / 2, [0, 0, 1])), [1, 0, 0])  # NED yaw +90 deg: nose east (clockwise from above)
    assert forward(half(math.radians(20), [0, 1, 0]))[2] > 0.3  # NED pitch up: nose up
    left = _rotate(to_gazebo(np.zeros(3), half(math.radians(20), [1, 0, 0]))[1], np.array([0, 1.0, 0]))
    assert left[2] > 0.3  # NED roll right: left side up
    assert np.allclose(to_gazebo([1, 2, -3], half(0, [0, 0, 1]))[0], [2, 1, 3])  # 3 m above ground
    line = course_sdf([[(0, 0), (0, 10)]])  # one strip, 10 m long, turned to the north
    assert "<size>10.0000 0.1500 0.0100</size>" in line and "1.5708" in line


def _rotate(q, v):
    return _multiply(_multiply(q, np.concatenate([[0.0], v])), q * [1, -1, -1, -1])[1:]


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    follow, flex = "--follow" in argv, "--flex" in argv
    stock = [a.split("=")[1] for a in argv if a.startswith("--stock-frame=")]
    argv = [a for a in argv if not a.startswith("--")]
    if len(argv) not in (1, 2):
        sys.exit("usage: python -m ardumorph.gazebo <spec.toml> [amc | quicktune | fixed] [--follow] [--flex] [--stock-frame=CLASS,TYPE]")
    _self_check()
    if len(argv) == 2:
        compare(argv[0], argv[1], follow, flex, tuple(int(x) for x in stock[0].split(",")) if stock else None)
    else:
        demo(argv[0], follow)


if __name__ == "__main__":
    main()
