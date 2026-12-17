"""ArduCopter or ArduPlane (QuadPlane tailsitter) SITL with an ArduMorph physics plant on the JSON backend.

The plant is a 6-DoF rigid body with the Layer 1 propulsion model, any motor
layout, a payload that can drop in flight and optional arm bending modes.
The built-in SITL frames have none of these.
"""

import json
import math
import os
import socket
import struct
import subprocess
import threading
import time
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from . import aero, export, physics, sim
from . import params as table
from .sim import FLEX_DAMPING, FLEX_GAIN


def _mavutil():
    try:
        from pymavlink import mavutil
    except ImportError as error:
        raise RuntimeError("pymavlink is required for SITL flights; install it with `pip install 'ardumorph[sitl]'`") from error
    return mavutil

LINEAR_DRAG = 0.25  # 1/s, keeps free flight speeds bounded. A vehicle with a wing has the aero.py drag in its place.
COPTER_MODES = {"STABILIZE": 0, "ALT_HOLD": 2, "GUIDED": 4, "LOITER": 5, "AUTOTUNE": 15, "SYSTEMID": 25}
PLANE_MODES = {"FBWA": 5, "FBWB": 6, "QSTABILIZE": 17, "QHOVER": 18, "QLOITER": 19}
IMU_HZ = 1000.0  # gyro sample rate of SITL
SENSOR_HZ = 400.0  # a vibration above this frequency would alias in the SITL gyro. A real gyro removes it.
SYSID_SWITCH = 7  # index of RC8 in Sitl.rc; RC8_OPTION = 184 starts and stops a chirp in ArduPlane


def _rotation(q):
    """Body frame to NED frame."""
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


@dataclass
class Rough:
    """A plant that is not the model of the tuner: gyro noise, rotor vibration, an arm bending mode, and errors in the airframe model.

    The sizes of the airframe errors are standard deviations of the logarithm, or of the CG as a fraction of the arm length.
    thrust: from the 182 static tests of docs/results.md (median error 10 %, 90th percentile 25 %). The others are estimates.
    """

    seed: int
    noise: float = 0.03  # rad/s for each 400 Hz sample, as in the cost of the tuner
    vibration: float = 0.2  # rad/s in hover: the rotors together, once per revolution, on each axis
    flex: bool = True  # a bending mode between the soft and the stiff frame of the tuner
    airframe: bool = True  # errors in thrust, torque, inertia, rotor inertia and CG
    thrust: float = 0.148
    inertia: float = 0.15  # of the mean square distance of the mass along each axis, not of Ixx, Iyy, Izz
    rotor: float = 0.20
    cg: float = 0.03
    voltage_sag: float = 0.08  # fractional bus voltage drop at 100% average motor duty
    spindown_factor: float = 0.6  # scale on the braking (negative) motor torque: 1 is full active braking, 0 a freewheeling ESC
    delay_ms: tuple[float, float] = (2.0, 8.0)  # ESC/PWM transport latency range (ms)
    gust: float = 0.05  # external random-walk disturbance moment (fraction of hover thrust * arm length)


class Airframe:
    def __init__(self, vehicle: physics.Vehicle, payload: float, flex_hz: float = 0.0, view_pitch: float = 0.0, rough: Rough | None = None):
        """view_pitch (rad): pitch of the hover frame (the spec frame) from the firmware body frame. 90 deg for a tailsitter."""
        self.rough, self.spread_factor, self.cg_error = rough, np.ones(3), np.zeros(3)
        self.delay_s = 0.0
        self._delay_queue: deque[np.ndarray] = deque()
        self._delay_dt: float | None = None
        self._gust = np.zeros(3)
        if rough:
            # draws first, in a fixed order: the same seed gives the same airframe with and without the other effects
            draws = np.random.default_rng(rough.seed).normal(size=8)
            flex = np.random.default_rng(rough.seed + 1).uniform(1, 2)
            self._rng = np.random.default_rng(rough.seed + 2)
            lo_ms, hi_ms = rough.delay_ms
            self.delay_s = float(np.random.default_rng(rough.seed + 3).uniform(lo_ms, hi_ms)) / 1000.0 if hi_ms > 0 else 0.0
            if rough.airframe:
                e = lambda x, size: float(np.exp(x * size))
                kt_s, kq_s, jr_s = e(draws[0], rough.thrust), e(draws[1], rough.thrust), e(draws[2], rough.rotor)
                perturb = lambda pr: replace(pr, k_t=pr.k_t * kt_s, k_q=pr.k_q * kq_s, rotor_inertia=pr.rotor_inertia * jr_s)
                prop = perturb(vehicle.prop)
                props = None if vehicle.props is None else [perturb(pr) for pr in vehicle.props]
                vehicle = replace(vehicle, prop=prop, props=props)
                self.spread_factor = np.exp(draws[[4, 3, 5]] * rough.inertia)  # x, y, z; the spread on y sets most of the roll inertia
                self.cg_error = np.array([*draws[6:8], 0.0]) * rough.cg * vehicle.arm_length
            if rough.flex:
                flex_hz = min(flex * physics.FLEX_HZ_M / vehicle.arm_length, 0.45 * SENSOR_HZ)
        self.phase = np.zeros(len(vehicle.spec.rotors))
        self.vehicle, self.prop, self.spec = vehicle, vehicle.prop, vehicle.spec
        if vehicle.props is not None:
            self._volts = np.array([pr.volts for pr in vehicle.props])
            self._kv = np.array([pr.kv for pr in vehicle.props])
            self._res = np.array([pr.resistance for pr in vehicle.props])
            self._i0 = np.array([pr.no_load_current for pr in vehicle.props])
            self._kq = np.array([pr.k_q for pr in vehicle.props])
            self._jr = np.array([pr.rotor_inertia for pr in vehicle.props])
        else:
            p = vehicle.prop
            self._volts, self._kv, self._res, self._i0, self._kq, self._jr = p.volts, p.kv, p.resistance, p.no_load_current, p.k_q, p.rotor_inertia
        c, s = math.cos(view_pitch), math.sin(view_pitch)
        self.to_hover = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])  # firmware body frame to hover frame (AP_AHRS_View)
        self.view_quat = np.array([math.cos(view_pitch / 2), 0.0, math.sin(view_pitch / 2), 0.0])
        self.flex_hz = flex_hz
        self.set_payload(payload)
        self.pos, self.vel = np.zeros(3), np.zeros(3)
        self.wind = np.zeros(3)  # m/s, NED velocity of the air mass (a gust test sets it in flight)
        self.quat = np.array([1.0, 0.0, 0.0, 0.0])
        self.omega = np.zeros(3)
        self.rotor = np.zeros(len(self.spec.rotors))  # rad/s
        self.flex = np.zeros((3, 2))  # per axis: deflection, rate
        self.gyro, self.accel_body = np.zeros(3), np.array([0.0, 0.0, -physics.G])
        self.time = 0.0
        self._flex_dt = None

    def set_payload(self, payload: float):
        self.mass, self.cg, self.inertia = physics.mass_properties(self.spec, payload)
        self.cg = self.cg + self.cg_error
        # The errors are on the mean square distance of the mass along each axis, not on the inertia: Izz > Ixx + Iyy is not possible for a rigid body.
        spread = np.trace(self.inertia) / 2 * np.eye(3) - self.inertia
        spread = spread * np.sqrt(np.outer(self.spread_factor, self.spread_factor))
        self.inertia = np.trace(spread) * np.eye(3) - spread
        self.inertia_inv = np.linalg.inv(self.inertia)

    def _flex_step(self, accel, dt):
        if self._flex_dt != dt:
            wf = 2 * math.pi * self.flex_hz
            m = np.array([[0, 1, 0], [-wf * wf, -2 * FLEX_DAMPING * wf, 2 * FLEX_DAMPING * FLEX_GAIN], [0, 0, 0]])
            self._flex_matrix = sim.expm(m * dt)
            self._flex_dt = dt
        state = np.column_stack([self.flex, accel]) @ self._flex_matrix.T
        self.flex = state[:, :2]

    def step(self, pwm, dt):
        duty = np.clip((np.asarray(pwm[: len(self.rotor)], dtype=float) - 1000) / 1000, 0, 1)
        if self.delay_s > 0:
            steps = max(0, int(round(self.delay_s / dt)))
            if self._delay_dt != dt:
                self._delay_queue = deque([np.zeros_like(duty) for _ in range(steps)], maxlen=steps + 1)
                self._delay_dt = dt
            if steps > 0:
                self._delay_queue.append(duty)
                duty = self._delay_queue.popleft()
        volts = self._volts
        if self.rough and self.rough.voltage_sag > 0:
            volts = volts * max(0.7, 1.0 - self.rough.voltage_sag * float(np.mean(duty)))
        torque = ((duty * volts - self.rotor / self._kv) / self._res - self._i0) / self._kv
        if self.rough and 0 <= self.rough.spindown_factor < 1:
            # an ESC without full active braking: a weaker negative (braking) motor torque. The propeller drag is unchanged,
            # and a small slow-down in hover, where the motor still drives, is not affected.
            torque = np.where(torque < 0, torque * self.rough.spindown_factor, torque)
        net = torque - self._kq * self.rotor**2
        rotor_accel = net / self._jr
        self.rotor = np.maximum(self.rotor + rotor_accel * dt, 0.0)

        rot = _rotation(self.quat)
        force_body, moment = aero.loads(self.vehicle, self.cg, rot.T @ (self.vel - self.wind), self.omega, self.rotor, rotor_accel)
        if self.rough and self.rough.gust > 0:
            tau_g = 0.5  # s, correlation time of external wind gust moment
            decay = math.exp(-dt / tau_g)
            sigma = self.rough.gust * (self.mass * physics.G * self.vehicle.arm_length) * 0.15
            self._gust = decay * self._gust + math.sqrt(max(0.0, 1.0 - decay * decay)) * sigma * self._rng.normal(size=3)
            moment = moment + self._gust
        accel = rot @ force_body / self.mass
        if not self.spec.wings:
            accel = accel - LINEAR_DRAG * (self.vel - self.wind)
        accel_total = accel + np.array([0.0, 0.0, physics.G])
        on_ground = self.pos[2] >= 0 and accel_total[2] >= 0
        if on_ground:
            self.pos[2] = 0.0
            self.vel[:] = 0.0
            self.omega[:] = 0.0
            self.accel_body = rot.T @ np.array([0.0, 0.0, -physics.G])
            thrust_accel = np.zeros(3)
        else:
            thrust_accel = self.inertia_inv @ moment
            self.omega += (thrust_accel - self.inertia_inv @ aero.cross(self.omega, self.inertia @ self.omega)) * dt
            self.vel += accel_total * dt
            self.pos += self.vel * dt
            self.accel_body = rot.T @ accel
            w, x, y, z = self.quat
            ox, oy, oz = self.omega
            self.quat += 0.5 * dt * np.array([-x * ox - y * oy - z * oz, w * ox + y * oz - z * oy,
                                              w * oy - x * oz + z * ox, w * oz + x * oy - y * ox])
            self.quat /= math.sqrt(self.quat @ self.quat)  # np.linalg.norm of a vector, without its overhead
        if self.flex_hz > 0:
            self._flex_step(thrust_accel, dt)
        self.gyro = self.omega + self.flex[:, 1]
        if self.rough:
            self._vibrate(dt)
        self.time += dt

    def _vibrate(self, dt):
        """Rotor imbalance and white noise on the gyro."""
        self.phase = (self.phase + self.rotor * dt) % (2 * math.pi)
        hover = 2 * math.pi * self.vehicle.min.hover_hz
        size = (self.rotor / hover) ** 2 * (self.rotor < 2 * math.pi * SENSOR_HZ) * self.rough.vibration / math.sqrt(len(self.rotor))
        tone = np.array([size @ np.sin(self.phase), size @ np.cos(self.phase), size @ np.sin(self.phase + 1.0)])
        self.gyro = self.gyro + tone + self._rng.normal(size=3) * self.rough.noise * math.sqrt(IMU_HZ * sim.DT)

    def json(self) -> bytes:
        w, x, y, z = self.quat
        vw, _, vy, _ = self.view_quat
        quat = [w * vw - y * vy, x * vw - z * vy, y * vw + w * vy, z * vw + x * vy]  # hover attitude times the view rotation
        body = self.to_hover.T
        state = {"timestamp": self.time, "imu": {"gyro": (body @ self.gyro).tolist(), "accel_body": (body @ self.accel_body).tolist()},
                 "position": self.pos.tolist(), "quaternion": quat, "velocity": self.vel.tolist()}
        return ("\n" + json.dumps(state) + "\n").encode()


def serve(airframe: Airframe, port: int, stop: threading.Event):
    """Answer each servo packet from SITL with the next physics state (lock-step)."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", port))
    sock.settimeout(0.2)
    last_frame = -1
    while not stop.is_set():
        try:
            data, address = sock.recvfrom(128)
        except socket.timeout:
            continue
        if len(data) != 40:
            continue
        magic, rate, frame, *pwm = struct.unpack("<HHI16H", data)
        if magic != 18458:
            continue
        if frame == last_frame:
            continue  # SITL sends a frame again after 1 s without an answer; a second answer would put it one frame behind
        airframe.step(pwm, 1.0 / rate)
        last_frame = frame
        sock.sendto(airframe.json(), address)
    sock.close()


def binary(plane=False) -> Path:
    """The arducopter SITL binary, or the arduplane binary in the same folder."""
    path = os.environ.get("ARDUMORPH_SITL_BIN")
    if not path or not Path(path).is_file():
        raise RuntimeError("set ARDUMORPH_SITL_BIN to the arducopter SITL binary")
    if plane and not Path(path).with_name("arduplane").is_file():
        raise RuntimeError(f"missing {Path(path).with_name('arduplane')}: build it with `./waf plane`")
    return Path(path).with_name("arduplane") if plane else Path(path)


class Sitl:
    """One SITL instance with its plant. Use as a context manager."""

    def __init__(self, vehicle, run_dir, params: dict, script: str | None = None, payload: float | None = None,
                 flex_hz: float = 0.0, speedup: float = 5.0, instance: int = 0, plane: bool | None = None, view_deg: float | None = None, rough: Rough | None = None):
        """params: ArduCopter names. plane: fly ArduPlane as a motor-only QuadPlane tailsitter; the names are translated.
        The default is ArduPlane for a vehicle with a wing.

        view_deg: pitch of the hover frame from the fixed-wing frame of the firmware. The default is the incidence of the reference wing, or 90.
        """
        spec = vehicle.spec
        if spec.frame_class in physics.NON_MATRIX_FRAMES or spec.surfaces:
            raise NotImplementedError(
                "Sitl JSON backend supports matrix multirotors and motor-only tailsitters only "
                f"(not frame_class={spec.frame_class} or control surfaces)"
            )
        wings = spec.wings
        plane = bool(wings) if plane is None else plane
        if view_deg is None:
            view_deg = math.degrees(spec.incidence) if wings else 90.0
        autotest = binary(plane).parents[3] / "Tools/autotest"
        defaults = [autotest / "models/plane.parm", autotest / "default_params/quadplane.parm"] if plane else [autotest / "default_params/copter.parm"]
        for file in defaults:
            if not file.is_file():
                raise RuntimeError(f"missing {file}")
        self.vehicle = vehicle
        self.run_dir = Path(run_dir)
        self.payload = spec.mass_max - spec.mass_min if payload is None else payload
        self.airframe = Airframe(vehicle, self.payload, flex_hz, math.radians(view_deg) if plane else 0.0, rough)
        self.instance = instance
        self.plane = plane
        self.modes, self.hover_mode = (PLANE_MODES, "QHOVER") if plane else (COPTER_MODES, "ALT_HOLD")

        (self.run_dir / "scripts").mkdir(parents=True, exist_ok=True)
        for old in list(self.run_dir.glob("logs/*")) + [self.run_dir / "eeprom.bin"]:
            old.unlink(missing_ok=True)
        if script:
            (self.run_dir / "scripts/ardumorph.lua").write_text(script, encoding="utf-8")
        n = len(spec.rotors)
        sim_params = {
            "SIM_BATT_VOLTAGE": spec.cells * spec.cell_v_max,
            "ARMING_SKIPCHK": -1,
            "LOG_DISARMED": 0,
            "LOG_FILE_DSRMROT": 1,
            "LOG_FILE_BUFSIZE": 16000,  # KiB: with the default 200 KiB, a slow disk (WSL /mnt/c) loses log rows
            "SCHED_LOOP_RATE": 400 if spec.controller.fast_rate else int(round(spec.controller.loop_hz)),  # FSTRATE runs the fast loop
            "RC_OVERRIDE_TIME": -1,
            "FLTMODE_CH": 0,
            "BARO_GND_TEMP": 15,  # standard atmosphere, so the firmware air-density gain is 1
            "SCR_ENABLE": 1 if script else 0,
            **{f"SERVO{i + 1}_FUNCTION": (33 + i if i < 8 else 82 + i - 8) for i in range(n)},
        }
        if plane:
            sim_params |= {
                "LOG_BITMASK": 65535 | 1 << 20,  # all + attitude and QuadPlane PID at the loop rate
                **export.plane_setup(n, view_deg, spec.controller.loop_hz, spec.frame_class),
                "THR_FAILSAFE": 0,
                f"RC{SYSID_SWITCH + 1}_OPTION": 184,
            }
        else:
            sim_params |= {
                "LOG_BITMASK": 176126 | 1 | 4096,  # default + fast attitude + PID
                "FS_THR_ENABLE": 0,
                "FS_GCS_ENABLE": 0,
                "FS_EKF_ACTION": 0,
                "PILOT_THR_BHV": 0,
            }
        flight = dict(params)
        if params.get("INS_HNTCH_ENABLE"):
            flight |= export.notch(vehicle, esc_telemetry=False)  # the JSON backend has no ESC telemetry
        if plane:
            flight.pop("LOG_BITMASK", None)  # the bits have other meanings in ArduPlane
        sim_params |= table.plane(flight) if plane else flight
        (self.run_dir / "sitl.parm").write_text("".join(f"{k} {v}\n" for k, v in sim_params.items()))
        self._command = [str(binary(plane)), "-w", "--model", "JSON:127.0.0.1", "--speedup", str(speedup), "-I", str(instance),
                         "--home", "-35.0,149.0,0,0",  # sea level: the plant uses standard sea-level air density
                         "--defaults", ",".join(str(f) for f in [*defaults, self.run_dir.resolve() / "sitl.parm"])]

    def __enter__(self):
        self._stop = threading.Event()
        self._plant = threading.Thread(target=serve, args=(self.airframe, 9002 + 10 * self.instance, self._stop), daemon=True)
        self._plant.start()
        self._log = open(self.run_dir / "sitl.log", "w")
        self._process = subprocess.Popen(self._command, cwd=self.run_dir, stdout=self._log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        mavutil = _mavutil()
        self.mav = mavutil.mavlink_connection(f"tcp:127.0.0.1:{5760 + 10 * self.instance}", retries=30)
        self.mav.wait_heartbeat(timeout=60)
        self.mav.mav.request_data_stream_send(self.mav.target_system, self.mav.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)
        self.rc = [1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000]
        self.sim_time, self.texts, self.on_tick = 0.0, [], None
        return self

    def __exit__(self, *exc):
        self._process.terminate()
        self._process.wait(timeout=10)
        self._stop.set()
        self._plant.join()
        self._log.close()
        self.mav.close()

    # --- flight helpers. Time is simulation time. Altitude and climb rate are plant truth. ---

    @property
    def alt(self):
        return -self.airframe.pos[2]

    @property
    def climb(self):
        return -self.airframe.vel[2]

    def pump(self, seconds=0.0, until=None, timeout=120.0):
        """Read telemetry and send RC for a time, or until a condition is true."""
        start, wall, last = self.sim_time, time.time(), self.sim_time
        while True:
            msg = self.mav.recv_match(blocking=True, timeout=1.0)
            if self._process.poll() is not None:
                raise RuntimeError(f"SITL exited; see {self.run_dir / 'sitl.log'}")
            if msg is not None:
                kind = msg.get_type()
                if kind == "SYSTEM_TIME":
                    self.sim_time = msg.time_boot_ms / 1000
                    self.mav.mav.rc_channels_override_send(self.mav.target_system, self.mav.target_component, *self.rc)
                    if self.on_tick:
                        self.on_tick()
                elif kind == "STATUSTEXT":
                    self.texts.append(msg.text)
            if until is not None:
                if until():
                    return
                if self.sim_time - start > timeout:
                    raise TimeoutError(f"condition not met in {timeout} s; last messages: {self.texts[-5:]}")
            elif self.sim_time - start >= seconds:
                return
            if self.sim_time != last:
                last, wall = self.sim_time, time.time()
            if time.time() - wall > 600:
                raise TimeoutError("SITL made no progress for 600 s of wall time")


    def set_params(self, values: dict):
        for name, value in values.items():
            for _ in range(3):  # a busy link can lose the answer
                self.mav.param_set_send(name, value)
                ack = self.mav.recv_match(type="PARAM_VALUE", condition=f"PARAM_VALUE.param_id=='{name}'", blocking=True, timeout=10)
                if ack is not None and abs(ack.param_value - value) <= 1e-4 * max(1.0, abs(value)):
                    break
            else:
                raise RuntimeError(f"parameter {name} was not set (asked for {value}, answer {ack and ack.param_value})")

    def get_param(self, name: str) -> float:
        self.mav.param_fetch_one(name)
        msg = self.mav.recv_match(type="PARAM_VALUE", condition=f"PARAM_VALUE.param_id=='{name}'", blocking=True, timeout=10)
        if msg is None:
            raise RuntimeError(f"parameter {name} does not exist in this firmware")
        return msg.param_value

    def mode(self, name: str):
        number = self.modes[name]
        self.mav.set_mode(number)
        self.pump(until=lambda: self.mav.messages.get("HEARTBEAT") is not None and self.mav.messages["HEARTBEAT"].custom_mode == number, timeout=10)

    def wait_ready(self):
        """Wait until the estimator has attitude, velocity and position."""
        self.pump(until=lambda: (m := self.mav.messages.get("EKF_STATUS_REPORT")) is not None and m.flags & 0x37 == 0x37, timeout=120)

    def doublets(self, step=200, seconds=1.5):
        """Roll, then pitch: stick right, centre, left, centre."""
        for channel in (0, 1):
            for pwm in (1500 + step, 1500, 1500 - step, 1500):
                self.rc[channel] = pwm
                self.pump(seconds)

    def arm(self, on=True):
        """Arm or disarm, without the firmware checks."""
        mavutil = _mavutil()
        self.mav.mav.command_long_send(self.mav.target_system, self.mav.target_component,
                                       mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, int(on), 21196, 0, 0, 0, 0, 0)
        self.pump(until=lambda: bool(self.mav.motors_armed()) == on, timeout=20)

    def takeoff(self, altitude=10.0):
        """Arm in the altitude-hold mode (ALT_HOLD or QHOVER), climb, then hold."""
        self.wait_ready()
        self.mode(self.hover_mode)
        self.arm()
        self.rc[2] = 1800
        self.pump(until=lambda: self.alt >= altitude, timeout=60)
        self.rc[2] = 1500
        self.pump(4.0)

    def stabilize_hover(self):
        """Switch to STABILIZE and hold altitude with the throttle stick (SYSID needs a manual-throttle mode)."""
        target = self.alt
        state = {"trim": 1500.0}

        def hold():
            state["trim"] = float(np.clip(state["trim"] - 3.0 * self.climb, 1100, 1900))
            self.rc[2] = int(np.clip(state["trim"] - 60.0 * self.climb - 30.0 * (self.alt - target), 1050, 1950))

        self.on_tick = hold
        self.mode("STABILIZE")

    def sysid(self, axis: int, magnitude: float, f_start=1.0, f_stop=100.0, seconds=20.0):
        """Fly a SYSID mixer chirp on roll (0), pitch (1) or yaw (2), then hold altitude again."""
        self.set_params({"SID_AXIS": 10 + axis, "SID_MAGNITUDE": magnitude, "SID_F_START_HZ": f_start,
                         "SID_F_STOP_HZ": f_stop, "SID_T_FADE_IN": 2, "SID_T_REC": seconds, "SID_T_FADE_OUT": 1})
        seen = len(self.texts)
        wait = seconds + 2 / f_start + 3.0
        if self.plane:  # ArduPlane: a switch starts the chirp in QHOVER
            self.rc[SYSID_SWITCH] = 2000
            self.pump(wait)
            self.rc[SYSID_SWITCH] = 1000
            if not any("SystemID Starting" in t for t in self.texts[seen:]):
                raise RuntimeError(f"the chirp on axis {axis} did not start: {self.texts[seen:]}")
        else:  # ArduCopter: the SYSTEMID mode, entered from a manual-throttle mode
            self.stabilize_hover()
            self.pump(2.0)
            self.mode("SYSTEMID")
            self.pump(wait)
            stopped = [t for t in self.texts[seen:] if "SystemID Stopped" in t]
            if stopped:
                raise RuntimeError(f"the chirp on axis {axis} did not finish: {stopped[0]}")
            self.on_tick = None
            self.rc[2] = 1500
            self.mode("ALT_HOLD")
        self.pump(2.0)

    def land(self):
        """Disarm in the air: the log closes and the plant falls."""
        self.on_tick = None
        self.arm(False)
        self.pump(2.0)

    def log_path(self) -> Path:
        logs = sorted((self.run_dir / "logs").glob("*.BIN"))
        if not logs:
            raise RuntimeError("SITL wrote no dataflash log")
        return logs[-1]
