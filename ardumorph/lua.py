"""Generate ardumorph.lua: the adapter template with the data of one vehicle."""

import math

from importlib import resources

from . import params
from .physics import Vehicle
from .sim import INPUT_TC
from .tune import BOUNDS_RP

_ENABLED, _MIXER_ONLY = 'add_param(1, "ENABLE", 1)', 'add_param(1, "ENABLE", 0)'

OSC_SRATE = 5.0  # default of AMRF_OSC
OSC_SRATE_HELI = 2.0  # a helicopter hovers with a slew rate of 0.5 (2.7 at most in gusts with quick sticks), and its slow loops need a low limit


def _table(values: dict) -> str:
    return "{" + ", ".join(f"{k} = {v:.6g}" for k, v in values.items()) + "}"


def render(vehicle: Vehicle, low: dict, high: dict, gentle: dict, plane: bool | None = None, speed=(), hover_limit=None, takeoff=1.0) -> str:
    """low, high: scheduled parameters at minimum and maximum mass (ArduCopter names), in hover. gentle: feel dial factors.

    speed: the schedule points above hover, each (airspeed that the sensor shows in m/s, low, high).
    hover_limit: m/s, the airspeed limit of a flight with the hover gains (no airspeed estimate). None: no limit.
    takeoff: factor on the roll and pitch bandwidth in the first seconds of a flight (predict._takeoff).

    plane: ArduPlane QuadPlane parameter names; the default is ArduPlane for a vehicle with a wing.
    """
    spec = vehicle.spec
    plane = bool(spec.wings) if plane is None else plane
    view = (spec.incidence if (spec.vtol is None or spec.vtol.kind == "tailsitter") else 0.0) if (plane and spec.wings) else (math.pi / 2 if plane else 0.0)  # rad, pitch of the hover frame from the body frame of the firmware
    hover_airspeed = 3.0
    floor = {name: BOUNDS_RP[5][0] for name in low if name.startswith("ATC_ANG_")}  # lower range of the angle P parameters
    names = {"input_tc": "ATC_INPUT_TC", "frame_class": "FRAME_CLASS"}
    if plane:
        low, high, floor = params.plane(low), params.plane(high), params.plane(floor)
        speed = [(v, params.plane(a), params.plane(b)) for v, a, b in speed]
        names = dict(zip(names, params.plane(dict.fromkeys(names.values()))))
    points = "".join(f"\n        {{airspeed = {v:.6g}, low = {_table(a)}, high = {_table(b)}}}," for v, a, b in speed) + ("\n    " if speed else "")
    # the roll of a motors-only tailsitter in cruise is the torque of its propellers (flight.side_limit): the guard has a rule for it
    roll_torque = 0.5 * spec.cruise if spec.wings and spec.rotors and spec.vtol is None and not spec.surfaces and spec.cruise else 1e9
    limit = "" if hover_limit is None else f"\n    hover_limit = {hover_limit:.6g},"
    factors = ",\n".join("        {" + ", ".join(f"{x:.6g}" for x in row) + "}" for row in vehicle.factors)
    data = f"""-- Generated for {vehicle.spec.name}. Do not edit: run `ardumorph predict` again.
local DATA = {{
    low = {_table(low)},
    high = {_table(high)},
    speed = {{{points}}},
    floor = {_table(floor)},
    gentle = {_table(gentle)},
    u_min = {vehicle.min.hover:.6g},
    u_max = {vehicle.max.hover:.6g},
    osc = {OSC_SRATE if spec.heli is None else OSC_SRATE_HELI:.6g},
    takeoff = {takeoff:.6g},
    input_tc = {INPUT_TC:.6g},
    view = {view:.6g},
    hover_airspeed = {hover_airspeed:.6g},
    roll_torque = {roll_torque:.6g},
    mass_ratio = {vehicle.spec.mass_max / vehicle.spec.mass_min:.6g},{limit}
    heli = {"true" if spec.heli is not None else "false"},
    names = {{{", ".join(f'{k} = "{v}"' for k, v in names.items())}}},
    factors = {{  -- roll, pitch, yaw, throttle for each motor
{factors}
    }},
}}

"""
    return data + resources.files("ardumorph").joinpath("lua/ardumorph.lua").read_text(encoding="utf-8")


def mixer_only(script: str) -> str:
    """The script with AMRF_ENABLE = 0 as default: it loads the mixer and changes no parameter."""
    if _ENABLED not in script:
        raise RuntimeError("ardumorph.lua has no AMRF_ENABLE default to switch off")
    return script.replace(_ENABLED, _MIXER_ONLY)
