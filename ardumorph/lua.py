"""Generate ardumorph.lua: the adapter template with the data of one vehicle."""

from importlib import resources

from .physics import Vehicle
from .sim import INPUT_TC
from .tune import BOUNDS_RP

_ENABLED, _MIXER_ONLY = 'add_param(1, "ENABLE", 1)', 'add_param(1, "ENABLE", 0)'

OSC_SRATE = 5.0  # default of AMRF_OSC


def _table(values: dict) -> str:
    return "{" + ", ".join(f"{k} = {v:.6g}" for k, v in values.items()) + "}"


def render(vehicle: Vehicle, low: dict, high: dict, gentle: dict) -> str:
    """low, high: scheduled parameters at minimum and maximum mass. gentle: feel dial factors."""
    floor = {name: BOUNDS_RP[5][0] for name in low if name.startswith("ATC_ANG_")}  # lower range of the angle P parameters
    factors = ",\n".join("        {" + ", ".join(f"{x:.6g}" for x in row) + "}" for row in vehicle.factors)
    data = f"""-- Generated for {vehicle.spec.name}. Do not edit: run `ardumorph predict` again.
local DATA = {{
    low = {_table(low)},
    high = {_table(high)},
    floor = {_table(floor)},
    gentle = {_table(gentle)},
    u_min = {vehicle.min.hover:.6g},
    u_max = {vehicle.max.hover:.6g},
    osc = {OSC_SRATE:.6g},
    input_tc = {INPUT_TC:.6g},
    factors = {{  -- roll, pitch, yaw, throttle for each motor
{factors}
    }},
}}

"""
    return data + resources.files("ardumorph").joinpath("lua/ardumorph.lua").read_text()


def mixer_only(script: str) -> str:
    """The script with AMRF_ENABLE = 0 as default: it loads the mixer and changes no parameter."""
    if _ENABLED not in script:
        raise RuntimeError("ardumorph.lua has no AMRF_ENABLE default to switch off")
    return script.replace(_ENABLED, _MIXER_ONLY)
