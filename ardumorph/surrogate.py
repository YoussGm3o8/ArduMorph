"""Layer 2 surrogate: random airframes, the tuned-parameter dataset and the ensemble model.

The model maps the morphology encoding mu (7 values in [-1, 1]) of one mass case to
dimensionless tuned parameters of roll, pitch and yaw. Only the training needs PyTorch.
"""

import ast
import hashlib
import math
from pathlib import Path

import numpy as np

from . import tune
from .physics import CT_COEF, DRIVE_RESISTANCE, FIGURE_OF_MERIT, RHO, G, Vehicle, analyze, mass_properties
from .spec import SpecError, parse_spec, wing_axes, prop_mass as estimated_prop_mass

MODEL_FILE = "surrogate.npz"
ENSEMBLE = 5
DATASET_SOURCES = ("aero", "errors", "frames", "physics", "sim", "spec", "surrogate", "tune")  # the modules that make the dataset
# model outputs per axis: roll and pitch use P, I, D, FLTD, angle P; yaw uses P, I, FLTE, angle P
USED = np.array([[1, 1, 1, 1, 0, 1], [1, 1, 1, 1, 0, 1], [1, 1, 0, 0, 1, 1]], dtype=bool)


# --- random airframes -------------------------------------------------------

def _ring(n, radius, start):
    ang = np.radians(start + 360 / n * np.arange(n))
    return np.column_stack([radius * np.cos(ang), radius * np.sin(ang), np.zeros(n)])


def sample_spec(rng: np.random.Generator) -> dict:
    """One random airframe as a spec dictionary. Component values follow size scaling laws with spread."""
    u = rng.uniform
    spread = lambda sigma: math.exp(rng.normal(0, sigma))
    d_in = math.exp(u(math.log(2.0), math.log(50.0)))
    d = d_in * 0.0254
    layout = rng.choice(["quad", "hexa", "octa", "x8", "deadcat"], p=[0.4, 0.2, 0.1, 0.1, 0.2])
    n_ring = {"quad": 4, "hexa": 6, "octa": 8, "x8": 4, "deadcat": 4}[layout]
    arm = d / 2 * u(1.15, 1.6) / math.sin(math.pi / n_ring)
    pos = _ring(n_ring, arm, 180 / n_ring)
    spins = ["ccw", "cw"] * (n_ring // 2)
    if layout == "deadcat":  # front arms swept out, rear arms swept in, body shifted
        pos[:, 0] *= np.where(pos[:, 0] > 0, u(0.5, 0.9), u(1.0, 1.3))
        pos[:, 1] *= np.where(pos[:, 0] > 0, u(1.1, 1.4), u(0.8, 1.0))
    if layout == "x8":
        lower = pos + [0, 0, 0.25 * d + 0.03]
        pos, spins = np.vstack([pos, lower]), spins + spins[1:] + spins[:1]
    n = len(pos)

    ratio = float(np.clip(0.95 - 0.2 * math.log(d_in / 2) + rng.normal(0, 0.08), 0.27, 0.98))
    blades = 3 if d_in < 7 and u() < 0.6 else 2
    cells = int(np.clip(round(3 + 2.2 * math.log(d_in / 2) + rng.normal(0, 1)), 2, 14))
    volts = 4.2 * cells
    tip_speed = u(100, 170)  # m/s at full throttle
    kv = tip_speed / (math.pi * d) * 60 / (0.75 * volts)

    # size the motor for the propeller load at full throttle
    c_t = CT_COEF * ratio * (blades / 2) ** 0.8
    c_p = c_t**1.5 / (FIGURE_OF_MERIT * math.sqrt(math.pi / 2))
    rev = tip_speed / (math.pi * d)
    power = c_p * RHO * rev**3 * d**5
    current = power / (0.8 * volts)
    resistance = u(0.15, 0.45) * volts / (DRIVE_RESISTANCE * current)  # 15 to 45 % of the voltage lost at full current
    motor_mass = power / (1000 * float(np.clip(6 * (28 / d_in) ** 0.8, 5, 25))) * spread(0.2)
    prop_mass = estimated_prop_mass(d_in, blades) * spread(0.2)
    thrust = c_t * RHO * rev**2 * d**4  # rough, for mass sizing only

    twr = math.exp(u(math.log(2.2), math.log(12.0 if d_in < 8 else 5.0)))
    mass_min = 0.8 * n * thrust / (twr * G)
    mass_max = mass_min * (1 + u(0.0, 1.0))
    box = lambda mass, density, shape: (np.array(shape) * (mass / density / np.prod(shape)) ** (1 / 3)).tolist()
    battery_mass = mass_min * u(0.2, 0.4)
    return {
        "name": f"{layout}{d_in:.1f}",
        "prop": {"diameter_in": d_in, "pitch_in": d_in * ratio, "blades": blades, "mass_kg": prop_mass},
        "motor": {"kv": kv, "resistance_ohm": resistance, "no_load_current_a": 0.03 * current, "mass_kg": motor_mass,
                  "stator_diameter_mm": 22 * (motor_mass / 0.033) ** 0.38 * spread(0.15)},
        "battery": {"cells": cells, "mass_kg": battery_mass, "position_m": [u(-0.1, 0.1) * arm, 0.0, u(-0.15, 0.15) * arm],
                    "size_m": box(battery_mass, 2000, (3, 1.2, 1))},
        "mass": {"min_kg": mass_min, "max_kg": mass_max, "arm_kg": mass_min * u(0.01, 0.04),
                 "body_size_m": [arm * u(0.5, 0.9), arm * u(0.3, 0.6), arm * u(0.1, 0.3)],
                 "payload_position_m": [u(-0.15, 0.15) * arm, u(-0.15, 0.15) * arm, u(0.05, 0.3) * arm],
                 "payload_size_m": box(max(mass_max - mass_min, 1e-3), 500, (1, 1, 0.8))},
        "esc": {"telemetry": bool(u() < 0.5)},
        "motors": [{"position_m": p.tolist(), "spin": s} for p, s in zip(pos, spins)],
    }


def sample_wing_spec(rng: np.random.Generator) -> dict:
    """One random airframe with a wing: sample_spec with a [wing] section. The wing mass adds to the two masses."""
    d = sample_spec(rng)
    u = rng.uniform
    wing_mass = d["mass"]["min_kg"] * u(0.08, 0.18)
    d["mass"]["min_kg"] += wing_mass
    d["mass"]["max_kg"] += wing_mass
    mass = d["mass"]["min_kg"]
    loading = u(40.0, 150.0) * (mass / 2.0) ** (1 / 3)  # N/m^2; a larger vehicle has a higher wing loading
    area = mass * G / loading
    span = math.sqrt(u(4.0, 8.0) * area)
    chord = area / span
    incidence = u(30.0, 70.0)
    stall = math.sqrt(2 * loading / (RHO * 1.2))  # m/s, for a lift coefficient of 1.2
    d["wing"] = {
        "span_m": span, "area_m2": area, "incidence_deg": incidence, "mass_kg": wing_mass, "cruise_ms": stall * u(1.4, 1.9),
        "position_m": [0.0, 0.0, 0.0], "body_drag_area_m2": 0.02 * (mass / 1.6) ** (2 / 3) * u(0.6, 1.5),
    }
    d["name"] = f"wing{incidence:.0f}_{d['name']}"
    # A designer puts the wing behind the centre of gravity: the airframe is then stable in pitch in forward flight.
    # The quarter-chord point is `aft` behind the CG along the chord, at the mass that has the CG more to the rear.
    aft = u(0.05, 0.20) * chord
    try:
        for _ in range(4):  # the wing mass moves the CG
            spec = parse_spec(d)
            forward, _ = wing_axes(spec.wings[0])
            rear = min(float(mass_properties(spec, payload)[1] @ forward) for payload in (0.0, spec.mass_max - spec.mass_min))
            d["wing"]["position_m"] = ((rear - aft) * forward).tolist()
    except SpecError:
        pass  # not a possible airframe: analyze gives the error
    return d


def sample_vehicles(count: int, seed: int) -> list[Vehicle]:
    """Random airframes that pass the Layer 1 checks (can hover at maximum mass, positive body mass)."""
    rng = np.random.default_rng(seed)
    vehicles = []
    while len(vehicles) < count:
        try:
            vehicles.append(analyze(parse_spec(sample_spec(rng))))
        except SpecError:
            pass  # not a flyable combination: draw again
    return vehicles


# --- dataset ----------------------------------------------------------------

def plants_of(vehicles) -> tune.Plant:
    """Axis plants in the order vehicle, mass case (min, max), axis. Shape [V * 6]."""
    return tune.Plant.cat([tune.axis_plants(v, c) for v in vehicles for c in (v.min, v.max)])


def pairs(vehicles: int) -> np.ndarray:
    """For plants_of order: the index of the same axis at the other mass case."""
    return np.arange(vehicles * 6).reshape(-1, 2, 3)[:, ::-1].reshape(-1)


def invariants_of(vehicles) -> np.ndarray:
    """[V * 2, 7], one row per vehicle and mass case."""
    return np.array([c.invariants for v in vehicles for c in (v.min, v.max)])


def to_dimensionless(params, plant: tune.Plant):
    """[B, 6] parameters -> log of dimensionless groups (crossover * tau, I/P * tau, D/(P tau), filters * tau, angle P * tau)."""
    p, i, d, fltd, flte, ang = params.T
    tau = plant.tau_m
    groups = np.stack([p * plant.ka * tau, i / p * tau, d / (p * tau), fltd * tau, flte * tau, ang * tau], axis=1)
    return np.log(np.maximum(groups, 1e-12))


def from_dimensionless(log_groups, plant: tune.Plant):
    g = np.exp(log_groups)
    tau = plant.tau_m
    p = g[:, 0] / (plant.ka * tau)
    params = np.stack([p, g[:, 1] * p / tau, g[:, 2] * p * tau, g[:, 3] / tau, g[:, 4] / tau, g[:, 5] / tau], axis=1)
    return np.clip(params, *tune.bounds(plant.yaw))


def make_dataset(count: int, seed: int, device: str, chunk: int = 84, iters: int = 400, progress=print) -> dict:
    """Tune `count` random vehicles. Returns invariants [V, 2, 7], targets [V, 2, 3, 6] (log dimensionless), ok [V]."""
    vehicles = sample_vehicles(count, seed)
    targets, oks = [], []
    for start in range(0, count, chunk):
        plant = plants_of(vehicles[start:start + chunk])
        result = tune.tune(plant, iters=iters, pair=pairs(len(vehicles[start:start + chunk])), device=device)
        targets.append(to_dimensionless(result.params, plant).reshape(-1, 2, 3, 6))
        oks.append(result.ok.reshape(-1, 6).all(1))
        progress(f"tuned {min(start + chunk, count)}/{count} vehicles, {int(np.concatenate(oks).sum())} inside the margin limits")
    return {"invariants": invariants_of(vehicles).reshape(-1, 2, 7), "targets": np.concatenate(targets), "ok": np.concatenate(oks)}


def tuner_code() -> str:
    """A short code of the source that makes the dataset. It changes with the statements of the source, not with the comments."""
    trees = [ast.dump(ast.parse((Path(__file__).parent / f"{name}.py").read_text(encoding="utf-8"))) for name in DATASET_SOURCES]
    return hashlib.sha256("".join(trees).encode()).hexdigest()[:8]


# --- model ------------------------------------------------------------------

def encode(invariants, lo, hi):
    """Paper Eq. 4: log-affine map of the invariants to [-1, 1], and a flag for values outside the cohort."""
    mu = 2 * (np.log(invariants) - np.log(lo)) / (np.log(hi) - np.log(lo)) - 1
    return np.clip(mu, -1, 1), (np.abs(mu) > 1).any(-1)


def train(data: dict, epochs: int = 600, seed: int = 0, progress=print) -> dict:
    """Fit the ensemble on the vehicles that met the margin limits. Returns the model dictionary: numpy arrays. Needs PyTorch."""
    import torch

    torch.manual_seed(seed)
    net_of = lambda: torch.nn.Sequential(torch.nn.Linear(7, 64), torch.nn.SiLU(), torch.nn.Linear(64, 64), torch.nn.SiLU(),
                                         torch.nn.Linear(64, int(USED.sum())))
    keep = np.asarray(data["ok"])
    x_raw = np.asarray(data["invariants"])[keep].reshape(-1, 7)
    y = np.asarray(data["targets"])[keep].reshape(-1, 18)[:, USED.flatten()]
    lo, hi = x_raw.min(0), x_raw.max(0)
    mean, std = y.mean(0), np.maximum(y.std(0, ddof=1), 1e-6)
    x = torch.tensor(encode(x_raw, lo, hi)[0], dtype=torch.float32)
    y = torch.tensor((y - mean) / std, dtype=torch.float32)

    order = torch.randperm(len(x))
    n_held = max(1, len(x) // 10)  # at least one vehicle for the held-out error and the spread limit
    held, fit = order[:n_held], order[n_held:]
    nets = []
    for member in range(ENSEMBLE):
        net = net_of()
        opt = torch.optim.Adam(net.parameters(), lr=3e-3)
        schedule = torch.optim.lr_scheduler.CosineAnnealingLR(opt, epochs)
        rows = fit[torch.randint(len(fit), (len(fit),))]  # bootstrap sample
        for _ in range(epochs):
            for batch in rows[torch.randperm(len(rows))].split(256):
                opt.zero_grad()
                torch.nn.functional.mse_loss(net(x[batch]), y[batch]).backward()
                opt.step()
            schedule.step()
        nets.append(net)
        progress(f"ensemble member {member + 1}/{ENSEMBLE} trained")

    with torch.no_grad():
        out = torch.stack([net(x[held]) for net in nets]).double().numpy()
    error = np.abs((out.mean(0) - y[held].numpy()) * std)  # log units
    spread = (out.std(0, ddof=1) * std).mean(1)
    progress(f"held-out error: median {np.median(error):.3f}, 95th percentile {np.quantile(error, 0.95):.3f} (log units)")
    weights = {f"net{i}.{name}": w.numpy() for i, net in enumerate(nets) for name, w in net.state_dict().items()}
    return weights | {
        "lo": lo, "hi": hi, "mean": mean, "std": std,
        "spread_limit": np.quantile(spread, 0.99),  # above this the vehicle is out of distribution
        "held_out_error": np.median(error), "vehicles": np.array(int(keep.sum())),
    }


def load(path=None) -> dict:
    source = Path(path) if path else Path(__file__).parent / "data" / MODEL_FILE
    if not source.is_file():
        raise FileNotFoundError(f"no surrogate model at {source}; run `ardumorph train`")
    with source.open("rb") as f, np.load(f, allow_pickle=False) as file:
        return dict(file)


def _forward(model: dict, member: int, x):
    """Output of one network: three linear layers with SiLU between them."""
    for layer in (0, 2, 4):
        x = x @ model[f"net{member}.{layer}.weight"].T.astype(float) + model[f"net{member}.{layer}.bias"]
        if layer < 4:
            x = x / (1 + np.exp(-x))
    return x


def predict(model: dict, invariants, plant: tune.Plant):
    """Parameters [M * 3, 6] for M mass cases, and an out-of-distribution flag [M] (an invariant outside the training range).

    invariants: [M, 7]. plant: the axis plants of the same cases, [M * 3].
    """
    x, outside = encode(invariants, model["lo"], model["hi"])
    out = np.stack([_forward(model, i, x) for i in range(ENSEMBLE)]) * model["std"] + model["mean"]
    log_groups = np.zeros((len(x), 18))
    log_groups[:, USED.flatten()] = out.mean(0)
    params = from_dimensionless(log_groups.reshape(-1, 6), plant)
    # Only the invariant range marks a vehicle out of distribution. A large spread of the networks gives a poor start only:
    # the optimizer refines the gains in the physics model, and predict also tries the analytic start when a refinement fails.
    return params, outside
