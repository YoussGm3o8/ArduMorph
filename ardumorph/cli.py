"""Command line: ardumorph predict | upload | calibrate | train | analyze | design | sitl | view | gazebo-export | step | mcp."""

import argparse
import sys
from pathlib import Path

import numpy as np

from . import __version__


def _predict(args):
    from . import export
    from .predict import predict
    from .spec import load_spec

    spec = load_spec(args.spec)
    out = Path(args.out or f"{spec.name}_ardumorph")
    if out.is_file():  # before the tune, which takes some time
        raise ValueError(f"'{out}' is a file, and predict writes a folder: give another path with -o")
    result = predict(spec, iters=args.iters, first_flight=args.first_flight, profile=args.profile)
    written = export.files(result.vehicle, result.values, result.script, result.report)
    export.write(out, result.vehicle, result.values, result.script, result.report)
    print(result.report)
    print("Wrote " + ", ".join(str(out / name) for name in written))


def _upload(args):
    from . import upload

    try:
        upload.upload(args.out_dir, args.device, args.baud, dry_run=args.dry_run)
    except ModuleNotFoundError as error:
        raise ValueError(f"the upload needs pymavlink and pyserial ({error}): run uv sync --extra upload") from error


def _calibrate(args):
    import tomllib

    from . import calibrate, noise, physics, spec

    path = Path(args.spec)
    given = tomllib.loads(path.read_text(encoding="utf-8"))
    out, m = calibrate.calibrate(given, args.log)
    new = Path(args.out or path.with_name(f"{path.stem}_calibrated.toml"))
    new.write_text(spec.to_toml(out), encoding="utf-8")
    print(f"hover throttle {m.hover:.3f}, the model gives {physics.at_site(physics.analyze(spec.parse_spec(given))).min.hover:.3f}")
    for i, (axis, ka) in enumerate(zip(("roll", "pitch", "yaw"), m.ka)):
        print(f"{axis} response {ka:.2f} x the model" + (" (not clear)" if m.misfit is not None and m.misfit[i] > calibrate.MISFIT else ""))
    print(f"motor time constant {m.tau:.2f} x the model")
    verdicts = {"good": "good", "near": "near the limit", "high": "too low, the gains are too high", "low": "too low, the gains are too low, or I or angle P is too high", "wrong": "too low, make a new tune"}
    try:
        rows = calibrate.flown(out, m, args.log)
        for a in rows:
            if a["verdict"] == "unknown":
                print(f"{a['axis']} with the gains of this flight: cannot tell, wind or small stick movements hide the margins")
                continue
            print(f"{a['axis']} with the gains of this flight: phase margin {a['pm'][0]:.0f} to {a['pm'][1]:.0f} deg, gain margin {a['gm'][0]:.1f} to {a['gm'][1]:.1f} dB: {verdicts[a['verdict']]}")
        print("These margins are for calm air. With a slow ESC or a very soft frame, the margin can be below the lower number."
              + {"parameters": " The log has no PID messages, so the gains are those of its parameters.",
                 "P only": " The log is slower than the rate loop, so I and D are those of its parameters."}.get(rows[0]["source"], ""))
    except calibrate.LogError as error:
        print(f"margins of this flight: not measured, {error}")
    if m.balance is not None:
        x, y = 1e3 * m.balance
        print(f"balance: the CG is {abs(x):.0f} mm {'forward' if x > 0 else 'aft'} and {abs(y):.0f} mm {'right' if y > 0 else 'left'} of the CG of the specification")
    if m.battery_ohm is not None:
        kept = given["battery"].get("resistance_mohm")
        print(f"battery resistance {1e3 * m.battery_ohm:.1f} mohm" + ("" if kept is None else f" (the specification gives {kept:g} mohm: kept)"))
    if m.bending_hz is not None:
        guess = physics.FLEX_HZ_M / physics.analyze(spec.parse_spec(given)).arm_length
        print(f"bending mode: possibly {m.bending_hz:.1f} Hz (the estimate from the arm length is {guess:.1f} Hz). {noise.mode_text(m.bending_hz, new)}")
    for w in m.warnings:
        print(f"warning: {w}")
    print(f"Wrote {new}. {'Make' if m.bending_hz is None else 'Confirm the bending mode first, then make'} the final tune: ardumorph predict {new}")


def _train(args):
    import torch

    from . import surrogate

    device = args.device or ("cuda" if torch.cuda.is_available() else "cpu")
    work = Path(args.work)
    work.mkdir(parents=True, exist_ok=True)
    dataset = work / f"dataset_{args.vehicles}_{args.seed}.npz"
    if dataset.is_file():
        data = dict(np.load(dataset))
        print(f"Loaded {dataset}")
    else:
        data = surrogate.make_dataset(args.vehicles, args.seed, device, chunk=args.chunk)
        np.savez(dataset, **data)
    model = surrogate.train(data)
    path = args.model if args.model.endswith(".npz") else args.model + ".npz"  # np.savez_compressed adds it
    np.savez_compressed(path, **model)
    print(f"Wrote {path}: {model['vehicles']} vehicles, {len(data['ok']) - model['vehicles']} dropped (margin limits not met)")


def _design(args):
    from . import design, design_plane, spec

    asked = {k: v for k, v in vars(args).items() if k in (*design.LIMITS, *design_plane.LIMITS, "goal", "chemistry") and v is not None}
    r = design.design(asked | ({"avionics_separate": True} if args.avionics_separate else {}) | {"vehicle": "plane" if args.plane else "multirotor"})
    for line in r["assumed"]:
        print(f"assumed: {line}")
    if not r["options"]:
        change = "; ".join(f"{b['key']} {b['best']} instead of {b['asked']}" for b in r["blocked"])
        raise ValueError("no design meets all the requirements. " + (f"One of these changes is enough: {change}" if change else "A change of one limit is not enough: change two or more"))
    for i, o in enumerate(r["options"], 1):
        s = o["spec"]
        m, p, b = s["motor"], s["prop"], s["battery"]
        if args.plane:
            w = s["wings"][0]
            print(f"option {i}: wing {w['span_m']:.2f} m, {w['area_m2']:.2f} m2, motor {m['stator_diameter_mm']:g}x{m['stator_height_mm']:g} mm {m['kv']:g} KV (about {1000 * m['mass_kg']:.0f} g), "
                  f"propeller {p['diameter_in']:g}x{p['pitch_in']:g} in, ESC {s['esc']['current_a']:g} A, battery {b['cells']}S {b['capacity_mah']:g} mAh {b['chemistry']} {b['c_rating']}C "
                  f"(about {b['mass_kg']:.2f} kg)\n  takeoff {o['takeoff_kg']:.2f} kg, at a cruise speed of {o['cruise_ms']:.1f} m/s: flight {o['flight_min']:.0f} min, range {o['range_km']:.0f} km "
                  f"(with a reserve of 20 %), stall {o['stall_ms']:.1f} m/s, top speed {o['speed_ms']:.0f} m/s, climb {o['climb_ms']:.1f} m/s")
            continue
        print(f"option {i}: {o['rotors']} motors {m['stator_diameter_mm']:g}x{m['stator_height_mm']:g} mm {m['kv']:g} KV (about {1000 * m['mass_kg']:.0f} g), propeller "
              f"{p['diameter_in']:g}x{p['pitch_in']:g} in {p['blades']} blades, ESC {s['esc']['current_a']:g} A, battery {b['cells']}S {b['capacity_mah']:g} mAh {b['chemistry']} "
              f"{b['c_rating']}C (about {b['mass_kg']:.2f} kg), frame {1000 * o['size_m']:.0f} mm\n  takeoff {o['takeoff_kg']:.2f} kg, hover {o['hover_min']:.0f} min (with a reserve of 20 %), "
              f"top speed {o['speed_ms']:.0f} m/s, thrust to weight {o['twr']:.1f}" + (f", avionics battery {b['avionics_wh']:g} Wh" if "avionics_wh" in b else ""))
    if args.out:
        if not 1 <= args.option <= len(r["options"]):
            raise ValueError(f"--option must be from 1 to {len(r['options'])}")
        Path(args.out).write_text(spec.to_toml(r["options"][args.option - 1]["spec"]), encoding="utf-8")
        print(f"Wrote option {args.option} to {args.out}. Put in the values of the parts that you buy.")


def _analyze(args):
    from . import logs, noise

    s = logs.summary(args.log)
    if s["guard"]:
        print("guard: " + "; ".join(f"{e['axis']} cut to {e['factor']:.2f} at {e['t']:.1f} s ({e['why']})" for e in s["guard"]))
    if s["dmod"]:
        print("slew limiter: lowest Dmod " + ", ".join(f"{axis} {x:.2f}" for axis, x in s["dmod"].items()))
    for e in s["transitions"]:
        print(f"transition at {e['t']:.1f} s: failed after {e['seconds']:.1f} s. {e['why']}")
    def margins(a):
        if "problem" in a:
            raise ValueError(a["problem"])
        return f"phase margin {a['pm']:.1f} deg, gain margin {a['gm']:.1f} dB" if "pm" in a else "no SYSID chirp"

    print("\n".join(noise.text(s["noise"])))  # before the margins: an axis with a problem ends the command
    for a in s["surfaces"]:
        print(f"{a['axis']} surfaces: {margins(a)}")
    for a in s["axes"]:
        if "tracking" in a or "problem" in a:
            print(f"{a['axis']}: {', '.join(f'{k} {v:.4g}' for k, v in a.get('tracking', {}).items())}, {margins(a)}")
        else:
            print(f"{a['axis']}: the log has no rate controller messages")


def _sitl(args):
    from . import validate
    from .predict import predict
    from .spec import load_spec

    result = predict(load_spec(args.spec))
    out = validate.run(result, args.out or f"{result.vehicle.spec.name}_sitl", args.mode)
    if "chirps" in out:  # vehicle with a wing
        print("mass  airspeed  axis   phase margin (deg)  gain margin (dB)  model phase margin (deg)")
        for c in out["chirps"]:
            print(f"{c['mass']:4s} {c['airspeed']:8.1f}  {c['axis']:5s} {c['pm']:19.1f} {c['gm']:17.1f} {c['model_pm']:25.1f}")
        out = {k: v for k, v in out.items() if k not in ("chirps", "points")}
    for t in out.pop("transitions", []):  # vehicle with a wing
        print(f"transition to {t['to']}: altitude loss {t['loss_m']:.2f} m, gain {t['gain_m']:.2f} m, end speed {t['speed_end_ms']:.1f} m/s, {'; '.join(t['messages'])}")
    for name, value in out.items():
        print(f"{name}: {', '.join(f'{x:.3f}' for x in (value if isinstance(value, list) else [value]))}")


def _view(args):
    from . import gazebo

    gazebo._self_check()
    if args.compare:
        stock = tuple(int(x) for x in args.stock_frame.split(",")) if args.stock_frame else None
        gazebo.compare(args.spec, args.compare, args.follow, args.flex, stock)
    else:
        gazebo.demo(args.spec, args.follow)


def _gazebo_export(args):
    from . import gazebo_export
    from .spec import load_spec

    spec = load_spec(args.spec)
    shape = None
    if args.step:
        from . import cad
        shape = cad.read(args.step, args.front_deg, args.propellers)
    written = gazebo_export.export(spec, args.out_dir, payload=args.payload, shape=shape)
    print("Wrote " + ", ".join(str(p) for p in written.values()))


def _step(args):
    import tomllib

    from . import cad, spec

    g = cad.read(args.step, args.front_deg, args.propellers)
    print(cad.text(g))
    print(f"front: {g.front_deg:.1f} deg. When the nose is not there, give another --front-deg")
    motors = g.motors
    if args.out:
        if not args.spec:
            raise ValueError("-o needs --spec: the specification that has the weight, the motor and the battery")
        out = cad.apply(tomllib.loads(Path(args.spec).read_text(encoding="utf-8")), g)
        spec.parse_spec(out)
        Path(args.out).write_text(spec.to_toml(out), encoding="utf-8")
        motors = out.get("motors", motors)  # a vehicle with a wing keeps the order and the spins of the specification
        print(f"Wrote {args.out}")
    for m in motors:
        print(f"motor at {m['position_m']} m, spin {m['spin']}" + (f", axis {m['axis']}" if "axis" in m else ""))


def _add_step(p):
    p.add_argument("--front-deg", type=float, metavar="DEG", help="direction of the nose from the CAD X axis, counterclockwise from above; default: where the motors tilt to, or a direction that fits the frame")
    p.add_argument("--propellers", metavar="NAME", help="a part of the names of the propellers in the CAD file, or the numbers of the parts: 3,8,12,15")


def _mcp(args):
    try:
        from . import mcp_server
    except ModuleNotFoundError as error:
        raise RuntimeError("the MCP server needs the mcp extra: run uv sync --extra mcp") from error
    mcp_server.server().run()


def _count(text: str) -> int:
    """A whole number of 0 or more."""
    value = int(text)
    if value < 0:
        raise argparse.ArgumentTypeError("use 0 or more")
    return value


def _file_error(error: OSError) -> str:
    """One line for a file or a folder that the command cannot use."""
    if error.filename is None:  # not a file: a serial port, a network link
        return str(error)
    if Path(error.filename).is_dir():  # Windows tells "permission denied" for a folder
        return f"'{error.filename}' is a folder, give a file"
    if isinstance(error, (FileExistsError, NotADirectoryError)):
        return f"'{error.filename}' is a file, or is in a file: give a folder"
    return f"'{error.filename}': {(error.strerror or str(error)).lower()}"


def main(argv=None):
    parser = argparse.ArgumentParser(prog="ardumorph", description="Zero-shot tuning for ArduPilot 4.7 multirotors, helicopters, planes, and VTOLs")
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("predict", help="make the parameter file and the Lua script for an airframe")
    p.add_argument("spec", help="airframe specification (TOML)")
    p.add_argument("-o", "--out", help="output directory")
    p.add_argument("--iters", type=_count, default=300, help="refinement iterations")
    p.add_argument("--first-flight", action="store_true", help="a tune with more margin for a vehicle that has not flown yet")
    p.add_argument("--profile", choices=("standard", "sport"), default="standard",
                   help="sport: less margin (35 deg, 4.5 dB) for faster disturbance rejection; needs a calibrated multirotor specification")
    p.set_defaults(run=_predict)

    p = sub.add_parser("upload", help="load ardumorph.param and ardumorph.lua into the flight controller over MAVLink, then reboot it")
    p.add_argument("out_dir", help="output directory of predict")
    p.add_argument("device", help="COM3, /dev/ttyACM0, tcp:host:port or udpin:0.0.0.0:14550")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--dry-run", action="store_true", help="write the backup and print the changes, but set nothing (no script, no reboot)")
    p.set_defaults(run=_upload)

    p = sub.add_parser("calibrate", help="correct the specification with the log of one hover flight")
    p.add_argument("spec", help="airframe specification (TOML)")
    p.add_argument("log", help="dataflash log (.bin) of the hover flight")
    p.add_argument("-o", "--out", help="calibrated specification; default: <spec>_calibrated.toml")
    p.set_defaults(run=_calibrate)

    p = sub.add_parser("train", help="make the dataset and train the surrogate model")
    p.add_argument("--vehicles", type=int, default=5000)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--chunk", type=int, default=84, help="vehicles tuned together; lower it if GPU memory is short")
    p.add_argument("--device")
    p.add_argument("--work", default="local/train", help="directory for the dataset")
    p.add_argument("--model", default=str(Path(__file__).parent / "data" / "surrogate.npz"))
    p.set_defaults(run=_train)

    p = sub.add_parser("analyze", help="tracking metrics and SYSID margins from a dataflash log")
    p.add_argument("log")
    p.set_defaults(run=_analyze)

    from . import design_plane
    from .design import GOALS, LIMITS, PACKS
    p = sub.add_parser("design", help="find the best multirotor or plane, in numbers, for the requirements that you give")
    p.add_argument("--plane", action="store_true", help="design a plane; default: a multirotor")
    for name in {**LIMITS, **design_plane.LIMITS}:
        whole = name in ("cells", "rotors")
        limits = [f"{who}{t[name][0]:g} to {t[name][1]:g}" for who, t in (("multirotor: ", LIMITS), ("plane: ", design_plane.LIMITS)) if name in t]
        p.add_argument("--" + name.replace("_", "-"), type=int if whole else float, metavar="N" if whole else "X", help="; ".join(limits))
    p.add_argument("--goal", choices=tuple(GOALS), default="light", help="light: the lightest vehicle; time: the longest flight; small: the smallest frame or wing span")
    p.add_argument("--chemistry", choices=tuple(PACKS), help="battery type; default: the better one")
    p.add_argument("--avionics-separate", action="store_true", help="a second battery gives the avionics power")
    p.add_argument("-o", "--out", help="write the specification of one option (.toml)")
    p.add_argument("--option", type=int, default=1, help="the option that -o writes")
    p.set_defaults(run=_design)

    p = sub.add_parser("sitl", help="fly the standard test flight in ArduCopter or ArduPlane SITL and print the measurements")
    p.add_argument("spec")
    p.add_argument("-o", "--out", help="run directory")
    p.add_argument("--mode", default="ardumorph", help="ardumorph, fixed, amc, quicktune, quicktune_min, autotune or autotune_min")
    p.set_defaults(run=_sitl)

    p = sub.add_parser("view", help="show a SITL demo flight with a payload drop in Gazebo")
    p.add_argument("spec")
    p.add_argument("--compare", metavar="BASELINE", help="fly ArduMorph and a baseline side by side: amc, quicktune or fixed")
    p.add_argument("--follow", action="store_true", help="the camera follows the vehicle; the default is a free camera")
    p.add_argument("--flex", action="store_true", help="with --compare: the two airframes have an arm bending mode")
    p.add_argument("--stock-frame", metavar="CLASS,TYPE", help="with --compare amc: the baseline uses this standard ArduPilot mixer")
    p.set_defaults(run=_view)

    p = sub.add_parser("gazebo-export", help="export a physics-matched Gazebo Harmonic model and SITL setup files")
    p.add_argument("spec", help="airframe specification (TOML)")
    p.add_argument("out_dir", help="output directory")
    p.add_argument("--payload", type=float, default=0.0, help="payload mass in kg (default: 0)")
    p.add_argument("--step", metavar="FILE", help="STEP file of the vehicle: Gazebo shows its shape")
    _add_step(p)
    p.set_defaults(run=_gazebo_export)

    p = sub.add_parser("step", help="read the motor positions, the propellers and the drag area from a STEP file of a multirotor, a tiltrotor or a QuadPlane")
    p.add_argument("step", metavar="FILE", help="STEP file (.step, .stp) of the whole vehicle")
    p.add_argument("--spec", help="specification with the weight, the motor and the battery")
    p.add_argument("-o", "--out", help="write the specification with the geometry of the STEP file")
    _add_step(p)
    p.set_defaults(run=_step)

    p = sub.add_parser("mcp", help="serve ArduMorph to an AI agent (Model Context Protocol over stdin and stdout)")
    p.set_defaults(run=_mcp)

    args = parser.parse_args(argv)
    from . import upset
    upset.use_workers()  # this entry point has a __main__ guard (and so has the console script)
    try:
        args.run(args)
    except OSError as error:
        sys.exit(f"error: {_file_error(error)}")
    except (ValueError, RuntimeError, ImportError) as error:
        sys.exit(f"error: {error}")


if __name__ == "__main__":
    main()
