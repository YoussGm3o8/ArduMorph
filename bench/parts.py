"""Build ardumorph/data/props.json and batteries.json from FPV-DB (https://fpv-db.com, CC BY 4.0).

    python bench/parts.py [COMMIT]

COMMIT pins the fpvdb/fpv-db-data revision (default: the one in the files now). Each entry keeps its source URL.
Changes to the data: units in SI (kg, m), a propeller mass more than 3x from the estimate of spec.prop_mass (a pack mass
on the shop page) is dropped, and an entry that the spec refuses (for example pitch over diameter above 1) is left out.
"""

import json
import re
import sys
import urllib.request
from pathlib import Path

from ardumorph.spec import SpecError, parse_spec, prop_mass

DATA = Path(__file__).parent.parent / "ardumorph" / "data"
REPO = "https://raw.githubusercontent.com/fpvdb/fpv-db-data/{commit}/{name}.json"
CREDIT = {"source": "FPV-DB, https://fpv-db.com, https://github.com/fpvdb/fpv-db-data",
          "license": "CC BY 4.0, https://creativecommons.org/licenses/by/4.0/",
          "changes": "filtered to the fields of ArduMorph, units in kg and m, implausible propeller masses and entries that the spec refuses left out"}
# A small quad: a part goes in only if this specification with the part parses
REFERENCE = {"frame": {"class": 1, "type": 1, "size_m": 0.5}, "mass": {"min_kg": 1.1, "max_kg": 2.1},
             "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16}, "prop": {"diameter_in": 10, "pitch_in": 4.5},
             "battery": {"cells": 4}}
CHEMISTRY = {"LiPo": "lipo", "LiHV": "lihv", "Li-ion": "liion"}


def fetch(commit: str, name: str) -> list[dict]:
    with urllib.request.urlopen(REPO.format(commit=commit, name=name), timeout=60) as r:
        return json.load(r)["items"]


def number(text, unit: str) -> float | None:
    m = re.fullmatch(rf"\s*(\d+(?:\.\d+)?)\s*{unit}\s*", str(text or ""), re.I)
    return float(m.group(1)) if m and float(m.group(1)) > 0 else None


def valid(table: str, values: dict) -> bool:
    try:
        parse_spec(REFERENCE | {table: values})
        return True
    except SpecError:
        return False


def prop(item: dict) -> dict | None:
    s = item["specs"]
    d, pitch, blades = s.get("diameter_in"), s.get("pitch_in"), s.get("blades")
    if not (d and pitch and blades and item["sources"]):
        return None
    out = {"name": f"{item['brand']} {item['model']}", "diameter_in": d, "pitch_in": pitch, "blades": int(blades)}
    grams = s.get("weight_g")
    if grams and 1 / 3 < grams / 1000 / prop_mass(d, blades) < 3:
        out["mass_kg"] = round(grams / 1000, 5)
    return out | {"source": item["sources"][0]} if valid("prop", {k: v for k, v in out.items() if k != "name"}) else None


def battery(item: dict) -> dict | None:
    s = item["specs"]
    cells, chem = number(s.get("cells"), "S"), CHEMISTRY.get(s.get("chemistry"))
    if not (cells and cells == int(cells) and chem and s.get("capacity_mah") and s.get("weight_g") and item["sources"]):
        return None
    out = {"name": f"{item['brand']} {item['model']}", "chemistry": chem, "cells": int(cells),
           "capacity_mah": s["capacity_mah"], "mass_kg": round(s["weight_g"] / 1000, 4)}
    if (c := number(s.get("c_rating"), "C")) is not None:
        out["c_rating"] = c  # the maker's figure: for a LiPo it is often a burst rate, not a continuous one
    size = re.fullmatch(r"\s*(\d+(?:\.\d+)?)\s*x\s*(\d+(?:\.\d+)?)\s*x\s*(\d+(?:\.\d+)?)\s*mm\s*", str(s.get("dimensions_mm") or ""), re.I)
    if size and all(float(x) > 0 for x in size.groups()):
        out["size_m"] = sorted((float(x) / 1000 for x in size.groups()), reverse=True)  # longest along x: the usual mount
    return out | {"source": item["sources"][0]} if valid("battery", {k: v for k, v in out.items() if k != "name"}) else None


def write(name: str, rows: list[dict], commit: str):
    rows = sorted({r["name"]: r for r in rows if r}.values(), key=lambda r: r["name"])
    body = CREDIT | {"revision": commit, "items": rows}
    (DATA / f"{name}.json").write_text(json.dumps(body, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"{name}: {len(rows)} entries")


def main(commit: str):
    write("props", [prop(i) for i in fetch(commit, "props")], commit)
    write("batteries", [battery(i) for i in fetch(commit, "batteries")], commit)


if __name__ == "__main__":
    pinned = json.loads((DATA / "props.json").read_text(encoding="utf-8"))["revision"] if (DATA / "props.json").exists() else None
    main(sys.argv[1] if len(sys.argv) > 1 else pinned or "main")
