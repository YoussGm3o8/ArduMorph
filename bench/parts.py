"""Build ardumorph/data/props.json and batteries.json from FPV-DB (https://fpv-db.com, CC BY 4.0).

    python bench/parts.py [COMMIT]

COMMIT pins the fpvdb/fpv-db-data revision (default: the one in the files now). Each entry keeps its source URLs.
A propeller mass more than 3x from the estimate of spec.prop_mass is a pack mass on the shop page: it is dropped.
"""

import json
import re
import sys
import urllib.request
from pathlib import Path

from ardumorph.spec import prop_mass

DATA = Path(__file__).parent.parent / "ardumorph" / "data"
REPO = "https://raw.githubusercontent.com/fpvdb/fpv-db-data/{commit}/{name}.json"
CREDIT = "FPV-DB (https://fpv-db.com), CC BY 4.0"
CHEMISTRY = {"LiPo": "lipo", "LiHV": "lihv", "Li-ion": "liion"}


def fetch(commit: str, name: str) -> list[dict]:
    with urllib.request.urlopen(REPO.format(commit=commit, name=name), timeout=60) as r:
        return json.load(r)["items"]


def number(text, unit: str) -> float | None:
    m = re.fullmatch(rf"\s*(\d+(?:\.\d+)?)\s*{unit}\s*", str(text or ""), re.I)
    return float(m.group(1)) if m else None


def prop(item: dict) -> dict | None:
    s = item["specs"]
    d, pitch, blades = s.get("diameter_in"), s.get("pitch_in"), s.get("blades")
    if not (d and pitch and blades):
        return None
    out = {"name": f"{item['brand']} {item['model']}", "diameter_in": d, "pitch_in": pitch, "blades": int(blades)}
    grams = s.get("weight_g")
    if grams and 1 / 3 < grams / 1000 / prop_mass(d, blades) < 3:
        out["mass_kg"] = round(grams / 1000, 5)
    return out | {"source": item["sources"][0]}


def battery(item: dict) -> dict | None:
    s = item["specs"]
    cells, chem = number(s.get("cells"), "S"), CHEMISTRY.get(s.get("chemistry"))
    if not (cells and chem and s.get("capacity_mah") and s.get("weight_g")):
        return None
    out = {"name": f"{item['brand']} {item['model']}", "chemistry": chem, "cells": int(cells),
           "capacity_mah": s["capacity_mah"], "mass_kg": round(s["weight_g"] / 1000, 4)}
    if (c := number(s.get("c_rating"), "C")) is not None:
        out["c_rating"] = c  # the maker's figure: for a LiPo it is often a burst rate, not a continuous one
    if (size := re.fullmatch(r"\s*(\d+(?:\.\d+)?)x(\d+(?:\.\d+)?)x(\d+(?:\.\d+)?)\s*mm\s*", str(s.get("dimensions_mm") or ""))):
        out["size_m"] = sorted((float(x) / 1000 for x in size.groups()), reverse=True)  # longest along x: the usual mount
    return out | {"source": item["sources"][0]}


def write(name: str, rows: list[dict], commit: str):
    rows = sorted({r["name"]: r for r in rows if r}.values(), key=lambda r: r["name"])
    body = {"credit": CREDIT, "revision": commit, "items": rows}
    (DATA / f"{name}.json").write_text(json.dumps(body, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"{name}: {len(rows)} entries")


def main(commit: str):
    write("props", [prop(i) for i in fetch(commit, "props")], commit)
    write("batteries", [battery(i) for i in fetch(commit, "batteries")], commit)


if __name__ == "__main__":
    pinned = json.loads((DATA / "props.json").read_text(encoding="utf-8"))["revision"] if (DATA / "props.json").exists() else None
    main(sys.argv[1] if len(sys.argv) > 1 else pinned or "main")
