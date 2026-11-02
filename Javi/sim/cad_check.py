"""Check the CAD robot: size vs the start box, mass / CoM, walking, jump robustness.  -> results/cad_results.json

    FreeCADCmd export_meshes.py && python cad_check.py        (~1 min, 8 cores)
"""
import copy
import json
import math
from multiprocessing import Pool
from pathlib import Path

import numpy as np

import build_model as B
from jump_sim import one
from walk_sim import straight

OUT = Path(__file__).resolve().parent / "results"
SETUP = dict(BAND_L0=75, PIN=3)
GAPS = (150, 180, 210)


def walk_with_drop(drop):
    """Straight walk with both leg pivot sets moved down by `drop` mm from the CAD."""
    lay = copy.deepcopy(B.cad_layout())
    for p in lay["legs"].values():
        for k in p:
            p[k][2] -= drop
    B._LAYOUT["d"] = lay
    w = straight(seconds=6, phase=math.pi, lock=True)
    return dict(drop_mm=drop, speed_mm_s=round(w["speed_mm_s"], 1), slip=round(w["slip"], 2),
                heading_deg=round(w["heading_end_deg"], 1), bob_mm=round(w["bob_mm"], 1))


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    m, info = B.build(with_step=False)
    res = dict(mass=B.mass_report(m, info), mass_groups=B.mass_table(info), size=B.size_report(m, info))
    print(res["mass"])
    print("mass by group (g):", ", ".join(f"{k} {v:.0f}" for k, v in res["mass_groups"].items()))
    sz = res["size"]
    for k in ("still", "walking"):
        print("size %-8s x %5.1f  y %5.1f  z %5.1f mm   (x %s, y %s, z %s)" % (k, *sz[k]["size"], sz[k]["x"], sz[k]["y"], sz[k]["z"]))
    print("start pose in a %.0f mm box: %s, room left x %.1f  y %.1f  z %.1f mm" % (sz["box_mm"], "FITS" if sz["fits"] else "DOES NOT FIT", *sz["margin_mm"]))

    with Pool(8) as pool:
        res["walk_vs_leg_drop"] = pool.map(walk_with_drop, [0.0, 1.0, 2.0, 2.5, 3.0])
        for r in res["walk_vs_leg_drop"]:
            print("legs %.1f mm lower: %5.1f mm/s, slip %.2f, heading %5.1f deg" % (r["drop_mm"], r["speed_mm_s"], r["slip"], r["heading_deg"]))

        res["gap_sweep"] = []
        for g in range(60, 301, 30):
            r = one(dict(SETUP, STEP_GAP=g))
            res["gap_sweep"].append(dict(gap=g, outcome=r["outcome"], tilt=round(r["end_tilt_deg"])))
        print("gap sweep", [(r["gap"], r["outcome"]) for r in res["gap_sweep"]])

        rng = np.random.default_rng(3)
        errs = [dict(dgap=float(rng.normal(0, 15)), G=float(0.45 * rng.uniform(0.8, 1.2)), ret=float(rng.uniform(0.75, 0.92)),
                     extra=float(rng.uniform(-40, 120)), com=float(rng.normal(0, 6)), mu=float(rng.uniform(0.5, 0.95)))
                for _ in range(100)]
        res["robust"] = []
        for gap in GAPS:
            jobs = [dict(SETUP, STEP_GAP=gap + x["dgap"], BAND_G=x["G"], BAND_RETURN=x["ret"], EXTRA_MASS=x["extra"],
                         COM_OFFSET=x["com"], MU=dict(floor=0.1, rubber=x["mu"], pla=0.3, skid=0.25)) for x in errs]
            o = pool.map(one, jobs)
            r = dict(gap=gap, **{k: sum(y["outcome"] == k for y in o) for k in ("clean", "wall", "messy", "fail")})
            print(r, flush=True)
            res["robust"].append(r)
    (OUT / "cad_results.json").write_text(json.dumps(res, indent=1, default=float))
    print("wrote", OUT / "cad_results.json")
