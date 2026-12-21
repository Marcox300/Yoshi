"""Compare leg designs and leg motors on the same robot  -> ../../docs/analysis/simulation_results/legs_compare.json

    python scripts/compare_legs.py              # ~3 min on 8 cores
    python scripts/compare_legs.py --quick      # fewer jump samples

Designs (LEGS): "fourbar" = one four-bar leg per side + skids (jordan.FCStd)
                "hexapod" = three legs per side (jordan.FCStd)
Motors (LEG_MOTOR): "n20" (1:298, 100 rpm, 0.30 N*m) and "tt" (1:48, 200 rpm, 0.078 N*m), see MOTORS in config/params.py.

Per combination: mass and balance, size vs the 25 cm box, straight walk (speed, crank rpm under load, how
often the motor is at stall torque, bob / roll), mount height sweep, +150 g payload, spin in place, jump
window and robustness, and the full mission (walk to the riser, park, fire, land).
"""
import json
import math
import sys
from itertools import product
from multiprocessing import Pool
from pathlib import Path

import numpy as np

import build_model as B
from jump_sim import one
from walk_sim import mission, spin, straight

OUT = Path(__file__).resolve().parents[3] / "docs" / "analysis" / "simulation_results"
QUICK = "--quick" in sys.argv
COMBOS = [dict(LEGS=l, LEG_MOTOR=m) for l, m in product(("fourbar", "hexapod"), ("n20", "tt"))]
DROPS = dict(fourbar=(0.0, 1.0, 2.0, 3.0), hexapod=(-4.0, -2.0, 0.0, 2.0, 4.0))
JUMP = dict(BAND_L0=75, PIN=3)
GAPS = (120, 150, 180, 210, 240)
N_ROBUST = 20 if QUICK else 50


def name(c):
    return f'{c["LEGS"]}+{c["LEG_MOTOR"]}'


def walk(job):
    c, kw = job
    r = straight(lock=True, **c, **kw)
    keep = ("speed_mm_s", "slip", "heading_end_deg", "bob_mm", "roll_pp", "pitch_pp", "crank_rpm", "torque_sat", "torque_p95_Nm")
    return {k: round(r[k], 3) for k in keep}


def spin_job(c):
    return {k: round(v, 1) for k, v in spin(**c).items()}


def mission_job(c):
    r = mission(start_front_mm=400.0, fire_gap=180.0, lock=True, mismatch=0.05, **JUMP, **c)
    return dict(success=bool(r["success"] and r["end_tilt"] < 35), end_tilt_deg=round(r["end_tilt"], 1),
                events=[(e[0], round(e[1], 2)) for e in r["events"]])


def jump_job(kw):
    r = one(kw)
    return r["outcome"]


def tt_fit(c):
    """Mesh vertices of other parts that fall inside the TT gearbox (a clash in the real robot)."""
    m, info = B.build(with_step=False, LEG_MOTOR="tt", **{k: v for k, v in c.items() if k != "LEG_MOTOR"})
    import mujoco
    d = mujoco.MjData(m)
    B.set_initial(m, d, info)
    out = {}
    for sd in "lr":
        g = m.geom(f"legmotor_{sd}").id
        cen, half = d.geom_xpos[g], m.geom_size[g]
        hits = {}
        for o in range(m.ngeom):
            if o == g or m.geom_type[o] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            mid = m.geom_dataid[o]
            v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
            w = v @ d.geom_xmat[o].reshape(3, 3).T + d.geom_xpos[o]
            n = int(np.sum(np.all(np.abs(w - cen) < half - 0.0005, axis=1)))
            if n:
                nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, o) or m.mesh(mid).name
                hits[nm] = n
        out[sd] = hits
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    res = {}
    for c in COMBOS:
        m, info = B.build(with_step=False, **c)
        sz = B.size_report(m, info)
        res[name(c)] = dict(mass=B.mass_report(m, info), legs_g=B.mass_table(info)["legs (side plates, links, motors)"],
                            size=dict(still=sz["still"]["size"], walking=sz["walking"]["size"], fits=sz["fits"],
                                      room=sz["margin_mm"]))
        if c["LEG_MOTOR"] == "tt":
            res[name(c)]["tt_clash_vertices"] = tt_fit(c)
    rng = np.random.default_rng(3)
    errs = [dict(dgap=float(rng.normal(0, 15)), G=float(0.45 * rng.uniform(0.8, 1.2)), ret=float(rng.uniform(0.75, 0.92)),
                 extra=float(rng.uniform(-40, 120)), com=float(rng.normal(0, 6)), mu=float(rng.uniform(0.5, 0.95)))
            for _ in range(N_ROBUST)]
    with Pool(8) as pool:
        walks = pool.map(walk, [(c, dict(seconds=8)) for c in COMBOS])
        loaded = pool.map(walk, [(c, dict(seconds=6, EXTRA_MASS=150.0)) for c in COMBOS])
        drops = {name(c): pool.map(walk, [(c, dict(seconds=6, LEG_DROP=dr)) for dr in DROPS[c["LEGS"]]]) for c in COMBOS}
        spins = pool.map(spin_job, COMBOS)
        missions = pool.map(mission_job, COMBOS)
        for i, c in enumerate(COMBOS):
            r = res[name(c)]
            r.update(walk=walks[i], walk_plus150g=loaded[i], spin=spins[i], mission=missions[i],
                     drop_sweep=[dict(drop_mm=dr, **w) for dr, w in zip(DROPS[c["LEGS"]], drops[name(c)])])
            r["gap_sweep"] = dict(zip(GAPS, pool.map(jump_job, [dict(JUMP, STEP_GAP=g, **c) for g in GAPS])))
            jobs = [dict(JUMP, STEP_GAP=180 + x["dgap"], BAND_G=x["G"], BAND_RETURN=x["ret"], EXTRA_MASS=x["extra"],
                         COM_OFFSET=x["com"], MU=dict(floor=0.1, rubber=x["mu"], pla=0.3, skid=0.25), **c) for x in errs]
            o = pool.map(jump_job, jobs)
            r["robust_180"] = {k: sum(y == k for y in o) for k in ("clean", "wall", "messy", "fail")}
            print(name(c), json.dumps({k: v for k, v in r.items() if k not in ("drop_sweep",)}, default=str), flush=True)
    (OUT / "legs_compare.json").write_text(json.dumps(res, indent=1, default=float))
    print("wrote", OUT / "legs_compare.json")
    table(res)


def table(res):
    rows = [("", *res.keys())]
    g = lambda f: tuple(f(r) for r in res.values())
    rows += [
        ("mass g", *g(lambda r: f'{r["mass"]["total_g"]:.0f}')),
        ("legs + motors g", *g(lambda r: f'{r["legs_g"]:.0f}')),
        ("CoM off thrust mm", *g(lambda r: f'{r["mass"]["com_off_thrust_mm"]:+.1f}')),
        ("size still x,y,z", *g(lambda r: "x".join(f"{v:.0f}" for v in r["size"]["still"]))),
        ("speed mm/s", *g(lambda r: f'{r["walk"]["speed_mm_s"]:.0f}')),
        ("crank rpm loaded", *g(lambda r: f'{r["walk"]["crank_rpm"]:.0f}')),
        ("torque p95 N*m", *g(lambda r: f'{r["walk"]["torque_p95_Nm"]:.3f}')),
        ("heading 8 s deg", *g(lambda r: f'{r["walk"]["heading_end_deg"]:.0f}')),
        ("bob / roll", *g(lambda r: f'{r["walk"]["bob_mm"]:.1f} mm / {r["walk"]["roll_pp"]:.1f} deg')),
        ("+150 g speed", *g(lambda r: f'{r["walk_plus150g"]["speed_mm_s"]:.0f}')),
        ("best drop: speed", *g(lambda r: "%+.0f mm: %.0f" % max(((d["drop_mm"], d["speed_mm_s"]) for d in r["drop_sweep"]), key=lambda t: t[1]))),
        ("spin deg/s", *g(lambda r: f'{r["spin"]["yaw_rate_deg_s"]:.0f}')),
        ("jump gaps clean", *g(lambda r: " ".join(str(k) for k, v in r["gap_sweep"].items() if v == "clean") or "-")),
        ("robust @180 clean/wall/messy/fail", *g(lambda r: "/".join(str(r["robust_180"][k]) for k in ("clean", "wall", "messy", "fail")))),
        ("mission", *g(lambda r: "OK" if r["mission"]["success"] else "fail")),
    ]
    wd = [max(len(str(row[i])) for row in rows) for i in range(len(rows[0]))]
    for row in rows:
        print("  ".join(str(v).ljust(wd[i]) for i, v in enumerate(row)))


if __name__ == "__main__":
    main()
