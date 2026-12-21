"""
Jump study: which band setup and start gap get Saltarín onto the Lab III step, and how robust it is.

    python scripts/jump_sim.py            # full study (~5 min on 8 cores) -> ../../docs/analysis/simulation_results/jump_results.json + plots
    python scripts/jump_sim.py --quick    # smaller grid

Outcome of one run (robot fires from standing, settles for ~2 s):
    clean   CoM ends on the tread, chassis tilt < 35 deg, didn't touch the riser face or slam the next riser
    wall    ends on the tread upright, but hit the next riser (2nd step) faster than 0.6 m/s
    messy   ends on the tread but scraped the riser or ends tilted/on its side
    fail    falls back to the floor
"""
import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from build_model import band_energy, cfg
from sim_common import run_jump

OUT = Path(__file__).resolve().parents[3] / "docs" / "analysis" / "simulation_results"
QUICK = "--quick" in sys.argv
FORCE = None
if "--best" in sys.argv:
    _a = sys.argv[sys.argv.index("--best") + 1].split(",")
    FORCE = (float(_a[0]), int(_a[1]), float(_a[2]))


def classify(r):
    if not r.get("on_step"):
        return "fail"
    if r["nosing_hit"] or r["end_tilt_deg"] > 35:
        return "messy"
    if r["wall_hit_speed"] is not None and r["wall_hit_speed"] > 0.6:
        return "wall"
    return "clean"


def one(kw):
    kw = dict(kw)
    with_step = kw.pop("with_step", True)
    keep = kw.pop("_keep_trace", False)
    yaw0 = kw.pop("yaw0_deg", 0.0)
    r, s = run_jump(with_step=with_step, t_end=2.4, yaw0_deg=yaw0, **kw)
    if yaw0:
        kw["yaw0_deg"] = yaw0
    tr = r.pop("trace")
    r["outcome"] = classify(r) if with_step else None
    r["x_rel_end"] = r["end_com_mm"][0] - s.info["x_riser"]
    r["kw"] = kw
    if keep:
        r["trace"] = tr.tolist()
    return {k: (float(v) if isinstance(v, (np.floating,)) else v) for k, v in r.items()}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    L0s = [60, 65, 70, 75, 80] if QUICK else [60, 65, 70, 72.5, 75, 77.5, 80, 85]
    gaps = list(range(0, 301, 40 if QUICK else 20))
    pins = [1, 2, 3]
    res = {}

    with Pool(8) as pool:
        # 1. flat floor: what each band setup does
        flat_jobs = [dict(with_step=False, BAND_L0=L0, PIN=p) for L0 in L0s for p in pins]
        flat = pool.map(one, flat_jobs)
        res["flat"] = [dict(L0=f["kw"]["BAND_L0"], pin=f["kw"]["PIN"], band_J=f["band_J"], v=f.get("v_takeoff"),
                            angle=f.get("angle_deg"), rise=f.get("com_rise_mm"), eff=f.get("efficiency"),
                            pitch=f.get("max_pitch_flight_deg"), takeoff_ms=f.get("takeoff_ms")) for f in flat]
        print("flat done")

        # 2. step grid: band setup x start gap
        jobs = [dict(BAND_L0=L0, PIN=p, STEP_GAP=g) for L0 in L0s for p in pins for g in gaps]
        grid = pool.map(one, jobs)
        res["grid"] = [dict(L0=r["kw"]["BAND_L0"], pin=r["kw"]["PIN"], gap=r["kw"]["STEP_GAP"], band_J=r["band_J"],
                            outcome=r["outcome"], tilt=r["end_tilt_deg"], x_end=r["x_rel_end"],
                            nosing=r["nosing_hit"], wall=r["wall_hit_speed"],
                            pitch=r.get("max_pitch_flight_deg")) for r in grid]
        print("grid done")

        # candidates: the setups with the widest window of consecutive clean gaps
        step = gaps[1] - gaps[0]
        cands = []
        for L0 in L0s:
            for p in pins:
                ok = {g["gap"] for g in res["grid"] if g["L0"] == L0 and g["pin"] == p and g["outcome"] == "clean"}
                run, longest, start, bstart = 0, 0, None, None
                for g in gaps:
                    if g in ok:
                        start = g if run == 0 else start
                        run += 1
                        if run > longest:
                            longest, bstart = run, start
                    else:
                        run = 0
                if longest:
                    cands.append(dict(L0=L0, pin=p, gap_from=bstart, gap_to=bstart + (longest - 1) * step,
                                      width=(longest - 1) * step, band_J=band_energy(cfg(BAND_L0=L0, PIN=p))))
        cands.sort(key=lambda c: (-c["width"], c["band_J"]))
        cands = cands[:5]
        if FORCE:   # --best L0,pin,gap: evaluate this setup instead of the automatic pick
            fl0, fp, fg = FORCE
            cands = [c for c in cands if not (c["L0"] == fl0 and c["pin"] == fp)]
            w = next((c for c in cands), None)
            cands = [dict(L0=fl0, pin=fp, gap_aim=fg, gap_from=fg - 60, gap_to=fg + 60, width=120,
                          band_J=band_energy(cfg(BAND_L0=fl0, PIN=fp)))] + cands[:2]
        for c in cands:
            c["gap_aim"] = round((c["gap_from"] + c["gap_to"]) / 2 / 5) * 5

        # 3. robustness: random build/aim errors around each candidate; winner = most often on the step
        rng = np.random.default_rng(1)
        n = 50 if QUICK else 120
        errs = [dict(dgap=float(rng.normal(0, 15)),             # ToF + stopping error
                     G=float(0.45 * rng.uniform(0.8, 1.2)),     # latex batch
                     ret=float(rng.uniform(0.75, 0.92)),        # hysteresis
                     extra=float(rng.uniform(-40, 120)),        # weight estimate error
                     com=float(rng.normal(0, 6)),               # battery placement
                     mu=float(rng.uniform(0.5, 0.95)))          # rubber on terrazzo
                for _ in range(n)]
        res["robust"] = {}
        for c in cands:
            jobs = [dict(BAND_L0=c["L0"], PIN=c["pin"], STEP_GAP=c["gap_aim"] + e["dgap"], BAND_G=e["G"],
                         BAND_RETURN=e["ret"], EXTRA_MASS=e["extra"], COM_OFFSET=e["com"],
                         MU=dict(floor=0.1, rubber=e["mu"], pla=0.3, skid=0.25)) for e in errs]
            out = pool.map(one, jobs)
            c.update({k: sum(o["outcome"] == k for o in out) for k in ("clean", "wall", "messy", "fail")}, n=n)
            res["robust"][f'L{c["L0"]}p{c["pin"]}'] = [
                dict(e, outcome=o["outcome"], tilt=o["end_tilt_deg"]) for e, o in zip(errs, out)]
            print("robust", c)
        res["candidates"] = cands
        win = cands[0] if FORCE else max(cands, key=lambda c: (c["clean"], c["clean"] + c["wall"] + c["messy"], -c["band_J"]))
        res["best"] = win
        bL0, bpin, gmid, g0, g1 = win["L0"], win["pin"], win["gap_aim"], win["gap_from"], win["gap_to"]
        print("best", win)

        if True:
            # 4. one-factor sensitivities around the best point
            sens = {}
            for name, vals, mk in (
                ("com_offset_mm", [-20, -12, -6, 0, 6, 12, 20], lambda v: dict(COM_OFFSET=v)),
                ("foot_mu", [0.3, 0.4, 0.5, 0.6, 0.8, 1.0], lambda v: dict(MU=dict(floor=0.1, rubber=v, pla=0.3, skid=0.25))),
                ("extra_mass_g", [-50, 0, 50, 100, 150, 200, 300], lambda v: dict(EXTRA_MASS=v)),
                ("band_G_MPa", [0.33, 0.38, 0.45, 0.52, 0.58], lambda v: dict(BAND_G=v)),
                ("foot_sole_gap_mm", [0, 3, 6, 10, 15], lambda v: dict(FOOT_SOLE_GAP=v)),
                ("yaw_to_riser_deg", [0, 5, 10, 15, 20], lambda v: dict(yaw0_deg=v)),
                ("start_gap_mm", [100, 120, 140, 160, 180, 200, 220, 240, 260], lambda v: dict(STEP_GAP=v)),
            ):
                jobs = [dict(dict(BAND_L0=bL0, PIN=bpin, STEP_GAP=gmid), **mk(v)) for v in vals]
                o = pool.map(one, jobs)
                fl = pool.map(one, [dict(j, with_step=False) for j in jobs])
                sens[name] = [dict(value=v, outcome=a["outcome"], tilt=a["end_tilt_deg"],
                                   pitch=a.get("max_pitch_flight_deg"), rise=b.get("com_rise_mm"),
                                   v=b.get("v_takeoff"), angle=b.get("angle_deg"))
                              for v, a, b in zip(vals, o, fl)]
            res["sensitivity"] = sens
            print("sensitivity done")

            # 5. traces for the report animation: best, too close, too far
            tr = pool.map(one, [dict(BAND_L0=bL0, PIN=bpin, STEP_GAP=g, _keep_trace=True)
                                for g in (gmid, max(0, g0 - 40), g1 + 40)])
            res["traces"] = [dict(gap=t["kw"]["STEP_GAP"], outcome=t["outcome"], trace=t["trace"][::5]) for t in tr]

    (OUT / "jump_results.json").write_text(json.dumps(res, indent=1, default=float))
    print("wrote", OUT / "jump_results.json")


if __name__ == "__main__":
    main()
