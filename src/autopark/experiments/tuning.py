"""Controller tuning (T0). Each controller gets the same small grid, evaluated
on a separate set of tuning scenarios with Hybrid A* and TrajOpt plans on the
dynamic plant. Score = success rate, ties broken by mean |cte|. The chosen
values are written to results/T0_tuning/ and copied into the controller
defaults by hand (documented in the report).

The tuning scenarios are variants of the catalogue layouts (other gap, slot,
aisle, angle and start pose) that are not used by any experiment, so the
evaluation (D1-D10) is not done on the tuning data."""
from __future__ import annotations

import itertools
import json
import multiprocessing as mp
from pathlib import Path

import pandas as pd

from ..controllers import trackers as T
from ..sim.executor import ExecConfig, execute
from ..sim.pipeline import plan_case
from ..sim.scenario import load_scenario

OUT = Path(__file__).resolve().parents[3] / "results" / "T0_tuning"
# name -> (base scenario, overrides); none of these layouts is used in D1-D10
TUNE = {
    "T0a_parallel": ("S01", {"layout": {"gap_factor": 1.45, "lane_width": 4.5, "start_dx": 2.0, "start_lateral": 1.3},
                             "seed": 11}),
    "T0b_perp_reverse": ("S03_", {"layout": {"slot_width": 2.8, "aisle_width": 6.5, "start_dx": -8.0}, "seed": 13}),
    "T0c_angled_55": ("S04_", {"layout": {"angle_deg": 55, "slot_width": 2.7, "aisle_width": 5.5, "start_dx": -10.0},
                               "seed": 14}),
    "T0d_perp_forward": ("S03b", {"layout": {"slot_width": 2.7, "aisle_width": 7.0, "start_dx": -7.0}, "seed": 15}),
}
SCEN = list(TUNE)


def tuning_scenario(name: str):
    base, ov = TUNE[name]
    return load_scenario(base, **ov)
GRIDS = {
    "pure_pursuit": {"cls": T.PurePursuit, "cfg": T.PurePursuitConfig,
                     "grid": {"l0": [1.0, 1.6, 2.2], "k_v": [0.2, 0.5, 1.0]}},
    "stanley": {"cls": T.Stanley, "cfg": T.StanleyConfig,
                "grid": {"k": [0.6, 1.2, 2.5], "k_reverse": [0.3, 0.6, 1.2]}},
    "lqr": {"cls": T.LQR, "cfg": T.LQRConfig, "grid": {"q_psi": [0.5, 1.5, 4.0], "r": [0.5, 2.0, 6.0]}},
    "mpc": {"cls": T.MPC, "cfg": T.MPCConfig, "grid": {"r_d": [0.2, 1.0, 5.0], "q_psi": [1.0, 2.0, 6.0]}},
}


def _plans():
    plans = {}
    for s in SCEN:
        sc = tuning_scenario(s)
        ha = plan_case(sc, "hybrid_astar")
        to = plan_case(sc, "trajopt", warm=ha)
        plans[s] = {"hybrid_astar": ha.path, "trajopt": to.path}
    return plans


def _eval(args):
    ctl, params, plans = args
    g = GRIDS[ctl]
    rows = []
    for s, pp in plans.items():
        sc = tuning_scenario(s)
        for pl, path in pp.items():
            tr = g["cls"](sc.vehicle, g["cfg"](**params))
            ex = execute(sc, path, tr, ExecConfig(plant="dynamic"), seed=0)
            rows.append(dict(controller=ctl, **{f"p_{k}": v for k, v in params.items()}, scenario=s, planner=pl,
                             success=int(ex.success), cte_mean=ex.metrics["cte_mean"], outcome=ex.metrics["outcome"]))
    return rows


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    plans = _plans()
    jobs = []
    for ctl, g in GRIDS.items():
        keys = list(g["grid"])
        for vals in itertools.product(*g["grid"].values()):
            jobs.append((ctl, dict(zip(keys, vals)), plans))
    with mp.Pool(6) as pool:
        rows = sum(pool.map(_eval, jobs), [])
    df = pd.DataFrame(rows)
    df.to_csv(OUT / "runs.csv", index=False)
    best = {}
    for ctl, g in GRIDS.items():
        d = df[df.controller == ctl]
        pcols = [f"p_{k}" for k in g["grid"]]
        agg = d.groupby(pcols).agg(success=("success", "mean"), cte=("cte_mean", "mean")).reset_index()
        agg = agg.sort_values(["success", "cte"], ascending=[False, True])
        top = agg.iloc[0]
        best[ctl] = {"params": {c[2:]: float(top[c]) for c in pcols}, "success": float(top.success),
                     "cte_mean": float(top.cte)}
        print(ctl, best[ctl])
    (OUT / "best.json").write_text(json.dumps(best, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
