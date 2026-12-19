"""Generate demonstration media (GIFs in assets/media, 3D HTML in simulation/viewer3d),
including a two-vehicle comparison GIF.

    python simulation/make_media.py
"""
from autopark.sim.pipeline import run_case
from autopark.sim.scenario import load_scenario
from autopark.viz.render import MEDIA, render_case
from autopark.viz.viewer3d import VIEWER_DIR, export_html

CASES = [
    # (scenario, planner, controller, plant, gif, html)
    ("S01", "hybrid_astar", "lqr", "kinematic", True, False),
    ("S02", "trajopt", "lqr", "dynamic", True, True),
    ("S02", "hybrid_astar", "lqr", "dynamic", True, False),      # same geometry, raw HA* path: not trackable
    ("S03_", "trajopt", "stanley", "dynamic", True, True),
    ("S04b", "hybrid_astar", "pure_pursuit", "kinematic", True, False),
    # obstacle appears -> plan invalidated -> replanning (event position as in experiment D7)
    ("S07@0.5", "hybrid_astar", "lqr", "kinematic", True, True),
    ("S07@0.3", "state_lattice", "lqr", "dynamic", True, True),
    ("S11", "trajopt", "lqr", "dynamic", True, False),
    ("S11", "hybrid_astar", "lqr", "dynamic", True, True),
    # pedestrian crossing: stop - wait - go (README demo)
    ("S13", "trajopt", "lqr", "dynamic", True, True),
]
# comparison GIFs: the same plan executed twice (A green, B purple)
COMPARE = [
    # (scenario, planner, (controller, plant) of A, (controller, plant) of B)
    ("S02", "hybrid_astar", ("lqr", "kinematic"), ("lqr", "dynamic")),
]


def main():
    for scn, pl, ct, plant, gif, html in CASES:
        name, _, frac = scn.partition("@")
        over = {}
        if frac:
            over["events"] = [{"type": "obstacle_on_path", "time": 2.0, "path_fraction": float(frac),
                               "size": 0.5, "lateral": 0.0}]
        sc = load_scenario(name, **over)
        case = run_case(sc, pl, ct, plant, seed=0 if frac else sc.seed)
        tag = f"{sc.name.split('_')[0]}{'_obs' + frac if frac else ''}_{pl}_{ct}_{plant}"
        if case.execution is None:
            print(tag, "plan failed:", case.plan.reason)
            continue
        print(tag, case.execution.metrics["outcome"])
        if gif:
            render_case(case, MEDIA / f"{tag}.gif")
        if html:
            export_html(case, VIEWER_DIR / f"{tag}.html")
    for scn, pl, (ca, pa), (cb, pb) in COMPARE:
        sc = load_scenario(scn)
        a = run_case(sc, pl, ca, pa, seed=sc.seed)
        b = run_case(sc, pl, cb, pb, seed=sc.seed, plan=a.plan)
        tag = f"{sc.name.split('_')[0]}_compare_{pl}_{ca}_{pa}_vs_{cb}_{pb}"
        print(tag, a.execution.metrics["outcome"], "|", b.execution.metrics["outcome"])
        render_case(a, MEDIA / f"{tag}.gif", other=b)


if __name__ == "__main__":
    main()
