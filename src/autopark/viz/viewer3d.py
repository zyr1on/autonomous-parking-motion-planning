"""3D viewer export: a single self-contained HTML file (three.js r158 inlined,
MIT licence, see simulation/viewer3d/vendor/THREE_LICENSE) with the scenario,
planned path(s) and executed trajectory embedded as JSON. Opens by double
click, works offline, no server needed."""
from __future__ import annotations

import json
from pathlib import Path as FsPath

import numpy as np

ROOT = FsPath(__file__).resolve().parents[3]
VIEWER_DIR = ROOT / "simulation" / "viewer3d"


def case_to_json(case, stride: int = 2) -> dict:
    sc, ex = case.scenario, case.execution
    L = ex.log
    sl = slice(None, None, stride)
    v = sc.vehicle
    return {
        "name": sc.name, "description": sc.description,
        "planner": case.planner, "controller": case.controller, "plant": case.plant,
        "outcome": ex.metrics["outcome"], "metrics": ex.metrics,
        "bounds": list(sc.bounds), "obstacles": [o.tolist() for o in sc.obstacles],
        "labels": [np.asarray(l["poly"]).tolist() for l in sc.labels],
        "goal": sc.goal.tolist(),
        "vehicle": {"L": v.wheelbase, "length": v.length, "width": v.width, "rear_overhang": v.rear_overhang,
                    "max_steer": v.max_steer},
        "paths": [{"x": p.x[::2].round(3).tolist(), "y": p.y[::2].round(3).tolist(),
                   "gear": p.gear[::2].tolist()} for p in ex.paths],
        "events": [e for e in ex.events if e["type"] in ("obstacle_added", "replan", "PLAN_INVALIDATED",
                                                          "COLLISION_DURING_EXECUTION")],
        "traj": {k: np.round(np.asarray(L[k])[sl], 4).tolist()
                 for k in ("t", "x", "y", "yaw", "delta", "v", "gear", "cte")},
        # pedestrians: centres of the moving obstacles at every exported step; 1 while the vehicle yields
        "movers": [[np.asarray(q).mean(0).round(3).tolist() for q in m]
                   for m in getattr(ex, "mover_log", [])[sl]],
        "yield": [int(ph == "yield") for ph in L["phase"][sl]],
    }


def export_html(case, out: str | FsPath) -> FsPath:
    out = FsPath(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    tpl = (VIEWER_DIR / "template.html").read_text(encoding="utf-8")
    three = (VIEWER_DIR / "vendor" / "three.min.js").read_text(encoding="utf-8")
    data = json.dumps(case_to_json(case))
    html = tpl.replace("/*__THREE__*/", three).replace("/*__DATA__*/null", data)
    out.write_text(html, encoding="utf-8")
    return out
