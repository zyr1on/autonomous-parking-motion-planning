"""Development-only cross-check of our Reeds-Shepp lengths against the
PythonRobotics implementation (https://github.com/AtsushiSakai/PythonRobotics,
MIT License). PythonRobotics is NOT a dependency: download
PathPlanning/ReedsSheppPath/reeds_shepp_path_planning.py and utils/angle.py
into a folder and pass that folder as the first argument.

    python tests/dev/compare_pythonrobotics_rs.py <folder> [n_samples]
"""
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np

from autopark.geometry import reeds_shepp as rs


def main():
    folder = Path(sys.argv[1]).resolve()
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 1000
    sys.path.insert(0, str(folder))
    spec = importlib.util.spec_from_file_location("pr_rs", folder / "reeds_shepp_path_planning.py")
    pr = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pr)
    rng = np.random.default_rng(2026)
    radius = 4.0
    diffs, ours_shorter, theirs_shorter, theirs_none = [], 0, 0, 0
    for _ in range(n):
        a = rng.uniform([-10, -10, -np.pi], [10, 10, np.pi])
        b = rng.uniform([-10, -10, -np.pi], [10, 10, np.pi])
        ours = rs.shortest_path(a, b, radius).length
        paths = pr.generate_path(a, b, 1.0 / radius, 0.001)
        if not paths:
            theirs_none += 1
            continue
        theirs = min(p.L for p in paths) * radius
        d = ours - theirs
        diffs.append(d)
        ours_shorter += d < -1e-6
        theirs_shorter += d > 1e-6
    diffs = np.array(diffs)
    out = {"n_queries": n, "radius_m": radius, "seed": 2026,
           "compared": int(len(diffs)), "pythonrobotics_no_path": theirs_none,
           "max_abs_length_diff_m": float(np.abs(diffs).max()),
           "mean_abs_length_diff_m": float(np.abs(diffs).mean()),
           "ours_shorter_count": int(ours_shorter), "theirs_shorter_count": int(theirs_shorter)}
    print(json.dumps(out, indent=2))
    dst = Path(__file__).resolve().parents[2] / "docs" / "verification" / "reeds_shepp_vs_pythonrobotics.json"
    dst.write_text(json.dumps(out, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
