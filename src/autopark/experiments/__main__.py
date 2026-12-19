"""Run experiments and build figures.

    python -m autopark.experiments run --all            # all experiments (parallel)
    python -m autopark.experiments run --exp D1 D3      # selected experiments
    python -m autopark.experiments run --all --quick    # small smoke-test subset
    python -m autopark.experiments figures              # figures + summary tables from saved results
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import multiprocessing as mp
import os
import platform
import subprocess
import time
from pathlib import Path

import pandas as pd

from .definitions import EXPERIMENTS
from .tasks import run_task

ROOT = Path(__file__).resolve().parents[3]
RESULTS = ROOT / "results"


def _git_commit():
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, text=True).strip()
    except Exception:
        return "unknown"


def run(exps, workers, quick):
    for name in exps:
        tasks = EXPERIMENTS[name](quick=quick)
        out = RESULTS / name
        out.mkdir(parents=True, exist_ok=True)
        t0 = time.perf_counter()
        print(f"[{name}] {len(tasks)} tasks on {workers} workers ...", flush=True)
        rows = []
        with mp.Pool(workers) as pool:
            for k, rs in enumerate(pool.imap_unordered(run_task, tasks, chunksize=1)):
                rows += rs
                if (k + 1) % max(len(tasks) // 20, 1) == 0 or k + 1 == len(tasks):   # ~5 % steps
                    print(f"  {k + 1}/{len(tasks)} tasks, {time.perf_counter() - t0:.0f} s", flush=True)
        traces = [dict({k: r[k] for k in ("scenario", "planner", "controller", "plant", "seed", "tag")
                        if k in r}, **r.pop("_trace")) for r in rows if "_trace" in r]
        df = pd.DataFrame(rows)
        sort_cols = [c for c in ("scenario", "planner", "seed", "controller", "plant", "tag") if c in df]
        df = df.sort_values(sort_cols, kind="stable").reset_index(drop=True)
        df.to_csv(out / "runs.csv", index=False)
        if traces:
            with open(out / "traces.jsonl", "w", encoding="utf-8") as f:
                for t in traces:
                    f.write(json.dumps(t) + "\n")
        meta = {"experiment": name, "quick": quick, "n_tasks": len(tasks), "n_rows": len(df),
                "wall_time_s": round(time.perf_counter() - t0, 1), "git_commit": _git_commit(),
                "date": dt.datetime.now().isoformat(timespec="seconds"), "python": platform.python_version(),
                "platform": platform.platform(), "workers": workers}
        (out / "meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
        errs = int((df.get("outcome") == "ERROR").sum()) if "outcome" in df else 0
        print(f"[{name}] done: {len(df)} rows, {errs} errors, {meta['wall_time_s']} s", flush=True)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="autopark.experiments")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--exp", nargs="*", default=[])
    r.add_argument("--all", action="store_true")
    r.add_argument("--quick", action="store_true")
    r.add_argument("--workers", type=int, default=max(os.cpu_count() - 1, 1))
    sub.add_parser("figures")
    a = ap.parse_args(argv)
    if a.cmd == "run":
        exps = list(EXPERIMENTS) if a.all else a.exp
        unknown = [e for e in exps if e not in EXPERIMENTS]
        if unknown or not exps:
            ap.error(f"choose from {list(EXPERIMENTS)}")
        run(exps, a.workers, a.quick)
    else:
        from .figures import build_all
        build_all()


if __name__ == "__main__":
    main()
