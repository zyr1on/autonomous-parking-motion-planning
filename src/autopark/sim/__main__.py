"""Command line entry point.

    python -m autopark.sim                          # interactive 2D GUI (S01)
    python -m autopark.sim --scenario S07 --planner hybrid_astar --controller mpc
    python -m autopark.sim --scenario S02 --headless --gif out.gif --html3d out.html
    python -m autopark.sim --live3d                 # live 3D simulation in the browser
"""
from __future__ import annotations

import argparse
import json
import sys


def main(argv=None):
    ap = argparse.ArgumentParser(prog="autopark.sim", description="Otonom park simülasyonu")
    ap.add_argument("--scenario", default="S01", help="senaryo adı veya öneki (örn. S03)")
    ap.add_argument("--planner", default="hybrid_astar",
                    choices=["hybrid_astar", "state_lattice", "rrt_star", "trajopt"])
    ap.add_argument("--controller", default="lqr", choices=["pure_pursuit", "stanley", "lqr", "mpc"])
    ap.add_argument("--plant", default="dynamic", choices=["dynamic", "kinematic"])
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--headless", action="store_true", help="GUI açmadan çalıştır, metrikleri yazdır")
    ap.add_argument("--gif", default=None, help="GIF/MP4 çıktısı yolu")
    ap.add_argument("--html3d", default=None, help="3B görüntüleyici HTML çıktısı yolu")
    ap.add_argument("--list", action="store_true", help="senaryoları listele")
    ap.add_argument("--live3d", action="store_true",
                    help="canlı 3B simülasyonu başlat (yerel sunucu + tarayıcı)")
    ap.add_argument("--port", type=int, default=8765, help="--live3d sunucu portu (doluysa sonraki denenir)")
    ap.add_argument("--no-browser", action="store_true", help="--live3d: tarayıcıyı otomatik açma")
    a = ap.parse_args(argv)
    from .scenario import list_scenarios, load_scenario
    if a.live3d:
        from ..viz.live3d import serve
        serve(a.port, open_browser=not a.no_browser, scenario=a.scenario)
        return 0
    if a.list:
        for n in list_scenarios():
            print(n, "-", load_scenario(n).description)
        return 0
    if not a.headless and not a.gif and not a.html3d:
        from ..viz.app import ParkingApp
        # opens with the scenario loaded; the run starts when "Planla + Yürüt" is pressed
        app = ParkingApp(a.scenario, a.planner, a.controller, a.plant)
        app.show()
        return 0
    from .pipeline import run_case
    sc = load_scenario(a.scenario)
    case = run_case(sc, a.planner, a.controller, a.plant, seed=sc.seed if a.seed is None else a.seed)
    print(json.dumps(case.row(), indent=2, ensure_ascii=False, default=str))
    if case.execution is None:
        print(f"Plan bulunamadı: {case.plan.reason} — {case.plan.detail}", file=sys.stderr)
        return 1
    if a.gif:
        from ..viz.render import render_case
        print("GIF:", render_case(case, a.gif))
    if a.html3d:
        from ..viz.viewer3d import export_html
        print("3B:", export_html(case, a.html3d))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
