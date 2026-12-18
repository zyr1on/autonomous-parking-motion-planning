import json

import matplotlib

matplotlib.use("Agg")

from autopark.sim.pipeline import run_case  # noqa: E402
from autopark.sim.scenario import load_scenario  # noqa: E402


def _case():
    return run_case(load_scenario("S04_"), "hybrid_astar", "lqr", "kinematic")


def test_gui_builds_headless(tmp_path):
    from autopark.viz.app import ParkingApp
    app = ParkingApp("S04_", "hybrid_astar", "lqr", "kinematic")
    app.on_run()
    app.frame = 10 ** 6
    app._update_frame()
    assert "BAŞARILI" in app.info.get_text()
    app.fig.savefig(tmp_path / "gui.png")


def test_exports(tmp_path):
    from autopark.viz.render import render_case
    from autopark.viz.viewer3d import export_html
    c = _case()
    g = render_case(c, tmp_path / "a.gif", stride_s=1.0)
    assert g.stat().st_size > 1000
    h = export_html(c, tmp_path / "a.html").read_text(encoding="utf-8")
    assert "THREE" in h and "/*__DATA__*/" not in h
    start = h.index("const D = ") + len("const D = ")
    data = json.loads(h[start:h.index(";\nconst T = D.traj")])
    assert data["outcome"] == "SUCCESS" and len(data["traj"]["t"]) > 10
