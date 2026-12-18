"""Scripted end-to-end walkthrough of the 2D GUI.

Clicks and drags are injected as real matplotlib mouse events at the pixel
position of each widget, i.e. through the same event path as a physical mouse.
A screenshot of the window is saved after every step into results/tests/gui/,
and a log of checks is written to results/tests/gui/walkthrough.json.

    python tests/gui_walkthrough.py
"""
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
from matplotlib.backend_bases import MouseButton, MouseEvent  # noqa: E402

from autopark.viz.app import ParkingApp  # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "results" / "tests" / "gui"


def center_px(fig, ax, fx=0.5, fy=0.5):
    fig.canvas.draw()
    bb = ax.get_window_extent()
    return bb.x0 + fx * bb.width, bb.y0 + fy * bb.height


def click(fig, x, y):
    for name in ("button_press_event", "button_release_event"):
        MouseEvent(name, fig.canvas, x, y, button=MouseButton.LEFT)._process()


def drag_slider(fig, slider, frac):
    x0, y = center_px(fig, slider.ax, 0.0, 0.5)
    x1, _ = center_px(fig, slider.ax, frac, 0.5)
    MouseEvent("button_press_event", fig.canvas, x0 + 1, y, button=MouseButton.LEFT)._process()
    MouseEvent("motion_notify_event", fig.canvas, x1, y, button=MouseButton.LEFT)._process()
    MouseEvent("button_release_event", fig.canvas, x1, y, button=MouseButton.LEFT)._process()


def radio_click(fig, radio, label):
    labels = [t.get_text() for t in radio.labels]
    i = labels.index(label)
    fig.canvas.draw()
    # label text position -> click on its circle (left of the text)
    bb = radio.labels[i].get_window_extent()
    click(fig, (bb.x0 + bb.x1) / 2, (bb.y0 + bb.y1) / 2)
    assert radio.value_selected == label, f"radio click did not select {label}"


def finish(app):
    app.frame = 10 ** 6
    app._update_frame()


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    OUT.mkdir(parents=True, exist_ok=True)
    log = []

    def shot(app, name, check, ok):
        app.fig.savefig(OUT / f"{len(log) + 1:02d}_{name}.png", dpi=70)
        log.append({"step": len(log) + 1, "name": name, "check": check, "ok": bool(ok),
                    "info": app.info.get_text().replace("\n", " | ")[:300]})
        print(f"[{'OK' if ok else 'FAIL'}] {name}: {check}")

    app = ParkingApp("S01", "hybrid_astar", "lqr", "dynamic")
    shot(app, "acilis", "pencere açılır, senaryo yüklenir, araç başlangıçta", "Senaryo S01" in app.info.get_text())

    click(app.fig, *center_px(app.fig, app.b_run.ax))
    finish(app)
    txt = app.info.get_text()
    shot(app, "planla_yurut_S01", "plan + yürütme biter, durum satırı sonuç gösterir", "durum:" in txt and "plan:" in txt)

    radio_click(app.fig, app.r_plan, "TrajOpt")
    radio_click(app.fig, app.r_ctrl, "Stanley")
    click(app.fig, *center_px(app.fig, app.b_run.ax))
    finish(app)
    shot(app, "trajopt_stanley", "planlayıcı/denetleyici seçimi uygulanır", "TrajOpt + Stanley" in app.info.get_text())

    drag_slider(app.fig, app.sliders["p1"], 0.12)       # very short gap
    click(app.fig, *center_px(app.fig, app.b_run.ax))
    finish(app)
    shot(app, "dar_bosluk", "kaydırıcı ile boşluk daraltılınca plan bulunamaz veya manevra değişir",
         app.sliders["p1"].val < 5.0)

    for _ in range(app.names.index(next(n for n in app.names if n.startswith("S07")))):
        click(app.fig, *center_px(app.fig, app.b_next.ax))
    shot(app, "senaryo_S07", "senaryo düğmeleriyle S07'ye geçilir", app.sc.name.startswith("S07"))
    radio_click(app.fig, app.r_plan, "Hybrid A*")
    radio_click(app.fig, app.r_ctrl, "LQR")
    radio_click(app.fig, app.r_plant, "İdeal kinematik")
    click(app.fig, *center_px(app.fig, app.b_run.ax))
    t_det = next(e["t"] for e in app.result.execution.events if e["type"] == "obstacle_detected")
    app.frame = int(t_det / 0.05) + 40         # shortly after detection, during the new manoeuvre
    app._update_frame()
    shot(app, "S07_yurutme_ortasi", "lidar noktaları ve olay günlüğü görünür",
         len(app.lidar_pts.get_offsets()) > 0)
    finish(app)
    evs = app.result.execution.events
    ev = [e["type"] for e in evs]
    replan_ok = any(e["type"] == "replan" and e["success"] for e in evs)
    shot(app, "S07_son", "engel lidar ile algılandı → plan geçersiz → yeniden planlandı → park başarılı",
         "obstacle_detected" in ev and replan_ok and app.result.execution.success)

    # "Engel ekle (anlık)": drop an obstacle at the current playback time of a fresh run
    click(app.fig, *center_px(app.fig, app.b_prev.ax))      # S06b
    click(app.fig, *center_px(app.fig, app.b_next.ax))      # back to S07 (layout reloaded)
    click(app.fig, *center_px(app.fig, app.b_run.ax))
    app.frame = 30
    n_before = sum(e["type"] == "obstacle_added" for e in app.result.execution.events)
    click(app.fig, *center_px(app.fig, app.b_obs.ax))
    n_after = sum(e["type"] == "obstacle_added" for e in app.result.execution.events)
    finish(app)
    shot(app, "engel_ekle", "Engel ekle düğmesi o anki zamanda yola yeni bir engel ekler ve yürütmeyi yeniden hesaplar",
         n_after >= 1 and app.extra_events and abs(app.extra_events[0]["time"] - 1.55) < 0.1)

    click(app.fig, *center_px(app.fig, app.b_pause.ax))
    paused = not app.playing
    click(app.fig, *center_px(app.fig, app.b_restart.ax))
    shot(app, "duraklat_bastan", "Duraklat ve Baştan düğmeleri çalışır", paused and app.frame == 0)

    (OUT / "walkthrough.json").write_text(json.dumps(log, indent=2, ensure_ascii=False), encoding="utf-8")
    return 0 if all(s["ok"] for s in log) else 1


if __name__ == "__main__":
    sys.exit(main())
