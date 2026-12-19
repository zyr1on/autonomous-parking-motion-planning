"""2D GUI frame-time benchmark with the real TkAgg backend (needs a display).

Measures (1) the cost of one playback frame update and (2) the frame rate the
GUI actually delivers while its timer plays back a run inside the Tk event
loop, plus the window size/position chosen for the screen. Results are written
to results/tests/gui_performans.json.

    python tests/gui_benchmark.py
"""
import json
import platform
import sys
import time
from pathlib import Path

import matplotlib

matplotlib.use("TkAgg")
import matplotlib.pyplot as plt  # noqa: E402

from autopark.viz.app import PLAYBACK_SPEED, TIMER_MS, ParkingApp  # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "results" / "tests" / "gui_performans.json"


def measure(scenario="S01", frames=150, play_s=2.5) -> dict:
    app = ParkingApp(scenario, "hybrid_astar", "lqr", "dynamic")
    plt.show(block=False)
    plt.pause(0.3)
    app.on_run()
    app.playing = False
    plt.pause(0.5)
    n = len(app.result.execution.log["t"])
    # (a) planning display: the recorded search grows before the vehicle moves
    intro = []
    for k in range(40):
        t0 = time.perf_counter()
        app.intro_u = app.intro_T * k / 40
        app._update_frame()
        app.fig.canvas.flush_events()
        intro.append(time.perf_counter() - t0)
    intro.sort()
    # (b) execution playback (the search is then part of the cached background)
    app.intro_u = app.intro_T
    app.frame = 1
    app._update_frame()
    plt.pause(0.3)
    times = []
    for _ in range(frames):
        t0 = time.perf_counter()
        app.frame = (app.frame + 2) % n
        app._update_frame()
        app.fig.canvas.flush_events()
        times.append(time.perf_counter() - t0)
    times.sort()
    app.frame, app.playing, app._t_wall = 1, True, None
    app.frame_times.clear()
    app.fig.canvas.start_event_loop(play_s)          # the Tk event loop, as under plt.show()
    L = app.result.execution.log
    win = app.fig.canvas.manager.window
    res = {
        "scenario": scenario, "backend": matplotlib.get_backend(), "blitting": app.blit,
        "timer_ms": TIMER_MS, "playback_speed": PLAYBACK_SPEED,
        "frame_update_ms_median": round(1000 * times[len(times) // 2], 1),
        "frame_update_ms_p90": round(1000 * times[int(0.9 * len(times))], 1),
        "planning_display_frame_ms_median": round(1000 * intro[len(intro) // 2], 1),
        "delivered_fps": round(len(app.frame_times) / play_s, 1),
        "sim_seconds_per_wall_second": round(float(L["t"][app.frame]) / play_s, 2),
        "figure_px": [round(v) for v in app.fig.get_size_inches() * app.fig.dpi],
        "window_geometry": win.winfo_geometry(),
        "screen_px": [win.winfo_screenwidth(), win.winfo_screenheight()],
        "python": platform.python_version(), "matplotlib": matplotlib.__version__, "os": platform.platform(),
        "date": time.strftime("%Y-%m-%d"),
    }
    plt.close("all")
    return res


if __name__ == "__main__":
    r = measure()
    print(json.dumps(r, indent=2))
    data = json.loads(OUT.read_text(encoding="utf-8")) if OUT.exists() else {}
    data["after"] = r
    OUT.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
    sys.exit(0)
