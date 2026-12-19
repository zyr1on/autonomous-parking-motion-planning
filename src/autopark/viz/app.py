"""Interactive 2D simulation (matplotlib).

User-facing labels are Turkish. Workflow: choose a scenario, adjust the
parameters with the sliders, press "Planla + Yürüt". The planned path is drawn
blue (forward) / red (reverse) with cusp markers, the executed trace in black,
the vehicle with steered front wheels and its safety-margin outline. Side
panels show steering angle (with the +-delta_max limits), speed and
cross-track error over time. "Engel ekle" drops an unexpected obstacle on the
remaining path at the current time: the plan is invalidated and the vehicle
stops and replans. "Yaya ekle" sends a pedestrian across the remaining path
ahead of the vehicle: it stops, waits until the way is clear and goes on with
the same plan. A slider sets the ground slope.

Rendering: the static scene (map, plans, time series, widgets) is drawn once
per run; during playback only the moving artists (vehicle, trace, lidar points,
time cursors, status text) are redrawn on top of a cached background
(blitting) and the vehicle patches are updated in place. Playback is driven by
the wall clock, so the simulated time advances at ``PLAYBACK_SPEED`` x real time
however long a frame takes to draw. On non-interactive backends (Agg, used by
the tests and the scripted walkthrough) the same artists are drawn normally.
"""
from __future__ import annotations

import time

import matplotlib
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection
from matplotlib.transforms import Bbox
from matplotlib.widgets import Button, RadioButtons, Slider

from ..controllers.trackers import TRACKER_LABELS
from ..planners import PLANNER_LABELS
from ..sim.executor import ExecConfig
from ..sim.pipeline import plan_case, run_case
from ..sim.scenario import list_scenarios, load_scenario
from .drawing import (EVENT_COLOR, EXEC_COLOR, PED_COLOR, TR_OUTCOME, car_patches, car_polygons, draw_world,
                      gear_segments, intro_durations)

FIG_ASPECT = 9.5 / 16.0        # height / width of the window content
TIMER_MS = 30                  # GUI timer period (Windows timers tick in ~15.6 ms steps)
PLAYBACK_SPEED = 1.0           # simulated seconds per wall-clock second (real time)
TEXT_PERIOD = 0.15             # status text is re-rendered at most this often [s]


NON_INTERACTIVE = {"agg", "pdf", "svg", "ps", "pgf", "cairo", "template"}


def _interactive_backend() -> bool:
    return matplotlib.get_backend().lower() not in NON_INTERACTIVE


def screen_fit(screen_w: int, screen_h: int, frac_w: float = 0.9, frac_h: float = 0.85,
               toolbar_px: int = 60) -> tuple[int, int, int, int]:
    """Window size and top-left position that fit the screen and centre the window.

    Returns (width, height, x, y) in pixels. The figure keeps ``FIG_ASPECT``;
    ``toolbar_px`` reserves space for the navigation toolbar and title bar.
    """
    w = int(min(frac_w * screen_w, 1800))
    h = int(w * FIG_ASPECT) + toolbar_px
    if h > frac_h * screen_h:
        h = int(frac_h * screen_h)
        w = int((h - toolbar_px) / FIG_ASPECT)
    x = max((screen_w - w) // 2, 0)
    y = max((screen_h - h) // 2 - 20, 0)      # slightly above centre (taskbar)
    return w, h, x, y


class ParkingApp:
    def __init__(self, scenario: str = "S01", planner: str = "hybrid_astar", controller: str = "lqr",
                 plant: str = "dynamic"):
        self.names = list_scenarios()
        self.si = next((i for i, n in enumerate(self.names) if n.startswith(scenario)), 0)
        self.planner, self.controller, self.plant = planner, controller, plant
        self.result = None
        self.frame = 0
        self.playing = True
        self.extra_events = []
        self.anim: list = []           # artists redrawn every frame
        self._bg = None
        self._info_cache = None
        self._info_box = None
        self._t_text = -1e9
        self._t_wall = None
        self.intro_u = 0.0             # elapsed time of the planning display [s]
        self.intro_T = 0.0
        self._search_static = False      # search drawn into the cached background
        self.blit = False
        self.frame_times: list[float] = []      # wall time of each frame update (diagnostics)
        self._build_figure()
        self._load_scenario()

    # ------------------------------------------------------------ layout
    def _build_figure(self):
        self.fig = plt.figure(figsize=(16, 9.5))
        self.blit = _interactive_backend() and self.fig.canvas.supports_blit
        self._place_window()
        try:
            self.fig.canvas.manager.set_window_title("Otonom Park — Nonholonomic Hareket Planlama")
        except Exception:
            pass
        self.ax = self.fig.add_axes([0.03, 0.33, 0.60, 0.62])
        self.ax_d = self.fig.add_axes([0.68, 0.70, 0.30, 0.20])
        self.ax_v = self.fig.add_axes([0.68, 0.50, 0.30, 0.15])
        self.ax_e = self.fig.add_axes([0.68, 0.33, 0.30, 0.12])
        self.info = self.fig.text(0.03, 0.965, "", fontsize=10, family="monospace", va="top")
        # sliders
        self.sliders = {}
        specs = [("p1", 0.27), ("p2", 0.235), ("p3", 0.20), ("mu", 0.165), ("noise", 0.13),
                 ("delay", 0.095), ("margin", 0.06), ("slope", 0.025)]
        for key, y in specs:
            axs = self.fig.add_axes([0.165, y, 0.25, 0.022])
            self.sliders[key] = Slider(axs, key, 0, 1, valinit=0.5)
        self._set_slider("mu", "Sürtünme μ", 0.1, 1.2, 0.9)
        self._set_slider("noise", "Ölçüm gürültüsü σ (m)", 0.0, 0.15, 0.0)
        self._set_slider("delay", "Direksiyon gecikmesi (s)", 0.0, 0.4, 0.05)
        self._set_slider("margin", "Güvenlik payı (m)", 0.0, 0.4, 0.1)
        self._set_slider("slope", "Zemin eğimi (°)", 0.0, 15.0, 0.0)
        # radio buttons
        ax_r1 = self.fig.add_axes([0.45, 0.10, 0.12, 0.18])
        ax_r2 = self.fig.add_axes([0.58, 0.10, 0.10, 0.18])
        ax_r3 = self.fig.add_axes([0.69, 0.16, 0.10, 0.12])
        self.r_plan = RadioButtons(ax_r1, list(PLANNER_LABELS.values()),
                                   active=list(PLANNER_LABELS).index(self.planner))
        self.r_ctrl = RadioButtons(ax_r2, list(TRACKER_LABELS.values()),
                                   active=list(TRACKER_LABELS).index(self.controller))
        self.r_plant = RadioButtons(ax_r3, ["Dinamik tesis", "İdeal kinematik"], active=0 if self.plant == "dynamic" else 1)
        ax_r1.set_title("Planlayıcı", fontsize=9); ax_r2.set_title("Denetleyici", fontsize=9)
        ax_r3.set_title("Yürütme modeli", fontsize=9)
        # buttons
        def btn(rect, label, cb):
            b = Button(self.fig.add_axes(rect), label)
            b.on_clicked(cb)
            return b
        self.b_run = btn([0.81, 0.235, 0.17, 0.045], "Planla + Yürüt", self.on_run)
        self.b_obs = btn([0.81, 0.18, 0.08, 0.045], "Engel ekle", self.on_obstacle)
        self.b_ped = btn([0.90, 0.18, 0.08, 0.045], "Yaya ekle", self.on_pedestrian)
        self.b_pause = btn([0.81, 0.125, 0.08, 0.045], "Duraklat", self.on_pause)
        self.b_restart = btn([0.90, 0.125, 0.08, 0.045], "Baştan", self.on_restart)
        self.b_prev = btn([0.81, 0.07, 0.08, 0.045], "◀ Senaryo", lambda e: self.on_scenario(-1))
        self.b_next = btn([0.90, 0.07, 0.08, 0.045], "Senaryo ▶", lambda e: self.on_scenario(+1))
        self.fig.canvas.mpl_connect("draw_event", self._on_draw)
        self.timer = self.fig.canvas.new_timer(interval=TIMER_MS)
        self.timer.add_callback(self._tick)
        self.timer.start()

    def _place_window(self):
        """Size the window from the screen resolution and centre it (TkAgg; other
        backends keep their default placement)."""
        try:
            win = self.fig.canvas.manager.window
            sw, sh = win.winfo_screenwidth(), win.winfo_screenheight()
        except Exception:
            return
        w, h, x, y = screen_fit(sw, sh)
        dpi = self.fig.dpi
        self.fig.set_size_inches(w / dpi, (h - 60) / dpi, forward=True)
        try:
            win.geometry(f"{w}x{h}+{x}+{y}")
        except Exception:
            pass

    def _set_slider(self, key, label, lo, hi, val):
        s = self.sliders[key]
        s.label.set_text(label)
        s.valmin, s.valmax = lo, hi
        s.ax.set_xlim(lo, hi)
        if getattr(s, "vline", None) is not None:      # no initial-value marker: less clutter
            s.vline.set_visible(False)
        s.set_val(val)

    # ------------------------------------------------------------ scenario
    def _load_scenario(self):
        base = load_scenario(self.names[self.si])
        self.base = base
        lay = base.layout
        if lay["type"] == "parallel":
            gap = lay.get("gap_length", lay.get("gap_factor", 1.6) * base.vehicle.length)
            self._set_slider("p1", "Boşluk uzunluğu (m)", 3.5, 12.0, gap)
            self._set_slider("p2", "Şerit genişliği (m)", 2.5, 7.0, lay.get("lane_width", 3.5))
            self._set_slider("p3", "Hedef boyuna kayma (m)", -0.8, 0.8, lay.get("goal_dx", 0.0))
        else:
            self._set_slider("p1", "Park yeri genişliği (m)", 2.0, 3.6, lay.get("slot_width", 2.6))
            self._set_slider("p2", "Koridor genişliği (m)", 3.0, 10.0, lay.get("aisle_width", 6.0))
            self._set_slider("p3", "Hedef derinlik kayması (m)", -0.8, 0.3, lay.get("goal_depth_offset", 0.0))
        pl = base.plant
        self.sliders["mu"].set_val(pl.get("mu", 0.9))
        self.sliders["delay"].set_val(pl.get("steer_delay", 0.05))
        self.sliders["slope"].set_val(pl.get("slope_deg", 0.0))
        self.sliders["noise"].set_val(base.noise.get("pos_std", 0.0))
        self.sliders["margin"].set_val(base.planner.get("margin", 0.1))
        self.result = None
        self.extra_events = []
        self._draw_static(self._scenario_from_controls())

    def _scenario_from_controls(self):
        if self.base.layout["type"] == "parallel":
            lay_over = {"gap_length": self.sliders["p1"].val, "lane_width": self.sliders["p2"].val,
                        "goal_dx": self.sliders["p3"].val}
        else:
            lay_over = {"slot_width": self.sliders["p1"].val, "aisle_width": self.sliders["p2"].val,
                        "goal_depth_offset": self.sliders["p3"].val}
        plant = dict(self.base.plant)
        plant.update(mu=float(self.sliders["mu"].val), steer_delay=float(self.sliders["delay"].val),
                     slope_deg=float(self.sliders["slope"].val))
        plant.setdefault("slope_dir_deg", 90.0)      # rising towards the aisle / away from the curb
        noise = dict(self.base.noise)
        noise["pos_std"] = float(self.sliders["noise"].val)
        sc = load_scenario(self.names[self.si], layout=lay_over, plant=plant, noise=noise,
                           planner={"margin": float(self.sliders["margin"].val)})
        sc.events = list(sc.events) + self.extra_events
        return sc

    # ------------------------------------------------------------ actions
    def on_run(self, _=None):
        self.extra_events = []
        self._run()

    def _run(self, keep_frame=False):
        sc = self._scenario_from_controls()
        self.planner = list(PLANNER_LABELS)[list(PLANNER_LABELS.values()).index(self.r_plan.value_selected)]
        self.controller = list(TRACKER_LABELS)[list(TRACKER_LABELS.values()).index(self.r_ctrl.value_selected)]
        self.plant = "dynamic" if self.r_plant.value_selected.startswith("Dinamik") else "kinematic"
        self.info.set_text("Planlanıyor ...")
        self.info.set_animated(False)
        self.fig.canvas.draw_idle()
        if self.blit:
            plt.pause(0.01)
        margin = float(self.sliders["margin"].val)
        prev_plan = self.result.plan if (keep_frame and self.result is not None) else None
        if prev_plan is None:
            # record the search so that it can be shown before the vehicle moves
            prev_plan = plan_case(sc, self.planner, seed=sc.seed, margin=margin, record_search=True)
        self.result = run_case(sc, self.planner, self.controller, self.plant, seed=sc.seed,
                               margin=margin, plan=prev_plan, exec_cfg=ExecConfig(plant=self.plant))
        if not keep_frame:
            self.frame = 0
        self.playing = True
        self._t_wall = None
        self._draw_static(sc)
        self.intro_u = self.intro_T if keep_frame else 0.0

    def on_obstacle(self, _):
        if self.result is None or self.result.execution is None:
            return
        t = float(self.result.execution.log["t"][min(self.frame, len(self.result.execution.log["t"]) - 1)])
        self.extra_events = self.extra_events + [{"type": "obstacle_on_path", "time": t + 0.05,
                                                  "path_fraction": 0.5, "size": 0.5}]
        self._run(keep_frame=True)

    def on_pedestrian(self, _):
        """A pedestrian crosses the remaining plan 5 m ahead of the vehicle (stop - wait - go)."""
        if self.result is None or self.result.execution is None:
            return
        t = float(self.result.execution.log["t"][min(self.frame, len(self.result.execution.log["t"]) - 1)])
        self.extra_events = self.extra_events + [{"type": "moving_obstacle", "time": t + 0.05, "ahead": 5.0,
                                                  "cross": 3.0, "speed": 1.0, "size": 0.5}]
        self._run(keep_frame=True)

    def on_pause(self, _):
        self.playing = not self.playing
        self._t_wall = None
        self.b_pause.label.set_text("Devam" if not self.playing else "Duraklat")
        self.fig.canvas.draw_idle()

    def on_restart(self, _):
        self.frame = 0
        self.intro_u = 0.0
        self.playing = True
        self._t_wall = None
        self._update_frame()

    def on_scenario(self, d):
        self.si = (self.si + d) % len(self.names)
        self._load_scenario()

    # ------------------------------------------------------------ drawing
    def _draw_static(self, sc):
        ax = self.ax
        ax.clear()
        draw_world(ax, sc)
        self.sc = sc
        self.anim = []
        desc = sc.description if len(sc.description) <= 95 else sc.description[:92] + "..."
        ax.set_title(f"{sc.name}: {desc}\nAraç: sarı farlar ve koyu ön cam = ÖN, kırmızı lambalar = ARKA",
                     fontsize=9)
        for a in (self.ax_d, self.ax_v, self.ax_e):
            a.clear()
        r = self.result
        self.info.set_animated(False)
        if r is None:
            for a in car_patches(sc.vehicle, sc.start, 0.0, color="#2ca02c"):
                ax.add_patch(a)
            self.info.set_text(f"Senaryo {sc.name} — parametreleri ayarlayıp 'Planla + Yürüt'e basın.\n"
                               f"Araç: {sc.vehicle.name}, L={sc.vehicle.wheelbase} m, "
                               f"δmax={np.rad2deg(sc.vehicle.max_steer):.1f}°, ρmin={sc.vehicle.min_turn_radius:.2f} m")
            self.fig.canvas.draw_idle()
            return
        if not r.plan.success:
            for a in car_patches(sc.vehicle, sc.start, 0.0, color="#d62728"):
                ax.add_patch(a)
            self.info.set_text(f"PLAN BULUNAMADI — {r.plan.planner}: {r.plan.reason}\n{r.plan.detail[:150]}\n"
                               f"süre {r.plan.plan_time:.2f} s, genişletilen düğüm {r.plan.nodes_expanded}")
            self.fig.canvas.draw_idle()
            return
        ex = r.execution
        L = ex.log
        vmax = np.rad2deg(sc.vehicle.max_steer)
        # time series grow with the playback (plotted in full once to fix the axis limits)
        self.ts_lines = []

        def series(ax_, y, **kw):
            ln = ax_.plot(L["t"], y, **kw)[0]
            self.ts_lines.append((ln, np.asarray(y)))
            return ln
        series(self.ax_d, np.rad2deg(L["delta_cmd"]), color="#999999", lw=1, label="komut")
        series(self.ax_d, np.rad2deg(L["delta"]), color="k", lw=1.2, label="gerçek δ")
        self.ax_d.axhline(vmax, color="r", ls="--", lw=0.8); self.ax_d.axhline(-vmax, color="r", ls="--", lw=0.8)
        self.ax_d.set_ylabel("δ (°)"); self.ax_d.legend(fontsize=7, loc="upper right"); self.ax_d.grid(alpha=.3)
        self.ax_d.set_title("Direksiyon açısı ve ±δmax sınırı", fontsize=9)
        series(self.ax_v, L["v"], color="k", lw=1.2)
        # reverse-gear shading: one rectangle per reverse interval, widened as time passes
        g = np.asarray(L["gear"])
        vlim = float(np.max(np.abs(L["v"])) + 0.1)
        edges_ = np.flatnonzero(np.diff(np.r_[0, (g < 0).astype(int), 0]))
        self.rev_spans = []
        for a_, b_ in zip(edges_[::2], edges_[1::2]):
            t0_, t1_ = float(L["t"][a_]), float(L["t"][min(b_, len(g) - 1)])
            rect = mpatches.Rectangle((t0_, -vlim), 0.0, vlim, color="#d62728", alpha=0.12, lw=0)
            self.ax_v.add_patch(rect)
            self.rev_spans.append((rect, t0_, t1_))
        self.ax_v.set_ylabel("v (m/s)"); self.ax_v.grid(alpha=.3)
        self.ax_v.set_title("Hız (kırmızı alan = geri vites)", fontsize=9)
        series(self.ax_e, L["cte"], color="#9467bd", lw=1)
        self.ax_e.set_ylabel("e_y (m)"); self.ax_e.set_xlabel("t (s)"); self.ax_e.grid(alpha=.3)
        # ---- moving artists (created once per run, updated in place)
        self.cursor = [a.axvline(0, color="g", lw=1) for a in (self.ax_d, self.ax_v, self.ax_e)]
        self.trace = ax.plot([], [], color=EXEC_COLOR, lw=1.2, zorder=8)[0]
        self.lidar_pts = ax.scatter(np.zeros(0), np.zeros(0), s=4, color="#6a4ce2", zorder=9, label="lidar")
        self.detected = []
        for e in ex.events:
            if e["type"] == "obstacle_detected":
                p = np.asarray(e["polygon"])
                ln = ax.plot(*np.vstack([p, p[:1]]).T, color=EVENT_COLOR, ls="--", lw=1.2, zorder=9)[0]
                ln.set_visible(False)
                self.detected.append((e["t"], ln))
        self.lidar_rays = LineCollection([], colors="#6a4ce2", linewidths=0.4, alpha=0.35, zorder=7)
        ax.add_collection(self.lidar_rays)
        # moving obstacles (pedestrians): one patch per walker that is in the scene at the same time
        self.mover_log = getattr(ex, "mover_log", [])
        n_mov = max((len(q) for q in self.mover_log), default=0)
        self.mover_art = [mpatches.Polygon(np.zeros((4, 2)), closed=True, fc=PED_COLOR, ec="k", lw=0.8,
                                           zorder=9, visible=False) for _ in range(n_mov)]
        for a in self.mover_art:
            ax.add_patch(a)
        # ---- planner search (recorded), shown before the vehicle moves
        search = r.plan.meta.get("search") or {}
        edges = np.asarray(search.get("edges", np.zeros((0, 5))), float).reshape(-1, 5)
        self.search_segs = edges[:, :4].reshape(-1, 2, 2)
        self.search_lc = LineCollection([], colors=["#4a90c8" if g_ > 0 else "#e8694a" for g_ in edges[:, 4]],
                                        linewidths=1.0, zorder=3)
        ax.add_collection(self.search_lc)
        self.iterates = search.get("iterates", [])
        self.iter_line = ax.plot([], [], color="#8c564b", lw=1.6, zorder=6)[0]
        warm = search.get("warm")
        self.warm_line = ax.plot(*(warm if warm is not None else ([], [])), color="#7f7f7f", lw=1.0, ls="--",
                                 zorder=5)[0]
        self.warm_line.set_visible(False)
        self.T_search, self.T_iter, self.T_path = intro_durations(len(self.search_segs), len(self.iterates))
        self.intro_T = self.T_search + self.T_iter + self.T_path
        self.n_expanded = r.plan.nodes_expanded
        # ---- planned paths: the first is drawn after the search, replans appear when they are made
        replan_t = [e["t"] for e in ex.events if e["type"] == "replan" and e.get("success")]
        self.path_art = []
        for k, p in enumerate(ex.paths):
            segs, cols = gear_segments(p.x, p.y, p.gear)
            lc = LineCollection([], colors=cols, linewidths=2.0, zorder=4)
            ax.add_collection(lc)
            idx = np.flatnonzero(np.diff(p.gear) != 0)
            cusp = ax.scatter(p.x[idx], p.y[idx], marker="o", s=22, fc="white", ec="k", zorder=5)
            cusp.set_visible(False)
            t_show = 0.0 if k == 0 else (replan_t[k - 1] if k - 1 < len(replan_t) else 0.0)
            self.path_art.append((t_show, lc, cusp, segs))
        self.obs_art = []
        for e in ex.events:
            if e["type"] == "obstacle_added":
                patch = ax.fill(*np.asarray(e["polygon"]).T, color=EVENT_COLOR, zorder=5)[0]
                patch.set_visible(False)
                self.obs_art.append((e["t"], patch))
        self.car_artists = car_patches(sc.vehicle, sc.start, 0.0, margin=r.margin)
        for a in self.car_artists:
            ax.add_patch(a)
        self._scan_t = np.array([s_["t"] for s_ in getattr(ex, "scans", [])])
        self.anim = [*(ln for ln, _ in self.ts_lines), *(r_ for r_, _, _ in self.rev_spans),
                     self.search_lc, self.warm_line, self.iter_line,
                     *(a for _, lc, cu, _ in self.path_art for a in (lc, cu)), *(p for _, p in self.obs_art),
                     *self.car_artists, self.trace, self.lidar_rays, self.lidar_pts, *self.mover_art,
                     *(ln for _, ln in self.detected), *self.cursor, self.info]
        for a in self.anim:
            a.set_animated(self.blit)
        self._bg = None
        self.intro_u = 0.0
        self._search_static = False
        self._update_frame(full=True)

    def _on_draw(self, _event):
        """After every full redraw: cache the background and draw the moving artists on it."""
        if not self.blit or not self.anim:
            return
        self._bg = self.fig.canvas.copy_from_bbox(self.fig.bbox)
        self._info_cache = None
        for a in self.anim:
            self.fig.draw_artist(a)

    def _set_artists(self, i):
        r = self.result
        L = r.execution.log
        n = len(L["t"])
        pose = np.array([L["x"][i], L["y"][i], L["yaw"][i]])
        failed = i == n - 1 and not r.execution.success
        color = "#d62728" if failed else "#2ca02c"
        for patch, xy in zip(self.car_artists, car_polygons(r.scenario.vehicle, pose, L["delta"][i], r.margin)):
            patch.set_xy(xy)
        self.car_artists[0].set_facecolor(color)
        if r.margin > 0:
            self.car_artists[1].set_edgecolor(color)
        self.trace.set_data(L["x"][: i + 1], L["y"][: i + 1])
        t_now = L["t"][i]
        scans = getattr(r.execution, "scans", [])
        k = int(np.searchsorted(self._scan_t, t_now, side="right")) - 1 if len(self._scan_t) else -1
        pts = np.asarray(scans[k]["points"]) if k >= 0 and scans[k]["points"] else np.zeros((0, 2))
        self.lidar_pts.set_offsets(pts)
        if len(pts):
            o = np.asarray(scans[k]["origin"])
            self.lidar_rays.set_segments([[o, p_] for p_ in pts[::3]])
        else:
            self.lidar_rays.set_segments([])
        movers = self.mover_log[i] if i < len(self.mover_log) else []
        for k, a in enumerate(self.mover_art):
            a.set_visible(k < len(movers))
            if k < len(movers):
                a.set_xy(np.asarray(movers[k]))
        self._set_paths(t_now, 1.0)
        self.iter_line.set_visible(False)
        self.warm_line.set_visible(False)
        for to, patch in self.obs_art:
            patch.set_visible(t_now >= to)
        for td, ln in self.detected:
            ln.set_visible(t_now >= td)
        for c in self.cursor:
            c.set_xdata([t_now, t_now])
        self._set_series(i, t_now)
        gear = "İLERİ" if L["gear"][i] > 0 else "GERİ"
        clr = L["clearance"][max(i - (i % 2), 0)]
        m = r.execution.metrics
        status = TR_OUTCOME.get(m["outcome"], m["outcome"]) if i == n - 1 else "yürütülüyor"
        self.info.set_text(
            f"{r.scenario.name} | {PLANNER_LABELS[r.planner]} + {TRACKER_LABELS[r.controller]} | "
            f"{'dinamik tesis' if r.plant == 'dynamic' else 'ideal kinematik'}   "
            f"plan: {r.plan.plan_time:.2f} s, {r.plan.path.length:.1f} m, {r.plan.path.n_cusps} yön değişimi\n"
            f"t={L['t'][i]:5.1f} s  vites={gear:5s}  v={L['v'][i]:+.2f} m/s  "
            f"δ={np.rad2deg(L['delta'][i]):+5.1f}° (sınır ±{np.rad2deg(r.scenario.vehicle.max_steer):.1f}°)  "
            f"e_y={L['cte'][i]:+.3f} m  açıklık={clr:.2f} m  yeniden planlama={m['replans']}\n"
            f"algılama: {'lidar' if m.get('perception') == 'lidar' else 'tam bilgi'}"
            + (f"   eğim: {r.scenario.plant.get('slope_deg', 0.0):.1f}°" if r.scenario.plant.get("slope_deg") else "")
            + ("   YAYA YOLDA: araç duruyor ve bekliyor" if L["phase"][i] == "yield" else "")
            + f"   durum: {status}"
            + (f"   son konum hatası {m['pos_err']:.3f} m, yönelim hatası {m['yaw_err_deg']:.1f}°"
               if i == n - 1 else ""))

    def _set_series(self, i: int, t_now: float) -> None:
        """Time series up to the current sample (i < 0: empty)."""
        t = self.result.execution.log["t"]
        for ln, y in self.ts_lines:
            ln.set_data(t[: i + 1], y[: i + 1])
        for rect, t0_, t1_ in self.rev_spans:
            rect.set_width(float(np.clip(t_now - t0_, 0.0, t1_ - t0_)) if i >= 0 else 0.0)

    def _set_paths(self, t_now: float, frac0: float) -> None:
        """Planned paths: path 0 is revealed by ``frac0`` (intro), a replanned path
        appears at its replanning time and is drawn over one second; older plans fade."""
        for k, (t_show, lc, cusp, segs) in enumerate(self.path_art):
            frac = frac0 if k == 0 else float(np.clip((t_now - t_show) / 1.0, 0.0, 1.0)) * (t_now >= t_show)
            lc.set_segments(segs[: int(round(frac * len(segs)))])
            cusp.set_visible(frac >= 1.0)
            newer = k + 1 < len(self.path_art) and t_now >= self.path_art[k + 1][0] and frac0 >= 1.0
            lc.set_alpha(0.3 if newer else 0.95)
            lc.set_linewidth(1.0 if newer else 2.0)

    def _set_intro(self, u: float) -> None:
        """Planning shown before execution: the recorded search grows, then (TrajOpt)
        the optimiser iterates, then the final path is drawn from start to goal."""
        n_e = len(self.search_segs)
        a = float(np.clip(u / self.T_search, 0, 1)) if self.T_search else 1.0
        self.search_lc.set_segments(self.search_segs[: int(round(a * n_e))])
        self.search_lc.set_alpha(0.8)
        u2 = u - self.T_search
        in_iter = self.T_iter > 0 and 0 <= u2 < self.T_iter
        self.warm_line.set_visible(in_iter)
        self.iter_line.set_visible(in_iter)
        if in_iter:
            j = min(int(u2 / self.T_iter * len(self.iterates)), len(self.iterates) - 1)
            self.iter_line.set_data(*self.iterates[j])
        u3 = u - self.T_search - self.T_iter
        frac = float(np.clip(u3 / self.T_path, 0, 1)) if u3 > 0 else 0.0
        self._set_paths(0.0, frac)
        self._set_series(-1, 0.0)
        for _, patch in self.obs_art:
            patch.set_visible(False)
        self.lidar_rays.set_segments([])
        self.lidar_pts.set_offsets(np.zeros((0, 2)))
        r = self.result
        lab = PLANNER_LABELS[r.planner]
        if u < self.T_search:
            dr = {"reverse": "hedeften geriye", "forward": "başlangıçtan ileri"}.get(r.plan.meta.get("direction"), "")
            phase = (f"{lab} arıyor{' (' + dr + ')' if dr else ''}: {int(a * self.n_expanded)} / {self.n_expanded} "
                     f"düğüm; açık mavi/kırmızı: denenen ileri/geri hareketler")
        elif in_iter:
            phase = (f"TrajOpt optimize ediyor: ara çözüm {j + 1} / {len(self.iterates)} "
                     f"(kesikli gri: Hybrid A* başlangıç yolu)")
        else:
            phase = f"Bulunan yol çiziliyor: {r.plan.path.length:.1f} m, {r.plan.path.n_cusps} yön değişimi"
        self.info.set_text(f"{r.scenario.name} | {lab} + {TRACKER_LABELS[r.controller]} | "
                           f"{'dinamik tesis' if r.plant == 'dynamic' else 'ideal kinematik'}\n"
                           f"PLANLAMA: {phase}\naraç başlangıçta bekliyor; yürütme plan çizilince başlar")

    def _update_frame(self, full: bool = False):
        r = self.result
        if r is None or r.execution is None:
            return
        t0 = time.perf_counter()
        n = len(r.execution.log["t"])
        self.frame = min(self.frame, n - 1)
        intro = self.frame == 0 and self.intro_u < self.intro_T
        if intro == self._search_static:
            full = self._set_search_static(not intro) or full
        self._set_artists(self.frame)
        if intro:
            self._set_intro(self.intro_u)
        canvas = self.fig.canvas
        if not self.blit or full or self._bg is None:
            canvas.draw_idle()            # full redraw; _on_draw caches the new background
        else:
            canvas.restore_region(self._bg)
            # Text rendering dominates the frame cost (~24 ms for the status lines),
            # so the rendered text is cached as pixels and refreshed at <= 1/TEXT_PERIOD Hz.
            last = self.frame >= n - 1
            if self._info_cache is None or last or t0 - self._t_text >= TEXT_PERIOD:
                self.fig.draw_artist(self.info)
                fb = self.fig.bbox
                ext = self.info.get_window_extent()
                self._info_box = Bbox.from_extents(0, max(ext.y0 - 4, fb.y0), fb.x1, fb.y1)
                self._info_cache = canvas.copy_from_bbox(self._info_box)
                self._t_text = t0
            else:
                canvas.restore_region(self._info_cache)
            for a in self.anim:
                if a is not self.info:
                    self.fig.draw_artist(a)
            for bb in self._blit_boxes():      # copy only the regions that change
                canvas.blit(bb)
            canvas.flush_events()
        self.frame_times.append(time.perf_counter() - t0)
        if len(self.frame_times) > 2000:
            del self.frame_times[:1000]

    def _set_search_static(self, static: bool) -> bool:
        """After the planning display the search tree is hidden so that the plan,
        the vehicle and its trace stay readable during execution ("Baştan" shows the
        search again). Returns True: a full redraw is needed."""
        self._search_static = static
        self.search_lc.set_visible(not static)
        if static:
            if self.search_lc in self.anim:
                self.anim.remove(self.search_lc)
            self.search_lc.set_animated(False)
        else:
            if self.search_lc not in self.anim:
                self.anim.insert(0, self.search_lc)
            self.search_lc.set_animated(self.blit)
        return True

    def _blit_boxes(self):
        """Screen regions touched by the moving artists: the map, the three time
        series axes and the status text (padded for its tallest content)."""
        right = Bbox.union([self.ax_d.bbox, self.ax_v.bbox, self.ax_e.bbox])
        return [self.ax.bbox.padded(2), right.padded(2), self._info_box]

    def _tick(self):
        r = self.result
        if r is None or r.execution is None or not self.playing:
            self._t_wall = None
            return
        L = r.execution.log
        n = len(L["t"])
        now = time.perf_counter()
        if self._t_wall is None:
            self._t_wall = now
            return
        if self.frame == 0 and self.intro_u < self.intro_T:       # planning display first
            self.intro_u += now - self._t_wall
            self._t_wall = now
            self._update_frame()
            return
        if self.frame >= n - 1:
            return
        dt_log = float(L["t"][1] - L["t"][0]) if n > 1 else 0.05
        adv = int((now - self._t_wall) * PLAYBACK_SPEED / dt_log)
        if adv <= 0:
            return
        self._t_wall += adv * dt_log / PLAYBACK_SPEED
        self.frame = min(self.frame + adv, n - 1)
        self._update_frame()

    def show(self):
        plt.show()


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="Etkileşimli 2B park simülasyonu")
    ap.add_argument("--scenario", default="S01")
    ap.add_argument("--planner", default="hybrid_astar")
    ap.add_argument("--controller", default="lqr")
    ap.add_argument("--plant", default="dynamic", choices=["dynamic", "kinematic"])
    ap.add_argument("--autorun", action="store_true")
    a = ap.parse_args(argv)
    app = ParkingApp(a.scenario, a.planner, a.controller, a.plant)
    if a.autorun:
        app.on_run()
    app.show()


if __name__ == "__main__":
    main()
