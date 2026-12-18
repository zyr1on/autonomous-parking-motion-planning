"""Interactive 2D simulation (matplotlib).

User-facing labels are Turkish. Workflow: choose a scenario, adjust the
parameters with the sliders, press "Planla + Yürüt". The planned path is drawn
blue (forward) / red (reverse) with cusp markers, the executed trace in black,
the vehicle with steered front wheels and its safety-margin outline. Side
panels show steering angle (with the +-delta_max limits), speed and
cross-track error over time. "Engel ekle" drops an unexpected obstacle on the
remaining path at the current time: the plan is invalidated and the vehicle
stops and replans.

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
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.transforms import Bbox
from matplotlib.widgets import Button, RadioButtons, Slider

from ..collision.footprint import footprint_corners
from ..controllers.trackers import TRACKER_LABELS
from ..planners import PLANNER_LABELS
from ..sim.executor import ExecConfig
from ..sim.pipeline import run_case
from ..sim.scenario import list_scenarios, load_scenario
from .drawing import EVENT_COLOR, EXEC_COLOR, TR_OUTCOME, car_patches, car_polygons, draw_path, draw_world

FIG_ASPECT = 9.5 / 16.0        # height / width of the window content
TIMER_MS = 30                  # GUI timer period (Windows timers tick in ~15.6 ms steps)
PLAYBACK_SPEED = 2.0           # simulated seconds per wall-clock second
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
                 ("delay", 0.095), ("margin", 0.06)]
        for key, y in specs:
            axs = self.fig.add_axes([0.165, y, 0.25, 0.022])
            self.sliders[key] = Slider(axs, key, 0, 1, valinit=0.5)
        self._set_slider("mu", "Sürtünme μ", 0.1, 1.2, 0.9)
        self._set_slider("noise", "Ölçüm gürültüsü σ (m)", 0.0, 0.15, 0.0)
        self._set_slider("delay", "Direksiyon gecikmesi (s)", 0.0, 0.4, 0.05)
        self._set_slider("margin", "Güvenlik payı (m)", 0.0, 0.4, 0.1)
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
        self.b_obs = btn([0.81, 0.18, 0.17, 0.045], "Engel ekle (anlık)", self.on_obstacle)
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
        plant.update(mu=float(self.sliders["mu"].val), steer_delay=float(self.sliders["delay"].val))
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
        prev_plan = self.result.plan if (keep_frame and self.result is not None) else None
        self.result = run_case(sc, self.planner, self.controller, self.plant, seed=sc.seed,
                               margin=float(self.sliders["margin"].val), plan=prev_plan,
                               exec_cfg=ExecConfig(plant=self.plant))
        if not keep_frame:
            self.frame = 0
        self.playing = True
        self._t_wall = None
        self._draw_static(sc)

    def on_obstacle(self, _):
        if self.result is None or self.result.execution is None:
            return
        t = float(self.result.execution.log["t"][min(self.frame, len(self.result.execution.log["t"]) - 1)])
        self.extra_events = [{"type": "obstacle_on_path", "time": t + 0.05, "path_fraction": 0.5, "size": 0.5}]
        self._run(keep_frame=True)

    def on_pause(self, _):
        self.playing = not self.playing
        self._t_wall = None
        self.b_pause.label.set_text("Devam" if not self.playing else "Duraklat")
        self.fig.canvas.draw_idle()

    def on_restart(self, _):
        self.frame = 0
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
        ax.set_title(f"{sc.name}: {desc}", fontsize=9)
        for a in (self.ax_d, self.ax_v, self.ax_e):
            a.clear()
        r = self.result
        self.info.set_animated(False)
        if r is None:
            fp = footprint_corners(sc.start, sc.vehicle)[0]
            ax.fill(fp[:, 0], fp[:, 1], color="#2ca02c", alpha=0.5)
            self.info.set_text(f"Senaryo {sc.name} — parametreleri ayarlayıp 'Planla + Yürüt'e basın.\n"
                               f"Araç: {sc.vehicle.name}, L={sc.vehicle.wheelbase} m, "
                               f"δmax={np.rad2deg(sc.vehicle.max_steer):.1f}°, ρmin={sc.vehicle.min_turn_radius:.2f} m")
            self.fig.canvas.draw_idle()
            return
        if not r.plan.success:
            fp = footprint_corners(sc.start, sc.vehicle)[0]
            ax.fill(fp[:, 0], fp[:, 1], color="#d62728", alpha=0.5)
            self.info.set_text(f"PLAN BULUNAMADI — {r.plan.planner}: {r.plan.reason}\n{r.plan.detail[:150]}\n"
                               f"süre {r.plan.plan_time:.2f} s, genişletilen düğüm {r.plan.nodes_expanded}")
            self.fig.canvas.draw_idle()
            return
        ex = r.execution
        for k, p in enumerate(ex.paths):
            draw_path(ax, p, lw=2.0 if k == len(ex.paths) - 1 else 1.0, alpha=0.9 if k == len(ex.paths) - 1 else 0.35)
        for e in ex.events:
            if e["type"] == "obstacle_added":
                ax.fill(*np.asarray(e["polygon"]).T, color=EVENT_COLOR, zorder=5)
        L = ex.log
        vmax = np.rad2deg(sc.vehicle.max_steer)
        self.ax_d.plot(L["t"], np.rad2deg(L["delta_cmd"]), color="#999999", lw=1, label="komut")
        self.ax_d.plot(L["t"], np.rad2deg(L["delta"]), color="k", lw=1.2, label="gerçek δ")
        self.ax_d.axhline(vmax, color="r", ls="--", lw=0.8); self.ax_d.axhline(-vmax, color="r", ls="--", lw=0.8)
        self.ax_d.set_ylabel("δ (°)"); self.ax_d.legend(fontsize=7, loc="upper right"); self.ax_d.grid(alpha=.3)
        self.ax_d.set_title("Direksiyon açısı ve ±δmax sınırı", fontsize=9)
        self.ax_v.plot(L["t"], L["v"], color="k", lw=1.2)
        self.ax_v.fill_between(L["t"], 0, L["gear"] * np.max(np.abs(L["v"]) + 0.1), where=L["gear"] < 0,
                               color="#d62728", alpha=0.12, step="mid")
        self.ax_v.set_ylabel("v (m/s)"); self.ax_v.grid(alpha=.3)
        self.ax_v.set_title("Hız (kırmızı alan = geri vites)", fontsize=9)
        self.ax_e.plot(L["t"], L["cte"], color="#9467bd", lw=1)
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
        self.car_artists = car_patches(sc.vehicle, sc.start, 0.0, margin=r.margin)
        for a in self.car_artists:
            ax.add_patch(a)
        self._scan_t = np.array([s_["t"] for s_ in getattr(ex, "scans", [])])
        self.anim = [*self.car_artists, self.trace, self.lidar_pts, *(ln for _, ln in self.detected),
                     *self.cursor, self.info]
        for a in self.anim:
            a.set_animated(self.blit)
        self._bg = None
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
        for td, ln in self.detected:
            ln.set_visible(t_now >= td)
        for c in self.cursor:
            c.set_xdata([t_now, t_now])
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
            f"algılama: {'lidar' if m.get('perception') == 'lidar' else 'tam bilgi'}   durum: {status}"
            + (f"   son konum hatası {m['pos_err']:.3f} m, yönelim hatası {m['yaw_err_deg']:.1f}°"
               if i == n - 1 else ""))

    def _update_frame(self, full: bool = False):
        r = self.result
        if r is None or r.execution is None:
            return
        t0 = time.perf_counter()
        n = len(r.execution.log["t"])
        self.frame = min(self.frame, n - 1)
        self._set_artists(self.frame)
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
