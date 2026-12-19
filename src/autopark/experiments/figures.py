"""Figures and summary tables built ONLY from results/*/runs.csv
(and traces.jsonl). Output: assets/figures/*.png and results/summary/*.csv.

Colour: categorical slots of the validated default palette, assigned in fixed
order per entity (planner / controller); sequential single-hue ramp for
heatmaps. Static images: identity is also given by direct labels / markers.
"""
from __future__ import annotations

import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

from ..collision.checker import CollisionChecker  # noqa: E402
from ..sim.scenario import list_scenarios, load_scenario  # noqa: E402
from ..viz.drawing import draw_path, draw_world, ghost_footprints  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
RES = ROOT / "results"
FIG = ROOT / "assets" / "figures"
SUM = RES / "summary"

SLOTS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
PLANNERS = ["hybrid_astar", "state_lattice", "rrt_star", "trajopt"]
PL_LABEL = {"hybrid_astar": "Hybrid A*", "state_lattice": "State Lattice", "rrt_star": "RRT*",
            "trajopt": "TrajOpt", "hybrid_astar_fwd_only": "Hybrid A* (yalnız ileri)",
            "holonomic_shortcut": "Holonomik kestirme"}
PL_COLOR = dict(zip(PLANNERS, SLOTS))
CONTROLLERS = ["pure_pursuit", "stanley", "lqr", "mpc"]
CT_LABEL = {"pure_pursuit": "Pure Pursuit", "stanley": "Stanley", "lqr": "LQR", "mpc": "MPC"}
CT_COLOR = dict(zip(CONTROLLERS, SLOTS))
MARKERS = {"hybrid_astar": "o", "state_lattice": "s", "rrt_star": "^", "trajopt": "D",
           "pure_pursuit": "o", "stanley": "s", "lqr": "^", "mpc": "D"}
SEQ = LinearSegmentedColormap.from_list("seq_blue", ["#f3f7fd", "#9cc3f0", "#257de0", "#0b3d7a"])
TEXT, GRID = "#191919", "#d9d9d9"

plt.rcParams.update({"font.size": 9, "axes.edgecolor": "#888888", "axes.labelcolor": TEXT,
                     "xtick.color": "#444444", "ytick.color": "#444444", "axes.grid": True,
                     "grid.color": GRID, "grid.linewidth": 0.6, "axes.spines.top": False,
                     "axes.spines.right": False, "lines.linewidth": 2.0, "lines.markersize": 6,
                     "savefig.dpi": 150, "savefig.bbox": "tight"})


def short(sc: str) -> str:
    return sc.split("_")[0]


def load(exp: str) -> pd.DataFrame | None:
    f = RES / exp / "runs.csv"
    if not f.exists():
        return None
    d = pd.read_csv(f)
    d = d[d.get("outcome", "") != "ERROR"] if "outcome" in d else d
    return d


def with_plan_failures(d: pd.DataFrame) -> pd.DataFrame:
    """Execution rows where a missing plan counts as a failed run.

    The runner writes one row per failed plan (no controller). Here that row is
    repeated for every controller and plant of the experiment with success 0, so
    success rates are end-to-end: same denominator for every method.
    """
    e = d[d.controller.fillna("") != ""]
    f = d[d.plan_success == 0]
    if f.empty:
        return e
    combos = e[["controller", "plant"]].drop_duplicates()
    f = f.drop(columns=["controller", "plant"]).merge(combos, how="cross")
    f["success"] = 0
    f["outcome"] = f["plan_reason"]
    return pd.concat([e, f], ignore_index=True)


def traces(exp: str) -> list[dict]:
    f = RES / exp / "traces.jsonl"
    return [json.loads(l) for l in f.read_text(encoding="utf-8").splitlines()] if f.exists() else []


def save(fig, name):
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / name)
    plt.close(fig)


def write_table(df: pd.DataFrame, name: str):
    SUM.mkdir(parents=True, exist_ok=True)
    df.to_csv(SUM / f"{name}.csv", index=False)


def heat(ax, M: pd.DataFrame, fmt="{:.0%}", vmin=0, vmax=1, title=""):
    im = ax.imshow(M.values.astype(float), cmap=SEQ, vmin=vmin, vmax=vmax, aspect="auto")
    ax.set_xticks(range(M.shape[1]), M.columns, rotation=30, ha="right")
    ax.set_yticks(range(M.shape[0]), M.index)
    ax.grid(False)
    for i in range(M.shape[0]):
        for j in range(M.shape[1]):
            v = M.values[i, j]
            if pd.isna(v):
                ax.text(j, i, "–", ha="center", va="center", color="#888888")
                continue
            dark = (v - vmin) / (vmax - vmin + 1e-12) > 0.55
            ax.text(j, i, fmt.format(v), ha="center", va="center", fontsize=8,
                    color="white" if dark else TEXT)
    ax.set_title(title, fontsize=10)
    return im


# ---------------------------------------------------------------- scenario overview
def fig_scenarios():
    names = list_scenarios()
    n = len(names)
    cols = 4
    rows = int(np.ceil(n / cols))
    fig, axs = plt.subplots(rows, cols, figsize=(16, 3.0 * rows))
    for ax, name in zip(axs.ravel(), names):
        sc = load_scenario(name)
        draw_world(ax, sc)
        from ..collision.footprint import footprint_corners
        q = footprint_corners(sc.start, sc.vehicle)[0]
        ax.fill(q[:, 0], q[:, 1], color="#257de0", alpha=0.5)
        ax.set_title(f"{name}", fontsize=8)
        ax.tick_params(labelsize=6)
        ax.grid(False)
    for ax in axs.ravel()[n:]:
        ax.axis("off")
    fig.suptitle("Senaryo kataloğu (mavi: başlangıç, yeşil kesikli: hedef park pozu, gri: park etmiş araçlar)")
    save(fig, "F00_scenarios.png")


def fig_cspace():
    """C-space slices: rear-axle positions in collision for three fixed headings."""
    sc = load_scenario("S02")
    cc = CollisionChecker(sc.obstacles, sc.bounds, sc.vehicle)
    x0, y0, x1, y1 = sc.bounds
    xs, ys = np.linspace(x0, x1, 360), np.linspace(y0, y1, 110)
    X, Y = np.meshgrid(xs, ys)
    fig, axs = plt.subplots(1, 3, figsize=(15, 3.6))
    for ax, th in zip(axs, [0, 30, 90]):
        P = np.column_stack([X.ravel(), Y.ravel(), np.full(X.size, np.deg2rad(th))])
        C = cc.in_collision(P, 0.0).reshape(X.shape)
        ax.imshow(C, origin="lower", extent=[x0, x1, y0, y1], cmap=SEQ, vmin=0, vmax=1.6, aspect="equal")
        for o in sc.obstacles:
            ax.fill(o[:, 0], o[:, 1], fill=False, ec="k", lw=1)
        ax.plot(*sc.goal[:2], "o", color="#00b894", ms=6)
        ax.set_title(f"C-space dilimi θ = {th}° (koyu: çarpışmalı arka aks konumları)", fontsize=9)
        ax.grid(False)
    save(fig, "F01_cspace_slices.png")


# ---------------------------------------------------------------- D1
def d1(d: pd.DataFrame):
    plans = d.drop_duplicates(["scenario", "planner", "seed"]).copy()
    plans["sc"] = plans.scenario.map(short)
    succ = plans.pivot_table(index="sc", columns="planner", values="plan_success", aggfunc="mean")[PLANNERS]
    succ.columns = [PL_LABEL[c] for c in succ.columns]
    ok = plans[plans.plan_success == 1]
    agg = ok.groupby("planner").agg(plan_time_s=("plan_time_total_s", "median"),
                                    path_length=("path_length", "mean"), n_cusps=("n_cusps", "mean"),
                                    min_clearance=("plan_min_clearance", "mean"),
                                    curvature_jump=("plan_max_curvature_jump", "mean")).reindex(PLANNERS)
    agg.insert(0, "plan_success_rate", plans.groupby("planner").plan_success.mean().reindex(PLANNERS))
    agg.insert(1, "n_problems", plans.groupby("planner").size().reindex(PLANNERS))
    write_table(agg.reset_index(), "D1_planner_summary")
    per = ok.groupby(["scenario", "planner"]).agg(plan_time_s=("plan_time_total_s", "median"),
                                                   path_length=("path_length", "mean"),
                                                   n_cusps=("n_cusps", "mean"),
                                                   min_clearance=("plan_min_clearance", "mean")).reset_index()
    write_table(per, "D1_planner_per_scenario")
    fails = plans[plans.plan_success == 0].groupby(["scenario", "planner", "plan_reason"]).size() \
        .rename("count").reset_index()
    write_table(fails, "D1_plan_failures")

    fig, axs = plt.subplots(1, 2, figsize=(14, 4.8), gridspec_kw={"width_ratios": [1, 1.4]})
    heat(axs[0], succ, title="Planlama başarı oranı (RRT*: 5 tohum ortalaması)")
    ax = axs[1]
    scs = sorted(ok.scenario.map(short).unique())
    w = 0.2
    for k, pl in enumerate(PLANNERS):
        sub = ok[ok.planner == pl].groupby(ok.scenario.map(short)).plan_time_total_s.median()
        xs = [scs.index(s) + (k - 1.5) * w for s in sub.index]
        ax.bar(xs, sub.values, width=w * 0.9, color=PL_COLOR[pl], label=PL_LABEL[pl])
    ax.set_yscale("log")
    ax.set_xticks(range(len(scs)), scs)
    ax.set_ylabel("planlama süresi (s, log)")
    ax.set_title("Başarılı planlarda medyan hesaplama süresi (TrajOpt: sıcak başlangıç dahil)", fontsize=10)
    ax.legend(ncol=4, fontsize=8, loc="upper left")
    save(fig, "F02_planner_success_time.png")

    fig, axs = plt.subplots(1, 3, figsize=(15, 4))
    for ax, col, lab in zip(axs, ["n_cusps", "path_length", "plan_min_clearance"],
                            ["ileri-geri geçiş sayısı", "yol uzunluğu (m)", "plan min. açıklık (m)"]):
        for k, pl in enumerate(PLANNERS):
            sub = ok[ok.planner == pl]
            xs = sub.scenario.map(lambda s: scs.index(short(s))) + (k - 1.5) * 0.18
            ax.scatter(xs, sub[col], s=28, marker=MARKERS[pl], color=PL_COLOR[pl], label=PL_LABEL[pl],
                       edgecolor="white", linewidth=0.6)
        ax.set_xticks(range(len(scs)), scs, rotation=45)
        ax.set_title(lab, fontsize=10)
    axs[0].legend(fontsize=8)
    fig.suptitle("Manevra karmaşıklığı ve güvenlik payı (her nokta bir plan)")
    save(fig, "F03_plan_complexity.png")

    # ---- execution matrix (D2/D3 view)
    e = d[(d.controller.fillna("") != "") & (d.plan_success == 1)].copy()
    rows = []
    for plant in ["kinematic", "dynamic"]:
        M = e[e.plant == plant].pivot_table(index="planner", columns="controller", values="success",
                                            aggfunc="mean").reindex(index=PLANNERS, columns=CONTROLLERS)
        for pl in PLANNERS:
            for ct in CONTROLLERS:
                sub = e[(e.plant == plant) & (e.planner == pl) & (e.controller == ct)]
                rows.append(dict(plant=plant, planner=pl, controller=ct, n=len(sub),
                                 success_rate=sub.success.mean(), pos_err_mean=sub.pos_err.mean(),
                                 yaw_err_deg_mean=sub.yaw_err_deg.mean(), cte_max_mean=sub.cte_max.mean(),
                                 min_clearance_mean=sub.min_clearance.mean(),
                                 steer_sat_ratio=sub.steer_sat_ratio.mean(),
                                 steer_rate_sat_ratio=sub.steer_rate_sat_ratio.mean()))
    write_table(pd.DataFrame(rows), "D2_execution_matrix")
    fig, axs = plt.subplots(1, 2, figsize=(12, 4))
    for ax, plant, t in zip(axs, ["kinematic", "dynamic"], ["İdeal kinematik yürütme", "Dinamik tesis ile yürütme"]):
        M = e[e.plant == plant].pivot_table(index="planner", columns="controller", values="success",
                                            aggfunc="mean").reindex(index=PLANNERS, columns=CONTROLLERS)
        M.index = [PL_LABEL[i] for i in M.index]
        M.columns = [CT_LABEL[c] for c in M.columns]
        heat(axs[list(["kinematic", "dynamic"]).index(plant)], M, title=f"{t}: başarı oranı")
    fig.suptitle("Aynı planlar, iki yürütme modeli: geometrik olarak geçerli ≠ izlenebilir")
    save(fig, "F04_execution_matrix.png")

    overall_success(d, plans)

    # ---- geometric-vs-trackable classification
    key = ["scenario", "planner", "seed", "controller"]
    k = e[e.plant == "kinematic"].set_index(key).success.rename("kin")
    dy = e[e.plant == "dynamic"].set_index(key).success.rename("dyn")
    j = pd.concat([k, dy], axis=1).dropna().reset_index()
    j["class"] = np.select([(j.kin == 1) & (j.dyn == 1), (j.kin == 1) & (j.dyn == 0),
                            (j.kin == 0) & (j.dyn == 1)],
                           ["iki modelde başarılı", "kinematikte başarılı / dinamikte başarısız",
                            "kinematikte başarısız / dinamikte başarılı"], "iki modelde başarısız")
    cls = j.groupby(["planner", "class"]).size().unstack(fill_value=0).reindex(PLANNERS)
    write_table(cls.reset_index(), "D3_trackability_classes")
    write_table(j, "D3_trackability_pairs")
    # failure reasons of executions
    fr = e.groupby(["plant", "outcome"]).size().rename("count").reset_index()
    write_table(fr, "D2_execution_outcomes")
    # dynamic deviation stats
    dyn = e[e.plant == "dynamic"]
    st = dyn.groupby("planner").agg(cte_max=("cte_max", "mean"), steer_rate_sat=("steer_rate_sat_ratio", "mean"),
                                    curvature_jump=("plan_max_curvature_jump", "mean")).reindex(PLANNERS)
    write_table(st.reset_index(), "D3_dynamic_deviation_by_planner")

    # ---- example paths (traces)
    tr = traces("D1")
    if tr:
        for scn in ("S02_parallel_tight", "S03_perpendicular_reverse"):
            sc = load_scenario(short(scn))
            fig, axs = plt.subplots(2, 2, figsize=(13, 6.5 if scn.startswith("S02") else 9))
            for ax, pl in zip(axs.ravel(), PLANNERS):
                draw_world(ax, sc)
                t = next((t for t in tr if t["scenario"] == scn and t["planner"] == pl and t["seed"] == 0
                          and t["controller"] == "lqr" and t["plant"] == "kinematic"), None)
                if t is None:
                    ax.set_title(f"{PL_LABEL[pl]}: plan bulunamadı", fontsize=9)
                    continue
                from ..geometry.path import Path as GPath
                p = GPath.from_dict(t["plan"])
                draw_path(ax, p)
                ghost_footprints(ax, sc.vehicle, p.poses, every=30, color="#888888")
                ax.set_title(f"{PL_LABEL[pl]}: {p.length:.1f} m, {p.n_cusps} geçiş", fontsize=9)
                ax.grid(False)
            fig.suptitle(f"{scn}: planlanan yollar (mavi: ileri, kırmızı: geri, daire: ileri-geri geçiş)")
            save(fig, f"F05_paths_{short(scn)}.png")


def overall_success(d: pd.DataFrame, plans: pd.DataFrame):
    """End-to-end success with one denominator for every method.

    Denominator: every attempt (scenario x seed) on the solvable scenarios, so a
    plan that was not found counts as a failure of every controller. The
    impossible scenarios (S06, S06b) are scored separately: there the correct
    answer is to report that no plan exists.
    """
    impossible = plans.scenario.str.startswith("S06")
    solv, imp = plans[~impossible], plans[impossible]
    n = solv.groupby("planner").size()
    e = d[(d.controller.fillna("") != "") & (d.plan_success == 1) & ~d.scenario.str.startswith("S06")]
    rows = []
    for plant in ["kinematic", "dynamic"]:
        for pl in PLANNERS:
            for ct in CONTROLLERS:
                k = int(e[(e.plant == plant) & (e.planner == pl) & (e.controller == ct)].success.fillna(0).sum())
                rows.append(dict(plant=plant, planner=pl, controller=ct, n_problems=int(n[pl]),
                                 n_success=k, success_rate=k / n[pl]))
    long = pd.DataFrame(rows)
    write_table(long, "D1_overall_success")
    piv = {p: long[long.plant == p].pivot(index="planner", columns="controller", values="success_rate")
           .reindex(index=PLANNERS, columns=CONTROLLERS) for p in ("kinematic", "dynamic")}
    t = pd.DataFrame({
        "planner": PLANNERS,
        "n_problems": [int(n[p]) for p in PLANNERS],
        "plan_found_rate": [solv[solv.planner == p].plan_success.mean() for p in PLANNERS],
        "correct_reject_rate": [1 - imp[imp.planner == p].plan_success.mean() for p in PLANNERS],
        "success_kinematic": [piv["kinematic"].loc[p].mean() for p in PLANNERS],
        "success_dynamic": [piv["dynamic"].loc[p].mean() for p in PLANNERS],
        "best_dynamic_rate": [piv["dynamic"].loc[p].max() for p in PLANNERS],
        "best_dynamic_controller": [piv["dynamic"].loc[p].idxmax() for p in PLANNERS],
    })
    write_table(t, "D1_overall_planner")

    fig, axs = plt.subplots(1, 2, figsize=(12, 4))
    for ax, plant, title in zip(axs, ["kinematic", "dynamic"], ["İdeal kinematik yürütme", "Dinamik tesis ile yürütme"]):
        M = piv[plant].copy()
        M.index = [f"{PL_LABEL[i]} (n={int(n[i])})" for i in M.index]
        M.columns = [CT_LABEL[c] for c in M.columns]
        heat(ax, M, title=f"{title}: uçtan uca başarı")
    axs[1].set_yticklabels([])
    fig.suptitle("Uçtan uca başarı: çözülebilir 10 senaryodaki tüm denemeler (plan bulunamayan deneme başarısız sayılır)")
    save(fig, "F15_overall_success.png")


# ---------------------------------------------------------------- D3
def d3(d: pd.DataFrame):
    # (a) holonomic shortcut / (b) forward only
    hol = d[d.part == "holonomic"]
    fwd = d[d.part == "forward_only"].drop_duplicates(["scenario"])
    t = pd.concat([
        hol[["scenario", "planner", "controller", "plant", "plan_geometric_collision",
             "plan_nonholonomic_violation", "outcome", "pos_err"]],
        fwd[["scenario", "planner", "plan_success", "plan_reason", "plan_time_s", "outcome"]]])
    write_table(t, "D3_holonomic_forward_only")
    act = d[d.part == "actuator"]
    dyn = act[act.plant == "dynamic"].copy()
    fig, axs = plt.subplots(2, 2, figsize=(13, 7.5), sharey=True)
    for row, (tag, col, lab) in enumerate([("rate", "param_max_steer_rate", "direksiyon hızı sınırı (rad/s)"),
                                           ("delay", "param_steer_delay", "direksiyon gecikmesi (s)")]):
        for c_i, pl in enumerate(["hybrid_astar", "trajopt"]):
            ax = axs[row, c_i]
            sub = dyn[(dyn.tag == tag) & (dyn.planner == pl)]
            for ct in CONTROLLERS:
                s2 = sub[sub.controller == ct].groupby(col).success.mean()
                ax.plot(s2.index, s2.values, marker=MARKERS[ct], color=CT_COLOR[ct], label=CT_LABEL[ct])
            ax.set_xlabel(lab)
            ax.set_ylim(-0.05, 1.05)
            ax.set_title(f"{PL_LABEL[pl]} planları (S01, S02, S11)", fontsize=10)
    axs[0, 0].set_ylabel("başarı oranı"); axs[1, 0].set_ylabel("başarı oranı")
    axs[0, 0].legend(fontsize=8)
    fig.suptitle("Aynı geometrik plan, değişen aktüatör sınırları: izlenebilirlik eşiği")
    fig.tight_layout()
    save(fig, "F06_actuator_sweeps.png")
    summ = dyn.groupby(["tag", "planner", "controller",
                        dyn.param_max_steer_rate.fillna(dyn.param_steer_delay)]).success.mean() \
        .rename("success_rate").reset_index().rename(columns={"param_max_steer_rate": "value"})
    write_table(summ, "D3_actuator_sweeps")
    # trace figure S11 / holonomic
    tr = traces("D3")
    s11 = [t for t in tr if t["scenario"].startswith("S11") and t.get("tag") in ("ideal", "rate")]
    if s11:
        sc = load_scenario("S11")
        fig, axs = plt.subplots(2, 2, figsize=(14, 7.5))
        for col, pl in enumerate(["hybrid_astar", "trajopt"]):
            ax = axs[0, col]
            draw_world(ax, sc)
            ki = next((t for t in s11 if t["planner"] == pl and t["controller"] == "lqr" and t["plant"] == "kinematic"), None)
            dy_ = [t for t in s11 if t["planner"] == pl and t["controller"] == "lqr" and t["plant"] == "dynamic"]
            if ki is None:
                continue
            from ..geometry.path import Path as GPath
            draw_path(ax, GPath.from_dict(ki["plan"]), lw=1.5, alpha=0.6, cusps=False)
            ax.plot(ki["exec"]["x"], ki["exec"]["y"], color="#191919", lw=1.2, label="ideal kinematik")
            if dy_:
                t2 = dy_[len(dy_) // 2]
                ax.plot(t2["exec"]["x"], t2["exec"]["y"], color="#6a4ce2", lw=1.2, ls="--", label="dinamik tesis")
                axs[1, col].plot(t2["exec"]["t"], np.rad2deg(t2["exec"]["delta_cmd"]), color="#999999", lw=1, label="komut")
                axs[1, col].plot(t2["exec"]["t"], np.rad2deg(t2["exec"]["delta"]), color="#6a4ce2", lw=1.2, label="gerçek δ (dinamik)")
            axs[1, col].plot(ki["exec"]["t"], np.rad2deg(ki["exec"]["delta"]), color="#191919", lw=1, label="δ (kinematik)")
            lim = np.rad2deg(sc.vehicle.max_steer)
            axs[1, col].axhline(lim, color="#ec4647", ls="--", lw=0.8); axs[1, col].axhline(-lim, color="#ec4647", ls="--", lw=0.8)
            axs[1, col].set_xlabel("t (s)"); axs[1, col].set_ylabel("δ (°)")
            ax.legend(fontsize=8, loc="upper left"); ax.grid(False)
            ax.set_title(f"S11 – {PL_LABEL[pl]} planı + LQR", fontsize=10)
        axs[1, 0].legend(fontsize=8)
        fig.suptitle("Planlanan yol (renkli), ideal kinematik iz (siyah) ve dinamik tesis izi (mor kesikli)")
        save(fig, "F07_S11_traces.png")
    hl = [t for t in tr if t["planner"] == "holonomic_shortcut" and t["controller"] == "lqr"]
    if hl:
        t = hl[0]
        sc = load_scenario(short(t["scenario"]))
        fig, ax = plt.subplots(figsize=(10, 3.6))
        draw_world(ax, sc)
        from ..geometry.path import Path as GPath
        p = GPath.from_dict(t["plan"])
        ax.plot(p.x, p.y, color="#f47230", lw=2, label="holonomik kestirme (yana kayma)")
        ghost_footprints(ax, sc.vehicle, p.poses, every=25, color="#f47230")
        ax.plot(t["exec"]["x"], t["exec"]["y"], color="#191919", lw=1.4, label="kinematik araç + LQR")
        ax.legend(fontsize=8, loc="upper right"); ax.grid(False)
        ax.set_title("Çarpışmasız ama nonholonomic kısıtı ihlal eden geometrik yol izlenemez", fontsize=10)
        save(fig, "F08_holonomic_shortcut.png")


# ---------------------------------------------------------------- D4
def d4(d: pd.DataFrame):
    plans = d.drop_duplicates(["sweep", "value", "planner", "seed"])
    fig, axs = plt.subplots(2, 3, figsize=(16, 7.5))
    for row, (sw, lab) in enumerate([("parallel_gap", "paralel boşluk uzunluğu (m)"),
                                     ("perpendicular_aisle", "dik park koridor genişliği (m)")]):
        p = plans[plans.sweep == sw]
        for pl in PLANNERS:
            sub = p[p.planner == pl]
            s = sub.groupby("value").plan_success.mean()
            axs[row, 0].plot(s.index, s.values, marker=MARKERS[pl], color=PL_COLOR[pl], label=PL_LABEL[pl])
            ok = sub[sub.plan_success == 1].groupby("value")
            axs[row, 1].plot(ok.n_cusps.mean().index, ok.n_cusps.mean().values, marker=MARKERS[pl], color=PL_COLOR[pl])
            axs[row, 2].plot(ok.plan_time_total_s.median().index, ok.plan_time_total_s.median().values,
                             marker=MARKERS[pl], color=PL_COLOR[pl])
        axs[row, 0].set_ylabel("planlama başarısı"); axs[row, 1].set_ylabel("ort. ileri-geri geçiş")
        axs[row, 2].set_ylabel("medyan planlama süresi (s)"); axs[row, 2].set_yscale("log")
        for ax in axs[row]:
            ax.set_xlabel(lab)
    if row == 1:
        vlen = load_scenario("S01").vehicle.length
        axs[0, 0].axvline(vlen, color="#888888", ls=":", lw=1)
        axs[0, 0].text(vlen + 0.05, 0.5, "araç boyu", fontsize=8, color="#666666")
    axs[0, 0].legend(fontsize=8)
    fig.suptitle("Ortam geometrisi değiştikçe manevra ve çözülebilirlik")
    save(fig, "F09_geometry_sweeps.png")
    t = plans.groupby(["sweep", "value", "planner"]).agg(plan_success=("plan_success", "mean"),
                                                         n_cusps=("n_cusps", "mean"),
                                                         path_length=("path_length", "mean"),
                                                         plan_time_s=("plan_time_total_s", "median")).reset_index()
    write_table(t, "D4_geometry_sweeps")
    e = with_plan_failures(d)
    te = e.groupby(["sweep", "value", "planner", "plant"]).success.mean().rename("exec_success").reset_index()
    write_table(te, "D4_geometry_exec")


# ---------------------------------------------------------------- D5
def d5(d: pd.DataFrame):
    e = d[(d.controller.fillna("") != "") & (d.tag != "S10")]
    specs = [("mu", "param_mu", "sürtünme μ (hız 2×)"), ("noise", "noise_pos_std", "konum gürültüsü σ (m)"),
             ("delay", "param_steer_delay", "direksiyon gecikmesi (s)"), ("wheelbase", "param_wheelbase_error", "dingil mesafesi bağıl hatası")]
    fig, axs = plt.subplots(2, 4, figsize=(17, 7), sharey="row")
    rows = []
    for c_i, (tag, col, lab) in enumerate(specs):
        sub = e[(e.tag == tag) & (e.planner == "trajopt")]
        for ct in CONTROLLERS:
            g = sub[sub.controller == ct].groupby(col)
            axs[0, c_i].plot(g.success.mean().index, g.success.mean().values, marker=MARKERS[ct], color=CT_COLOR[ct], label=CT_LABEL[ct])
            axs[1, c_i].plot(g.cte_max.mean().index, g.cte_max.mean().values, marker=MARKERS[ct], color=CT_COLOR[ct])
        axs[1, c_i].set_xlabel(lab)
        for pl in ["hybrid_astar", "trajopt"]:
            for ct in CONTROLLERS:
                g = e[(e.tag == tag) & (e.planner == pl) & (e.controller == ct)].groupby(col)
                for v, gg in g:
                    rows.append(dict(factor=tag, value=v, planner=pl, controller=ct, n=len(gg),
                                     success_rate=gg.success.mean(), cte_max=gg.cte_max.mean(),
                                     pos_err=gg.pos_err.mean(), yaw_err_deg=gg.yaw_err_deg.mean(),
                                     min_clearance=gg.min_clearance.mean(), max_rear_slip=gg.max_rear_slip.mean()))
    axs[0, 0].set_ylabel("başarı oranı (TrajOpt planları)"); axs[1, 0].set_ylabel("ort. maks. çapraz iz hatası (m)")
    axs[0, 0].legend(fontsize=8)
    fig.suptitle("Belirsizlik ve model hatası altında izleme (S01, S03, S04; gürültüde 5 tohum)")
    save(fig, "F10_uncertainty.png")
    write_table(pd.DataFrame(rows), "D5_uncertainty")
    s10 = d[d.tag == "S10"]
    write_table(s10.groupby(["planner", "controller", "plant"]).agg(
        success=("success", "mean"), pos_err=("pos_err", "mean"), yaw_err_deg=("yaw_err_deg", "mean"),
        cte_max=("cte_max", "mean"), max_rear_slip=("max_rear_slip", "mean"), outcome=("outcome", "first")).reset_index(),
        "D5_S10_combined")


# ---------------------------------------------------------------- D6
def d6(d: pd.DataFrame):
    g = d.groupby(["scenario", "planner", "direction"]).agg(success=("plan_success", "mean"),
                                                            plan_time_s=("plan_time_s", "median"),
                                                            nodes=("nodes_expanded", "median")).reset_index()
    write_table(g, "D6_search_direction")
    fig, axs = plt.subplots(1, 3, figsize=(16, 4.2), sharey=True)
    for ax, pl in zip(axs, ["hybrid_astar", "state_lattice", "rrt_star"]):
        M = g[g.planner == pl].pivot_table(index=g.scenario.map(short), columns="direction", values="success")
        M = M.reindex(columns=["forward", "reverse", "auto"])
        M.columns = ["ileri (başlangıç→hedef)", "ters (hedef→başlangıç)", "otomatik"]
        heat(ax, M, title=PL_LABEL[pl])
    fig.suptitle("Arama yönünün çözülebilirliğe etkisi (30 s bütçe)")
    save(fig, "F11_search_direction.png")


# ---------------------------------------------------------------- D7
def d7(d: pd.DataFrame):
    e = d[(d.controller.fillna("") != "")].copy()
    e["plant_tr"] = e.plant.map({"dynamic": "dinamik", "kinematic": "kinematik"})
    # main comparison: oracle vs lidar (12 m), replanning on
    main = e[e.tag.isin(["oracle", "lidar"])]
    t = main.groupby(["planner", "tag", "plant_tr", "controller"]).agg(
        success=("success", "mean"), replans=("replans", "mean"), replan_time_s=("replan_time_s", "mean"),
        n=("success", "size")).reset_index().rename(columns={"tag": "perception", "plant_tr": "mode"})
    write_table(t, "D7_replanning")
    oc = e.assign(mode=np.where(e.tag == "no_replan", "yeniden planlama kapalı",
                                e.tag + " / " + e.plant_tr)).groupby(["mode", "outcome"]).size() \
        .rename("count").reset_index()
    write_table(oc, "D7_outcomes")
    # lidar range sweep (LQR)
    rs = e[e.tag.str.startswith("lidar") & (e.controller == "lqr")].copy()   # same controller for every range
    rs["range"] = rs.lidar_range
    sweep = rs.groupby(["range", "plant_tr"]).agg(
        success=("success", "mean"), detected=("detection_distance_m", lambda x: float(np.mean(~x.isna()))),
        detection_delay_s=("detection_delay_s", "mean"), detection_distance_m=("detection_distance_m", "mean"),
        n=("success", "size")).reset_index()
    sweep = sweep[sweep.n > 0]
    write_table(sweep, "D7_lidar_range")
    fig, axs = plt.subplots(1, 2, figsize=(12, 4))
    for k, (pm, col) in enumerate([("kinematik", SLOTS[0]), ("dinamik", SLOTS[1])]):
        x = sweep[sweep.plant_tr == pm].sort_values("range")
        axs[0].plot(x["range"], x.detected, marker="o", color=col, label=pm)
        axs[1].plot(x["range"], x.success, marker="s", color=col, label=pm)
    axs[0].set_xlabel("lidar menzili (m)"); axs[0].set_ylabel("engelin algılandığı koşu oranı")
    axs[1].set_xlabel("lidar menzili (m)"); axs[1].set_ylabel("park başarısı (LQR)")
    axs[0].legend(fontsize=8); axs[1].legend(fontsize=8)
    fig.suptitle("S07: beklenmedik engelin lidar ile algılanması — menzil ↔ algılama ↔ güvenli kurtarma")
    fig.tight_layout()
    save(fig, "F14_lidar_range.png")
    tr = traces("D7")
    t0 = next((t for t in tr if t["planner"] == "hybrid_astar" and t["controller"] == "lqr" and t["plant"] == "kinematic"
               and t.get("tag", "") == "lidar"), None)
    if t0:
        sc = load_scenario("S07")
        fig, ax = plt.subplots(figsize=(8, 5.5))
        draw_world(ax, sc)
        from ..geometry.path import Path as GPath
        draw_path(ax, GPath.from_dict(t0["plan"]), lw=1.2, alpha=0.4, cusps=False)
        ax.plot(t0["exec"]["x"], t0["exec"]["y"], color="#191919", lw=1.4, label="gerçekleşen iz (yeniden planlama sonrası)")
        ax.set_title("S07: lidar ile algılanan engel → plan geçersiz → dur → yeniden planla", fontsize=10)
        ax.legend(fontsize=8); ax.grid(False)
        save(fig, "F12_replanning.png")


# ---------------------------------------------------------------- D9 / D10
def d9(d: pd.DataFrame):
    plans = d.drop_duplicates(["scenario", "planner", "margin_sweep"])
    e = with_plan_failures(d)
    fig, axs = plt.subplots(1, 2, figsize=(13, 4.2))
    for pl in ["hybrid_astar", "trajopt"]:
        s = plans[plans.planner == pl].groupby("margin_sweep").plan_success.mean()
        axs[0].plot(s.index, s.values, marker=MARKERS[pl], color=PL_COLOR[pl], label=PL_LABEL[pl])
        for ct in CONTROLLERS:
            s2 = e[(e.planner == pl) & (e.controller == ct)].groupby("margin_sweep").success.mean()
            axs[1].plot(s2.index, s2.values, marker=MARKERS[ct], color=CT_COLOR[ct],
                        ls="-" if pl == "trajopt" else ":", label=f"{PL_LABEL[pl]} + {CT_LABEL[ct]}")
    axs[0].set_xlabel("planlama güvenlik payı (m)"); axs[0].set_ylabel("planlama başarısı"); axs[0].legend(fontsize=8)
    axs[1].set_xlabel("planlama güvenlik payı (m)"); axs[1].set_ylabel("dinamik yürütme başarısı (plan başarısız → 0)")
    axs[1].legend(fontsize=7, ncol=2)
    fig.suptitle("Güvenlik payı: planlanabilirlik ile izleme toleransı arasındaki ödünleşim (S01, S03, S04, S05)")
    save(fig, "F13_margin_sweep.png")
    write_table(e.groupby(["margin_sweep", "planner", "controller"]).agg(
        exec_success=("success", "mean"), min_clearance=("min_clearance", "mean")).reset_index(), "D9_margin_exec")
    write_table(plans.groupby(["margin_sweep", "planner"]).plan_success.mean().reset_index(), "D9_margin_plan")


def d10(d: pd.DataFrame):
    plans = d.drop_duplicates(["planner", "seed"])
    e = with_plan_failures(d)
    t = plans.groupby("planner").agg(plan_success=("plan_success", "mean"), n=("plan_success", "size"),
                                     plan_time_s=("plan_time_total_s", "median"),
                                     n_cusps=("n_cusps", "mean")).reindex(PLANNERS).reset_index()
    ex = e.groupby(["planner", "controller", "plant"]).success.mean().rename("exec_success").reset_index()
    write_table(t, "D10_random_starts_plan")
    write_table(ex, "D10_random_starts_exec")


# ---------------------------------------------------------------- D11
SENSOR_TAGS = ["clean", "pose_noise", "pose_delay_loss", "lidar", "all"]
SENSOR_LABEL = {"clean": "bozulmasız", "pose_noise": "konum gürültüsü", "pose_delay_loss": "gecikme + ölçüm kaybı",
                "lidar": "lidar ışın kaybı", "all": "hepsi (S15)"}


def d11(d: pd.DataFrame):
    """Pedestrian (S13), slope (S14) and sensor degradation (S15). Rates are over
    the runs whose plan was found; plan success is reported separately."""
    e = d[d.controller.fillna("") != ""].copy()
    keys = ["part", "planner", "seed"] + [k for k in ("ped_time",) if k in d]
    plans = d.drop_duplicates(keys + (["param_slope_deg"] if "param_slope_deg" in d else []))
    write_table(plans.groupby(["part", "planner"]).plan_success.mean().reset_index(), "D11_plans")
    e["collision"] = (e.outcome == "COLLISION_DURING_EXECUTION").astype(int)
    fig, axs = plt.subplots(1, 3, figsize=(17, 4.6))
    # (a) pedestrian: yielding vs not yielding (LQR, every planner and moment)
    ped = e[e.part == "pedestrian"]
    t = ped.groupby(["tag", "plant", "controller"]).agg(
        n=("success", "size"), success=("success", "mean"), collision=("collision", "mean"),
        hit_pedestrian=("hit_pedestrian", "mean"),
        yield_stops=("yield_stops", "mean"), yield_wait_s=("yield_wait_s", "mean"),
        duration_s=("exec_duration_s", "mean")).reset_index()
    write_table(t, "D11_pedestrian")
    lq = t[t.controller == "lqr"].set_index(["tag", "plant"])
    xs, labels = np.arange(4), []
    for k, (tag, pk) in enumerate([("yield", "kinematic"), ("yield", "dynamic"), ("no_yield", "kinematic"),
                                   ("no_yield", "dynamic")]):
        r = lq.loc[(tag, pk)] if (tag, pk) in lq.index else None
        labels.append(("yol verir" if tag == "yield" else "yol vermez") + "\n" + ("kinematik" if pk == "kinematic" else "dinamik"))
        if r is not None:
            axs[0].bar(k - 0.2, r.success, 0.4, color=SLOTS[2], label="başarı" if k == 0 else None)
            axs[0].bar(k + 0.2, r.hit_pedestrian, 0.4, color=SLOTS[7], label="yayaya çarpma" if k == 0 else None)
    axs[0].set_xticks(xs, labels); axs[0].set_ylim(0, 1.05); axs[0].set_ylabel("oran (LQR, planı bulunan koşular)")
    axs[0].legend(fontsize=8); axs[0].set_title("S13: yaya — dur, bekle, devam et", fontsize=10)
    # (b) slope with / without gravity compensation (TrajOpt plans, dynamic plant)
    sl = e[e.part == "slope"].copy()
    t = sl.groupby(["planner", "param_slope_deg", "tag", "controller"]).agg(
        n=("success", "size"),
        success=("success", "mean"), outcome=("outcome", "first"), cte_max=("cte_max", "mean"),
        pos_err=("pos_err", "mean"), duration_s=("exec_duration_s", "mean")).reset_index()
    write_table(t, "D11_slope")
    for tag, col, mk, lab in [("comp", SLOTS[0], "o", "eğim ileri beslemeli hız döngüsü"),
                              ("no_comp", SLOTS[1], "s", "yalnız P hız döngüsü")]:
        g = sl[(sl.planner == "trajopt") & (sl.tag == tag)].groupby("param_slope_deg").success.mean()
        axs[1].plot(g.index, g.values, marker=mk, color=col, label=lab)
    axs[1].set_xlabel("zemin eğimi (°)"); axs[1].set_ylabel("başarı (TrajOpt, 4 denetleyici, dinamik)")
    axs[1].set_ylim(-0.05, 1.05); axs[1].legend(fontsize=8); axs[1].set_title("S14: eğimli zemin", fontsize=10)
    # (c) sensor degradation
    se = e[e.part == "sensor"]
    t = se.groupby(["tag", "plant", "planner"]).agg(
        n=("success", "size"), success=("success", "mean"), collision=("collision", "mean"),
        cte_mean=("cte_mean", "mean"), detected=("detection_distance_m", lambda x: float(np.mean(~x.isna()))),
        detection_distance_m=("detection_distance_m", "mean")).reset_index()
    write_table(t, "D11_sensor")
    for k, (pk, col) in enumerate([("kinematic", SLOTS[0]), ("dynamic", SLOTS[1])]):
        g = se[se.plant == pk].groupby("tag").success.mean().reindex(SENSOR_TAGS)
        axs[2].bar(np.arange(5) + (k - 0.5) * 0.4, g.values, 0.4, color=col,
                   label="ideal kinematik" if pk == "kinematic" else "dinamik tesis")
    axs[2].set_xticks(np.arange(5), [SENSOR_LABEL[x] for x in SENSOR_TAGS], rotation=20, ha="right")
    axs[2].set_ylim(0, 1.05); axs[2].set_ylabel("başarı (LQR+MPC, planı bulunan koşular)")
    axs[2].legend(fontsize=8); axs[2].set_title("S15: algılayıcı bozulması (beklenmedik engelli düzen)", fontsize=10)
    fig.tight_layout()
    save(fig, "F16_dynamic_conditions.png")


def build_all():
    FIG.mkdir(parents=True, exist_ok=True)
    fig_scenarios()
    fig_cspace()
    for exp, fn in [("D1", d1), ("D3", d3), ("D4", d4), ("D5", d5), ("D6", d6), ("D7", d7), ("D9", d9), ("D10", d10), ("D11", d11)]:
        df = load(exp)
        if df is None:
            print(f"[figures] {exp}: no results, skipped")
            continue
        fn(df)
        print(f"[figures] {exp}: ok")
