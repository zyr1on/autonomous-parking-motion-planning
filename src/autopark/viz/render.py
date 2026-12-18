"""Offline rendering of an executed case to GIF / MP4 (assets/media)."""
from __future__ import annotations

from pathlib import Path as FsPath

import imageio.v2 as imageio
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from ..controllers.trackers import TRACKER_LABELS  # noqa: E402
from ..planners import PLANNER_LABELS  # noqa: E402
from .drawing import EVENT_COLOR, EXEC_COLOR, TR_OUTCOME, car_patches, draw_path, draw_world  # noqa: E402

ROOT = FsPath(__file__).resolve().parents[3]
MEDIA = ROOT / "assets" / "media"


def render_case(case, out: str | FsPath, fps: int = 10, stride_s: float = 0.2, dpi: int = 80) -> FsPath:
    sc, ex = case.scenario, case.execution
    L = ex.log
    out = FsPath(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    idx = np.arange(0, len(L["t"]), max(int(round(stride_s / (L["t"][1] - L["t"][0]))), 1))
    if idx[-1] != len(L["t"]) - 1:
        idx = np.append(idx, len(L["t"]) - 1)
    frames = []
    fig = plt.figure(figsize=(9, 5.6), dpi=dpi)
    ax = fig.add_axes([0.04, 0.22, 0.92, 0.68])
    axd = fig.add_axes([0.08, 0.05, 0.86, 0.12])
    vmax = np.rad2deg(sc.vehicle.max_steer)
    added = [e for e in ex.events if e["type"] == "obstacle_added"]
    for i in idx:
        ax.clear(); axd.clear()
        draw_world(ax, sc)
        t = L["t"][i]
        for k, p in enumerate(ex.paths):
            replan_t = [e["t"] for e in ex.events if e["type"] == "replan"]
            if k > 0 and t < replan_t[k - 1]:
                continue
            draw_path(ax, p, lw=1.8 if k == len(ex.paths) - 1 else 1.0, alpha=0.9 if k else 0.5)
        for e in added:
            if t >= e["t"]:
                ax.fill(*np.asarray(e["polygon"]).T, color=EVENT_COLOR, zorder=5)
        ax.plot(L["x"][: i + 1], L["y"][: i + 1], color=EXEC_COLOR, lw=1.2, zorder=8)
        cur = [s_ for s_ in getattr(ex, "scans", []) if s_["t"] <= t]
        if cur and cur[-1]["points"]:
            pts = np.asarray(cur[-1]["points"])
            o = cur[-1]["origin"]
            for p_ in pts[::6]:
                ax.plot([o[0], p_[0]], [o[1], p_[1]], color="#6a4ce2", lw=0.3, alpha=0.35, zorder=7)
            ax.scatter(pts[:, 0], pts[:, 1], s=3, color="#6a4ce2", zorder=9)
        for e in ex.events:
            if e["type"] == "obstacle_detected" and t >= e["t"]:
                p_ = np.asarray(e["polygon"])
                ax.plot(*np.vstack([p_, p_[:1]]).T, color=EVENT_COLOR, ls="--", lw=1.2, zorder=9)
        failed = i == len(L["t"]) - 1 and not ex.success
        for a in car_patches(sc.vehicle, [L["x"][i], L["y"][i], L["yaw"][i]], L["delta"][i],
                             color="#d62728" if failed else "#2ca02c", margin=case.margin):
            ax.add_patch(a)
        gear = "İLERİ" if L["gear"][i] > 0 else "GERİ"
        ax.set_title(f"{sc.name} | {PLANNER_LABELS[case.planner]} + {TRACKER_LABELS[case.controller]} | "
                     f"{'dinamik tesis' if case.plant == 'dynamic' else 'ideal kinematik'}\n"
                     f"t={t:4.1f} s  vites={gear}  v={L['v'][i]:+.2f} m/s  δ={np.rad2deg(L['delta'][i]):+5.1f}°"
                     + (f"   → {TR_OUTCOME.get(ex.metrics['outcome'], ex.metrics['outcome'])}" if i == len(L['t']) - 1 else ""), fontsize=9)
        axd.plot(L["t"], np.rad2deg(L["delta"]), color="#bbbbbb", lw=0.8)
        axd.plot(L["t"][: i + 1], np.rad2deg(L["delta"][: i + 1]), color="k", lw=1)
        axd.axhline(vmax, color="r", ls="--", lw=0.7); axd.axhline(-vmax, color="r", ls="--", lw=0.7)
        axd.set_ylabel("δ (°)", fontsize=8); axd.tick_params(labelsize=7)
        fig.canvas.draw()
        frames.append(np.asarray(fig.canvas.buffer_rgba())[..., :3].copy())
    plt.close(fig)
    frames += [frames[-1]] * fps      # hold the final frame
    if out.suffix == ".gif":
        save_gif(frames, out, fps)
    else:
        imageio.mimsave(out, frames, fps=fps, codec="libx264", quality=7, macro_block_size=8)
    return out


def save_gif(frames, out: str | FsPath, fps: int = 10, colors: int = 96) -> FsPath:
    """Write RGB frames as a compact GIF: one palette shared by all frames
    (built from a mosaic of sampled frames so late colours such as the red
    failure car or the orange event obstacle are included), no dithering, and
    Pillow's inter-frame optimisation (only the changed region is stored)."""
    out = FsPath(out)
    imgs = [Image.fromarray(np.asarray(f)) for f in frames]
    sample = imgs[:: max(len(imgs) // 8, 1)] + [imgs[-1]]
    w, h = imgs[0].size
    mosaic = Image.new("RGB", (w, h * len(sample)))
    for k, im in enumerate(sample):
        mosaic.paste(im, (0, h * k))
    pal = mosaic.quantize(colors=colors, method=Image.Quantize.MEDIANCUT)
    q = [im.quantize(palette=pal, dither=Image.Dither.NONE) for im in imgs]
    q[0].save(out, save_all=True, append_images=q[1:], duration=int(1000 / fps), loop=0, optimize=True,
              disposal=1)
    return out
