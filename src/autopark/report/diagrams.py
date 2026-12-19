"""System diagrams for docs/diagrams (architecture and run workflow).

    python -m autopark.report.diagrams
"""
from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch  # noqa: E402

OUT = Path(__file__).resolve().parents[3] / "docs" / "diagrams"
BLUE, GREEN, VIOLET, GREY, ORANGE = "#dbe9fb", "#d8f3e7", "#e6e1fb", "#efefef", "#fde3d3"


def box(ax, x, y, w, h, title, body="", fc=GREY):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.08",
                                fc=fc, ec="#555555", lw=1.0))
    ax.text(x + w / 2, y + h - 0.18, title, ha="center", va="top", fontsize=9.5, weight="bold", color="#191919")
    if body:
        ax.text(x + w / 2, y + h - 0.48, body, ha="center", va="top", fontsize=7.6, color="#333333", linespacing=1.3)


def arrow(ax, p, q, text="", style="-|>", color="#444444", rad=0.0, fs=7.5, off=(0, 0.08)):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle=style, mutation_scale=11, color=color, lw=1.1,
                                 connectionstyle=f"arc3,rad={rad}"))
    if text:
        ax.text((p[0] + q[0]) / 2 + off[0], (p[1] + q[1]) / 2 + off[1], text, ha="center", fontsize=fs, color="#333333")


def architecture():
    fig, ax = plt.subplots(figsize=(13, 7.2))
    ax.set_xlim(0, 13); ax.set_ylim(0, 7.2); ax.axis("off")
    box(ax, 0.2, 5.3, 2.6, 1.6, "Senaryo (YAML)", "park düzeni, hedef poz,\naraç, tesis, eğim, gürültü,\nolaylar (engel, yaya)", BLUE)
    box(ax, 3.3, 5.3, 3.0, 1.6, "Dünya / Bilinen harita", "dışbükey engeller\nSAT çarpışma + shapely\nmesafe alanı (EDT)", BLUE)
    box(ax, 6.8, 5.3, 3.0, 1.6, "Planlayıcı", "Hybrid A* · State Lattice\nRRT* · TrajOpt\n(yalnızca kinematik model)", GREEN)
    box(ax, 10.2, 5.3, 2.6, 1.6, "Yol", "(x, y, θ, κ, vites)\nyoğun örnekli\nileri/geri parçalar", GREEN)
    box(ax, 10.2, 2.9, 2.6, 1.7, "Denetleyici", "Pure Pursuit · Stanley\nLQR · MPC\nhız profili, geçiş yön.", VIOLET)
    box(ax, 6.8, 2.9, 3.0, 1.7, "Fiziksel tesis", "harmanlanmış kinematik/\ndinamik bisiklet, lastik,\ndireksiyon hız/gecikme, eğim", ORANGE)
    box(ax, 3.3, 2.9, 3.0, 1.7, "Algılama", "poz ölçümü (gürültü,\ngecikme, kayıp), 2B lidar\n(180 ışın), engel haritası", ORANGE)
    box(ax, 0.2, 2.9, 2.6, 1.7, "İzleyici (monitor)", "çarpışma, e_y ıraksama,\nplan geçerliliği, yayaya\nyol verme, zaman aşımı", VIOLET)
    box(ax, 3.3, 0.3, 6.5, 1.6, "Kayıt ve analiz", "koşu günlüğü → metrikler → results/*.csv → şekiller (assets/figures)\n→ teorik rapor (md → docx/pdf) ve README sonuç tablosu", GREY)
    def poly(pts, color="#444444", text="", tpos=None, fs=7.5):
        xs, ys = zip(*pts)
        ax.plot(xs[:-1], ys[:-1], color=color, lw=1.1)
        arrow(ax, pts[-2], pts[-1], color=color)
        if text:
            ax.text(*tpos, text, ha="center", fontsize=fs, color=color if color != "#444444" else "#333333")
    arrow(ax, (2.8, 6.1), (3.3, 6.1))
    arrow(ax, (6.3, 6.1), (6.8, 6.1))
    ax.text(6.55, 6.6, "C_free\nsorguları", ha="center", fontsize=7.5, color="#333333")
    arrow(ax, (9.8, 6.1), (10.2, 6.1))
    arrow(ax, (11.5, 5.3), (11.5, 4.6))
    ax.text(11.9, 4.9, "referans", fontsize=7.5, color="#333333")
    for x0, x1, lab in ((10.2, 9.8, "(v_cmd, δ_cmd)"), (6.8, 6.3, "gerçek durum"), (3.3, 2.8, "yeni engel")):
        arrow(ax, (x0, 3.15), (x1, 3.15))
        ax.text((x0 + x1) / 2, 3.95, lab, ha="center", va="center", rotation=90, fontsize=7, color="#333333")
    # measured pose: below the boxes, to the controller
    poly([(4.8, 2.9), (4.8, 2.5), (11.5, 2.5), (11.5, 2.9)], text="ölçülen poz (gürültülü)", tpos=(9.9, 2.58))
    # map update and replanning: from the monitor up through the gap between the rows
    poly([(1.0, 4.6), (1.0, 4.95), (4.8, 4.95), (4.8, 5.3)], text="haritayı güncelle", tpos=(2.9, 5.03))
    poly([(2.2, 4.6), (2.2, 4.8), (8.3, 4.8), (8.3, 5.3)], color="#c0392b",
         text="plan geçersiz → dur → yeniden planla", tpos=(7.0, 4.86))
    poly([(1.5, 2.9), (1.5, 1.1), (3.3, 1.1)], text="koşu günlüğü", tpos=(2.3, 1.18))
    ax.set_title("Sistem mimarisi: planlayıcı yalnızca kinematik modeli, yürütme ayrı fiziksel tesisi kullanır", fontsize=11)
    OUT.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT / "mimari.png", dpi=150, bbox_inches="tight")
    plt.close(fig)


def workflow():
    steps = [
        ("1. Senaryo yükle", "YAML → engeller, başlangıç/hedef, araç"),
        ("2. Ön denetim", "başlangıç/hedef çarpışmalı mı? → GOAL_IN_COLLISION"),
        ("3. Planla", "arama (ters + ileri) / örnekleme / OCP; zaman bütçesi"),
        ("4. Yolu doğrula", "kesin çarpışma, |κ| ≤ κmax, açıklık"),
        ("5. Parçala", "sabit vitesli parçalar + hız profili"),
        ("6. Kapalı çevrim (20 Hz)", "ölç → izdüşür → direksiyon → tesis (RK4)"),
        ("7. Geçiş noktası", "dur → tekerleği hizala → vites değiştir"),
        ("8. İzleyici", "algılanan engel → plan geçersiz → dur → yeniden planla"),
        ("9. Bitiş", "konum ≤ 0.25 m, yönelim ≤ 5°, çarpışma yok → BAŞARILI"),
        ("10. Kaydet", "metrikler + neden → results/ → şekil → rapor"),
    ]
    fig, ax = plt.subplots(figsize=(9.2, 11))
    ax.set_xlim(0, 9.2); ax.set_ylim(0, 11.2); ax.axis("off")
    for k, (t, b) in enumerate(steps):
        y = 10.2 - k * 1.05
        fc = GREEN if k in (2, 3) else VIOLET if k in (5, 6, 7) else BLUE
        box(ax, 1.0, y, 6.5, 0.82, t, b, fc)
        if k < len(steps) - 1:
            arrow(ax, (4.25, y), (4.25, y - 0.23))
    y8, y3 = 10.2 - 7 * 1.05 + 0.41, 10.2 - 2 * 1.05 + 0.41
    ax.plot([7.5, 8.2, 8.2], [y8, y8, y3], color="#c0392b", lw=1.1)
    arrow(ax, (8.2, y3), (7.5, y3), color="#c0392b")
    ax.text(8.55, (y8 + y3) / 2, "yeniden\nplanla", color="#c0392b", fontsize=8, ha="center", rotation=90, va="center")
    ax.set_title("Temel çalışma akışı (tek bir koşu)", fontsize=11)
    fig.savefig(OUT / "calisma_akisi.png", dpi=150, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    architecture()
    workflow()
    print("diagrams written to", OUT)
