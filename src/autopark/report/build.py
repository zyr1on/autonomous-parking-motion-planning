"""Build the Turkish theoretical report.

    python -m autopark.report build

1. theory.md (+ results.py generated sections) -> docs/report/teorik_rapor.md
   placeholders <<name>> are filled from code/data, citations [@key] become IEEE [n]
2. pandoc -> docs/report/teorik_rapor.docx (TeX math -> native Word equations, OMML)
3. pandoc -> Typst -> docs/report/teorik_rapor.pdf (second output)
4. checks: number of OMML equations, embedded images, verbatim project blocks
"""
from __future__ import annotations

import json
import re
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

import numpy as np
import pandas as pd
import yaml

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / "docs" / "report"
RES = ROOT / "results"
SUM = RES / "summary"
FIG = ROOT / "assets" / "figures"
HERE = Path(__file__).resolve().parent


# ---------------------------------------------------------------- helpers
def md_table(df: pd.DataFrame, floatfmt: dict | None = None) -> str:
    floatfmt = floatfmt or {}
    esc = lambda x: str(x).replace("|", "\\|")
    cols = list(df.columns)
    out = ["| " + " | ".join(esc(c) for c in cols) + " |", "|" + "|".join("---" for _ in cols) + "|"]
    for _, r in df.iterrows():
        cells = []
        for c in cols:
            v = r[c]
            if isinstance(v, (float, np.floating)):
                cells.append("–" if pd.isna(v) else (floatfmt.get(c, "{:.2f}").format(v)))
            else:
                cells.append(esc(v))
        out.append("| " + " | ".join(cells) + " |")
    return "\n".join(out)


def pct(x) -> str:
    return "–" if pd.isna(x) else f"%{100 * x:.0f}"


def read_sum(name: str) -> pd.DataFrame:
    return pd.read_csv(SUM / f"{name}.csv")


class Doc:
    def __init__(self):
        self.fig_n = 0
        self.tab_n = 0
        self.fig_ids: dict[str, int] = {}
        self.tab_ids: dict[str, int] = {}

    def figure(self, fname: str, caption: str) -> str:
        self.fig_n += 1
        self.fig_ids[fname.split(".")[0]] = self.fig_n
        return f"![Şekil {self.fig_n}. {caption}](../../assets/figures/{fname}){{width=100%}}\n"

    def table(self, key: str, caption: str, body: str) -> str:
        self.tab_n += 1
        self.tab_ids[key] = self.tab_n
        return f"**Tablo {self.tab_n}.** {caption}\n\n{body}\n"


def cite_numbers(text: str, bib_keys: set[str]) -> tuple[str, list[str]]:
    order: list[str] = []

    def repl(m):
        keys = [k.strip().lstrip("@") for k in m.group(1).split(";")]
        nums = []
        for k in keys:
            if k not in bib_keys:
                raise KeyError(f"citation key not in bibliography: {k}")
            if k not in order:
                order.append(k)
            nums.append(order.index(k) + 1)
        return "[" + ", ".join(str(n) for n in sorted(nums)) + "]"

    return re.sub(r"\[(@[^\]]+)\]", repl, text), order


def bibliography(order: list[str]) -> str:
    refs = (ROOT / "references" / "references.md").read_text(encoding="utf-8")
    lines = []
    for i, k in enumerate(order, 1):
        m = re.search(r"- \*\*\[" + re.escape(k) + r"\]\*\* (.+?)  \n", refs)
        lines.append(f"[{i}] {m.group(1) if m else k}")
    return "\n\n".join(lines)


# ---------------------------------------------------------------- placeholders from code
def code_values(doc: Doc) -> dict:
    from ..controllers import trackers as T
    from ..planners.hybrid_astar import HybridAStarConfig
    from ..planners.lattice_primitives import load_or_generate
    from ..planners.state_lattice import StateLatticeConfig
    from ..sensors.lidar import LidarConfig
    from ..sim.executor import ExecConfig
    from ..sim.scenario import load_scenario
    from ..vehicle.params import PROFILES
    from ..vehicle.plant import PlantConfig
    vrows = []
    for n, v in PROFILES.items():
        vrows.append({"Profil": n, "L (m)": v.wheelbase, "Boy × en (m)": f"{v.length} × {v.width}",
                      "δmax (°)": round(float(np.rad2deg(v.max_steer)), 1),
                      "ρmin (m)": round(v.min_turn_radius, 2), "δ̇max (rad/s)": v.max_steer_rate,
                      "m (kg)": v.mass, "Cα (N/rad)": v.cornering_front})
    pc = PlantConfig()
    prow = pd.DataFrame([
        {"Parametre": "Sürtünme katsayısı μ", "Değer": pc.mu},
        {"Parametre": "Direksiyon saf gecikmesi τd (s)", "Değer": pc.steer_delay},
        {"Parametre": "Direksiyon zaman sabiti τδ (s)", "Değer": pc.steer_tau},
        {"Parametre": "Direksiyon hız sınırı (rad/s)", "Değer": "araç profili (0.5)"},
        {"Parametre": "İvme zaman sabiti τa (s)", "Değer": pc.accel_tau},
        {"Parametre": "Hız döngüsü kazancı kv (1/s)", "Değer": pc.speed_gain},
        {"Parametre": "Maks. fren (m/s²)", "Değer": pc.max_brake},
        {"Parametre": "Harmanlama hızları vlo / vhi (m/s)", "Değer": f"{pc.v_blend_low} / {pc.v_blend_high}"},
        {"Parametre": "Entegrasyon adımı (s)", "Değer": pc.dt},
    ])
    best = json.loads((RES / "T0_tuning" / "best.json").read_text(encoding="utf-8"))
    trows = [{"Denetleyici": {"pure_pursuit": "Pure Pursuit", "stanley": "Stanley", "lqr": "LQR", "mpc": "MPC"}[k],
              "Seçilen parametreler": ", ".join(f"{p}={v:g}" for p, v in b["params"].items()),
              "Ayar başarısı": pct(b["success"]), "Ort. |e_y| (m)": f"{b['cte_mean']:.3f}"} for k, b in best.items()]
    rs = json.loads((ROOT / "docs" / "verification" / "reeds_shepp_vs_pythonrobotics.json").read_text())
    sc = load_scenario("S01")
    ha = HybridAStarConfig()
    v = PROFILES["sedan"]
    return {
        "tol_pos": sc.tolerance["pos"], "tol_yaw": sc.tolerance["yaw_deg"],
        "rs_maxdiff": f"{rs['max_abs_length_diff_m']:.1e}",
        "v_lo": pc.v_blend_low, "v_hi": pc.v_blend_high, "plant_dt": pc.dt,
        "ctrl_hz": int(round(1 / ExecConfig().ctrl_dt)),
        "lat_res": StateLatticeConfig().res,
        "lat_nprims": len(load_or_generate(StateLatticeConfig().res, v.max_curvature)),
        "lidar_n": LidarConfig().n_beams, "lidar_minpts": LidarConfig().min_points,
        "lidar_inflate": LidarConfig().inflate,
        "ha_nsteer": ha.n_steer, "ha_step": ha.step, "ha_short": ha.short_step, "ha_w": ha.heuristic_weight,
        "table:vehicles": doc.table("vehicles", "Araç profilleri (modelleme varsayımları).", md_table(pd.DataFrame(vrows))),
        "table:plant": doc.table("plant", "Yürütme tesisinin varsayılan parametreleri (`PlantConfig`).", md_table(prow)),
        "table:tuning": doc.table("tuning", "Eşit bütçeli ayar (T0) sonucu seçilen denetleyici parametreleri.",
                                  md_table(pd.DataFrame(trows))),
    }


def fill(text: str, values: dict, doc: Doc) -> str:
    def repl(m):
        key = m.group(1)
        if key.startswith("figure:"):
            fname, cap = key[len("figure:"):].split("|", 1)
            return doc.figure(fname, cap)
        if key.startswith("fig:"):
            return str(doc.fig_ids.get(key[4:], doc.fig_n + 1))
        if key.startswith("tab:"):
            return str(doc.tab_ids.get(key[4:], doc.tab_n + 1))
        if key not in values:
            raise KeyError(f"placeholder without value: {key}")
        return str(values[key])
    # figures/tables first, in document order, so references resolve
    return re.sub(r"<<([^<>]+?)>>", repl, text)


def two_pass_fill(text, values, doc):
    # table/figure definitions may appear after references: pre-register ids
    for m in re.finditer(r"<<(figure:[^|]+)\|", text):
        name = m.group(1)[len("figure:"):].split(".")[0]
        doc.fig_ids.setdefault(name, len(doc.fig_ids) + 1)
    out = fill(text, values, doc)
    return out


# ---------------------------------------------------------------- build
def build_markdown() -> Path:
    from .results import results_sections
    doc = Doc()
    # pre-assign figure numbers in order of appearance
    vals = code_values(doc)
    theory = (HERE / "theory.md").read_text(encoding="utf-8")
    results = results_sections(doc)
    body = theory + "\n\n" + results
    # register figures in order of appearance before filling references
    order = [m.group(1).split(".")[0] for m in re.finditer(r"<<figure:([^|]+)\|", body)]
    doc.fig_ids = {k: i + 1 for i, k in enumerate(order)}
    doc.fig_n = 0
    def fig_repl(m):
        fname, cap = m.group(1).split("|", 1)
        n = doc.fig_ids[fname.split(".")[0]]
        return f"![Şekil {n}. {cap}](../../assets/figures/{fname}){{width=100%}}\n"
    body = re.sub(r"<<figure:([^<>]+?)>>", fig_repl, body)
    body = fill(body, vals, doc)
    bib_keys = set(re.findall(r"^@\w+\{([^,]+),", (ROOT / "references" / "references.bib").read_text(encoding="utf-8"), re.M))
    body, order_keys = cite_numbers(body, bib_keys)
    blocks = (ROOT / "docs" / "proje_tanimi.md").read_text(encoding="utf-8")
    meta = yaml.safe_load((HERE / "meta.yaml").read_text(encoding="utf-8"))
    head = "---\n" + yaml.safe_dump(meta, allow_unicode=True, sort_keys=False) + "---\n\n"
    head += ("> Bu rapor `python -m autopark.report build` ile üretilmiştir. Rapordaki tüm sayısal sonuçlar, "
             "tablolar ve şekiller `results/` altındaki deney verisinden otomatik olarak türetilmiştir.\n\n")
    tail = ("\n\n# Kaynakça\n\n" + bibliography(order_keys) +
            "\n\n# Ek A. Proje Tanımı (birebir)\n\n" + blocks +
            "\n\n# Ek B. Yeniden Üretim\n\n" + (HERE / "appendix_b.md").read_text(encoding="utf-8"))
    OUT.mkdir(parents=True, exist_ok=True)
    md = OUT / "teorik_rapor.md"
    md.write_text(head + body + tail, encoding="utf-8")
    return md


def pandoc_bin() -> str:
    import pypandoc
    return pypandoc.get_pandoc_path()


def to_docx(md: Path) -> Path:
    out = md.with_suffix(".docx")
    cmd = [pandoc_bin(), md.name, "-f", "markdown+tex_math_dollars+pipe_tables+implicit_figures",
           "-t", "docx", "-o", out.name, "--resource-path", str(md.parent), "--toc", "--toc-depth=2"]
    ref = HERE / "reference.docx"
    if ref.exists():
        cmd += ["--reference-doc", str(ref)]
    subprocess.run(cmd, cwd=md.parent, check=True)
    return out


def to_pdf(md: Path) -> Path | None:
    import typst
    typ = md.with_suffix(".typ")
    # Typst numbers figures itself: drop our "Şekil N. " prefix in a temporary copy
    tmp = md.with_name(md.stem + "_typst.md")
    tmp.write_text(re.sub(r"!\[Şekil \d+\. ", "![", md.read_text(encoding="utf-8")), encoding="utf-8")
    subprocess.run([pandoc_bin(), tmp.name, "-f", "markdown+tex_math_dollars", "-t", "typst", "-s",
                    "-o", typ.name, "--toc"], cwd=md.parent, check=True)
    tmp.unlink()
    txt = typ.read_text(encoding="utf-8")
    txt = '#set figure(supplement: "Şekil")\n#set text(lang: "tr", size: 10.5pt)\n#set page(numbering: "1")\n#set par(justify: true)\n' + txt
    typ.write_text(txt, encoding="utf-8")
    pdf = md.with_suffix(".pdf")
    try:
        typst.compile(str(typ), output=str(pdf), root=str(ROOT))
    except Exception as exc:  # report but do not hide
        print("Typst PDF failed:", exc)
        return None
    return pdf


def check_docx(docx: Path, md: Path) -> dict:
    z = zipfile.ZipFile(docx)
    xml = z.read("word/document.xml").decode("utf-8")
    n_omml = xml.count("<m:oMath>") + xml.count("<m:oMath ")
    n_media = len([n for n in z.namelist() if n.startswith("word/media/")])
    src = md.read_text(encoding="utf-8")
    n_display = len(re.findall(r"\$\$", src)) // 2
    n_inline = len(re.findall(r"(?<!\$)\$(?!\$)", src)) // 2
    n_figs = len(re.findall(r"!\[", src))
    blocks = (ROOT / "docs" / "proje_tanimi.md").read_text(encoding="utf-8").strip().split("\n\n")
    plain = re.sub(r"<[^>]+>", "", xml)
    res = {"omml_equations": n_omml, "source_math_display": n_display, "source_math_inline": n_inline,
           "embedded_images": n_media, "source_figures": n_figs,
           "project_blocks_in_md": all(b in src for b in blocks)}
    res["ok"] = (n_omml >= n_display + n_inline and n_media >= n_figs and res["project_blocks_in_md"])
    return res


def update_readme():
    """Fill README section 7 between RESULTS markers from the summary tables."""
    from .results import CT, CTRLS, PL, PLANNERS
    ps = read_sum("D1_planner_summary").set_index("planner").reindex(PLANNERS)
    m = read_sum("D2_execution_matrix")
    best = {}
    for plant in ("kinematic", "dynamic"):
        x = m[m.plant == plant]
        best[plant] = x.loc[x.groupby("planner").success_rate.idxmax()].set_index("planner")
    t1 = pd.DataFrame({
        "Planlayıcı": [PL[p] for p in PLANNERS],
        "Planlama başarısı (D1)": [pct(ps.loc[p, "plan_success_rate"]) for p in PLANNERS],
        "Medyan planlama süresi (s)": [f"{ps.loc[p, 'plan_time_s']:.2f}" for p in PLANNERS],
        "Ort. ileri-geri geçiş": [f"{ps.loc[p, 'n_cusps']:.1f}" for p in PLANNERS],
        "Ort. plan açıklığı (m)": [f"{ps.loc[p, 'min_clearance']:.2f}" for p in PLANNERS],
        "En iyi yürütme — ideal kinematik": [f"{pct(best['kinematic'].loc[p, 'success_rate'])} ({CT[best['kinematic'].loc[p, 'controller']]})" for p in PLANNERS],
        "En iyi yürütme — dinamik tesis": [f"{pct(best['dynamic'].loc[p, 'success_rate'])} ({CT[best['dynamic'].loc[p, 'controller']]})" for p in PLANNERS],
    })
    d = m[m.plant == "dynamic"]
    t2 = pd.DataFrame({"Denetleyici": [CT[c] for c in CTRLS]})
    for p in PLANNERS:
        t2[f"{PL[p]} (dinamik)"] = [pct(d[(d.planner == p) & (d.controller == c)].success_rate.mean()) for c in CTRLS]
    t2["Ort. son konum hatası, TrajOpt + dinamik (m)"] = [f"{d[(d.planner == 'trajopt') & (d.controller == c)].pos_err_mean.mean():.3f}" for c in CTRLS]
    t2["Ort. son yönelim hatası, TrajOpt + dinamik (°)"] = [f"{d[(d.planner == 'trajopt') & (d.controller == c)].yaw_err_deg_mean.mean():.2f}" for c in CTRLS]
    cls = read_sum("D3_trackability_classes")
    kok = int(cls["kinematikte başarılı / dinamikte başarısız"].sum())
    block = ("**Planlayıcılar (D1, 12 senaryo; ortalamalar başarılı planlar üzerinden):**\n\n" + md_table(t1) +
             "\n\n**Denetleyiciler (D1 planları, dinamik tesiste yürütme başarısı):**\n\n" + md_table(t2) +
             f"\n\n**Ana bulgu:** Aynı planlar ideal kinematik modelde ve fiziksel tesiste yürütüldüğünde {kok} plan–denetleyici "
             "çifti “kinematikte başarılı / dinamikte başarısız” sınıfına düşmüştür. Bu çiftler ağırlıkla eğriliği süreksiz "
             "planlardan (Hybrid A*, RRT*, State Lattice) gelir. Direksiyon hızı sınırını planlamaya katan TrajOpt yolları "
             "fiziksel tesiste izlenebilir kalmıştır (ayrıntı: rapor §13.2). İmkânsız düzenlerde (S06, S06b) tüm planlayıcılar "
             "başarısız olmuş ve nedenleri kaydedilmiştir. S07'de beklenmedik engel planı geçersiz kılmış ve yeniden "
             "planlama tetiklenmiştir.\n\n"
             "Şekiller: [yürütme matrisi](assets/figures/F04_execution_matrix.png), [S11 izleri](assets/figures/F07_S11_traces.png), "
             "[geometri taramaları](assets/figures/F09_geometry_sweeps.png), [güvenlik payı](assets/figures/F13_margin_sweep.png).")
    rd = ROOT / "README.md"
    txt = rd.read_text(encoding="utf-8")
    a, b = "<!-- RESULTS:START -->", "<!-- RESULTS:END -->"
    i, j = txt.index(a) + len(a), txt.index(b)
    rd.write_text(txt[:i] + "\n" + block + "\n" + txt[j:], encoding="utf-8")


def main(argv=None):
    update_readme()
    md = build_markdown()
    print("markdown:", md)
    docx = to_docx(md)
    print("docx:", docx)
    chk = check_docx(docx, md)
    print("docx check:", chk)
    (OUT / "build_check.json").write_text(json.dumps(chk, indent=2), encoding="utf-8")
    pdf = to_pdf(md)
    print("pdf:", pdf)
    if not chk["ok"]:
        sys.exit("docx check failed")


if __name__ == "__main__":
    main()
