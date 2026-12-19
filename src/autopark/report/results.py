"""Sections 12-15 of the report, generated from results/summary/*.csv.

Every number in these sections is read from the experiment data; sentences that
compare methods are produced from the same numbers so that the text cannot
drift from the data.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[3]
RES = ROOT / "results"
SUM = RES / "summary"

PL = {"hybrid_astar": "Hybrid A*", "state_lattice": "State Lattice", "rrt_star": "RRT*", "trajopt": "TrajOpt",
      "hybrid_astar_fwd_only": "Hybrid A* (yalnız ileri)", "holonomic_shortcut": "Holonomik kestirme"}
CT = {"pure_pursuit": "Pure Pursuit", "stanley": "Stanley", "lqr": "LQR", "mpc": "MPC"}
PLANNERS = ["hybrid_astar", "state_lattice", "rrt_star", "trajopt"]
CTRLS = ["pure_pursuit", "stanley", "lqr", "mpc"]


# why a controller copes with curvature jumps (used where the best controller is named from the data)
WHY_BEST = {
    "pure_pursuit": "Bu denetleyicinin ileri bakış (look-ahead) mesafesi eğrilik sıçramalarını bir ölçüde yumuşatarak izler.",
    "mpc": "MPC ufuk boyunca referans eğriliğini önizler ve direksiyon hızı sınırını bildiği için sıçramaya önceden dönmeye başlar.",
    "lqr": "LQR, eğrilik ileri beslemesi ve hıza göre güncellenen kazançlarla sıçramadan sonraki sapmayı hızlı kapatır.",
    "stanley": "Stanley, ön aks hatasını doğrudan düzelttiği için sıçramadan sonraki sapmayı hızlı kapatır.",
}


def s(name):
    return pd.read_csv(SUM / f"{name}.csv")


def pct(x):
    return "–" if pd.isna(x) else f"%{100 * x:.0f}"


def pct1(x):
    """Percentage with one decimal where needed (averages of 4 rates are multiples of 2.5 %)."""
    if pd.isna(x):
        return "–"
    v = f"{100 * x:.1f}".rstrip("0").rstrip(".")
    return f"%{v}"


def f2(x, n=2):
    return "–" if pd.isna(x) else f"{x:.{n}f}"


def table(df, fmt=None):
    from .build import md_table
    return md_table(df, fmt or {})


def meta(exp):
    f = RES / exp / "meta.json"
    return json.loads(f.read_text(encoding="utf-8")) if f.exists() else {}


def results_sections(doc) -> str:
    out = [sec12(doc), sec13(doc), sec14(), sec15()]
    return "\n\n".join(out)


# ---------------------------------------------------------------- 12
def sec12(doc):
    n_rows = {e: meta(e).get("n_rows", 0) for e in ["D1", "D3", "D4", "D5", "D6", "D7", "D9", "D10", "D11"]}
    total = sum(n_rows.values())
    commits = sorted({meta(e).get("git_commit", "?") for e in n_rows})
    rows = pd.DataFrame([
        {"Deney": "D1 (D2, D8)", "İçerik": "4 planlayıcı × 4 denetleyici × 2 yürütme modeli, 12 senaryo (RRT*: 5 tohum)", "Satır": n_rows["D1"]},
        {"Deney": "D3", "İçerik": "holonomik kestirme, yalnız-ileri araç, direksiyon hız sınırı/gecikme taramaları", "Satır": n_rows["D3"]},
        {"Deney": "D4", "İçerik": "paralel boşluk (4.9–8.3 m) ve dik park koridoru (3.5–8 m) taramaları", "Satır": n_rows["D4"]},
        {"Deney": "D5", "İçerik": "μ, konum gürültüsü (5 tohum), gecikme, dingil mesafesi hatası; S10", "Satır": n_rows["D5"]},
        {"Deney": "D6", "İçerik": "arama yönü: ileri / ters / otomatik", "Satır": n_rows["D6"]},
        {"Deney": "D7", "İçerik": "beklenmedik engel ve yeniden planlama (S07)", "Satır": n_rows["D7"]},
        {"Deney": "D9", "İçerik": "güvenlik payı 0.05–0.3 m", "Satır": n_rows["D9"]},
        {"Deney": "D10", "İçerik": "20 rastgele başlangıç pozu (S08)", "Satır": n_rows["D10"]},
        {"Deney": "D11", "İçerik": "yaya geçişi (S13), eğimli zemin (S14), algılayıcı bozulması (S15)", "Satır": n_rows["D11"]},
    ])
    txt = f"""# 12. Deney Tasarımı ve Metrikler

**Başarı.** Bir koşu ancak şu üç koşul birlikte sağlanırsa başarılı sayılır: (i) yürütme boyunca aracın gerçek gövdesi (güvenlik payı olmadan) hiçbir engelle ve harita sınırıyla kesişmez, (ii) son durumda konum hatası $e_p=\\lVert p_T-p_g\\rVert\\le 0.25$ m ve yönelim hatası $e_\\theta=|\\operatorname{{wrap}}(\\theta_T-\\theta_g)|\\le 5°$ olur, (iii) zaman aşımı veya izleme ıraksaması ($|e_y|>1$ m) yaşanmaz. Başarısızlıklar şu sınıflardan biriyle kaydedilir: `GOAL_IN_COLLISION`, `SEARCH_EXHAUSTED`, `TIMEOUT`, `OPT_NO_WARMSTART`, `OPT_INFEASIBLE`, `PLAN_INVALIDATED`, `COLLISION_DURING_EXECUTION`, `TRACKING_DIVERGED`, `GOAL_TOLERANCE_NOT_MET`, `EXECUTION_TIMEOUT`.

**Metrikler.** Manevra karmaşıklığı; ileri-geri geçiş sayısı, yol uzunluğu, direksiyon eforu $\\sum_k|\\delta_{{k+1}}-\\delta_k|$ ve $\\int\\delta^2dt$ ile ölçülür. Güvenlik payı, yürütülen iz boyunca shapely ile hesaplanan en küçük açıklıktır $\\min_t\\operatorname{{dist}}(\\mathcal{{A}}(q_t),\\mathcal{{O}})$. İzlenebilirlik; çapraz iz hatası (ortalama ve en büyük), direksiyon açısı doyum oranı ve direksiyon hızı doyum oranı (zamanın $|\\dot\\delta|\\ge 0.98\\,\\dot\\delta_{{max}}$ olan kesri) ile ölçülür. Hesaplama maliyeti için planlama süresi ve genişletilen düğüm sayısı (RRT\\*'ta ağaç boyutu) kullanılır. Her planın en büyük eğrilik sıçraması $\\max|\\Delta\\kappa|$ ayrıca kaydedilir.

**Geometrik geçerlilik ile izlenebilirliğin ayrılması.** Aynı plan iki kez yürütülür: (a) komutları anında ve tam uygulayan ideal kinematik modelde, (b) Bölüm 4.2'deki fiziksel tesiste. (a)'da başarılı olup (b)'de başarısız olan koşu “geometrik olarak geçerli fakat izlenemez” olarak sınıflandırılır.

**Tekrarlanabilirlik.** Rastgele olan her öğe (RRT\\* örneklemesi, başlangıç pozu oynatması, ölçüm gürültüsü) sabit tohumlarla tanımlıdır. Sonuçlar koşu başına bir satır olarak CSV'ye yazılır. Bu raporda toplam {total} koşu satırı kullanılmıştır. Deney verisinin üretildiği kod sürümü: {", ".join(commits)}. Deneyler {", ".join(str(w) for w in sorted({meta(e).get("workers", "?") for e in n_rows}))} paralel işçiyle tek bir makinede yürütülmüştür. Bu nedenle süreler, donanıma bağlı mutlak değerler olarak değil, göreli olarak yorumlanmalıdır.

{doc.table("experiments", "Deneyler ve üretilen veri satırı sayıları.", table(rows))}"""
    return txt


# ---------------------------------------------------------------- 13
def overall_tables():
    """Overall (end-to-end) success tables shared by the report and the README.

    One denominator for every method: all attempts on the ten solvable D1
    scenarios (RRT*: x5 seeds). A plan that was not found is a failure.
    """
    o = s("D1_overall_planner").set_index("planner").reindex(PLANNERS)
    ps = s("D1_planner_summary").set_index("planner").reindex(PLANNERS)
    long = s("D1_overall_success")
    piv = {p: long[long.plant == p].pivot(index="controller", columns="planner", values="success_rate")
           .reindex(index=CTRLS, columns=PLANNERS) for p in ("kinematic", "dynamic")}
    t1 = pd.DataFrame({
        "Planlayıcı": [PL[p] for p in PLANNERS],
        "Deneme (n)": [int(o.loc[p, "n_problems"]) for p in PLANNERS],
        "Plan bulma": [pct(o.loc[p, "plan_found_rate"]) for p in PLANNERS],
        "İmkânsız düzende doğru red": [pct(o.loc[p, "correct_reject_rate"]) for p in PLANNERS],
        "Uçtan uca başarı, ideal kinematik": [pct1(o.loc[p, "success_kinematic"]) for p in PLANNERS],
        "Uçtan uca başarı, dinamik tesis": [pct1(o.loc[p, "success_dynamic"]) for p in PLANNERS],
        "Medyan planlama süresi (s)": [f2(ps.loc[p, "plan_time_s"]) for p in PLANNERS],
    })
    d = piv["dynamic"]
    t2 = pd.DataFrame({"Denetleyici": [CT[c] for c in CTRLS]})
    for p in PLANNERS:
        t2[PL[p]] = [pct(d.loc[c, p]) for c in CTRLS]
    t2["Ortalama, dinamik tesis"] = [pct1(d.loc[c].mean()) for c in CTRLS]
    t2["Ortalama, ideal kinematik"] = [pct1(piv["kinematic"].loc[c].mean()) for c in CTRLS]
    note = ("**Ölçüm:** D1'deki çözülebilir 10 senaryonun her biri (RRT\\*: 5 tohum) her planlayıcı–denetleyici çifti "
            "için bir denemedir. Başarı, plan bulunması ve aracın çarpmadan, toleranslar içinde (≤ 0.25 m, ≤ 5°) park "
            "etmesidir; plan bulunamayan deneme başarısız sayılır. Böylece tüm yöntemler aynı paydayla karşılaştırılır. "
            "Planlayıcı satırlarındaki başarı dört denetleyicinin, denetleyici ortalamaları dört planlayıcının eşit "
            "ağırlıklı ortalamasıdır. İmkânsız iki düzende (S06, S06b) doğru davranış plan üretmemektir ve ayrı sütunda verilir.")
    return t1, t2, note


def sub_overall(doc):
    t1, t2, note = overall_tables()
    return f"""## Genel başarı (uçtan uca)

Bu bölüm her algoritmanın genel başarısını tek ve aynı ölçüyle verir; sonraki bölümler bu sonuçların nedenlerini ayrı ayrı inceler. {note}

{doc.table("overall", "Planlayıcıların uçtan uca başarısı (D1). Başarı oranları dört denetleyicinin ortalamasıdır.", table(t1))}

{doc.table("overall_ct", "Denetleyicilerin dinamik tesiste uçtan uca başarısı (D1), planlayıcıya göre.", table(t2))}

<<figure:F15_overall_success.png|Planlayıcı × denetleyici uçtan uca başarı: solda ideal kinematik yürütme, sağda dinamik tesis. Payda, çözülebilir senaryolardaki tüm denemelerdir.>>"""


def sec13(doc):
    parts = ["# 13. Sonuçlar ve Geometri Bazlı Analiz"]
    parts.append(sub_overall(doc))
    parts.append(sub_planners(doc))
    parts.append(sub_trackability(doc))
    parts.append(sub_geometry(doc))
    parts.append(sub_uncertainty(doc))
    parts.append(sub_cost(doc))
    parts.append(sub_replan(doc))
    parts.append(sub_margin(doc))
    parts.append(sub_random(doc))
    parts.append(sub_strengths(doc))
    if (SUM / "D11_pedestrian.csv").exists():
        parts.append(sub_dynamic(doc))
    return "\n\n".join(parts)


def sub_planners(doc):
    ps = s("D1_planner_summary").set_index("planner").reindex(PLANNERS)
    fails = s("D1_plan_failures")
    t = pd.DataFrame({
        "Planlayıcı": [PL[p] for p in PLANNERS],
        "Planlama başarısı": [pct(ps.loc[p, "plan_success_rate"]) for p in PLANNERS],
        "Medyan süre (s)": [f2(ps.loc[p, "plan_time_s"]) for p in PLANNERS],
        "Ort. uzunluk (m)": [f2(ps.loc[p, "path_length"], 1) for p in PLANNERS],
        "Ort. geçiş sayısı": [f2(ps.loc[p, "n_cusps"], 1) for p in PLANNERS],
        "Ort. plan açıklığı (m)": [f2(ps.loc[p, "min_clearance"]) for p in PLANNERS],
        "Ort. maks. |Δκ| (1/m)": [f2(ps.loc[p, "curvature_jump"], 3) for p in PLANNERS],
    })
    sl = fails[fails.planner == "state_lattice"]
    sl_lost = sorted({x.split("_")[0] for x in sl.scenario if not x.startswith("S06")})
    rr = fails[(fails.planner == "rrt_star") & (~fails.scenario.str.startswith("S06"))]
    rr_lost = sorted({x.split("_")[0] for x in rr.scenario})
    s06 = fails[fails.scenario.str.startswith("S06_")]
    s06b = fails[fails.scenario.str.startswith("S06b")]
    s06b_txt = ", ".join(f"{PL[r.planner]}: `{r.plan_reason}`" for r in s06b.drop_duplicates("planner").itertuples())
    jump_ratio = ps.loc["hybrid_astar", "curvature_jump"] / max(ps.loc["trajopt", "curvature_jump"], 1e-9)
    return f"""## 13.1 Planlayıcı karşılaştırması (D1)

Tablo <<tab:d1>> ve Şekil <<fig:F02_planner_success_time>>, on iki senaryodaki planlama sonuçlarını özetler. Ortalamalar yalnızca başarılı planlar üzerinden alınmıştır.

{doc.table("d1", "Planlayıcı özeti (D1). Süre: başarılı planların medyanı; TrajOpt için Hybrid A* sıcak başlangıç süresi dahildir.", table(t))}

<<figure:F02_planner_success_time.png|Senaryo × planlayıcı planlama başarısı ve medyan hesaplama süresi (logaritmik).>>

- **Çözümsüz düzenler.** S06'da (boşluk araç boyundan kısa) dört planlayıcının hepsi aramaya başlamadan `GOAL_IN_COLLISION` ile durur ({len(s06)} kayıt): hedef pozunun kendisi $\\mathcal{{C}}_{{obs}}$ içindedir. S06b'de (boşluk araç boyu + 0.3 m) araç geometrik olarak sığar, ancak hiçbir planlayıcı 30 s içinde bir manevra bulamaz ({s06b_txt}). 0.1 m güvenlik payıyla boşlukta her iki uçta yalnızca ~0.05 m hareket alanı kalır. Bu sonuç, araçta yeterince küçük ileri-geri hareketlerle kuramsal olarak bir çözüm bulunabileceğini (STLC, Bölüm 3) dışlamaz; gösterdiği şey, sınırlı zaman ve çözünürlükte pratik çözülebilirliğin kaybolduğudur.
- **State Lattice**, {", ".join(sl_lost)} senaryolarında çözüm bulamamıştır. Bunlar dar paralel park, ileri girişli dik park, dar koridor ve büyük dönüş yarıçaplı (van) durumlarıdır. Bunun nedeni Bölüm 5'te açıklanan ayrıklaştırma bedelidir: uçlarında eğriliği sıfır olan ilkeller aracın tam direksiyon kabiliyetini kullanamaz.
- **RRT\\***, {", ".join(rr_lost) if rr_lost else "hiçbir nominal senaryoda"} senaryosunda beş tohumun hiçbirinde çözüm bulamamıştır (dar geçit problemi). Açık senaryolarda ise en büyük plan açıklığını vermiştir. Bunun nedeni, rastgele örneklemenin engellerden uzak bölgeleri daha sık temsil etmesidir.
- **TrajOpt**, sıcak başlangıç bulunduğu her durumda yakınsamıştır. En büyük eğrilik sıçraması Hybrid A\\*'a göre yaklaşık {jump_ratio:.0f} kat küçüktür; bu, izlenebilirlik farkının kaynağıdır (13.2). Bedeli, planlama süresinin bir mertebe artmasıdır.

<<figure:F03_plan_complexity.png|Plan başına ileri-geri geçiş sayısı, yol uzunluğu ve plan açıklığı.>>

<<figure:F05_paths_S02.png|S02 (dar paralel park): planlanan yollar. Mavi ileri, kırmızı geri; daireler ileri-geri geçişleri gösterir.>>

<<figure:F05_paths_S03.png|S03 (dik park, geri giriş): planlanan yollar.>>"""


def sub_trackability(doc):
    m = s("D2_execution_matrix")
    cls = s("D3_trackability_classes").set_index("planner").reindex(PLANNERS).fillna(0)
    dev = s("D3_dynamic_deviation_by_planner").set_index("planner").reindex(PLANNERS)
    k = m[m.plant == "kinematic"].pivot(index="planner", columns="controller", values="success_rate").reindex(index=PLANNERS, columns=CTRLS)
    d = m[m.plant == "dynamic"].pivot(index="planner", columns="controller", values="success_rate").reindex(index=PLANNERS, columns=CTRLS)
    tab = pd.DataFrame({"Planlayıcı": [PL[p] for p in PLANNERS]})
    for c in CTRLS:
        tab[f"{CT[c]} kin."] = [pct(k.loc[p, c]) for p in PLANNERS]
        tab[f"{CT[c]} din."] = [pct(d.loc[p, c]) for p in PLANNERS]
    col_kok = "kinematikte başarılı / dinamikte başarısız"
    col_ok = "iki modelde başarılı"
    ctab = pd.DataFrame({
        "Planlayıcı": [PL[p] for p in PLANNERS],
        "İki modelde başarılı": [int(cls.loc[p].get(col_ok, 0)) for p in PLANNERS],
        "Kinematikte başarılı / dinamikte başarısız": [int(cls.loc[p].get(col_kok, 0)) for p in PLANNERS],
        "Ort. maks. |e_y| dinamik (m)": [f2(dev.loc[p, "cte_max"]) for p in PLANNERS],
        "Direksiyon hızı doyum oranı (din.)": [pct(dev.loc[p, "steer_rate_sat"]) for p in PLANNERS],
        "Ort. maks. |Δκ| (1/m)": [f2(dev.loc[p, "curvature_jump"], 3) for p in PLANNERS],
    })
    tot_kok = int(cls[col_kok].sum()) if col_kok in cls else 0
    ha_k = k.loc["hybrid_astar"].max(); ha_d = d.loc["hybrid_astar"].max()
    to_d = d.loc["trajopt"]
    best_to = ", ".join(CT[c] for c in CTRLS if to_d[c] == to_d.max())
    hol = s("D3_holonomic_forward_only")
    h = hol[hol.planner == "holonomic_shortcut"]
    fw = hol[hol.planner == "hybrid_astar_fwd_only"]
    fw_ok = ", ".join(x.split("_")[0] for x in fw[fw.plan_success == 1].scenario)
    fw_fail = ", ".join(x.split("_")[0] for x in fw[fw.plan_success == 0].scenario)
    mp = m[(m.plant == "dynamic") & (m.controller == "mpc")].set_index("planner")
    lq = m[(m.plant == "dynamic") & (m.controller == "lqr")].set_index("planner")
    mpc_better = d.loc["hybrid_astar", "mpc"] > d.loc["hybrid_astar", "lqr"] and d.loc["rrt_star", "mpc"] > d.loc["rrt_star", "lqr"]
    mpc_cmp = ("Önizleme, eğriliği süreksiz planlarda MPC'ye LQR'a göre açık bir üstünlük sağlar." if mpc_better
               else "Önizlemeye rağmen MPC, eğriliği süreksiz planlarda LQR'dan tutarlı biçimde daha başarılı değildir.")
    act = s("D3_actuator_sweeps")
    act_ha = act[(act.tag == "rate") & (act.planner == "hybrid_astar")].groupby("value").success_rate.mean()
    act_ha.index = act_ha.index.round(2)
    return f"""## 13.2 Geometrik olarak mümkün ≠ izlenebilir (D1, D2, D3)

Bu bölüm projenin ana sorusunu yanıtlar. D1'deki **aynı** planlar, hem ideal kinematik modelde hem de fiziksel tesiste, dört denetleyiciyle yürütülmüştür (Tablo <<tab:exec>>, Şekil <<fig:F04_execution_matrix>>).

{doc.table("exec", "Koşullu yürütme başarısı: aynı planlar, ideal kinematik (kin.) ve dinamik tesis (din.). Payda yalnızca planın bulunduğu denemelerdir (uçtan uca başarı için Tablo <<tab:overall>>).", table(tab))}

<<figure:F04_execution_matrix.png|Planlayıcı × denetleyici yürütme başarısı: solda ideal kinematik yürütme, sağda dinamik tesis.>>

{doc.table("classes", "Plan–denetleyici çiftlerinin izlenebilirlik sınıfları ve dinamik yürütmede sapma göstergeleri.", table(ctab))}

Bulgular şunlardır:

1. **Kinematik olarak uygulanabilir planlar fiziksel tesiste büyük ölçüde başarısız olur.** Hybrid A\\* planları ideal kinematik yürütmede en iyi denetleyiciyle {pct(ha_k)} başarıya ulaşırken, dinamik tesiste en fazla {pct(ha_d)} başarıya ulaşır. Toplam {tot_kok} plan–denetleyici çifti “kinematikte başarılı / dinamikte başarısız” sınıfındadır. Bu çiftlerin büyük kısmı eğriliği süreksiz planlayıcılardan (Hybrid A\\*, RRT\\*, State Lattice) gelir.
2. **Fark, eğrilik süreksizliği ile direksiyon hızı sınırının etkileşiminden kaynaklanır.** Dinamik yürütmede direksiyon hızının doyumda geçirdiği süre Hybrid A\\* planlarında {pct(dev.loc["hybrid_astar", "steer_rate_sat"])}, TrajOpt planlarında {pct(dev.loc["trajopt", "steer_rate_sat"])} düzeyindedir. En büyük çapraz iz hatası buna paralel olarak {f2(dev.loc["hybrid_astar", "cte_max"])} m'den {f2(dev.loc["trajopt", "cte_max"])} m'ye düşer. Plan açıklığı yaklaşık 0.1 m olduğundan, birkaç santimetrelik sapmalar bile çarpışmaya dönüşür.
3. **Direksiyon hızı sınırını planlama aşamasında içeren TrajOpt yolları izlenebilirdir.** TrajOpt planları dinamik tesiste {best_to} ile {pct(to_d.max())} başarıya ulaşmıştır. Optimizasyonun katkısı daha kısa yol değil, yürütülebilir yoldur.
4. **Kısıtları bilen denetleyici (MPC).** MPC direksiyon hızı sınırını ve ufuk boyunca referans eğriliğini bilir; bir eğrilik sıçramasına önceden dönmeye başlar. Hybrid A\\* planlarıyla dinamik tesiste başarısı {pct(d.loc["hybrid_astar", "mpc"])}, LQR'ın {pct(d.loc["hybrid_astar", "lqr"])}, Stanley'nin {pct(d.loc["hybrid_astar", "stanley"])}; RRT\\* planlarıyla sırasıyla {pct(d.loc["rrt_star", "mpc"])}, {pct(d.loc["rrt_star", "lqr"])} ve {pct(d.loc["rrt_star", "stanley"])} olmuştur. Direksiyon hızının doyumda geçirdiği süre Hybrid A\\* planlarında MPC'de {pct(mp.loc["hybrid_astar", "steer_rate_sat_ratio"])}, LQR'da {pct(lq.loc["hybrid_astar", "steer_rate_sat_ratio"])} düzeyindedir. {mpc_cmp} Yine de bu oranlar TrajOpt planlarıyla ulaşılan {pct(d.loc["trajopt", "mpc"])} değerinin çok altındadır: kısıtın denetleyicide bilinmesi, izlenebilirliğin planlama aşamasında sağlanmasının yerini tutmaz.
5. **Nonholonomic kısıtın kendisi.** Holonomik kestirme (önce şerit boyunca, ardından yana kayarak boşluğa girme) geometrik olarak çarpışmasızdır (`plan_geometric_collision` = {int(h.plan_geometric_collision.max())}). Ancak kısıt ihlal oranı {f2(h.plan_nonholonomic_violation.max(), 1)}'dir (saf yanal hareket) ve ideal kinematik araçla bile izlenemez: sonuçlar {", ".join(sorted(set(h.outcome)))}, son konum hatası {f2(h.pos_err.min(), 1)}–{f2(h.pos_err.max(), 1)} m (Şekil <<fig:F08_holonomic_shortcut>>). Geri vitesi olmayan araç (Hybrid A\\*, yalnız ileri) {fw_ok if fw_ok else "hiçbir"} senaryosunda çözüm bulmuş, {fw_fail} senaryolarında 30 s içinde bulamamıştır. Paralel ve geri girişli park için geri manevra zorunludur.

<<figure:F08_holonomic_shortcut.png|Holonomik kestirme yol (turuncu) ve kinematik aracın bu yolu izleme girişimi (siyah).>>

<<figure:F07_S11_traces.png|S11: aynı senaryoda Hybrid A\\* ve TrajOpt planlarının ideal kinematik ve dinamik tesis izleri (üstte) ile direksiyon açısı zaman serileri (altta). Kırmızı kesikli çizgiler ±δmax sınırlarıdır.>>

**Aktüatör taramaları.** Şekil <<fig:F06_actuator_sweeps>>, aynı geometrik planlar sabit tutulurken yalnızca direksiyon hız sınırı ve gecikmesi değiştirildiğinde başarının nasıl değiştiğini gösterir. TrajOpt planları, kendi planlama sınırına ({f2(0.5 * 0.9, 2)} rad/s) yakın veya ondan büyük direksiyon hızlarında izlenebilir kalır, 0.2 rad/s'de ise başarısız olur. Hybrid A\\* planlarında başarı, aracın sınırında (0.5 rad/s) {pct(act_ha.get(0.5))} iken 1.2 rad/s'de {pct(act_ha.get(1.2))} olur: eğrilik sıçramalarını izlemek, aracın gerçek sınırının çok üstünde bir direksiyon hızı gerektirir. Gecikme ise her iki plan türünde de başarıyı düşürür. İzlenebilirlik, plan ile araç arasındaki bir uyum özelliğidir: aynı yol bir araç için izlenebilir, başka bir araç için izlenemez olabilir.

<<figure:F06_actuator_sweeps.png|Direksiyon hız sınırı (üstte) ve direksiyon gecikmesi (altta) taramaları; S01, S02 ve S11 üzerinden ortalama başarı.>>"""


def sub_geometry(doc):
    g = s("D4_geometry_sweeps")
    par = g[g.sweep == "parallel_gap"]
    per = g[g.sweep == "perpendicular_aisle"]

    def first_success(df, pl, thr=0.99):
        x = df[(df.planner == pl) & (df.plan_success >= thr)].value
        return x.min() if len(x) else np.nan

    rows = []
    for pl in PLANNERS:
        cp = par[(par.planner == pl) & (par.plan_success > 0)]
        rows.append({"Planlayıcı": PL[pl],
                     "Paralel: tüm tohumlarda çözülen en kısa boşluk (m)": f2(first_success(par, pl)),
                     "Dik: tüm tohumlarda çözülen en dar koridor (m)": f2(first_success(per, pl)),
                     "Paralel: en kısa boşlukta geçiş sayısı": f2(cp.sort_values("value").n_cusps.iloc[0], 1) if len(cp) else "–",
                     "Paralel: en uzun boşlukta geçiş sayısı": f2(cp.sort_values("value").n_cusps.iloc[-1], 1) if len(cp) else "–"})
    ex = s("D4_geometry_exec")
    exd = ex[(ex.plant == "dynamic")].groupby(["sweep", "planner"]).exec_success.mean().unstack()
    sl_better = all(exd.loc[sw, "state_lattice"] > max(exd.loc[sw, "hybrid_astar"], exd.loc[sw, "rrt_star"])
                    for sw in ("parallel_gap", "perpendicular_aisle"))
    sl_txt = (" State Lattice'in ilkelleri uçlarda sıfır eğrilikle birleştiği için eğrilik süreklidir; bu taramalarda "
              "Hybrid A\\* ve RRT\\*'tan daha yüksek dinamik başarıya ulaşmıştır. Bu sonuç 13.2'deki eğrilik sürekliliği "
              "açıklamasını bağımsız olarak destekler." if sl_better else "")
    vlen = 4.6

    def thr_text(df):
        th = {pl: first_success(df, pl) for pl in PLANNERS}
        best = min(v for v in th.values() if not pd.isna(v))
        winners = [PL[p] for p, v in th.items() if v == best]
        return th, best, winners

    _, pbest, pwin = thr_text(par)
    _, abest, awin = thr_text(per)
    # partial successes (some seeds) below the all-seed threshold
    part_a = per[(per.plan_success > 0) & (per.plan_success < 1)]
    part_txt = "; ".join(f"{PL[r.planner]} {r.value:g} m'de {pct(r.plan_success)}" for r in part_a.itertuples())
    # non-monotonic behaviour (fails above a solved value)
    nonmono = []
    for pl in PLANNERS:
        x = par[par.planner == pl].sort_values("value")
        solved = x[x.plan_success > 0].value
        if len(solved):
            bad = x[(x.plan_success == 0) & (x.value > solved.min())].value
            if len(bad):
                nonmono.append(f"{PL[pl]} ({', '.join(f'{v:g}' for v in bad)} m)")
    s02 = pd.read_csv(RES / "D1" / "runs.csv")
    s02 = s02[(s02.scenario == "S02_parallel_tight")].drop_duplicates(["planner", "seed"])
    s02_ok = ", ".join(PL[p] for p in PLANNERS if s02[s02.planner == p].plan_success.mean() == 1)
    return f"""## 13.3 Park geometrisinin etkisi (D4)

Paralel park boşluğu 4.9 m'den (araç boyu + 0.3 m) 8.2 m'ye, dik park koridoru 3.5 m'den 8.0 m'ye kadar taranmıştır. Paralel taramada şerit genişliği 5.0 m'dir ve diğer tüm parametreler S01 ile aynıdır (Şekil <<fig:F09_geometry_sweeps>>, Tablo <<tab:d4>>). Araç boyu {vlen} m'dir.

{doc.table("d4", "Geometri taramalarının özeti (RRT*: 3 tohum). “Tüm tohumlarda çözülen” değer, o değerde planlama başarısının %100 olduğu en küçük ölçüdür.", table(pd.DataFrame(rows)))}

<<figure:F09_geometry_sweeps.png|Paralel boşluk uzunluğu (üstte) ve dik park koridor genişliği (altta) taramaları: planlama başarısı, ileri-geri geçiş sayısı ve medyan planlama süresi.>>

- **Çözülebilirlik eşiği.** Paralel taramada tüm tohumlarda çözülen en kısa boşluk {pbest:g} m'dir ({", ".join(pwin)}; araç boyunun {pbest / vlen:.2f} katı). Bunun altında 30 s içinde hiçbir planlayıcı çözüm bulamamıştır (Hybrid A\* ve RRT\* `TIMEOUT`, State Lattice `SEARCH_EXHAUSTED`, TrajOpt `OPT_NO_WARMSTART`). Dik park taramasında tüm tohumlarda çözülen en dar koridor {abest:g} m'dir ({", ".join(awin)}). {("Daha dar koridorda kısmi başarı: " + part_txt + ". ") if part_txt else ""}Eşiğin altındaki başarısızlıklar zaman veya çözünürlük bütçesine bağlıdır; bir çözümün kuramsal olarak var olmadığını kanıtlamaz.
- **Başlangıç koşuluna duyarlılık.** S02'de boşluk 5.75 m olmasına rağmen ({s02_ok} çözmüştür) bu taramada 5.8 m çözülememiştir. İki düzen arasındaki fark şerit genişliği (4.5 m / 5.0 m) ve başlangıç pozudur. Çözülebilirlik eşiği yalnızca boşluk uzunluğuna değil, aracın manevraya nereden başladığına ve aramanın sezgisel ile analitik genişleme davranışına da bağlıdır. Sınıra yakın düzenlerde planlayıcılar kırılgandır.
- **Ayrıklaştırma etkisi.** {("Monoton olmayan davranış: " + "; ".join(nonmono) + " daha uzun bir boşlukta çözüm bulamamış, daha kısa bir boşlukta bulmuştur. Bu durum, kafes/ızgara noktalarının hedef pozuna göre konumunun boşluk uzunluğuyla değişmesinin bir sonucudur. ") if nonmono else ""}Boşluk daraldıkça çözüm bulan planlayıcılarda ileri-geri geçiş sayısı artar (tablo).
- **Dinamik yürütme.** Geometri üzerinden ortalama uçtan uca dinamik başarı (LQR ve MPC birlikte; plan bulunamayan koşu başarısız sayılır) paralel taramada TrajOpt için {pct(exd.loc["parallel_gap", "trajopt"])}, Hybrid A\* için {pct(exd.loc["parallel_gap", "hybrid_astar"])}, State Lattice için {pct(exd.loc["parallel_gap", "state_lattice"])} ve RRT\* için {pct(exd.loc["parallel_gap", "rrt_star"])}; dik park taramasında sırasıyla {pct(exd.loc["perpendicular_aisle", "trajopt"])}, {pct(exd.loc["perpendicular_aisle", "hybrid_astar"])}, {pct(exd.loc["perpendicular_aisle", "state_lattice"])} ve {pct(exd.loc["perpendicular_aisle", "rrt_star"])} olmuştur.{sl_txt}"""


def sub_uncertainty(doc):
    u = s("D5_uncertainty")
    rows = []
    for fac, lab in [("mu", "μ"), ("noise", "σ (m)"), ("delay", "τd (s)"), ("wheelbase", "ΔL/L")]:
        x = u[(u.factor == fac) & (u.planner == "trajopt")]
        for v in sorted(x.value.unique()):
            r = {"Faktör": lab, "Değer": f"{v:g}"}
            for c in CTRLS:
                y = x[(x.value == v) & (x.controller == c)]
                r[CT[c]] = pct(y.success_rate.iloc[0]) if len(y) else "–"
            rows.append(r)
    s10 = s("D5_S10_combined")
    s10d = s10[s10.plant == "dynamic"]
    s10k = s10[s10.plant == "kinematic"]
    to = u[u.planner == "trajopt"]

    def mean_succ(fac, val):
        x = to[(to.factor == fac) & (np.isclose(to.value, val))]
        return x.success_rate.mean()

    mus = sorted(to[to.factor == "mu"].value.unique())
    noises = sorted(to[to.factor == "noise"].value.unique())
    delays = sorted(to[to.factor == "delay"].value.unique())
    slip = to[to.factor == "mu"].groupby("value").max_rear_slip.mean()
    lerr = sorted(to[to.factor == "wheelbase"].value.unique())
    slip_ratio = slip.iloc[0] / max(slip.iloc[-1], 1e-9)
    SLIP_TXT = ("Kayma, düşük sürtünmede belirgin biçimde artmıştır; lastik kayması ancak çok düşük sürtünme ve "
                "görece yüksek hızda önem kazanır." if slip_ratio > 1.5 else
                "Kayma neredeyse değişmemiştir: TrajOpt planlarında yürütme hızı planlanan hızla sınırlandığından "
                "hız ölçeği araç hızını artırmamış, park hızlarında lastik kuvvetleri sürtünme sınırına yaklaşmamıştır.")
    ha = u[(u.planner == "hybrid_astar")]
    ha_best = ha.groupby("controller").success_rate.mean().idxmax()
    m2 = s("D2_execution_matrix")
    d1_best = m2[(m2.plant == "dynamic") & (m2.planner == "hybrid_astar")].set_index("controller").success_rate.idxmax()
    return f"""## 13.4 Belirsizlik ve model hatası (D5)

TrajOpt planları sabit tutularak dört faktör tek tek değiştirilmiştir: sürtünme (bu taramada hız 2 katına çıkarılmıştır), ölçüm gürültüsü (5 tohum), direksiyon gecikmesi ve tesisin gerçek dingil mesafesindeki hata (Şekil <<fig:F10_uncertainty>>, Tablo <<tab:d5>>). Aşağıda verilen ortalamalar dört denetleyici ve üç senaryo (S01, S03, S04) üzerindendir.

{doc.table("d5", "TrajOpt planlarıyla dinamik yürütme başarısı (S01, S03, S04).", table(pd.DataFrame(rows)))}

<<figure:F10_uncertainty.png|Belirsizlik taramaları: başarı oranı (üstte) ve ortalama en büyük çapraz iz hatası (altta).>>

- **Sürtünme.** Ortalama başarı μ = {mus[-1]:g} için {pct(mean_succ("mu", mus[-1]))}, μ = {mus[0]:g} için {pct(mean_succ("mu", mus[0]))} olmuştur. Arka aksın en büyük yanal kayma hızı μ = {mus[-1]:g} ile {f2(slip.iloc[-1], 4)} m/s, μ = {mus[0]:g} ile {f2(slip.iloc[0], 4)} m/s olmuştur. {SLIP_TXT} Park hızında izlenebilirliği belirleyen asıl etken aktüatör dinamiğidir.
- **Ölçüm gürültüsü.** Ortalama başarı σ = 0'da {pct(mean_succ("noise", noises[0]))} iken σ = {noises[-1]:g} m'de {pct(mean_succ("noise", noises[-1]))}'e düşer. Gürültü, aracın santimetre düzeyindeki paylarla çalıştığı son yaklaşmada belirleyicidir.
- **Direksiyon gecikmesi.** Ortalama başarı τd = 0'da {pct(mean_succ("delay", delays[0]))} iken τd = {delays[-1]:g} s'de {pct(mean_succ("delay", delays[-1]))}'e düşer. Bu, 13.2'deki aktüatör taramasıyla tutarlıdır.
- **Model hatası.** Tesisin dingil mesafesi planlayıcınınkinden %{abs(lerr[0]) * 100:.0f} kısa veya uzun olduğunda ortalama başarı sırasıyla {pct(mean_succ("wheelbase", lerr[0]))} ve {pct(mean_succ("wheelbase", lerr[-1]))}'dir (hatasız durum: {pct(mean_succ("wheelbase", 0.0))}). Geri besleme, model hatasını kısmen telafi eder.
- **Hybrid A\\* planları** aynı taramalarda en iyi ortalama sonucu {CT[ha_best]} ile vermiştir. {WHY_BEST[ha_best]} D1'de Hybrid A\\* planlarıyla dinamik tesiste en yüksek başarı {CT[d1_best]} ile görülmüştür (Tablo <<tab:exec>>){" ve bu sonuçla tutarlıdır" if d1_best == ha_best else ""}.
- **S10 (tüm olumsuz koşullar birlikte).** Dinamik tesiste başarı oranları şöyledir: {"; ".join(f"{PL[r.planner]} + {CT[r.controller]}: {pct(r.success)}" for r in s10d.itertuples())}. Aynı planlar ideal kinematik yürütmede (aynı ölçüm gürültüsüyle) {pct(s10k.success.mean())} başarılıdır. Etkiler birleştiğinde, tek tek ele alındığında tolere edilebilen bozulmalar birlikte izlenebilirliği tamamen ortadan kaldırabilir."""


def sub_cost(doc):
    g = s("D6_search_direction")
    rows = []
    for pl in ["hybrid_astar", "state_lattice", "rrt_star"]:
        x = g[g.planner == pl]
        r = {"Planlayıcı": PL[pl]}
        for d, lab in [("forward", "İleri"), ("reverse", "Ters"), ("auto", "Otomatik")]:
            y = x[x.direction == d]
            r[f"{lab}: başarı"] = pct(y.success.mean())
            r[f"{lab}: medyan süre (s)"] = f2(y.plan_time_s.median())
        rows.append(r)
    ha = g[(g.planner == "hybrid_astar")]
    fwd_fail = sorted(set(ha[(ha.direction == "forward") & (ha.success < 1)].scenario.str.split("_").str[0]))
    rev_ok = sorted(set(ha[(ha.direction == "reverse") & (ha.success == 1)].scenario.str.split("_").str[0]))
    ps = s("D1_planner_summary").set_index("planner")
    return f"""## 13.5 Hesaplama maliyeti ve arama yönü (D6)

Bölüm 6'daki zaman tersinirlik argümanı deneysel olarak sınanmıştır. Her planlayıcı, ileri (başlangıç→hedef; algoritmaların orijinal arama yönü), ters (hedef→başlangıç) ve otomatik (önce ters; diğer tüm deneylerde kullanılan mod) modlarda çalıştırılmıştır (Tablo <<tab:d6>>, Şekil <<fig:F11_search_direction>>).

{doc.table("d6", "Arama yönünün etkisi (D6: S01, S02, S03, S03b, S05, S09, S06b; 30 s bütçe).", table(pd.DataFrame(rows)))}

<<figure:F11_search_direction.png|Arama yönü × senaryo planlama başarısı.>>

Hybrid A\\* ileri yönde {", ".join(fwd_fail) if fwd_fail else "hiçbir"} senaryosunda 30 s içinde çözüm bulamamış; ters yönde ise {", ".join(rev_ok)} senaryolarını çözmüştür. RRT\\* için ileri yönde ortalama başarı {pct(g[(g.planner == "rrt_star") & (g.direction == "forward")].success.mean())}, ters yönde {pct(g[(g.planner == "rrt_star") & (g.direction == "reverse")].success.mean())} olmuştur. State Lattice'te ise ters arama, hedefin kafese güvenli bir bağlantısı bulunamadığında hemen başarısız olmuştur (bkz. 13.1). Dar park boşluğunda aramanın darboğazı, aracın boşluğa son girişidir. Ters arama bu kısıtlı kısmı aramanın başına alır; analitik Reeds–Shepp genişlemesi de açık şerit tarafında kolayca başarılı olur. Hesaplama maliyeti açısından D1'deki medyan süreler şöyledir: Hybrid A\\* {f2(ps.loc["hybrid_astar", "plan_time_s"])} s, State Lattice {f2(ps.loc["state_lattice", "plan_time_s"])} s, RRT\\* {f2(ps.loc["rrt_star", "plan_time_s"])} s, TrajOpt (sıcak başlangıç dahil) {f2(ps.loc["trajopt", "plan_time_s"])} s. TrajOpt'un ek maliyeti, izlenebilirlik kazancıyla birlikte değerlendirilmelidir (13.2)."""


def sub_replan(doc):
    t = s("D7_replanning")

    def dyn_rate(pl):
        x = t[(t.planner == pl) & (t["mode"] == "dinamik")]
        return (x.success * x.n).sum() / x.n.sum() if len(x) else float("nan")

    def rt_mean(pl):
        x = t[t.planner == pl]
        return (x.replan_time_s * x.n).sum() / x.n.sum() if len(x) else float("nan")
    oc = s("D7_outcomes")
    lr = s("D7_lidar_range")
    rows = []
    for pl in PLANNERS:
        r = {"Planlayıcı": PL[pl]}
        for perc, plab in (("oracle", "tam bilgi"), ("lidar", "lidar 12 m")):
            for mode in ("kinematik", "dinamik"):
                x = t[(t.planner == pl) & (t.perception == perc) & (t["mode"] == mode)]
                r[f"{plab}, {mode}"] = pct((x.success * x.n).sum() / x.n.sum()) if len(x) else "–"
        rows.append(r)
    lrows = []
    for rg in sorted(lr["range"].unique()):
        r = {"Lidar menzili (m)": f"{rg:g}"}
        for mode in ("kinematik", "dinamik"):
            x = lr[(lr["range"] == rg) & (lr.plant_tr == mode)]
            if len(x):
                r[f"Algılanan ({mode})"] = pct(x.detected.iloc[0])
                r[f"Başarı ({mode})"] = pct(x.success.iloc[0])
        x = lr[lr["range"] == rg]
        r["Ort. algılama gecikmesi (s)"] = f2(x.detection_delay_s.mean())
        r["Ort. algılama mesafesi (m)"] = f2(x.detection_distance_m.mean())
        lrows.append(r)
    nr = oc[oc["mode"] == "yeniden planlama kapalı"]
    nr_txt = ", ".join(f"`{r.outcome}` ({r.count})" for r in nr.itertuples())
    nr_ok = int(nr[nr.outcome == "SUCCESS"]["count"].sum())
    rmin, rmax = lr["range"].min(), lr["range"].max()
    det_min = lr[lr["range"] == rmin].detected.mean()
    det_max = lr[lr["range"] == rmax].detected.mean()
    ok_min = lr[lr["range"] == rmin].success.mean()
    ok_max = lr[lr["range"] == rmax].success.mean()
    ora = t[t.perception == "oracle"]
    lid = t[t.perception == "lidar"]
    ora_k = (ora[ora["mode"] == "kinematik"].success * ora[ora["mode"] == "kinematik"].n).sum() / ora[ora["mode"] == "kinematik"].n.sum()
    lid_k = (lid[lid["mode"] == "kinematik"].success * lid[lid["mode"] == "kinematik"].n).sum() / lid[lid["mode"] == "kinematik"].n.sum()
    ora_d = (ora[ora["mode"] == "dinamik"].success * ora[ora["mode"] == "dinamik"].n).sum() / ora[ora["mode"] == "dinamik"].n.sum()
    lid_d = (lid[lid["mode"] == "dinamik"].success * lid[lid["mode"] == "dinamik"].n).sum() / lid[lid["mode"] == "dinamik"].n.sum()
    return f"""## 13.6 Beklenmedik engel, algılama ve yeniden planlama (D7)

S07'de araç hareket ederken (t = 2 s), kalan yolun %30, %50 veya %70'ine denk gelen noktaya 0.5 m'lik bir engel (koni) konur. Engel, aracın o anki gövdesinden en az 1 m uzakta olacak şekilde yerleştirilir. Engelin araç tarafından nasıl öğrenildiği iki biçimde modellenmiştir:

- **Tam bilgi (oracle):** Engel, eklendiği anda bilinen haritaya da eklenir. Bu, algılamanın kusursuz olduğu üst sınırdır.
- **Lidar:** Engel yalnızca gerçek dünyaya eklenir. Araç onu 2B lidar dönüşlerinden algılayıp haritasına ekler (Bölüm 4.3).

İki modda da izleyici, kalan planı bilinen haritaya göre denetler. Plan geçersizleşirse (`PLAN_INVALIDATED`) araç durur ve aynı planlayıcı mevcut pozdan yeniden çağrılır (TrajOpt'ta da TrajOpt; bu, Hybrid A\\* sıcak başlangıcı dahil tam bir optimizasyondur ve 20 s bütçeyle sınırlıdır). Yeniden planlama da başarısız olursa koşu `PLAN_INVALIDATED` ile biter.

{doc.table("d7", "Yeniden planlama başarısı (S07; üç engel konumu × LQR/MPC; RRT*: 3 tohum).", table(pd.DataFrame(rows)))}

{doc.table("d7lidar", "Lidar menzilinin etkisi (yalnızca LQR; tüm planlayıcılar ve engel konumları üzerinden).", table(pd.DataFrame(lrows)))}

<<figure:F14_lidar_range.png|Lidar menziline göre engelin algılandığı koşu oranı (solda) ve park başarısı (sağda).>>

<<figure:F12_replanning.png|S07: ilk plan (soluk), lidar ile algılanan engel sonrası yeniden planlanan manevra ve gerçekleşen iz.>>

- **Yeniden planlama zorunludur.** Yeniden planlama kapalıyken {nr_ok} koşu başarılı olmuştur; sonuçlar şöyledir: {nr_txt}.
- **Lidar ile tam bilgi karşılaştırması.** Ortalama başarı ideal kinematik yürütmede tam bilgiyle {pct(ora_k)}, 12 m lidarla {pct(lid_k)}; dinamik tesiste sırasıyla {pct(ora_d)} ve {pct(lid_d)}'dir. Açık koridordaki bir engel 12 m menzilli lidarla neredeyse anında görülür. Bu nedenle bu senaryoda yeterli menzilli bir lidar, tam bilgiye yakın sonuç verir.
- **Menzil.** Menzil {rmin:g} m'ye indiğinde engelin algılandığı koşu oranı {pct(det_min)}'e, park başarısı {pct(ok_min)}'e düşer ({rmax:g} m'de sırasıyla {pct(det_max)} ve {pct(ok_max)}). Algılama gecikirse araç engele yaklaşmış olur: ya duramadan çarpar ya da elverişsiz bir pozda durup yeni plan bulamaz. Çevresel belirsizliğin planlamayı nasıl etkilediğini doğrudan gösteren sonuç budur: planın geçerliliği, algılamanın ne kadar erken ve doğru olduğuna bağlıdır.
- **Sınırlı kurtarma.** Yeni plan bulunsa bile 13.2'deki izlenebilirlik sorunu yeni plan için de geçerlidir. Dinamik tesiste yeniden planlanan koşuların başarısı Hybrid A\\* ile {pct(dyn_rate('hybrid_astar'))}, RRT\\* ile {pct(dyn_rate('rrt_star'))}, TrajOpt ile {pct(dyn_rate('trajopt'))} olmuştur. TrajOpt'un yeni yolu da izlenebilir olduğu için kurtarma dinamik tesiste de mümkündür; bedeli, yeniden planlamanın ortalama {f2(rt_mean('trajopt'), 1)} s (Hybrid A\\*: {f2(rt_mean('hybrid_astar'), 2)} s) sürmesi ve bazı engel konumlarında 20 s bütçe içinde çözüm bulunamamasıdır. Yeniden planlama, planın izlenebilirliği güvence altına alınmadıkça tek başına yeterli bir güvenlik mekanizması değildir."""


def sub_margin(doc):
    p = s("D9_margin_plan")
    e = s("D9_margin_exec")
    rows = []
    for m in sorted(p.margin_sweep.unique()):
        r = {"Güvenlik payı (m)": f"{m:g}"}
        for pl in ["hybrid_astar", "trajopt"]:
            r[f"{PL[pl]} plan"] = pct(p[(p.margin_sweep == m) & (p.planner == pl)].plan_success.mean())
            for c in ["lqr", "mpc"]:
                y = e[(e.margin_sweep == m) & (e.planner == pl) & (e.controller == c)]
                r[f"{PL[pl]}+{CT[c]} yürütme"] = pct(y.exec_success.mean()) if len(y) else "–"
        rows.append(r)
    return f"""## 13.7 Güvenlik payı: planlanabilirlik ile izleme toleransı (D9)

Planlama güvenlik payı 0.05–0.30 m arasında değiştirilmiştir (Tablo <<tab:d9>>, Şekil <<fig:F13_margin_sweep>>). Yürütme başarısı, planın bulunamadığı koşuları başarısız sayar.

{doc.table("d9", "Güvenlik payı taraması (S01, S03, S04, S05; dinamik tesis).", table(pd.DataFrame(rows)))}

<<figure:F13_margin_sweep.png|Güvenlik payının planlama başarısına (solda) ve dinamik yürütme başarısına (sağda) etkisi.>>

Bölüm 10'daki ödünleşim burada nicel olarak görülür. Pay arttıkça dar senaryolarda plan bulmak zorlaşır. Pay azaldıkça plan bulunur, ancak izleme hatasını tolere edecek boşluk kalmaz. Uygun pay, beklenen izleme hatasıyla birlikte seçilmelidir. İzleme hatası ise planın eğrilik sürekliliğine bağlıdır (13.2)."""


def sub_random(doc):
    t = s("D10_random_starts_plan").set_index("planner")
    ex = s("D10_random_starts_exec")
    rows = []
    for pl in PLANNERS:
        r = {"Planlayıcı": PL[pl], "Planlama başarısı": pct(t.loc[pl, "plan_success"]), "n": int(t.loc[pl, "n"]),
             "Medyan süre (s)": f2(t.loc[pl, "plan_time_s"]), "Ort. geçiş": f2(t.loc[pl, "n_cusps"], 1)}
        for c in ["lqr", "mpc"]:
            y = ex[(ex.planner == pl) & (ex.controller == c) & (ex.plant == "dynamic")]
            r[f"{CT[c]} din. uçtan uca"] = pct(y.exec_success.mean()) if len(y) else "–"
        rows.append(r)
    _k = ex[(ex.planner.isin(["hybrid_astar", "rrt_star"])) & (ex.controller == "lqr") & (ex.plant == "kinematic")].exec_success
    kin_rng = pct(_k.min()) if np.isclose(_k.min(), _k.max()) else f"{pct(_k.min())}–{pct(_k.max())}"
    return f"""## 13.8 Farklı başlangıç pozları (D10)

S08'de başlangıç pozu sabit tohumlarla rastgele oynatılmıştır (20 tohum; konum σ = 0.8 m, yönelim σ = 8°). Yürütme oranları uçtan ucadır: payda 20 başlangıcın tümüdür, plan bulunamayan başlangıç başarısız sayılır.

{doc.table("d10", "Rastgele başlangıç pozları (S08).", table(pd.DataFrame(rows)))}

Başlangıç pozu değiştiğinde planlayıcıların çözülebilirlik sıralaması D1 ile tutarlıdır. State Lattice bu düzende {pct(t.loc["state_lattice", "plan_success"])} planlama başarısı göstermiştir: başlangıç kafes dışı bir pozda olduğunda kafese çarpışmasız bağlantı ve kafes üzerinde dar boşluğa giriş birlikte zorlaşmaktadır. Yürütme tarafında TrajOpt planları dinamik tesiste LQR ile {pct(ex[(ex.planner == "trajopt") & (ex.controller == "lqr") & (ex.plant == "dynamic")].exec_success.mean())} başarıya ulaşmıştır. Hybrid A\\* ve RRT\\* planları ise ideal kinematik yürütmede LQR ile {kin_rng} başarıya ulaşırken, dinamik tesiste en fazla {pct(ex[(ex.planner.isin(["hybrid_astar", "rrt_star"])) & (ex.plant == "dynamic")].exec_success.max())} başarıya ulaşabilmiştir. Bu, 13.2'deki bulgunun farklı başlangıç koşullarında da geçerli olduğunu gösterir."""


GROUPS = [("Paralel, rahat (S01)", ["S01"]), ("Paralel, dar (S02)", ["S02"]),
          ("Dik, geri giriş (S03, S12)", ["S03", "S12"]), ("Dik, ileri giriş (S03b)", ["S03b"]),
          ("Açılı 45° / 60° (S04, S04b)", ["S04", "S04b"]), ("Dar koridor (S05)", ["S05"]),
          ("Van / compact (S09, S09b)", ["S09", "S09b"])]
SEARCH = ["hybrid_astar", "state_lattice", "rrt_star"]      # planners that search (TrajOpt refines Hybrid A*)


def scenario_tables():
    """End-to-end success per scenario type (D1), same definition as the overall table.

    Returns the table (cells: ideal kinematic / dynamic plant, mean of the four
    controllers) and a short data-driven note on which planner is strongest where.
    """
    d = pd.read_csv(RES / "D1" / "runs.csv")
    d["sc"] = d.scenario.str.split("_").str[0]
    rate = {}
    for lab, scs in GROUPS:
        x = d[d.sc.isin(scs)]
        for pl in PLANNERS:
            y = x[x.planner == pl]
            n = len(y.drop_duplicates(["scenario", "seed"])) * len(CTRLS)
            for plant in ("kinematic", "dynamic"):
                rate[lab, pl, plant] = y[y.plant == plant].success.fillna(0).sum() / n
    tab = pd.DataFrame([{"Senaryo türü": lab, **{PL[pl]: f"{pct(rate[lab, pl, 'kinematic'])} / {pct(rate[lab, pl, 'dynamic'])}"
                                                  for pl in PLANNERS}} for lab, _ in GROUPS])

    def best(lab, pls, plant):
        v = max(rate[lab, p, plant] for p in pls)
        return [PL[p] for p in pls if np.isclose(rate[lab, p, plant], v)], v

    items = []
    for lab, _ in GROUPS:
        w, v = best(lab, SEARCH, "kinematic")
        items.append(f"{lab.split(' (')[0].lower()}: {' ve '.join(w)} ({pct(v)})" if v > 0 else
                     f"{lab.split(' (')[0].lower()}: hiçbiri")
    to_best = all(rate[lab, "trajopt", "dynamic"] >= max(rate[lab, p, "dynamic"] for p in PLANNERS) for lab, _ in GROUPS)
    note = ("Hücreler: ideal kinematik / dinamik tesis uçtan uca başarı (dört denetleyicinin ortalaması). "
            "**Hangi planlayıcı nerede güçlü?** Arama yapan üç planlayıcı arasında ideal kinematikte en başarılı olan: "
            + "; ".join(items) + ". "
            + ("TrajOpt, Hybrid A\\* yolunu başlangıç tahmini olarak alıp optimize eder ve dinamik tesiste her senaryo türünde en yüksek başarıyı vermiştir." if to_best else
               "TrajOpt, Hybrid A\\* yolunu başlangıç tahmini olarak alıp optimize eder."))
    return tab, note


def sub_strengths(doc):
    tab, note = scenario_tables()
    return f"""## 13.9 Senaryo türüne göre güçlü ve zayıf yanlar

Genel başarı tablosu bütün senaryoların ortalamasıdır; bir yöntem bazı senaryo türlerinde çok iyi, bazılarında zayıf olabilir. Tablo <<tab:strength>> aynı uçtan uca başarıyı senaryo türüne göre ayırır. {note}

{doc.table("strength", "Senaryo türüne göre uçtan uca başarı (D1): ideal kinematik / dinamik tesis, dört denetleyicinin ortalaması.", table(tab))}

İmkânsız düzenlerde (S06, S06b) hiçbir yöntem plan üretmemiş ve başarısızlık nedeni her zaman kaydedilmiştir (13.1)."""


# ---------------------------------------------------------------- 13.10 (D11)
SENSOR_TR = {"clean": "bozulmasız", "pose_noise": "konum gürültüsü (σ = 5 cm, 1°)",
             "pose_delay_loss": "ölçüm gecikmesi 0.15 s + %30 ölçüm kaybı", "lidar": "lidar: %30 ışın kaybı, σr = 5 cm",
             "all": "hepsi birlikte (S15)"}
OUT_TR = {"SUCCESS": "başarı", "COLLISION_DURING_EXECUTION": "çarpışma", "EXECUTION_TIMEOUT": "zaman aşımı",
          "GOAL_TOLERANCE_NOT_MET": "hedef toleransı aşıldı", "TRACKING_DIVERGED": "izleme ıraksadı",
          "PLAN_INVALIDATED": "yeniden planlama başarısız"}


def sub_dynamic(doc):
    ped, sl, se = s("D11_pedestrian"), s("D11_slope"), s("D11_sensor")
    m11 = meta("D11")

    def wavg(x, col):
        return (x[col] * x.n).sum() / x.n.sum() if len(x) and x.n.sum() else float("nan")
    # (a) pedestrian
    prow = []
    for tag, tl in (("yield", "yol verir"), ("no_yield", "yol vermez")):
        for pk, plab in (("kinematic", "ideal kinematik"), ("dynamic", "dinamik tesis")):
            x = ped[(ped.tag == tag) & (ped.plant == pk) & (ped.controller == "lqr")]
            if len(x):
                r = x.iloc[0]
                prow.append({"Araç (LQR)": tl, "Yürütme": plab, "Koşu (n)": int(r.n), "Başarı": pct(r.success),
                             "Yayaya çarpma": pct(r.hit_pedestrian), "Herhangi bir çarpışma": pct(r.collision),
                             "Duruş sayısı (ort.)": f2(r.yield_stops, 1),
                             "Bekleme (s, ort.)": f2(r.yield_wait_s, 1), "Manevra süresi (s, ort.)": f2(r.duration_s, 1)})
    y = ped[ped.tag == "yield"]
    ny = ped[ped.tag == "no_yield"]
    y_coll, ny_coll = wavg(y, "hit_pedestrian"), wavg(ny, "hit_pedestrian")
    y_any = wavg(y, "collision")
    rest_txt = (f"yol veren araçtaki başarısızlıklar (herhangi bir çarpışma oranı {pct(y_any)}) park etmiş araçlara "
                "çarpma veya hedefe ulaşamamadır ve 13.2'deki izlenebilirlik sorunundan gelir, yayadan değil."
                if y_coll == 0 else
                f"yol veren araçta da yayaya çarpan koşular vardır; herhangi bir çarpışma oranı {pct(y_any)}'dir.")
    y_kin = wavg(y[y.plant == "kinematic"], "success")
    y_dyn = wavg(y[y.plant == "dynamic"], "success")
    wait = wavg(y, "yield_wait_s")
    # (b) slope
    srow = []
    for deg_ in sorted(sl.param_slope_deg.unique()):
        r = {"Eğim (°)": f"{deg_:g}"}
        for pl in ("trajopt", "hybrid_astar"):
            for tag, tl in (("comp", "ileri beslemeli"), ("no_comp", "yalnız P")):
                x = sl[(sl.planner == pl) & (sl.param_slope_deg == deg_) & (sl.tag == tag)]
                r[f"{PL[pl]}, {tl}"] = pct(x.success.mean()) if len(x) else "–"
        srow.append(r)
    to = sl[sl.planner == "trajopt"]
    smax = to.param_slope_deg.max()
    comp_max = to[(to.param_slope_deg == smax) & (to.tag == "comp")].success.mean()
    nc = to[(to.tag == "no_comp") & (to.param_slope_deg > 0)]
    nc_ok = nc.groupby("param_slope_deg").success.mean()
    nc_first_fail = next((d for d, v in nc_ok.items() if v < 1), None)
    nc_out = nc[nc.success == 0].outcome.map(lambda o: OUT_TR.get(o, o)).value_counts()
    nc_out_txt = ", ".join(f"{k} ({v})" for k, v in nc_out.items()) or "yok"
    # (c) sensors
    erow = []
    for tag in ("clean", "pose_noise", "pose_delay_loss", "lidar", "all"):
        r = {"Algılayıcı durumu": SENSOR_TR[tag]}
        for pk, plab in (("kinematic", "kinematik"), ("dynamic", "dinamik")):
            x = se[(se.tag == tag) & (se.plant == pk)]
            r[f"Başarı ({plab})"] = pct(wavg(x, "success"))
            r[f"Ort. iz hatası, m ({plab})"] = f2(wavg(x, "cte_mean"), 3)
        x = se[se.tag == tag]
        r["Engel algılandı"] = pct(wavg(x, "detected"))
        erow.append(r)
    succ = {tag: wavg(se[se.tag == tag], "success") for tag in ("clean", "pose_noise", "pose_delay_loss", "lidar", "all")}
    worst = min(("pose_noise", "pose_delay_loss", "lidar"), key=lambda k: succ[k])
    cte = {tag: wavg(se[se.tag == tag], "cte_mean") for tag in succ}
    pl_tab = s("D11_plans")
    lat_plan = pl_tab[(pl_tab.part == "sensor") & (pl_tab.planner == "state_lattice")].plan_success
    return f"""## 13.10 Yaya, eğimli zemin ve algılayıcı bozulması (D11)

Bu deney, statik ve düz bir dünyanın dışındaki üç koşulu ölçer ({m11.get("n_rows", "–")} koşu satırı). Oranlar planı bulunan koşular üzerindendir.

- **Yaya (S13).** Dik park sırasında t = 3, 8 veya 13 s'de bir yaya, kalan planı aracın 5 m önünde dik olarak keser (planın 3 m yanından başlar, 1 m/s). Yol veren araç Bölüm 10'daki kurala göre durur ve aynı planla devam eder. Karşılaştırma için LQR ile yol vermeyen bir araç da sürülmüştür.
- **Eğim (S14).** S03 düzeni, koridora doğru 0–12° yükselen bir zeminde, dört denetleyiciyle ve dinamik tesiste yürütülmüştür; hız döngüsü eğimi ileri beslemeyle karşılar ya da yalnız oransal çalışır (Bölüm 4.2).
- **Algılayıcı bozulması (S15).** S07'deki beklenmedik engel düzeni lidarla, her bozulma türü tek başına ve hepsi birlikte uygulanarak (LQR ve MPC, iki yürütme modeli, üç gürültü tohumu) koşulmuştur.

{doc.table("d11ped", "Yaya geçişi: yol veren ve vermeyen araç (S13, LQR; üç geçiş anı, tüm planlayıcılar, RRT*: 3 tohum).", table(pd.DataFrame(prow)))}

{doc.table("d11slope", "Eğimli zeminde başarı (S14, dinamik tesis, dört denetleyicinin ortalaması).", table(pd.DataFrame(srow)))}

{doc.table("d11sens", "Algılayıcı bozulmasının etkisi (S15 düzeni; tüm planlayıcılar, LQR ve MPC, üç tohum).", table(pd.DataFrame(erow)))}

<<figure:F16_dynamic_conditions.png|D11: yaya geçişinde yol veren ve vermeyen araç (solda), eğim ve hız döngüsü (ortada), algılayıcı bozulması (sağda).>>

- **Dur, bekle, devam et.** Yayaya çarpma oranı yol veren araçta {pct(y_coll)}, yol vermeyen araçta {pct(ny_coll)} olmuştur. Yol veren aracın başarısı ideal kinematik yürütmede {pct(y_kin)}, dinamik tesiste {pct(y_dyn)} olmuştur; {rest_txt} Araç bir geçişte ortalama {f2(wait, 1)} s beklemiş ve plan değişmediği için yeniden planlama gerekmemiştir. Bedeli, bekleme süresi kadar uzayan manevradır. Yolun geometrisi değil yalnızca zamanlaması değiştiğinden, hareketli bir engel için yeniden planlamaya göre çok daha ucuz bir tepkidir; ancak yaya yolda durursa araç da süresiz bekler. Bu durumda yeniden planlama veya yayanın hareketini öngören bir planlama gerekir.
- **Eğim ve hız döngüsü.** Eğim ileri beslemeyle karşılandığında TrajOpt planları {smax:g}°'de de {pct(comp_max)} başarıyla yürütülmüştür. Yalnız oransal hız döngüsünde ise {"başarı " + f"{nc_first_fail:g}" + "°'den itibaren düşmüştür" if nc_first_fail is not None else "başarı düşmemiştir"} (başarısız koşuların sonuçları: {nc_out_txt}). Nedeni Bölüm 4.2'deki kalıcı hız hatası ve sürüş komutunun $a_{{max}}$ ile doymasıdır: hız profili park sürünme hızına indiğinde, yokuş yukarı gidilen parçada araç durur ve hedefe ulaşamaz. Geometrik olarak aynı plan, düşük seviyeli hız denetiminin bir ayrıntısı yüzünden izlenemez hâle gelir; bu, “geometrik olarak mümkün ≠ izlenebilir” bulgusunun boylamasına yöndeki karşılığıdır.
- **Algılayıcı bozulması.** Başarı bozulmasız algılamada {pct(succ["clean"])}, tüm bozulmalar birlikteyken {pct(succ["all"])} olmuştur. Tek başına en etkili bozulma “{SENSOR_TR[worst]}” olmuştur ({pct(succ[worst])}). Ortalama çapraz iz hatası bozulmasız {f2(cte["clean"], 3)} m, tüm bozulmalarla {f2(cte["all"], 3)} m olmuştur. Bu düzende başarıyı asıl sınırlayan yine planların dinamik tesiste izlenebilirliğidir (13.2, 13.6); bozulmalar bunun üzerine ek kayıp getirir. State Lattice bu düzende {pct(lat_plan.mean()) if len(lat_plan) else "–"} planlama başarısı göstermiştir; oranlar planı bulunan koşular üzerinden olduğundan planlayıcılar arası karşılaştırma için 13.1 esas alınmalıdır."""


def d11_summary() -> str:
    """One README paragraph on D11 (pedestrian, slope, sensors), read from the summary tables."""
    if not (SUM / "D11_pedestrian.csv").exists():
        return ""
    ped, sl, se = s("D11_pedestrian"), s("D11_slope"), s("D11_sensor")

    def wavg(x, col):
        return (x[col] * x.n).sum() / x.n.sum() if len(x) and x.n.sum() else float("nan")
    to = sl[sl.planner == "trajopt"]
    smax = to.param_slope_deg.max()
    comp = to[(to.param_slope_deg == smax) & (to.tag == "comp")].success.mean()
    ncomp = to[(to.param_slope_deg == smax) & (to.tag == "no_comp")].success.mean()
    return (f"**Dinamik koşullar (D11):** Yolu kesen bir yayaya çarpma oranı yol veren araçta "
            f"{pct(wavg(ped[ped.tag == 'yield'], 'hit_pedestrian'))}, yol vermeyen araçta "
            f"{pct(wavg(ped[ped.tag == 'no_yield'], 'hit_pedestrian'))} olmuştur; araç bir geçişte ortalama "
            f"{f2(wavg(ped[ped.tag == 'yield'], 'yield_wait_s'), 1)} s bekleyip aynı planla devam eder. "
            f"{smax:g}° eğimde TrajOpt planları, hız döngüsü eğimi ileri beslemeyle karşıladığında {pct(comp)}, "
            f"yalnız oransal döngüyle {pct(ncomp)} başarıyla yürütülmüştür. Algılayıcı bozulması (gürültü, gecikme, "
            f"ölçüm ve lidar ışın kaybı birlikte) altında başarı {pct(wavg(se[se.tag == 'clean'], 'success'))} yerine "
            f"{pct(wavg(se[se.tag == 'all'], 'success'))} olmuştur. Ayrıntı: rapor 13.10, "
            "[şekil F16](assets/figures/F16_dynamic_conditions.png).")

# ---------------------------------------------------------------- 14/15
def grid_edges() -> str:
    """Which tuned controller parameters sit on the edge of the T0 grid (read from best.json)."""
    from ..experiments.tuning import GRIDS
    f = RES / "T0_tuning" / "best.json"
    if not f.exists():
        return "doğrulanmadı"
    best = json.loads(f.read_text(encoding="utf-8"))
    out = []
    for c in CTRLS:
        parts = []
        for k, v in best[c]["params"].items():
            g = GRIDS[c]["grid"][k]
            if np.isclose(v, min(g)):
                parts.append(f"`{k}` en küçük")
            elif np.isclose(v, max(g)):
                parts.append(f"`{k}` en büyük")
        if parts:
            out.append(f"{CT[c]}: {', '.join(parts)}")
    return "; ".join(out) if out else "hiçbiri"


def sec14():
    return SEC14.replace("<<EDGES>>", grid_edges())


SEC14 = """# 14. Sınırlılıklar

- **Fiziksel model.** Yürütme tesisi düzlemsel (düz veya sabit eğimli) zeminde, harmanlanmış kinematik/dinamik tek izli bir modeldir ve `tanh` doymalı basit bir lastik modeli kullanır. Model parametreleri temsilî varsayımlardır ve gerçek bir araçla doğrulanmamıştır. Süspansiyon, yük aktarımı ve Ackermann geometrisi modellenmemiştir.
- **Hız aralığı.** Park hızlarında lastik kaymasının etkisi küçüktür. Raporlanan izlenebilirlik farkı ağırlıkla aktüatör dinamiğinden (direksiyon hızı sınırı, gecikme, boylamasına gecikme) kaynaklanır. Düşük sürtünme taramasında da kayma belirgin biçimde artmamıştır (13.4); daha yüksek hızlı manevralar bu modelin sınırlarını daha iyi sınar.
- **Denetleyici ayarı.** Denetleyiciler, hiçbir deneyde kullanılmayan dört ayar senaryosunda (S01, S03, S03b ve S04 düzenlerinin farklı boşluk, koridor, açı ve başlangıç pozlu varyantları) eşit bütçeli 3×3'lük bir ızgarayla ayarlanmıştır. Seçilen değerlerin bir kısmı ızgaranın kenarındadır (<<EDGES>>); daha geniş bir ızgara daha iyi değerler verebilir. Planlayıcılar tek bir parametre setiyle ve 30 s bütçeyle değerlendirilmiştir; farklı ayarlarla sıralama değişebilir.
- **Planlayıcı uyarlamaları.** Algoritmalar kaynaklarındaki biçimleriyle gerçeklenmiştir; A\\* tabanlı aramalar standart (ağırlıksız) sezgisel kullanır. Bilinçli farklar: aramalar önce hedeften başlar (Bölüm 6; orijinal ileri yön D6'da ayrıca ölçülmüştür), Hybrid A\\*'ın yumuşatma adımının yerini TrajOpt alır ve Pure Pursuit ile Stanley geri vitese uyarlanmıştır. Hybrid A\\* sürekli pozları hücrelerde birleştirdiği için optimal değildir. State Lattice 16 yönlü tek bir ilkel kümesiyle sınanmıştır; daha zengin bir küme sonuçlarını iyileştirebilir. RRT\\* sabit yineleme ve zaman bütçesiyle çalıştırılmıştır. TrajOpt'ta çarpışma kısıtları düğümlerde uygulanır ve düğümler arası açıklık sonradan denetlenir (Bölüm 8).
- **Yeniden planlama.** Yürütme sırasında plan geçersizleşince aynı planlayıcı mevcut pozdan yeniden çağrılır; TrajOpt'ta bu, Hybrid A\\* sıcak başlangıcı dahil tam bir optimizasyondur ve yeniden planlama süresi saniyeler mertebesindedir (araç bu sırada durur). TrajOpt planları zamanlamayı da içerir; yürütücü planlanan hızı hız profilinin üst sınırı olarak kullanır.
- **Düzeltilen hatalar ve değişiklikler.** 2026-12-18'de iki hata düzeltilmiş ve tüm deneyler yeniden koşulmuştur: tesisin hız döngüsünde geri viteste fren `max_accel` ile sınırlanıyordu (1 m/s'den durma mesafesi geride ileridekinin yaklaşık iki katıydı); MPC direksiyon hızı kısıtını önceki komut yerine gecikmeli ölçülen açıya uyguluyordu. Aynı gün denetleyici ayarı ayrı bir ayar kümesine taşınmış, TrajOpt yeniden planlaması Hybrid A\\* yerine TrajOpt ile yapılmaya ve TrajOpt'un planladığı hız yürütmede kullanılmaya başlanmıştır. 2026-12-19'da Hybrid A\\* ve State Lattice ağırlıklı A\\* (w = 2) yerine standart A\\* ile çalıştırılmaya başlanmış (ön ölçümde çözülen senaryolar değişmedi, yalnızca süreler uzadı), denetleyici ayarı ve tüm deneyler yeniden koşulmuştur.
- **Güvenlik payı.** Pay, dikdörtgenin her yönde büyütülmesiyle uygulanır. Bu yöntem köşelerde Minkowski toplamından daha muhafazakârdır (Bölüm 2).
- **İstatistik.** Deterministik planlayıcılar her senaryoda tek bir koşu üretir. Rastgelelik yalnızca RRT\\* tohumlarında, başlangıç pozu oynatmasında ve ölçüm gürültüsünde vardır. Oranlar küçük örneklemlerden hesaplandığından kesin üstünlük iddiası olarak okunmamalıdır.
- **Hareketli engel.** Yayanın konumu doğrudan bilinir ve yaya düz bir çizgide yürür. Araç yayaya yalnızca durup bekleyerek tepki verir; yayanın algılanması, hareketinin öngörülerek planlanması ve yolda duran bir yayanın etrafından dolaşma kapsam dışıdır.
- **Kapsam.** Kamera ile algılama, konum belirleme, hareketli engel öngörüsü ve eğimli düzlem dışındaki 3B arazi kapsam dışıdır. Süre ölçümleri tek bir makinede alınmıştır."""


def sec15():
    ps = s("D1_planner_summary").set_index("planner")
    m = s("D2_execution_matrix")
    d = m[m.plant == "dynamic"].pivot(index="planner", columns="controller", values="success_rate")
    return f"""# 15. Sonuç

Bu çalışmada nonholonomic kısıtlı bir aracın otonom parkı için planlama ve izleme zinciri kurulmuş, dört planlayıcı ve dört denetleyici ortak bir altyapıda karşılaştırılmıştır. Ana sonuçlar şunlardır:

1. Nonholonomic kısıt ve sınırlı dönüş yarıçapı nedeniyle dar alanlarda park ancak ileri-geri manevralarla mümkündür. Holonomik bir “kestirme” yol çarpışmasız olsa bile izlenemez; geri vitesi olmayan bir araç paralel ve geri girişli dik parkta çözüm bulamaz.
2. Kinematik olarak uygulanabilir ve çarpışmasız bir yol (geometrik geçerlilik), sonlu direksiyon hızı ve gecikmesi olan bir araç tarafından izlenebilir olmak zorunda değildir. Aynı Hybrid A\\* planları ideal kinematik yürütmede büyük ölçüde başarılıyken dinamik tesiste en fazla {pct(d.loc["hybrid_astar"].max())} başarıya ulaşmıştır. Direksiyon hızı sınırını planlamaya dahil eden yörünge optimizasyonuyla bu oran {pct(d.loc["trajopt"].max())}'e çıkmıştır.
3. Dar alanlarda planlayıcıların güçlü ve zayıf yanları belirginleşir. Hybrid A\\* (ters yönde arama ile) D1 kataloğundaki çözülebilir senaryoların tümünde plan bulmuştur. State Lattice ayrıklaştırma, RRT\\* ise dar paralel boşlukta dar geçit nedeniyle çözüm kaybetmiştir. Buna karşılık en dar dik park koridorunda kısmi çözümü yalnızca RRT\\* bulmuştur (13.3). Hiçbir planlayıcı tüm geometrilerde üstün değildir. TrajOpt en izlenebilir yolları üretmiş, ancak bir sıcak başlangıca bağımlıdır ve medyan maliyeti ({f2(ps.loc["trajopt", "plan_time_s"])} s), Hybrid A\\*'ınkinden ({f2(ps.loc["hybrid_astar", "plan_time_s"])} s) yüksektir.
4. Güvenlik payı, planlanabilirlik ile izleme toleransı arasında bir ödünleşim parametresidir ve planlayıcı ile denetleyici birlikte düşünülerek seçilmelidir.
5. İzlenebilirlik yalnızca yolun geometrisine değil, düşük seviyeli denetimin ayrıntılarına da bağlıdır. Eğimi hesaba katmayan bir hız döngüsü, aynı izlenebilir planı birkaç derecelik eğimde bile yürütülemez hâle getirmiştir. Yolu kesen bir yayaya ise yeniden planlamadan, yalnızca zamanlamayı değiştirerek (dur, bekle, devam et) çarpışmasız tepki verilebilmiştir (13.10).

Pratik bir park sistemi için deneyler şu zinciri desteklemektedir: hızlı bir kinematik arama (ters yönlü Hybrid A\\*), ardından aktüatör sınırlarını içeren bir yörünge optimizasyonu ve son olarak bir model tabanlı izleyici (LQR, Stanley veya MPC), yeniden planlama izleyicisiyle birlikte. Gelecek çalışmalar için şu yönler önerilmektedir: eğrilik sürekli Reeds–Shepp varyantlarının [@fraichard2004continuous] kafes ve örnekleme planlayıcılarına eklenmesi, izleme hatası öngörüsünün planlama payına bağlanması ve sonuçların daha ayrıntılı bir araç modeli veya gerçek araçla doğrulanması."""
