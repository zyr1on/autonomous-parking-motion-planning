"""Build references/references.bib, references/references.md and
references/source_map.md from sources.yaml + crossref_cache.json + notes.yaml.

    python -m autopark.report.refbuild
"""
from __future__ import annotations

import json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[3]
REF = ROOT / "references"

TOPICS = {
    "cspace": "Configuration Space",
    "nonholonomic": "Nonholonomic kısıtlar, Reeds–Shepp ve Dubins eğrileri",
    "vehicle_model": "Kinematik ve dinamik araç (bisiklet) modelleri, lastik modeli",
    "hybrid_astar": "Hybrid A* ve arama tabanlı planlama",
    "lattice": "Motion primitives ve State Lattice",
    "sampling": "Örnekleme tabanlı planlama (RRT, RRT*, PRM)",
    "trajopt": "Trajectory optimization ve optimizasyon tabanlı çarpışma kaçınma",
    "control": "Geri beslemeli yol izleme (Pure Pursuit, Stanley, LQR, MPC)",
    "survey": "Derlemeler (survey)",
    "software": "Yazılım ve referans kod",
}
MANUAL_TOPIC = {"dolgov2008practical": "hybrid_astar", "lavalle1998rrt": "sampling",
                "lavalle2006planning": "cspace", "coulter1992implementation": "control",
                "snider2009automatic": "control", "brockett1983asymptotic": "control",
                "rawlings2017model": "control", "sakai2018pythonrobotics": "software"}
SECTIONS = {
    "R1": "Giriş ve problem tanımı", "R2": "Configuration Space", "R3": "Nonholonomic kısıtlar",
    "R4": "Kinematik ve dinamik bisiklet modeli", "R5": "Motion primitives ve state lattice",
    "R6": "Hybrid A*", "R7": "Örnekleme tabanlı planlama", "R8": "Trajectory optimization",
    "R9": "Geri besleme denetimi", "R10": "Planlayıcı–denetleyici etkileşimi",
    "R11": "Hesaplama maliyeti ve geometrik uygulanabilirlik", "R12": "Deney tasarımı ve metrikler",
}


# Crossref records with incomplete/misspelled author lists (checked against the publisher page)
AUTHOR_FIX = {"lamiraux2001smooth": ["F. Lamiraux", "J.-P. Laumond"],
              "lozano1983spatial": ["T. Lozano-P{\\'e}rez"]}


def _bib_escape(s: str) -> str:
    return s.replace("&amp;#x00E9;", "{\\'e}").replace("&", "\\&")


def build():
    src = yaml.safe_load((REF / "sources.yaml").read_text(encoding="utf-8"))
    cache = json.loads((REF / "crossref_cache.json").read_text(encoding="utf-8"))
    notes = yaml.safe_load((REF / "notes.yaml").read_text(encoding="utf-8"))
    entries = []
    for e in src:
        m = cache[e["doi"]]
        entries.append({"key": e["key"], "topic": e["topic"], "doi": e["doi"], "cr": m,
                        "status": "doğrulandı (Crossref DOI kaydı)" if m.get("ok") else "doğrulanmadı"})
    for k, n in notes.items():
        if "manual" in n:
            entries.append({"key": k, "topic": MANUAL_TOPIC[k], "manual": n["manual"],
                            "status": "doğrulandı (web: yayıncı/kurum sayfası)"})
    keys = {e["key"] for e in entries}
    missing = keys - set(notes)
    assert not missing, f"notes missing for {missing}"
    # ---------------- bib
    bib = []
    for e in sorted(entries, key=lambda x: x["key"]):
        if "manual" in e:
            m = dict(e["manual"])
            typ = m.pop("type")
            fields = {k: str(v) for k, v in m.items()}
        else:
            c = e["cr"]
            typ = {"journal-article": "article", "proceedings-article": "inproceedings",
                   "book": "book", "monograph": "book", "edited-book": "book"}.get(c["type"], "misc")
            fields = {"title": _bib_escape(c["title"]), "year": str(c["year"]), "doi": e["doi"]}
            auth = c["authors"] or []
            auth = AUTHOR_FIX.get(e["key"], auth)
            if auth:
                fields["author"] = " and ".join(auth)
            elif c.get("editors"):
                fields["editor"] = " and ".join(c["editors"])
            if typ == "article":
                fields["journal"] = _bib_escape(c["container"])
            elif typ == "inproceedings":
                fields["booktitle"] = _bib_escape(c["container"])
            else:
                fields["publisher"] = c.get("publisher") or ""
                if c.get("container"):
                    fields["series"] = c["container"]
            for f in ("volume", "issue", "page"):
                if c.get(f):
                    fields[{"issue": "number", "page": "pages"}.get(f, f)] = str(c[f]).replace("-", "--")
        oa = notes[e["key"]].get("oa")
        if oa:
            fields["url"] = oa
        body = ",\n".join(f"  {k} = {{{v}}}" for k, v in fields.items())
        bib.append(f"@{typ}{{{e['key']},\n{body}\n}}")
    (REF / "references.bib").write_text("\n\n".join(bib) + "\n", encoding="utf-8")
    # ---------------- md
    def cite(e):
        if "manual" in e:
            m = e["manual"]
            where = m.get("booktitle") or m.get("publisher") or m.get("institution") or m.get("howpublished")
            num = f", {m['number']}" if m.get("number") else ""
            return f"{m['author'].replace(' and ', ', ')}, “{m['title']},” {where}{num}, {m['year']}."
        c = e["cr"]
        auth = AUTHOR_FIX.get(e["key"], c["authors"])
        a = ", ".join(auth) if auth else "(ed.) " + ", ".join(c.get("editors") or [])
        vol = f", vol. {c['volume']}" if c.get("volume") else ""
        no = f", no. {c['issue']}" if c.get("issue") else ""
        pp = f", pp. {c['page']}" if c.get("page") else ""
        cont = c["container"] or c.get("publisher") or ""
        return f"{a}, “{_bib_escape(c['title']).replace(chr(92), '')},” *{cont}*{vol}{no}{pp}, {c['year']}. DOI: [{e['doi']}](https://doi.org/{e['doi']})"
    lines = ["# Kaynaklar", "",
             "Bu dosya `python -m autopark.report.refbuild` ile `sources.yaml`, `crossref_cache.json` ve `notes.yaml` "
             "dosyalarından otomatik üretilir; elle düzenlemeyin.", "",
             "**Doğrulama yöntemi.** DOI'si olan her kayıt Crossref API'sinden sorgulanmış, dönen başlık/yazar/yıl/"
             "yayın bilgisi `crossref_cache.json` dosyasına kaydedilmiştir (`python -m autopark.report.refcheck`). "
             "DOI'si olmayan kayıtlar (kitap, teknik rapor, arXiv) yayıncı veya kurum sayfasından web aramasıyla "
             "doğrulanmıştır. Bir kaydın *içeriğine* ilişkin her iddia, PDF'ler okunduktan sonra yeniden kontrol "
             "edilecektir (bkz. `source_map.md`).", "",
             f"Toplam {len(entries)} kaynak; doğrulanamayan kaynak: "
             f"{sum('doğrulanmadı' == e['status'] for e in entries)}.", ""]
    for t, title in TOPICS.items():
        es = [e for e in entries if e["topic"] == t]
        if not es:
            continue
        lines += [f"## {title}", ""]
        for e in sorted(es, key=lambda x: x["key"]):
            n = notes[e["key"]]
            oa = f" — Açık erişim/PDF: <{n['oa']}>" if n.get("oa") else ""
            lines.append(f"- **[{e['key']}]** {cite(e)}  \n  *Neden önemli:* {n['note']}  \n"
                         f"  *Durum:* {e['status']}{oa}  \n  *Raporda:* "
                         + ", ".join(f"{s} ({SECTIONS.get(s, s)})" for s in n["sec"]))
        lines.append("")
    lines += ["## Referans depo: PythonRobotics", "",
              "- Depo: <https://github.com/AtsushiSakai/PythonRobotics> — Lisans: MIT "
              "(LICENSE dosyası okunarak doğrulandı: “Copyright (c) 2016 - now Atsushi Sakai and other contributors”).",
              "- Kullanım biçimi: kod **kopyalanmadı**. Yalnızca `PathPlanning/ReedsSheppPath/reeds_shepp_path_planning.py` "
              "geçici bir klasöre indirilip kendi Reeds–Shepp gerçeklememizle 1000 rastgele sorguda uzunluk karşılaştırması "
              "yapıldı (`tests/dev/compare_pythonrobotics_rs.py`, sonuç: `docs/verification/reeds_shepp_vs_pythonrobotics.json`).",
              "- İlgili algoritma sayfaları (URL'lerin erişilebilirliği doğrulandı):",
              "  - Hybrid A*: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/HybridAStar> — ilgili makale: [dolgov2010path]",
              "  - State Lattice: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/StateLatticePlanner> — ilgili makaleler: [pivtoraiko2009differentially], [kelly2003reactive]",
              "  - RRT* + Reeds–Shepp: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/RRTStarReedsShepp> — ilgili makale: [karaman2011sampling]",
              "  - Reeds–Shepp: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/ReedsSheppPath> — ilgili makale: [reeds1990optimal]",
              "  - Dubins: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/DubinsPath> — ilgili makale: [dubins1957curves]",
              "  - Pure Pursuit: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/pure_pursuit> — ilgili rapor: [coulter1992implementation]",
              "  - Stanley: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/stanley_control> — ilgili makaleler: [thrun2006stanley], [hoffmann2007autonomous]",
              "  - LQR direksiyon kontrolü: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/lqr_steer_control>",
              "  - MPC (hız + direksiyon): <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/model_predictive_speed_and_steer_control>",
              "- Makale: [sakai2018pythonrobotics].", "",
              "## Diğer yazılım bağımlılıkları", "",
              "- three.js r158 (3B görüntüleyici, MIT lisansı, `simulation/viewer3d/vendor/THREE_LICENSE`).",
              "- CasADi [andersson2019casadi], IPOPT [wachter2006implementation], OSQP [stellato2020osqp], "
              "NumPy, SciPy, Shapely, Matplotlib, pandas, pandoc (pypandoc_binary)."]
    (REF / "references.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    # ---------------- source map
    sm = ["# Kaynak → rapor bölümü eşlemesi", "",
          "PDF'leri `references/pdf/<anahtar>.pdf` adıyla koyduğunuzda rapordaki atıflar bu tabloya göre "
          "rafine edilecektir. “PDF” sütunu, dosyanın klasörde bulunup bulunmadığını gösterir (bu dosya yeniden "
          "üretildiğinde güncellenir).", "",
          "| Bölüm | Kaynaklar |", "|---|---|"]
    for s, title in SECTIONS.items():
        ks = sorted(k for k, n in notes.items() if s in n["sec"])
        sm.append(f"| {s} {title} | " + ", ".join(ks) + " |")
    sm += ["", "| Anahtar | PDF mevcut |", "|---|---|"]
    for k in sorted(keys):
        sm.append(f"| {k} | {'evet' if (REF / 'pdf' / f'{k}.pdf').exists() else 'hayır'} |")
    (REF / "source_map.md").write_text("\n".join(sm) + "\n", encoding="utf-8")
    print(f"{len(entries)} references written")


if __name__ == "__main__":
    build()
