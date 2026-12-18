# Proje Planı — Autonomous Parking with Nonholonomic Motion Planning

> Durum: **ONAYLANDI ve UYGULANDI** (2026-12-18). Kararlar: `tests/` kök dizinde; IEEE atıf stili; başarı eşikleri 0.25 m / 5°; görsel kontrol: otomatik OMML denetimi + Typst PDF; faz başına yerel commit, push yok. Kanıtlar: [izlenebilirlik_kanit.md](izlenebilirlik_kanit.md).
> Tarih: 2026-12-18

---

## 0. Mevcut Durum (tree)

```
.
├── CV/                 (ekip CV'leri — DOKUNULMAYACAK)
├── README.md           (iskelet: 8 bölüm, metrik/deney tabloları, 10 kaynak)
├── assets/.gitkeep
├── docs/.gitkeep
├── references/.gitkeep
├── requirements.txt    (BOŞ)
├── simulation/.gitkeep
└── src/.gitkeep
```

Ortam tespiti (bu makinede ölçüldü):

| Öğe | Durum |
|-----|-------|
| Python | Yalnızca `py` başlatıcısıyla erişilebilir: **3.11.9** (`python` PATH'te yok) |
| Kurulu paketler | numpy 2.4.6, scipy 1.17.1, matplotlib 3.11.2, pytest 9.2.0 |
| pandoc / MS Word / LibreOffice | **Kurulu değil** |
| Git | `main`, temiz; uzak depo `origin` (GitHub). Push yalnızca onayla. |

README'deki mevcut 10 kaynak henüz **doğrulanmadı**; Faz 2'de tek tek web üzerinden doğrulanacak.

---

## 1. Klasör Yerleşimi (mevcut yapı korunur)

| Klasör | İçerik |
|--------|--------|
| `src/autopark/` | Python paketi (src-layout): `geometry/`, `vehicle/` (kinematik + dinamik model), `collision/`, `planners/`, `controllers/`, `sim/`, `experiments/`, `viz/`, `report/` |
| `simulation/` | Çalıştırma betikleri, `scenarios/*.yaml` (senaryo kataloğu), `viewer3d/` (Three.js görüntüleyici), `results/` (deney CSV/JSON çıktıları) |
| `docs/` | `PLAN.md`, `traceability.md`, `report/` (üretilen `.md`, `.docx`, `.pdf`) |
| `references/` | `references.md`, `references.bib`, `source_map.md` (kaynak→bölüm), `pdf/` (sizin indireceğiniz PDF'ler; telif nedeniyle `.gitignore`'da) |
| `assets/` | Üretilen şekiller (`figures/`), GIF/MP4 (`media/`) |
| **`tests/` (YENİ, kök dizin)** | pytest birim/entegrasyon testleri. Gerekçe: pytest konvansiyonu, kaynak paketin dağıtımından ayrı tutulması. Alternatif: `src/autopark/tests/` (yeni üst klasör gerekmez) — **Soru 1**. |

Kök dizine ayrıca `pyproject.toml`, `.gitignore`, `CLAUDE.md` eklenir. `requirements.txt` içinde `-e .` satırı olacağı için `pip install -r requirements.txt` paketi de kurar.

---

## 2. Gereksinim İzlenebilirlik Tablosu

Kısaltmalar — Modüller: `M-*`; Deneyler: `D1…D8`; Senaryolar: `S01…S12` (Bölüm 5); Rapor bölümleri: `R§n` (Bölüm 7).

### 2.1 Project AREA

| ID | Gereksinim | Karşılayan | Kabul kriteri / doğrulama |
|----|-----------|------------|---------------------------|
| A1 | Autonomous Driving & Optimal Control | Trajectory optimization (M-TrajOpt, OCP), LQR/MPC (M-Ctrl); R§8, R§9 | Rapor en az bir optimal kontrol problemini (OCP) ve LQR Riccati/MPC formülasyonunu denklemlerle içerir; ikisi de kodda çalışır ve D1/D2'de ölçülür. |

### 2.2 CASE STUDY

| ID | Cümle (özet) | Karşılayan | Kabul kriteri |
|----|-------------|------------|---------------|
| C1 | Araç, park etmiş araçlar ve dar alanlar arasında ayrılmış boşluğa güvenle yerleşmeli | S01–S05, M-Sim; D1 | Nominal senaryolarda en az bir planlayıcı×denetleyici çifti çarpışmasız, tolerans içinde (varsayılan ‖e_p‖ ≤ 0.25 m, |e_θ| ≤ 5°) park eder; CSV'de `success=1`. |
| C2 | Yanal hareket yok + min. dönüş yarıçapı → düz geometrik yol her zaman uygulanabilir değil | M-Vehicle (kısıt), D3; R§3 | (a) Birim test: kinematik modelde yanal hız ≡ 0, eğrilik ≤ 1/ρ_min. (b) D3: düz çizgi / holonomik A* yolunun kinematik modelle izlenemediği (çarpışma veya hedefe ulaşamama) ölçülerek gösterilir. (c) Dubins (yalnızca ileri) ile S02 paralel parkta çözüm bulunamaması, Reeds–Shepp ile bulunması. |
| C3 | C-space, nonholonomic kısıt, kinematik/dinamik model, çarpışma kontrolü, motion planning, trajectory tracking birlikte değerlendirilmeli | Tüm boru hattı: M-Collision → M-Planners → M-Ctrl → M-Plant; R§2–R§10 | Uçtan uca tek komutla çalışan zincir; her bileşenin birim testi; rapor her başlığa ayrı bölüm ayırır. C-space dilimleri (θ sabit engel genişletmesi) şekil olarak üretilir. |
| C4 | İleri-geri hareketler, sınırda dönüşler, çevresel belirsizlikler planlamayı etkiler | Cusp yönetimi (M-Ctrl), δ_max sınırı, S10 (gürültü/kayma), D5 | Yön değiştirme (cusp) sayısı ve direksiyon doyum oranı loglanır; D5'te gürültü/gecikme/μ arttıkça başarı/hata eğrisi çizilir. |
| C5 | Geometrik olarak mümkün yol ≠ denetim tarafından izlenebilir yol farkı açıkça gösterilmeli | **D3** (ana deney), S11 | Aynı plan (a) ideal kinematik modelde, (b) dinamik tesiste yürütülür; çapraz iz hatası, min. mesafe ve sonuç karşılaştırılır. En az bir vakada "geometrik geçerli + kinematik başarılı + dinamik başarısız" sınıfı ölçülerek raporlanır. |
| C6 | Alternatif planlama/kontrol yaklaşımlarının dar alandaki ödünleşimleri | D1, D2, D4; R§13 | 4 planlayıcı × 4 denetleyici matrisi; dar boşluk taramasında (D4) her yöntemin başarı/süre/cusp eğrileri. |

### 2.3 EXPECTED WORKING SIMILATION

| ID | Cümle (özet) | Karşılayan | Kabul kriteri |
|----|-------------|------------|---------------|
| E1 | Sanal park alanında başlangıçtan hedefe çarpışmasız hareket gösterilmeli | M-Viz2D, `simulation/run_sim.py`; GIF'ler | Tek komutla canlı animasyon; her nominal senaryo için `assets/media/*.gif` üretilir. |
| E2 | Geometri, hedef yerleşimi ve dinamik koşullar değişince manevralar farklılaşmalı | S01–S10, canlı kaydırıcılar, D4/D5 | Parametre değişince yeni plan üretilir; D4'te boşluk genişliğine göre cusp sayısı/yol uzunluğu değişimi grafikle gösterilir. |
| E3 | İleri/geri manevralar, hareket sınırlamaları, yol izleme açıkça görülmeli | M-Viz2D, M-Viz3D | Yol rengi ileri/geri ayrı; direksiyon açısı göstergesi δ_max sınırıyla; planlanan vs gerçekleşen iz; güvenlik payı halkası; görsel kontrol ekran görüntüsüyle belgelenir. |
| E4 | Bazı düzenlerde çözümün güçleşmesi / planın geçersizleşmesi bilimsel olarak izlenebilir olmalı | S05, S06, S07; D6; hata nedenleri taksonomisi | Her başarısızlık yapılandırılmış nedenle (Bölüm 6.3) JSON'a yazılır; S06'da tüm planlayıcılar başarısız olur ve nedeni raporlanır; S07'de geçersizleşme→yeniden planlama olay günlüğü üretilir. |
| E5 | Planlanan hareket aracın fiziksel modeliyle gerçekten yürütülmeli | M-Plant (ayrı dinamik tesis), D3 | Kod düzeyinde ayrım: planlayıcılar yalnızca `KinematicBicycle`'ı, yürütme yalnızca `DynamicPlant`'ı kullanır (birim testle import/arayüz kontrolü). Tesis yalnızca aktüatör komutu (v_cmd, δ_cmd) alır. |

### 2.4 THEORECTIAL REPORT

| ID | Cümle (özet) | Karşılayan | Kabul kriteri |
|----|-------------|------------|---------------|
| T1 | C-space, nonholonomic, kinematik bisiklet, motion primitives, state lattice, Hybrid A*, sampling-based, trajectory optimization, feedback control araştırılmalı | R§2–R§9; `references.md` | Her konu için ayrı alt bölüm, her birinde ≥2 doğrulanmış kaynak atfı. |
| T2 | Planlayıcı–denetleyici etkileşimi hesaplama maliyeti ve geometrik uygulanabilirlik açısından sorgulanmalı | R§10, R§11; D3, D6 | Planlama süresi vs izleme başarısı grafiği; "yol eğriliği sürekliliği (trajopt sonrası) izleme hatasını ne kadar düşürüyor" ölçümü. |
| T3 | Başarı, konum/yönelim hatası, manevra karmaşıklığı, güvenlik payı için anlamlı karşılaştırma | D1, D2; Bölüm 6 metrikleri; R§12 | Metrik tanımları rapor içinde formülle; ortalama ± std ve %95 bootstrap güven aralığı; sabit tohumlar. |
| T4 | Farklı ortam geometrilerinin yöntemlerin güçlü/zayıf yanlarını nasıl açığa çıkardığı | D4, D6; R§13 | Senaryo türü × yöntem ısı haritası (başarı oranı, süre) ve yorumlayan metin. |

### 2.5 Ek (görev metnindeki diğer gereksinimler)

| ID | Gereksinim | Kabul kriteri |
|----|-----------|---------------|
| X1 | `pip install -r requirements.txt` ile Windows'ta kurulum | Temiz venv'de kurulum + `pytest` geçer (Faz 9'da kanıtlanır). |
| X2 | Tüm tablo/şekiller veriden otomatik | Rapor üreticisi yalnızca `simulation/results/` okuyarak sayı yazar; rapor içinde elle yazılmış sayı yok (grep kontrolü + gözden geçirme). |
| X3 | Rapor docx, denklemler OMML | docx içinde `m:oMath` sayısı ≥ kaynaktaki denklem sayısı (otomatik test) + görsel kontrol. |
| X4 | Kaynaklar doğrulanmış, uydurma yok | Her `.bib` kaydında DOI veya resmi URL; doğrulanamayan `note = {doğrulanmadı}`. |
| X5 | Dört blok README ve raporda birebir | Otomatik test: blokların metni dosyalarda bayt bayt aranır. |

---

## 3. Teknoloji Kararları

| Alan | Karar | Gerekçe | Alternatif (neden değil) |
|------|-------|---------|--------------------------|
| Dil | Python 3.11 | Kurulu, tüm paketlerin Windows wheel'i var | — |
| Sayısal | numpy, scipy | Kurulu; `scipy.ndimage.distance_transform_edt` hızlı mesafe alanı | — |
| Çarpışma | **İki katman:** (1) planlayıcı içinde çoklu disk + mesafe alanı (hızlı), (2) son doğrulama ve güvenlik payı ölçümü **shapely 2.x** ile kesin poligon | Planlayıcı döngüsünde shapely çok yavaş kalır; kesin ölçüm için shapely doğru | Yalnızca ızgara: güvenlik payı ölçümü kaba |
| Reeds–Shepp / Dubins | **Kendi gerçeklememiz** (48 kelime ailesi) | Rapor için türetme şart; pip paketleri bakımsız. PythonRobotics yalnızca test kehaneti (oracle) olarak karşılaştırılır, kopyalanmaz | Hazır paket: bağımlılık riski |
| Hybrid A* | Kendi gerçekleme; RS analitik genişletme; sezgisel = max(engelsiz RS mesafesi, engelli 2B Dijkstra) | Dolgov ve ark. yaklaşımı | — |
| State Lattice | 16 (veya 32) yön, önceden üretilmiş ilkel kümesi (düz, sabit eğrilik yayları, polinom spiral bağlantılar; scipy ile sınır değer çözümü), ileri/geri; JSON önbellek | Pivtoraiko & Kelly tarzı gerçek lattice | Yalnızca yaylar: kafes noktalarına tam oturmaz |
| Sampling-based | RRT* + Reeds–Shepp yönlendirme (steer) | Kinodinamik uygun, dar geçit zayıflığını göstermek için ideal | Kinodinamik RRT (kontrol örnekleme): yakınsama çok yavaş |
| Trajectory Opt. | **CasADi + IPOPT** (Windows wheel'i mevcut), Hybrid A* çıktısıyla ısıtılmış başlangıç, segment bazlı (vites sabit) OCP, çarpışma = araç diskleri için güvenli koridor kutuları (doğrusal kısıt) | Pürüzsüz, δ̇ ve ivme sınırlı yörünge; "iyi başlangıç ister" zayıflığı ölçülebilir | scipy.optimize SLSQP: bu boyutta yavaş/kırılgan |
| Denetleyiciler | **Pure Pursuit, Stanley, LQR (zamana bağlı, hata dinamiği), MPC (doğrusal-zaman-değişken, CasADi/qpOASES veya OSQP)** — dördü de | Görev "en az iki" diyor; dört tanesi C6/T2 karşılaştırmasını zenginleştirir | — |
| Cusp yönetimi | Yol, vites segmentlerine bölünür; her segment sonunda dur, vites değiştir, sıradaki segmente geç; geri viteste ön/arka aks referansı dönüşümü | Görevde açıkça istendi | — |
| Hız profili | Segment başına yamuk profil, eğriliğe ve ivme sınırına bağlı | Cusp'ta v=0 zorunlu | — |
| **Planlama modeli** | Kinematik bisiklet (arka aks): $\dot x=v\cos\theta,\ \dot y=v\sin\theta,\ \dot\theta=\tfrac{v}{L}\tan\delta$ | Standart | — |
| **Yürütme tesisi (ayrı)** | Birleşik (blended) kinematik–dinamik bisiklet: düşük hızda kinematik, hız arttıkça doğrusal/Fiala lastikli dinamik model (v→0 tekilliğini önlemek için); **direksiyon**: hız sınırı \|δ̇\|≤δ̇_max + 1. derece gecikme + saf zaman gecikmesi; **boylamasına**: 1. derece hız gecikmesi + ivme sınırı; **zemin**: sürtünme μ (yanal ivme doyumu → kayma); **ölçüm**: konum/yönelim Gauss gürültüsü; **parametre hatası**: tesisteki L, ρ_min planlayıcıdan farklı olabilir. RK4, dt=0.01 s; denetleyici 20 Hz | Park hızlarında lastik kayması küçük kalır; dürüstlük gereği raporda izlenebilirlik farkının ağırlıkla aktüatör dinamiğinden (δ̇ sınırı, gecikme) kaynaklandığı, kaymanın ise düşük μ / yüksek hız senaryosunda (S10) belirginleştiği gösterilecek | Saf dinamik bisiklet: v=0'da tekil (cusp'larda kullanılamaz) |
| 2B görselleştirme | **matplotlib** (FuncAnimation + Slider/Button/RadioButtons) | Kurulu, ek bağımlılık yok, canlı parametre değişimi destekli | pygame/DearPyGui: ek bağımlılık, grafik/çizim katmanı yeniden yazılmalı |
| Video | imageio + imageio-ffmpeg (ffmpeg'i wheel içinde getirir), Pillow (GIF) | Windows'ta sistem ffmpeg gerekmez | — |
| **3B görünüm** | **Three.js görüntüleyici** (`simulation/viewer3d/`, three.js dosyası depoya gömülü, MIT lisansı) + Python'un yörüngeyi gömdüğü **tek dosyalık kendi kendine yeten HTML** | Sıfır Python bağımlılığı, çift tıkla tarayıcıda açılır (`file://` sorununu veri gömerek aşar), Windows'ta sorunsuz, araç kutusu/tekerlek yönü/iz animasyonu kolay | **PyVista**: VTK wheel'i (~100 MB), GUI pencere yönetimi; **plotly 3D**: rijit gövde animasyonu hantal; **Open3D/Panda3D**: ağır, Python 3.11 wheel uyumu değişken |
| Senaryo formatı | YAML (`pyyaml`) | İnsan okunur, parametrik | JSON: yorum yok |
| Rapor | Python → Markdown (LaTeX matematik `$…$`) → **pandoc** → `.docx` (pandoc TeX matematiği OMML'e çevirir). pandoc, **`pypandoc_binary`** wheel'iyle pip üzerinden gelir (sistem kurulumu gerekmez — Faz 0'da doğrulanacak) | Tek kaynak, kayıpsız denklem, pip ile kurulum | Bkz. 7.2 |
| Test | pytest (+ pytest-cov) | Kurulu | — |

`requirements.txt` (taslak): `numpy, scipy, shapely>=2, matplotlib, casadi, pyyaml, imageio, imageio-ffmpeg, pillow, pandas, pypandoc_binary, pytest, pytest-cov, -e .` — sürümler Faz 0'da temiz venv'de sabitlenir. Hepsinin Windows/Python 3.11 wheel'i olduğu Faz 0'da `pip install` ile **doğrulanacak** (şu an doğrulanmadı).

---

## 4. Mimari

```
scenario.yaml ─▶ World (engeller, park yeri, hedef) ─▶ Planner (KinematicBicycle) ─▶ Path [(x,y,θ,κ,gear)]
                                                                                       │
                                     ┌──── replan (geçersizleşme / sapma) ◀────────────┤
                                     │                                                 ▼
                         Monitor (çarpışma öngörüsü, CTE eşiği)   ◀──  Tracker (PP/Stanley/LQR/MPC) + SpeedProfile + CuspManager
                                     ▲                                                 │ (v_cmd, δ_cmd)
                                     └──── ölçüm (gürültülü) ◀── DynamicPlant (aktüatör + lastik + μ) ◀┘
```

Arayüz kuralı: `planners/*` → yalnızca `vehicle.kinematic`; `sim/executor` → yalnızca `vehicle.plant`. Bu ayrım bir test ile korunur (E5).

---

## 5. Senaryo Kataloğu (`simulation/scenarios/*.yaml`)

| ID | Senaryo | Amaç / beklenen davranış |
|----|---------|--------------------------|
| S01 | Paralel park, rahat boşluk (≈1.6×araç boyu) | Tipik 1–3 cusp |
| S02 | Paralel park, dar boşluk (≈1.25×araç boyu) | Cusp sayısı artar; Dubins başarısız (C2) |
| S03 | Dik park (geri giriş / ileri giriş varyantları) | Hedef yönelimine göre farklı manevra (E2) |
| S04 | Açılı park (45° ve 60°) | Açıya göre yol uzunluğu değişimi |
| S05 | Dar koridorlu dik park (koridor genişliği taraması) | Zorlanma: süre/düğüm artışı, RRT* başarısının düşmesi |
| S06 | İmkânsız boşluk (araç boyu + ε'dan kısa) | **Tüm planlayıcılar başarısız olmalı**; neden: `GOAL_IN_COLLISION` / `SEARCH_EXHAUSTED` / `TIMEOUT` |
| S07 | Yürütme sırasında beklenmedik engel (ör. koni) | Kalan yol geçersiz → `PLAN_INVALIDATED` → yeniden planlama; olay günlüğü |
| S08 | Farklı başlangıç pozları (sabit tohumla rastgele N poz) | Başarı oranı dağılımı |
| S09 | Araç varyantları (küçük, sedan, van: L, boyut, δ_max) | ρ_min arttıkça cusp ↑ / başarı ↓ |
| S10 | Dinamik koşullar: düşük μ, ölçüm gürültüsü, direksiyon gecikmesi, parametre hatası | İzleme hatası ↑; bazı çiftler başarısız (C4) |
| S11 | "Geometrik geçerli ama izlenemez": tam kilit (δ_max) eğrilikli, eğrilik süreksiz RS yolu, sıkı boşluk + δ̇ sınırlı tesis | D3'ün ana vakası (C5) |
| S12 | Hedef poz kaydırma (aynı park yeri, farklı θ_goal / derinlik) | Manevra farklılaşması (E2) |

Her senaryo YAML'ı: harita sınırları, engel poligonları, park yeri, başlangıç/hedef pozu, araç profili, tesis parametreleri, gürültü, tohum, zaman aşımı.

---

## 6. Deney Tasarımı

### 6.1 Metrikler (hepsi koşu başına CSV satırı)

| Kategori | Metrik | Tanım |
|----------|--------|-------|
| Başarı | `success` | çarpışma yok ∧ ‖e_p‖≤0.25 m ∧ \|e_θ\|≤5° ∧ zaman aşımı yok (eşikler YAML'dan, **Soru 4**) |
| Hedef doğruluğu | `pos_err`, `yaw_err` | son durum ile hedef arası |
| İzleme | `cte_mean`, `cte_max`, `yaw_track_err_mean` | planlanan yola göre |
| Karmaşıklık | `n_cusps`, `path_length`, `steer_effort`=∫\|δ̇\|dt, `steer_sq`=∫δ²dt, `duration` | |
| Güvenlik | `min_clearance` (shapely, yürütülen iz boyunca), `clearance_p5` | |
| Sınırlar | `steer_sat_ratio`, `steer_rate_sat_ratio` | doyumda geçen süre oranı |
| Hesaplama | `plan_time_s`, `nodes_expanded`, `replans` | |
| Sınıf | `outcome` | `PLAN_FAIL(reason)`, `KIN_OK_DYN_FAIL`, `SUCCESS`, … |

### 6.2 Deneyler

| Deney | İçerik |
|-------|--------|
| D1 | Planlayıcı karşılaştırması: 4 planlayıcı × S01–S05, S08, S09 (yalnızca plan metrikleri + ideal izleme) |
| D2 | Denetleyici karşılaştırması: sabit plan (Hybrid A*+TrajOpt ve Hybrid A* ham) × 4 denetleyici |
| D3 | **Geometrik ≠ izlenebilir:** aynı plan → kinematik model vs dinamik tesis; S11 + tüm nominal senaryolar; holonomik/düz yol karşı-örneği; trajopt düzleştirmesinin etkisi |
| D4 | Geometri duyarlılığı: boşluk genişliği ve koridor genişliği taraması → başarı / cusp / süre eğrileri |
| D5 | Belirsizlik: μ, gürültü σ, gecikme, L hatası taraması (S10) |
| D6 | Hesaplama maliyeti + çözümsüz düzenler (S05 dar uç, S06): süre/düğüm, hata nedeni dağılımı |
| D7 | Plan geçersizleşmesi ve yeniden planlama (S07) |
| D8 | Araç varyantları / ρ_min etkisi (S09) |

Tekrarlanabilirlik: her koşu `(scenario, planner, controller, seed)` ile tanımlı; `numpy.random.default_rng(seed)`; tohumlar YAML'da sabit (varsayılan N=10). Çıktı: `simulation/results/<deney>/<tarih>/runs.csv` + koşu başına JSON (yol, iz, olaylar). İstatistik: ortalama ± std ve %95 bootstrap GA. Çoklu süreç (`multiprocessing`) ile paralel koşum.

### 6.3 Başarısızlık nedenleri taksonomisi
`START_IN_COLLISION, GOAL_IN_COLLISION, SEARCH_EXHAUSTED, TIMEOUT, OPT_INFEASIBLE, OPT_NO_WARMSTART, PLAN_INVALIDATED, COLLISION_DURING_EXECUTION, TRACKING_DIVERGED, GOAL_TOLERANCE_NOT_MET` — hepsi koşu JSON'una zaman damgası ve bağlam (düğüm sayısı, çarpışma noktası, vb.) ile yazılır, raporda dağılım tablosu olarak görünür.

---

## 7. Referans Stratejisi ve Rapor Hattı

### 7.1 Referanslar
- Web aramasıyla her kaynak için başlık/yazar/yıl/yayın/DOI doğrulanır (yayıncı sayfası, DOI çözümleme, dblp/Semantic Scholar). Doğrulanamayan → `doğrulanmadı`.
- Konular (her biri ≥2–3): nonholonomic & Reeds–Shepp/Dubins; kinematik/dinamik bisiklet modeli; Hybrid A* (Dolgov ve ark. + park uygulamaları); State Lattice (Pivtoraiko & Kelly ve ilgili); RRT/RRT*; trajectory optimization & optimizasyon tabanlı çarpışma kaçınma (ör. OBCA ailesi); Pure Pursuit; Stanley; LQR/MPC yol izleme; survey'ler; ders kitapları (LaValle, Rajamani, …).
- PythonRobotics: ilgili algoritma sayfaları ve atıfları listelenir; lisans (MIT — doğrulanacak) ve atıf belirtilir; kod kopyalanmaz, yalnızca test kehaneti/karşılaştırma.
- Çıktılar: `references/references.md` (konu gruplu, 1 cümle önem, doğrulama durumu, açık erişim PDF bağlantısı varsa), `references/references.bib`, `references/source_map.md` (kaynak → rapor bölümü).
- PDF'leri koyduğunuzda: PDF↔bib eşleme ve rapor atıflarını rafine etme adımı (bkz. Bölüm 9, skill önerisi).

### 7.2 Rapor üretimi (Türkçe)
`py -m autopark.report build` → `docs/report/teorik_rapor.md` (şablon metin + otomatik tablolar/şekiller) → pandoc → `teorik_rapor.docx` (+ isteğe bağlı PDF).

| Seçenek | Denklem kalitesi | Kurulum (Windows) | Karar |
|---------|-----------------|-------------------|-------|
| pandoc → docx (OMML) | Gerçek Word denklemi; çok satırlı `aligned`, matrisler destekli | `pypandoc_binary` (pip) | **Birincil** |
| pandoc → Typst → PDF | Çok iyi | `typst` pip paketi (derleyiciyi içerdiği söyleniyor — **doğrulanmadı**, Faz 8'de test) | **İkincil PDF çıktısı** |
| LaTeX → PDF | En iyi | MiKTeX/TeX Live (GB'larca, pip dışı) | Reddedildi (kurulum yükü) |

Rapor bölümleri: R§1 Giriş & problem tanımı · R§2 Configuration Space · R§3 Nonholonomic kısıtlar ve türetilmesi · R§4 Kinematik ve dinamik bisiklet modeli · R§5 Motion primitives & state lattice · R§6 Hybrid A* (+RS/Dubins) · R§7 Sampling-based planlama · R§8 Trajectory optimization · R§9 Geri besleme denetimi (PP, Stanley, LQR/MPC) · R§10 Planlayıcı–denetleyici etkileşimi · R§11 Hesaplama maliyeti & geometrik uygulanabilirlik · R§12 Deney tasarımı & metrikler · R§13 Sonuçlar & geometri bazlı güçlü/zayıf yan analizi · R§14 Sınırlılıklar · R§15 Sonuç · Kaynakça. Ekte dört proje bloğu birebir.

**Doğrulama:** (1) otomatik: docx XML'inde `m:oMath` sayısı ≥ kaynak denklem sayısı, tüm şekiller gömülü (`word/media`), (2) görsel: makinede Word/LibreOffice **yok** → **Soru 2**.

---

## 8. CLAUDE.md
Kök dizine eklendi (bu plan ile birlikte). İçerik: amaç, klasör yapısı, dil kuralları, komutlar, kodlama standartları, "yapma" listesi, commit kuralları.

## 9. Skill Kararı
- **Şimdi oluşturulmayacak.** Deney koşturma ve rapor üretimi tek komutlu CLI'lar olacak (`autopark.experiments`, `autopark.report`), CLAUDE.md'de belgelenir; ayrı skill tekrar yaratır.
- **Faz 7 sonunda önerilecek:** `sync-reference-pdfs` — `references/pdf/` içine eklenen PDF'lerin metadata'sını `.bib` ile eşleştirip eksik/uyumsuzları raporlayan, kaynak→bölüm eşlemesini güncelleyen tekrar eden iş. Gerçekten tekrarlanan tek iş budur.

---

## 10. Fazlar, Çıktılar ve Kabul Kriterleri

| Faz | İş | Çıktı | Kabul kriteri |
|-----|----|-------|---------------|
| F0 | Altyapı | `pyproject.toml`, `requirements.txt`, `.gitignore`, paket iskeleti, `tests/` | Temiz venv'de `pip install -r requirements.txt` + `pytest` (boş testler) Windows'ta geçer; tüm wheel'ler doğrulanır |
| F1 | Çekirdek | geometri, araç profilleri, kinematik model, çarpışma (disk+EDT, shapely), senaryo yükleyici, S01–S12 YAML | Birim testler: model tutarlılığı (dairesel hareket yarıçapı = L/tanδ, yanal hız 0), çarpışma çift katman uyumu (disk ⊇ poligon, muhafazakârlık), YAML doğrulama |
| F2 | Referanslar (paralel yürüyebilir) | `references.md`, `.bib`, `source_map.md` | Her kayıtta DOI/URL veya `doğrulanmadı`; README'deki 10 kaynak doğrulanmış |
| F3 | Reeds–Shepp + Dubins | `geometry/reeds_shepp.py`, `dubins.py` | Uç nokta hatası < 1e-6; rastgele 1000 pozda PythonRobotics ile uzunluk karşılaştırması (yalnızca geliştirme testi); simetri testleri |
| F4 | Planlayıcılar | Hybrid A*, State Lattice (+ilkel üretici), RRT*, TrajOpt | Her biri S01'i çözer; çıkan yol kinematik olarak geçerli (eğrilik ≤ κ_max, kesintisizlik) ve shapely ile çarpışmasız; S06'da doğru başarısızlık nedeni |
| F5 | Tesis + denetleyiciler | `vehicle/plant.py`, PP/Stanley/LQR/MPC, hız profili, cusp yöneticisi, yürütücü + izleyici | Tesis, gecikmeler→0 ve μ→∞ iken kinematik modele yakınsar (test); her denetleyici düz çizgi/daire/cusp'lu yolda eşik içinde izler |
| F6 | Simülasyon & görselleştirme | canlı 2B (kaydırıcılar, yeniden planla), GIF/MP4, 3B HTML görüntüleyici, S07 yeniden planlama | Tek komutla çalışır; ekran görüntüleri E3 öğelerini gösterir |
| F7 | Deneyler | D1–D8 koşucusu, CSV/JSON, otomatik şekiller | Sabit tohumla iki koşu aynı CSV'yi üretir (zaman alanları hariç); S06 başarısız, S11'de `KIN_OK_DYN_FAIL` görülür |
| F8 | Teorik rapor | `.md`, `.docx`, (PDF) | Bölüm listesi tam, OMML testi geçer, görsel kontrol, rakamlar yalnızca veriden |
| F9 | README + teslim | Genişletilmiş README (mevcut başlıklar korunur), teslim kontrol listesi raporu | Temiz kurulum testi, X5 blok testi, tüm testler yeşil |

Her faz sonunda yerel commit (İngilizce, **Claude ibaresi/trailer olmadan**); **push yalnızca açık onayınızla.**

---

## 11. Riskler
- CasADi/IPOPT çözüm süresi uzun olabilir → zaman aşımı ve `OPT_INFEASIBLE` kaydı; MPC için kısa ufuk.
- Park hızlarında lastik dinamiği etkisi küçük → bu bir bulgu olarak raporlanır, abartılmaz.
- Görsel docx doğrulaması için uygun görüntüleyici yok (Soru 2).
- Deney matrisi büyük (≈4×4×12×10) → paralel koşum, gerekirse senaryo alt kümesi; kısıtlama raporda belirtilir.
