# Gereksinim İzlenebilirliği — Kanıtlar

Bu belge, [PLAN.md](PLAN.md) §2'deki her gereksinimi karşılayan kodu, testi, deneyi ve rapor bölümünü gösterir. Sayısal sonuçlar burada tekrarlanmamıştır: hepsi `results/` verisinden üretilen [teorik raporda](report/teorik_rapor.pdf) ve [özet tablolarda](../results/summary) yer alır.

| ID | Gereksinim | Kanıt (kod / test / veri / rapor) |
|----|-----------|-----------------------------------|
| A1 | Autonomous Driving & Optimal Control | `planners/trajopt.py` (serbest zamanlı OCP, CasADi + IPOPT), `controllers/trackers.py` (LQR: ayrık Riccati; MPC: kısıtlı QP); rapor §8, §9; D1/D2 sonuçları |
| C1 | Dar boşlukta güvenli park | D1 nominal senaryolarda başarılı koşular (`results/D1/runs.csv`, `success=1`); GIF'ler `assets/media/`; rapor §13.1–13.2 |
| C2 | Yanal hareket yok + ρmin → düz yol her zaman uygulanamaz | `tests/test_core.py::test_nonholonomic_constraint_lateral_velocity_zero`, `test_min_turn_radius_matches_circle_motion`; D3 holonomik kestirme ve yalnız-ileri varyantı (`summary/D3_holonomic_forward_only.csv`, şekil F08); `tests/test_curves.py::test_parallel_shift_needs_reverse`; rapor §3, §13.2 |
| C3 | C-space, nonholonomic, model, çarpışma, planlama, izleme birlikte | Uçtan uca hat `sim/pipeline.py`; her modülün testleri (`tests/`); C-space dilimleri şekil F01; rapor §2–§10 |
| C4 | İleri-geri, sınırda dönüşler, belirsizlikler | 2B lidar algılaması ve menzil taraması (`sensors/lidar.py`, D7, şekil F14); geçiş yönetimi `sim/executor.py`; geçiş sayısı ve direksiyon doyum metrikleri (`steer_sat_ratio`); D5 belirsizlik taramaları (şekil F10); S10; eğim ve algılayıcı bozulması (S14, S15, D11, şekil F16) |
| C5 | Geometrik olarak mümkün ≠ izlenebilir | D1 aynı plan × iki yürütme modeli (şekil F04, `summary/D3_trackability_classes.csv`); D3 aktüatör taramaları (F06); S11 izleri (F07); rapor §13.2; canlı 3B karşılaştırma modu (aynı plan, iki yürütme modeli yan yana; `viz/live3d.py`, `tests/test_live3d.py`); eğimde yalnız oransal hız döngüsü (D11) |
| C6 | Alternatif yöntemlerin ödünleşimleri | 4 planlayıcı × 4 denetleyici matrisi (D1); geometri taramaları (D4, F09); güvenlik payı (D9, F13); rapor §13.9 |
| E1 | Başlangıçtan hedefe çarpışmasız hareket gösterimi | `python -m autopark.sim` (2B GUI); `python -m autopark.sim --live3d` (canlı 3B, `viz/live3d.py`, `tests/test_live3d.py`); `assets/media/*.gif`; `simulation/viewer3d/*.html`; README başındaki demo GIF'i (S13) |
| E2 | Geometri/hedef/dinamik koşullar değişince manevra farklılaşması | GUI kaydırıcıları; S03 ve S03b (hedef yönelimi), S12 (hedef kayması), S09/S09b (araç); D4 taramaları (geçiş sayısı değişimi, F09); D5; yaya (S13: dur-bekle-devam), eğim (S14), D11 |
| E3 | İleri/geri, hareket sınırları, yol izleme açıkça görülür | GUI: mavi/kırmızı yol, geçiş işaretleri, ±δmax sınırlı direksiyon grafiği, hız (geri vites gölgeli), çapraz iz hatası, güvenlik payı çerçevesi, ön tekerlek açısı; 3B görüntüleyici HUD; `tests/test_viz.py`; adım adım GUI testi ve ekran görüntüleri [results/tests/gui_test_kaydi.md](../results/tests/gui_test_kaydi.md) |
| E4 | Çözümün güçleşmesi / planın geçersizleşmesi izlenebilir | Başarısızlık sınıfları (`planners/base.py::Failure`), her koşuda `plan_reason`/`outcome`; S06/S06b (`summary/D1_plan_failures.csv`); S07 olay günlüğü: lidar algılaması → plan geçersiz → yeniden planlama (D7, F12, F14; `tests/test_lidar.py`); D6 arama yönü; yaya olayları `mover_appeared` / `yield_stop` / `yield_resume` (D11, `tests/test_dynamic_conditions.py`) |
| E5 | Plan fiziksel modelle gerçekten yürütülür | `vehicle/plant.py::DynamicPlant` (planlayıcılardan ayrı); canlı 3B görünümde tesis adım adım koşar ve durumu tarayıcıya akar; `tests/test_planners.py::test_planners_do_not_use_plant`; `tests/test_control.py` (tesis testleri); rapor §4.2 |
| T1 | Dokuz konu araştırılmış | Rapor §2–§9; [references.md](../references/references.md) (50 doğrulanmış kaynak), [source_map.md](../references/source_map.md) |
| T2 | Planlayıcı–denetleyici etkileşimi, maliyet ve uygulanabilirlik | Rapor §10, §11, §13.2, §13.5, §13.7; D6, D9 |
| T3 | Başarı, hata, karmaşıklık, güvenlik payı karşılaştırması | Metrik tanımları rapor §12; `sim/executor.py::compute_metrics`; tüm özet tablolar |
| T4 | Ortam geometrisinin güçlü/zayıf yanları açığa çıkarması | D4 (F09), D1 senaryo bazlı sonuçlar (F02), rapor §13.3, §13.9 |
| X1 | `pip install -r requirements.txt` ile Windows kurulumu | Temiz sanal ortamda kurulum + `pytest`; son test çıktısı `results/tests/pytest_cikti.txt` |
| X2 | Tablo ve şekiller veriden otomatik | `experiments/figures.py`, `report/results.py` (yalnızca `results/` okur) |
| X3 | docx'te denklemler gerçek (OMML) | `report/build.py::check_docx` → `docs/report/build_check.json` (yerel derleme çıktısı; 2026-12-18 kararıyla depoya yalnızca PDF girer, docx ve kontrol dosyası `python -m autopark.report build` ile yeniden üretilir) |
| X4 | Kaynaklar doğrulanmış | `report/refcheck.py` (Crossref), `references/crossref_cache.json`, references.md “Durum” alanı |
| X5 | Dört blok birebir korunur | `docs/proje_tanimi.md` ve rapor (`tests/test_docs.py`). 2026-12-18 ekip kararıyla README'de alıntılanmaz. |
