# Autonomous Parking with Nonholonomic Motion Planning

Otonom Sürüş ve Optimal Kontrol kapsamında, nonholonomic kısıtlı bir aracın dar park alanlarında çarpışmasız planlanması ve fiziksel araç modeliyle izlenmesi projesi.

> 01–10 numaralı bölümler projeyi tanıtır. Klasör yapısı [11. bölümde](#11-klasör-yapısı), sınırlılıklar 12. bölümde verilmiştir.

## 01 Proje Adı, Konu Numarası ve Grup Üyeleri

| Alan | Bilgi |
|---|---|
| Proje adı | **Autonomous Parking with Nonholonomic Motion Planning** (Nonholonomic Hareket Planlama ile Otonom Park) |
| Proje alanı | Autonomous Driving & Optimal Control |
| Ders | Robot Tasarım Projesi |
| Konu numarası | *eklenecek* |

**Grup üyeleri**

| Ad Soyad | Öğrenci No |
|----------|-----------|
| Semih Özdemir | 032390072 |
| Muhsin Yılmaz | 032390035 |
| Mustafa Ozan Aydın | 032390049 |
| Eren Boylu | 032390068 |
| Arda Berat Kosor | 032390048 |

### Proje tanımı (birebir)

Aşağıdaki dört blok proje tanımıdır ve değiştirilmeden aktarılmıştır (kaynak: [docs/proje_tanimi.md](docs/proje_tanimi.md)).

Project AREA: Autonomous Driving & Optimal Control

PROJECT / CASE STUDY TITLE: Autonomous Parking with Nonholonomic Motion Planning

CASE STUDY: Bir otonom araç, park etmiş araçlar ve dar manevra alanları arasında kendisine ayrılan park boşluğuna güvenli biçimde yerleşmelidir. Araç yanal hareket edemediğinden ve minimum dönüş yarıçapı bulunduğundan, düz bir geometrik yol her zaman uygulanabilir değildir. Öğrenciler Configuration Space, Nonholonomic Constraints, kinematik/dinamik model, çarpışma kontrolü, motion planning ve trajectory tracking problemlerini birlikte değerlendirmelidir. İleri-geri hareketler, sınırda dönüşler ve çevresel belirsizlikler planlamayı etkiler. Bir yolun geometrik olarak mümkün olması ile araç denetimi tarafından izlenebilir olması arasındaki farkı açıkça göstermeleri beklenir. Alternatif planlama ve kontrol yaklaşımlarının dar alanlarda yarattığı ödünleşimler araştırılmalıdır.

EXPECTED WORKING SIMILATION: Sanal park alanında aracın başlangıç konumundan hareket ederek çevredeki engellere çarpmadan hedef park pozuna ulaşması gösterilmelidir. Park alanı geometrisi, hedef yerleşimi ve dinamik koşullar değiştiğinde üretilen manevralar farklılaşmalıdır. İleri ve geri manevralar, hareket sınırlamaları ve yol izleme davranışı simülasyon üzerinde açıkça görülebilmelidir. Bazı düzenlerde çözüme ulaşmanın güçleşmesi veya planın geçersiz hâle gelmesi bilimsel olarak tartışılabilecek şekilde izlenebilir olmalıdır. Çalışma, planlanan hareketin aracın fiziksel modeliyle gerçekten yürütüldüğünü ortaya koymalıdır.

THEORECTIAL REPORT: Configuration Space, Nonholonomic Constraints, Kinematic Bicycle Model, Motion Primitives, State Lattice, Hybrid A*, Sampling-Based Motion Planning, Trajectory Optimization ve Feedback Control konularını araştırın. Planlayıcı ile izleme denetleyicisi arasındaki etkileşimi, hesaplama maliyeti ve geometrik uygulanabilirlik açısından sorgulayın. Başarı, konum/yönelim hatası, manevra karmaşıklığı ve güvenlik payı için anlamlı karşılaştırma tasarlayın. Farklı ortam geometrilerinin yöntemlerin güçlü ve zayıf yanlarını nasıl açığa çıkardığını analiz edin.

## 02 Amaç, Problem Tanımı ve Proje Kapsamı

### Proje Amacı ve Problem Tanımı

**Amaç:** Otonom bir aracın, park etmiş araçlar ve dar manevra alanları arasında kendisine ayrılan park boşluğuna güvenli biçimde yerleşmesini sağlayan bir planlama ve kontrol zinciri geliştirmek ve bunu sanal bir park alanında göstermektir.

**Motivasyon:** Park, otonom sürüşte en dar toleranslarla çalışılan manevradır: engellere kalan pay çoğu zaman birkaç on santimetredir, araç düşük hızda gider ama sık sık durup yön değiştirir.

**Problem:** Araç yanal hareket edemez (nonholonomic kısıt) ve direksiyon açısı sınırlı olduğu için minimum dönüş yarıçapına sahiptir. Bu nedenle başlangıçtan hedefe çizilen düz ya da “yana kayan” bir geometrik yol, çarpışmasız olsa bile araç tarafından izlenemez. Dar yerlerde ileri-geri manevralar gerekir.

Kinematik bisiklet modeli (arka aks referanslı), `L` aks mesafesi, `δ` direksiyon açısı olmak üzere:

```
ẋ = v·cos θ,   ẏ = v·sin θ,   θ̇ = (v/L)·tan δ
|δ| ≤ δ_max  →  ρ_min = L / tan(δ_max)
```

Nonholonomic kısıt: `ẋ·sin θ − ẏ·cos θ = 0`. Bu kısıt hızlar üzerindedir ve konuma integre edilemez. Lie parantezi `[g₁, g₂] = (sin θ, −cos θ, 0)` “yana kayma” yönünü üretir: yana kayma doğrudan yapılamaz, ancak ileri-geri ve dönme hareketlerinin birleşimiyle elde edilebilir. Paralel parktaki ileri-geri manevraların nedeni budur.

**“Geometrik olarak mümkün ≠ izlenebilir”:** Bir yolun çarpışmasız olması ve eğriliğinin `1/ρ_min` sınırı içinde kalması (geometrik uygulanabilirlik), gerçek araçta yürütülebileceği anlamına gelmez. Örneğin Reeds–Shepp ve Hybrid A* yollarında eğrilik anlık olarak `−κmax`'tan `+κmax`'a sıçrar; direksiyonu sonlu hızla dönen ve gecikmeli tepki veren bir araç bu sıçramayı izlerken yoldan sapar. Bu projede her plan **iki ayrı modelde** yürütülür: ideal kinematik model ve aktüatör dinamiği ile lastik kayması içeren fiziksel tesis. Aradaki fark ölçülür.

**Görev ve başarı tanımı:** Araç `x_start` pozundan `x_goal` pozuna, gövdesi engellerle hiç kesişmeden ve giriş sınırları içinde kalarak ulaşmalıdır. Son konum hatası ≤ 0.25 m ve son yönelim hatası ≤ 5° olmalı, yürütme zaman aşımına uğramamalıdır. Ayrıntılar için [teorik raporun](docs/report/teorik_rapor.pdf) 12. bölümüne bakın.

**Araştırma soruları:**
- Geometrik olarak mümkün bir yol hangi koşullarda araç tarafından izlenemez?
- Planlayıcı ile izleme denetleyicisinin etkileşimi başarıyı nasıl etkiler?
- Park alanı geometrisi değiştikçe manevralar ve başarı nasıl değişir?

### Kapsam ve İş Paketleri

**Kapsam içi:** 2B sanal park alanı; statik engeller ve yürütme sırasında beklenmedik biçimde eklenen, 2B lidar ile algılanan engel; kinematik planlama modeli ve ayrı bir dinamik yürütme tesisi; ileri-geri manevralar; dört planlayıcı ve dört denetleyicinin karşılaştırılması; ölçüm gürültüsü, aktüatör gecikmesi, düşük sürtünme ve model hatası; etkileşimli 2B simülasyon ve 3B görüntüleyici; otomatik deney, şekil ve rapor üretimi.

**Kapsam dışı:** ROS2/Gazebo (bilinçli olarak kullanılmadı; her şey saf Python ile çalışır), gerçek araç testi, konum belirleme (lokalizasyon) ve kamera tabanlı algılama, hareketli engellerin öngörüsü ve 3B arazi. Algılama yalnızca 2B lidar ile beklenmedik statik engellerin tespitini kapsar.

**Varsayımlar:** Düz zemin; engeller dışbükey çokgendir; konum ölçümü (isteğe bağlı gürültüyle) doğrudan alınır; araç parametreleri temsili değerlerdir (bir üreticinin verisi değildir); park hızları 1–2 m/s düzeyindedir.

| İP | Başlık | Çıktı | Durum |
|----|--------|-------|-------|
| İP1 | Literatür taraması ve problem formülasyonu | [references/references.md](references/references.md), [references.bib](references/references.bib) (50 kaynak, tamamı doğrulandı) | ✔ |
| İP2 | Araç modeli ve simülasyon ortamı | `vehicle/` (kinematik model + dinamik tesis), `collision/`, 16 senaryo | ✔ |
| İP3 | Planlayıcıların gerçeklenmesi | Hybrid A*, State Lattice, RRT*, TrajOpt (+ Reeds–Shepp/Dubins) | ✔ |
| İP4 | İzleme denetleyicilerinin gerçeklenmesi | Pure Pursuit, Stanley, LQR, MPC; ileri-geri geçiş yönetimi | ✔ |
| İP5 | Planlayıcı–denetleyici entegrasyonu | Yürütücü, izleyici, yeniden planlama; 2B GUI, canlı 3B simülasyon, 3B tekrar oynatıcı | ✔ |
| İP6 | Deney tasarımı ve ölçümler | D1–D10 deneyleri, T0 ayarı, `results/` | ✔ |
| İP7 | Analiz ve raporlama | [Teorik rapor (PDF)](docs/report/teorik_rapor.pdf) | ✔ |

Gereksinimlerin bu çıktılarla nasıl eşleştiği [docs/PLAN.md](docs/PLAN.md) içindeki izlenebilirlik tablosunda, kanıtları ise [docs/izlenebilirlik_kanit.md](docs/izlenebilirlik_kanit.md) dosyasında verilmiştir.

## 03 Kullanılan Yöntemler ve Algoritmalar

**Configuration Space:** Araç `C = ℝ² × S¹` uzayında `(x, y, θ)` ile temsil edilir. `C_obs`, aracın gövdesinin engelle kesiştiği konfigürasyonlardır. `θ` sabit tutularak alınan dilimler [F01](assets/figures/F01_cspace_slices.png) şeklinde gösterilmiştir.

**Çarpışma kontrolü:** Araç gövdesi yönlendirilmiş bir dikdörtgendir. Planlayıcılar, Ayırıcı Eksen Teoremi (SAT) ile vektörize ve kesin bir test kullanır. Açıklık ve güvenlik payı ölçümleri shapely ile kesin mesafe üzerinden yapılır. Güvenlik payı, dikdörtgenin her yönde büyütülmesiyle uygulanır.

**Planlayıcılar:**

| Yöntem | Kısa teori | Güçlü yön | Zayıf yön | Kullanım yeri |
|---|---|---|---|---|
| Hybrid A* (+ Reeds–Shepp) | Sürekli pozlu A*; ileri/geri sabit direksiyonlu yaylar; sezgisel `max(h_RS, h_holonomik)`; Reeds–Shepp analitik genişleme; hedeften başlangıca (park yerinden çıkış) arama | Dar alanlarda çok yönlü ve hızlı; D1 kataloğundaki çözülebilir senaryoların tümünde plan buldu | Eğrilik süreksiz; çözünürlüğe ve sezgisel ağırlığına duyarlı; optimal değil | Ana planlayıcı, TrajOpt sıcak başlangıcı |
| State Lattice | Kafes durumları + çevrim dışı üretilmiş kübik spiral ilkeller (16 yön) | Tekrarlanabilir; ilkeller arası eğrilik sürekli; arama ucuz | Ayrıklaştırma: uçlarda sıfır eğrilik etkin dönüş yarıçapını büyütür; dar alanda çözüm kaybı | Yapılandırılmış, geniş alanlar |
| RRT* (Reeds–Shepp kenarlı) | Rastgele örnekleme, yeniden bağlama, asimptotik optimallik | Yüksek boyutlu ve karmaşık geometride esnek | Dar geçitte (dar park boşluğu) örnek bulmak zor; sonuç rastgele | Açık alanlar, karşılaştırma |
| Trajectory Optimization (CasADi + IPOPT) | Serbest zamanlı OCP; δ durum, δ̇ sınırlı giriş; ayırıcı-doğru çarpışma kısıtları (kesin) | Eğrilik sürekli, direksiyon hızı sınırına uygun, izlenebilir yol | Yerel minimum; iyi bir başlangıç tahmini (Hybrid A*) gerekir; en pahalı adım | Son aşama: izlenebilir yörünge |

**İzleme denetleyicileri:**

| Denetleyici | Kısa teori | Güçlü yön | Zayıf yön |
|---|---|---|---|
| Pure Pursuit | İleride `L_d` uzaklıktaki noktaya giden yay: `κ = 2 sin α / L_d` | Basit, sağlam | Virajda köşe keser; `L_d` ayarına duyarlı |
| Stanley | `δ = ψ + atan(k e / (k_s + v))`; geri viteste eğrilik ileri beslemeli uyarlama | Düşük hızda iyi yakınsama | Geri viteste klasik yasa yetersiz |
| LQR | Arka aks hata modeli + her adımda ayrık Riccati | Tek tasarım her iki vitesi kapsar | Kısıtları bilmez |
| MPC (OSQP) | Önizlemeli, zamanla değişen doğrusal model; `|δ|` ve `|δ̇|` kısıtları | Aktüatör sınırlarını açıkça bilir | Sıçrayan eğriliği bilerek takip edemez; hesaplama yükü |

**İleri-geri geçiş yönetimi:** Plan sabit vitesli parçalara bölünür. Her parçanın sonunda araç durur; durarak direksiyon çevirmeye izin varsa tekerlekler bir sonraki parçanın başlangıç açısına getirilir. Hız profili, kalan mesafeyle orantılı olarak sıfıra iner.

**Planlayıcı–denetleyici etkileşimi:** Plan; konum, yön, vites ve eğriliği içeren yoğun bir yörünge olarak izleyiciye verilir. Bir izleyici (monitor) çarpışmayı, izleme ıraksamasını ve dünyadaki değişiklikleri denetler. Kalan plan geçersizleşirse araç durur ve mevcut pozdan yeniden plan yapılır.

**Algılama (2B lidar):** Beklenmedik engeller önceden bilinmez. Araç bunları 180 ışınlı, gürültülü ve menzili sınırlı bir 2B lidar ile algılar. Bilinen haritada açıklanamayan dönüşler kümelenir ve dışbükey engeller olarak haritaya eklenir. İzleyici, kalan planı güncellenmiş haritaya göre denetler ve plan geçersizleşirse aracı durdurup yeniden planlatır (`src/autopark/sensors/lidar.py`).

## 04 Yöntem Seçim Gerekçeleri ve Alternatifler

| Karar | Seçilen | Gerekçe | Değerlendirilen alternatifler (neden seçilmedi) |
|---|---|---|---|
| Simülasyon ortamı | Saf Python (numpy/scipy/shapely) | Windows'ta `pip install` ile kurulur; tüm modeller açık ve test edilebilir | ROS2 + Gazebo (Windows kurulumu ağır, Linux'a bağımlı; kapsam dışı bırakıldı) |
| Planlama modeli | Kinematik bisiklet (arka aks) | Düşük hızda yeterli doğruluk; kapalı formda yay integrasyonu; Reeds–Shepp ile uyumlu | Dinamik model ile planlama (v→0 tekilliği, maliyet) |
| Ana arama planlayıcısı | Hybrid A\* + Reeds–Shepp | Sürekli pozlar, ileri/geri, analitik genişleme; park literatüründe yaygın | Saf A\* ızgara (nonholonomic değil), PRM (çok sorgulu; tek park sorgusu için gereksiz) |
| Kafes planlayıcı | State Lattice (kübik spiral ilkeller) | Eğrilik sürekli ilkeller; tekrarlanabilirlik | Yalnızca yay ilkelleri (kafes noktalarına tam oturmaz) |
| Örnekleme planlayıcı | RRT\* + Reeds–Shepp kenarları | Asimptotik optimallik, kinematik uygun kenarlar | Kinodinamik RRT (kontrol örneklemeli; yakınsama çok yavaş), Dubins kenarları (geri vites yok) |
| Optimizasyon | CasADi + IPOPT, ayırıcı-doğru çarpışma kısıtı | Kesin çarpışma kısıtı, direksiyon hızı sınırı, Windows wheel | OBCA dual formülasyonu (daha fazla değişken), disk yaklaşımı (dar boşlukta aşırı muhafazakâr), scipy SLSQP (bu boyutta yavaş) |
| Denetleyiciler | Pure Pursuit, Stanley, LQR, MPC | Geometrik → model tabanlı → kısıtlı optimal; karşılaştırma için geniş yelpaze | Yalnızca iki denetleyici (dördü ödünleşimi daha iyi gösterir) |
| Yürütme modeli | Harmanlanmış kinematik/dinamik tek izli model + aktüatörler | Geri vites ve durma ile uyumlu; planlayıcıdan ayrı | Saf dinamik bisiklet (v→0'da tekil), tam araç modeli (kapsam dışı) |
| Algılama | 2B lidar + basit engel haritalayıcı | Engelin “kendiliğinden bilinmesi” yerine algılanması; menzil etkisi ölçülebilir | Kamera/derin öğrenme (kapsam dışı), kusursuz bilgi (oracle; karşılaştırma tabanı olarak tutuldu) |
| 2B görselleştirme | Matplotlib widget'ları | Ek bağımlılık yok, canlı parametre değişimi | pygame, Dear PyGui (ek bağımlılık, çizim katmanının yeniden yazılması) |
| 3B görselleştirme | three.js: canlı sayfa + yerel sunucu (standart kütüphane, SSE) ve tek dosyalık tekrar oynatıcı | Fizik Python'da kalır, tarayıcı yalnızca çizer; ek bağımlılık yok, çevrimdışı | PyVista (VTK, ~100 MB), plotly 3D (rijit gövde animasyonu hantal), Open3D/Panda3D (ağır), WebSocket kütüphaneleri (ek bağımlılık; tek yönlü akış için SSE yeterli) |
| Rapor | Markdown → pandoc → Typst PDF (depoda yalnızca PDF; md/docx yerelde üretilir) | Tüm sayılar veriden; LaTeX kurulumu gerekmez | LaTeX (MiKTeX/TeX Live kurulumu gerekir) |

## 05 Sistem Mimarisi ve Temel Çalışma Akışı

![Sistem mimarisi](docs/diagrams/mimari.png)

![Temel çalışma akışı](docs/diagrams/calisma_akisi.png)

```
scenario.yaml ─▶ Dünya (engeller, park yeri, hedef) ─▶ Planlayıcı (yalnızca kinematik model) ─▶ Yol [(x,y,θ,κ,vites)]
                                                                                                  │
                         ┌───── yeniden planla (plan geçersiz / dünya değişti) ◀──────────────────┤
                         │                                                                        ▼
                  İzleyici (monitor)  ◀── çapraz iz hatası, çarpışma ──  Denetleyici (PP / Stanley / LQR / MPC)
                         ▲                                                + hız profili + geçiş yöneticisi
                         │                                                                        │ (v_cmd, δ_cmd)
                         └──── ölçüm (gürültülü) ◀── Fiziksel tesis (aktüatör + lastik + μ) ◀──────┘
```

Planlayıcı modülleri yürütme tesisini hiçbir zaman içe aktarmaz; bu ayrım bir birim testle korunur.

## 06 Geliştirme Araçları / Simülasyon Ortamı

- **Yazılım:** Python 3.11; numpy, scipy, shapely, pandas, CasADi (IPOPT, OSQP), matplotlib (2B GUI), three.js r158 (3B görüntüleyici, depoya gömülü), pandoc + Typst (rapor).
- **Araç parametreleri (sedan):** `L = 2.7 m`, `δ_max ≈ 34.4°` (0.60 rad), boyutlar `4.6 × 1.85 m`, `ρ_min ≈ 3.95 m`, maks. park hızı `1.5 m/s`, direksiyon hız sınırı `0.5 rad/s`; `compact` ve `van` profilleri de vardır (`src/autopark/vehicle/params.py`).
- **Zaman adımları:** denetleyici `0.05 s` (20 Hz), tesis entegrasyonu RK4 `0.005 s`.
- **Belirsizlik:** ölçüm gürültüsü, direksiyon gecikmesi ve zaman sabiti, direksiyon hız sınırı, sürtünme `μ`, dingil mesafesi model hatası, durarak direksiyon çevirememe.

- **Geliştirme araçları:** Python 3.11, pytest, git, CasADi (IPOPT/OSQP), shapely, matplotlib, pandoc (`pypandoc_binary`), Typst (`typst` paketi), three.js r158.

### Senaryo kataloğu

| ID | Senaryo | Amaç |
|---|---|---|
| S01 | Paralel park, rahat boşluk (1.6 × araç boyu) | Nominal durum |
| S02 | Paralel park, dar boşluk (1.25 × araç boyu) | Çok sayıda ileri-geri manevra |
| S03 / S03b | Dik park, geri giriş / ileri giriş | Hedef yönelimi değişince farklı manevra |
| S04 / S04b | 45° / 60° açılı park | Açıya göre manevra; 60° kafes yönlerinde yok |
| S05 | Dar koridorlu dik park (koridor 4.5 m) | Zorlanma |
| S06 | Araç boyundan kısa boşluk | İmkânsız: tüm planlayıcılar başarısız olmalı |
| S06b | Araç boyu + 0.3 m boşluk | Sığar ama manevra bulunamaz |
| S07 | Yürütme sırasında yola engel eklenir | Plan geçersizleşmesi + yeniden planlama |
| S08 | Rastgele başlangıç pozları (sabit tohum) | Başarı dağılımı |
| S09 / S09b | Aynı boşlukta van / compact araç | Araç boyutu ve dönüş yarıçapı etkisi |
| S10 | Düşük sürtünme + gürültü + gecikme + model hatası | Dinamik koşullar |
| S11 | Dar şeritte dar paralel park, sınırlı direksiyon hızı | Geometrik geçerli ama izlenemez vakası |
| S12 | S03'te hedef pozu kaydırılmış ve döndürülmüş | Hedef yerleşimi değişimi |

Senaryolar parametriktir (`simulation/scenarios/*.yaml`); boşluk, koridor, açı ve hedef kayması GUI'deki kaydırıcılarla canlı olarak değiştirilebilir.

## 07 Kurulum ve Projeyi Çalıştırma Adımları

### Kurulum (Windows)

Gereken tek şey Python 3.11'dir (bu makinede `py` başlatıcısıyla erişilir). Derleme gerektiren veya Linux'a özgü bağımlılık yoktur. pandoc, `pypandoc_binary` paketiyle birlikte gelir.

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
pytest
```

### Hızlı Başlangıç

**Canlı 3B simülasyon** (tarayıcıda, tek komut):

```powershell
python -m autopark.sim --live3d
```

Komut yerel bir sunucu başlatır (`http://127.0.0.1:8765/`, port doluysa sonraki boş port) ve tarayıcıyı kendisi açar. Fizik Python'da adım adım çalışır: araç durumu, plan, lidar noktaları ve olaylar her denetim adımında (20 Hz) sayfaya akar, sayfa yalnızca gelen durumu çizer. Sayfada senaryo, planlayıcı, denetleyici ve yürütme modeli seçilir. **Planla + Yürüt**, **Engel ekle** (yürütme sırasında kalan yola engel koyar; plan geçersizleşir, araç durur ve yeniden planlar), **Duraklat / Devam**, **Durdur**, hız (0.5×–4×) ve kamera (üstten / takip / serbest) denetimleri vardır. İnternet gerekmez; three.js depoda gömülüdür. Sunucu yalnızca bu bilgisayardan erişilebilir (127.0.0.1). Kapatmak için terminalde Ctrl+C. Seçenekler: `--port 9000`, `--no-browser`, `--scenario S07`.

**Etkileşimli 2B simülasyon** (matplotlib penceresi):

```powershell
python -m autopark.sim
```

Pencere ekran çözünürlüğüne göre boyutlanır ve ekranın ortasında açılır. Oynatma gerçek zamanın 2 katı hızındadır. Statik sahne bir kez çizildiği ve yalnızca hareket eden öğeler güncellendiği için akıcıdır: kare süresi 282 ms'den 8 ms'ye indi ([ölçüm](results/tests/gui_performans.json)).

Bu pencerede senaryo, planlayıcı, denetleyici ve yürütme modeli seçilebilir. Boşluk/koridor genişliği, hedef kayması, sürtünme, gürültü, direksiyon gecikmesi ve güvenlik payı kaydırıcılarla değiştirilir. **Planla + Yürüt** düğmesi çalıştırır, **Engel ekle** düğmesi yürütme sırasında yola beklenmedik bir engel koyar. Ekranda ileri (mavi) ve geri (kırmızı) yol parçaları, geçiş noktaları, aracın izi, ön tekerlek açısı, güvenlik payı çerçevesi, ±δmax sınırlı direksiyon grafiği, hız (geri vites gölgeli) ve çapraz iz hatası görünür.

Diğer kullanım örnekleri:

```powershell
python -m autopark.sim --scenario S02 --planner trajopt --controller lqr
python -m autopark.sim --scenario S07 --headless --gif assets/media/s07.gif --html3d simulation/viewer3d/s07.html
python -m autopark.sim --list
```

Hazır gösterim kayıtları (`python simulation/make_media.py` ile üretilir):

| Dosya | Gösterdiği |
|---|---|
| [S01 – Hybrid A* + LQR, ideal kinematik](assets/media/S01_hybrid_astar_lqr_kinematic.gif) | Paralel park, ileri-geri manevra |
| [S02 – TrajOpt + LQR, dinamik tesis](assets/media/S02_trajopt_lqr_dynamic.gif) | Dar paralel park, çok sayıda geçiş, başarılı |
| [S02 – Hybrid A* + LQR, dinamik tesis](assets/media/S02_hybrid_astar_lqr_dynamic.gif) | Aynı geometri, eğriliği süreksiz plan: izlenemez, çarpışma |
| [S03 – TrajOpt + Stanley, dinamik tesis](assets/media/S03_trajopt_stanley_dynamic.gif) | Dik park, geri giriş |
| [S04b – Hybrid A* + Pure Pursuit](assets/media/S04b_hybrid_astar_pure_pursuit_kinematic.gif) | 60° açılı park |
| [S07 – engel %50, Hybrid A* + LQR](assets/media/S07_obs0.5_hybrid_astar_lqr_kinematic.gif) / [S07 – engel %30, State Lattice + LQR, dinamik](assets/media/S07_obs0.3_state_lattice_lqr_dynamic.gif) | Plan geçersizleşmesi → dur → yeniden planla |
| [S11 – Hybrid A* / TrajOpt + LQR, dinamik](assets/media/S11_hybrid_astar_lqr_dynamic.gif) | Sınırlı direksiyon hızı ve durarak direksiyon çevirememe: iki plan da izlenemez |

**3B tekrar oynatıcı:** Hesaplanmış bir koşu, sunucu gerektirmeyen tek dosyalık bir HTML olarak da dışa aktarılabilir (`--html3d`). Dosya çift tıklayınca tarayıcıda açılır ve internet gerektirmez. Üstten, takip ve serbest kamera seçenekleri ile zaman çubuğu vardır. Hazır örnekler [simulation/viewer3d](simulation/viewer3d) klasöründe, GIF'ler [assets/media](assets/media) klasöründedir.

## 08 Test, Deney, Metrik ve Örnek Çıktılar

### Testler

```powershell
pytest
```

Birim ve entegrasyon testleri (`tests/`) şunları doğrular:
- model tutarlılığı ve nonholonomic kısıt,
- çarpışma denetiminin shapely ile birebir uyumu,
- Reeds–Shepp/Dubins doğruluğu (simetri, üçgen eşitsizliği, uç noktalar),
- her planlayıcının basit senaryoyu çözmesi ve imkânsız düzeni doğru nedenle reddetmesi,
- denetleyicilerin yakınsaması ve tesisin kinematik modele yakınsaması,
- lidar ışın izleme ile engel algılama → yeniden planlama zinciri,
- GUI ve dışa aktarımlar,
- dört proje bloğunun birebir korunması.

Son test çıktısı `results/tests/` klasöründedir. GUI ve 3B görüntüleyicinin uçtan uca el ile test kaydı [results/tests/gui_test_kaydi.md](results/tests/gui_test_kaydi.md) dosyasındadır.

### Deneyler ve metrikler

**Metrikler:**

| Kategori | Metrik |
|----------|--------|
| Başarı | Çarpışmasız ve toleranslar içinde hedefe ulaşma oranı; başarısızlık nedeni |
| Hedef doğruluğu | Son konum hatası (m), son yönelim hatası (°) |
| Manevra karmaşıklığı | İleri-geri geçiş sayısı, yol uzunluğu, direksiyon eforu `Σ|Δδ|`, `∫δ² dt` |
| Güvenlik payı | Plan ve yürütme boyunca minimum açıklık (shapely, kesin) |
| İzlenebilirlik | Çapraz iz hatası (ortalama/maks.), direksiyon ve direksiyon hızı doyma oranı, “kinematikte başarılı / dinamikte başarısız” sınıfı |
| Hesaplama | Planlama süresi, genişletilen düğüm / ağaç boyutu, yeniden planlama süresi |

**Deney planı:**

| Deney | Amaç |
|-------|------|
| D1 | Planlayıcı × denetleyici × yürütme modeli ana matrisi (12 senaryo; RRT* 5 tohum). D2 (denetleyici karşılaştırması) ve D8 (araç profilleri) bu matristen çıkarılır. |
| D3 | Geometrik yol ile izlenebilir yol farkı: holonomik kestirme, yalnız ileri giden araç, direksiyon hız sınırı ve gecikme taramaları |
| D4 | Park yeri geometrisi: paralel boşluk uzunluğu ve dik park koridor genişliği taramaları |
| D5 | Sürtünme, gürültü (5 tohum), gecikme ve dingil mesafesi hatasının etkisi; S10 birleşik koşullar |
| D6 | Hesaplama maliyeti ve arama yönü (ileri / ters / otomatik), çözümsüz düzenler |
| D7 | Beklenmedik engel, plan geçersizleşmesi ve yeniden planlama |
| D9 | Güvenlik payı taraması (planlanabilirlik ↔ izleme toleransı) |
| D10 | Rastgele başlangıç pozları (20 tohum) |
| T0 | Denetleyicilerin eşit bütçeli ayarı (yalnızca S01, S03, S04) |

Rastgele olan her şey sabit tohumla üretilir; ortalamaların yanında koşu sayıları da tablolarda verilir.

### Sonuçlar

Aşağıdaki özet tablo `python -m autopark.report build` ile deney verisinden otomatik olarak üretilir. Ayrıntılı analiz için [teorik raporun](docs/report/teorik_rapor.pdf) 13. bölümüne, tüm şekiller için [assets/figures](assets/figures) klasörüne bakın.

<!-- RESULTS:START -->
**Planlayıcılar (D1, 12 senaryo; ortalamalar başarılı planlar üzerinden):**

| Planlayıcı | Planlama başarısı (D1) | Medyan planlama süresi (s) | Ort. ileri-geri geçiş | Ort. plan açıklığı (m) | En iyi yürütme — ideal kinematik | En iyi yürütme — dinamik tesis |
|---|---|---|---|---|---|---|
| Hybrid A* | %83 | 0.24 | 2.0 | 0.15 | %90 (Stanley) | %50 (Pure Pursuit) |
| State Lattice | %50 | 0.28 | 4.3 | 0.16 | %50 (Pure Pursuit) | %17 (Pure Pursuit) |
| RRT* | %75 | 2.38 | 1.7 | 0.23 | %96 (Stanley) | %24 (Pure Pursuit) |
| TrajOpt | %83 | 7.03 | 2.0 | 0.10 | %100 (Stanley) | %100 (Stanley) |

**Denetleyiciler (D1 planları, dinamik tesiste yürütme başarısı):**

| Denetleyici | Hybrid A* (dinamik) | State Lattice (dinamik) | RRT* (dinamik) | TrajOpt (dinamik) | Ort. son konum hatası, TrajOpt + dinamik (m) | Ort. son yönelim hatası, TrajOpt + dinamik (°) |
|---|---|---|---|---|---|---|
| Pure Pursuit | %50 | %17 | %24 | %80 | 0.838 | 9.19 |
| Stanley | %0 | %0 | %7 | %100 | 0.040 | 0.86 |
| LQR | %0 | %17 | %9 | %100 | 0.021 | 0.47 |
| MPC | %10 | %17 | %4 | %70 | 2.493 | 36.80 |

**Ana bulgu:** Aynı planlar ideal kinematik modelde ve fiziksel tesiste yürütüldüğünde 145 plan–denetleyici çifti “kinematikte başarılı / dinamikte başarısız” sınıfına düşmüştür. Bu çiftler ağırlıkla eğriliği süreksiz planlardan (Hybrid A*, RRT*, State Lattice) gelir. Direksiyon hızı sınırını planlamaya katan TrajOpt yolları fiziksel tesiste izlenebilir kalmıştır (ayrıntı: rapor §13.2). İmkânsız düzenlerde (S06, S06b) tüm planlayıcılar başarısız olmuş ve nedenleri kaydedilmiştir. S07'de beklenmedik engel planı geçersiz kılmış ve yeniden planlama tetiklenmiştir.

Şekiller: [yürütme matrisi](assets/figures/F04_execution_matrix.png), [S11 izleri](assets/figures/F07_S11_traces.png), [geometri taramaları](assets/figures/F09_geometry_sweeps.png), [güvenlik payı](assets/figures/F13_margin_sweep.png).
<!-- RESULTS:END -->

### Deneylerin Tekrarı

```powershell
python -m autopark.experiments run --all      # tüm deneyler (paralel)
python -m autopark.experiments run --exp D3   # tek deney
python -m autopark.experiments figures        # şekiller + özet tablolar
python -m autopark.report build               # teorik rapor (PDF; md/docx yerel ara çıktı) + README sonuç tablosu
python -m autopark.report refs                # kaynakları Crossref ile yeniden doğrula ve derle
```

Her deney `results/<deney>/runs.csv` (koşu başına bir satır) ve `meta.json` (git commit, tarih, platform) dosyalarını üretir. Rapor, tablo ve şekiller yalnızca bu dosyalardan türetilir.

## 09 Yol Haritası ve İlerleme Günlüğü

Ayrıntılı ve tarihli günlük: [docs/ilerleme_gunlugu.md](docs/ilerleme_gunlugu.md). Proje planı ve gereksinim izlenebilirliği: [docs/PLAN.md](docs/PLAN.md), [docs/izlenebilirlik_kanit.md](docs/izlenebilirlik_kanit.md).

| Tarih | Kilometre taşı |
|---|---|
| 2026-11-11 | Depo, README iskeleti, klasör yapısı, ekip CV'leri |
| 2026-12-18 | Plan ve izlenebilirlik tablosu onaylandı; araç modeli, çarpışma, senaryolar |
| 2026-12-18 | Reeds–Shepp/Dubins (PythonRobotics ile doğrulandı); dört planlayıcı |
| 2026-12-18 | Fiziksel tesis, dört denetleyici, 2B GUI, 3B görüntüleyici |
| 2026-12-18 | Deneyler D1–D10, denetleyici ayarı, teorik rapor, 50 doğrulanmış kaynak |
| 2026-12-18 | Klasör düzeni, lidar algılama, diyagramlar, GUI'nin uçtan uca testi |
| 2026-12-18 | Canlı 3B simülasyon (yerel sunucu), 2B GUI hızlandırma, tesiste geri vites fren düzeltmesi ve deneylerin yeniden koşulması, repo düzeni |
| Planlandı | Kaynak PDF'leriyle atıfların rafine edilmesi; ekip içi gözden geçirme ve sunum |

## 10 Araştırma Kaynakları ve Referanslar

Tam ve doğrulanmış kaynak listesi (50 kaynak; konuya göre gruplu; her kaynağın önemi, doğrulama durumu ve açık erişim bağlantısı): [references/references.md](references/references.md). BibTeX: [references/references.bib](references/references.bib). Kaynak → rapor bölümü eşlemesi: [references/source_map.md](references/source_map.md).

Başlıca kaynaklar: Reeds & Shepp (1990), Dubins (1957), LaValle (2006), Dolgov ve ark. (2010), Pivtoraiko, Knepper & Kelly (2009), Karaman & Frazzoli (2011), Zhang, Liniger & Borrelli (2021), Kong ve ark. (2015), Coulter (1992), Hoffmann ve ark. (2007), Rawlings, Mayne & Diehl (2017), Paden ve ark. (2016).

## 11 Klasör Yapısı

| Klasör / dosya | İçerik |
|---|---|
| [README.md](README.md) | Proje tanıtımı ve takip (bu dosya) |
| [src/autopark/](src/autopark) | Kaynak kodlar |
| [simulation/](simulation) | Çalışan simülasyon: başlatıcı, senaryolar, canlı 3B sayfası ve 3B tekrar oynatıcı, medya üretici |
| [docs/](docs) | Plan, teorik rapor (PDF), diyagramlar, izlenebilirlik, ilerleme günlüğü |
| [results/](results) | Deney çıktıları (CSV/JSON), özet tablolar, test çıktıları |
| [cv/](cv) | Tüm grup üyelerinin CV'leri |
| [requirements.txt](requirements.txt) | Yazılım bağımlılıkları (sabitlenmiş sürümler) |
| [assets/](assets) | Görseller (şekiller) ve medya (GIF) |
| [references/](references) | Araştırma kaynakları, BibTeX, kaynak→bölüm eşlemesi |

```
├── src/autopark/        Python paketi
│   ├── geometry/        açı yardımcıları, Path, Reeds–Shepp, Dubins
│   ├── vehicle/         araç profilleri, kinematik model, dinamik tesis
│   ├── collision/       SAT çarpışma denetimi, shapely mesafe, mesafe alanı
│   ├── planners/        Hybrid A*, State Lattice (+ ilkel üretici), RRT*, TrajOpt
│   ├── controllers/     referans/hız profili, Pure Pursuit, Stanley, LQR, MPC
│   ├── sim/             senaryolar, yürütücü, plan→yürüt hattı, CLI
│   ├── experiments/     deney tanımları, paralel koşucu, ayar, şekiller
│   ├── sensors/         2B lidar ve engel haritalayıcı
│   ├── viz/             2B GUI, canlı 3B sunucusu, GIF üretici, 3B HTML dışa aktarımı
│   └── report/          kaynak doğrulama/derleme, diyagramlar, rapor üretimi
├── simulation/          başlatıcı, senaryolar (YAML), 3B görüntüleyici, medya üretici
├── results/             deney çıktıları (D1–D10, T0), özet tablolar, test çıktıları
├── docs/                plan, izlenebilirlik, ilerleme günlüğü, diyagramlar, teorik rapor
├── references/          references.md, .bib, kaynak→bölüm eşlemesi, pdf/ (git dışı)
├── assets/              üretilen şekiller ve videolar
├── tests/               pytest testleri
└── cv/                  ekip CV'leri
```

## 12 Sınırlılıklar

- Fiziksel tesis basitleştirilmiş bir tek izli modeldir (düz zemin, harmanlanmış kinematik/dinamik model, `tanh` doymalı lastik). Gerçek bir araçla doğrulanmamıştır.
- Park hızlarında lastik kaymasının etkisi küçüktür. İzlenebilirlik farkı ağırlıkla aktüatör dinamiğinden (direksiyon hızı sınırı, gecikme) kaynaklanır; kayma etkisi ancak düşük sürtünme ve daha yüksek hızlarda belirginleşir.
- Denetleyici ayar senaryoları (S01, S03, S04) değerlendirme kümesinde de yer alır; bu nedenle bu senaryolardaki denetleyici sonuçları iyimser olabilir. Raporda (§13.2) bu senaryolar çıkarılarak hesaplanan başarı oranları ayrıca verilir. Ayrı bir ayar kümesiyle yeniden ayar yapılmamıştır.
- Yürütme sırasında plan geçersizleşince yeniden planlama, hız nedeniyle TrajOpt yerine her zaman Hybrid A* ile yapılır. TrajOpt ile başlayan bir koşuda yeni yol eğriliği süreksiz bir yoldur ve dinamik tesiste izlenemeyebilir.
- Tesiste geri viteste frenin yanlış sınırla (`max_accel`) kısıtlandığı bir hata 2026-12-18'de düzeltildi ve tüm deneyler yeniden koşuldu. Denetleyici ayarı (T0) düzeltmeden önceki tesisle yapılmıştır.
- Planlayıcılar sabit zaman bütçeleriyle (30 s) ve tek bir parametre setiyle değerlendirilmiştir. Hybrid A* ağırlıklı A* (w = 2) kullanır. Süreler tek bir makinede ölçülmüştür.
- Algılama, konum belirleme ve hareketli engeller kapsam dışıdır; engeller dışbükey çokgendir.
- Algılama yalnızca 2B lidar ile engel tespitini kapsar; konum belirleme (lokalizasyon), nesne takibi ve hareketli engel öngörüsü yoktur. Lidar nesnenin yalnızca görünen yüzeyini görür; çıkarılan engel şekli yaklaşıktır.

## 13 Lisans ve Atıf

- Kod bu proje ekibine aittir. PythonRobotics (MIT lisansı) yalnızca Reeds–Shepp gerçeklemesini doğrulamak için karşılaştırma amaçlı kullanılmış, kodu kopyalanmamıştır ([references/references.md](references/references.md)).
- three.js r158 MIT lisansıyla `simulation/viewer3d/vendor/` altında dağıtılır ([lisans](simulation/viewer3d/vendor/THREE_LICENSE)).
- CasADi, IPOPT, OSQP, NumPy, SciPy, Shapely, Matplotlib, pandas ve pandoc kendi lisanslarıyla kullanılmıştır.
