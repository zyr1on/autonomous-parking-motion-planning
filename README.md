# Autonomous Parking with Nonholonomic Motion Planning

[![CI](https://github.com/zyr1on/autonomous-parking-motion-planning/actions/workflows/ci.yml/badge.svg)](https://github.com/zyr1on/autonomous-parking-motion-planning/actions/workflows/ci.yml) ![Python 3.11](https://img.shields.io/badge/python-3.11-blue) ![Platform: Windows](https://img.shields.io/badge/platform-Windows-lightgrey)

Nonholonomic kısıtlı bir aracın dar park alanlarında çarpışmasız planlanması ve fiziksel bir araç modeliyle izlenmesi. Dört planlayıcı ve dört izleme denetleyicisi aynı altyapıda karşılaştırılır; etkileşimli 2B ve canlı 3B simülasyon içerir.

![Demo: dik park sırasında yaya geçişi — araç durur, bekler, aynı planla devam eder (TrajOpt + LQR, dinamik tesis)](assets/media/S13_trajopt_lqr_dynamic.gif)

*S13: TrajOpt planı LQR ile fiziksel tesis üzerinde yürütülüyor. Yaya (pembe) aracın yolunu kesince araç durur, yol açılınca aynı planla devam eder. Mavi: ileri, kırmızı: geri yol parçaları; siyah: gerçekleşen iz.*

> Simülasyonu çalıştırmak için: [Hızlı Başlangıç](#hızlı-başlangıç). Sonuçlar: [Sonuçlar](#sonuçlar).

## 01 Proje Adı, Konu Numarası ve Grup Üyeleri

| Alan | Bilgi |
|---|---|
| Proje adı | **Autonomous Parking with Nonholonomic Motion Planning** (Nonholonomic Hareket Planlama ile Otonom Park) |
| Proje alanı | Autonomous Driving & Optimal Control |
| Ders | Robot Tasarım Projesi |
| Konu numarası | 12 |
| Grup numarası | 08 |

| Ad Soyad | Öğrenci No |
|----------|-----------|
| Semih Özdemir | 032390072 |
| Muhsin Yılmaz | 032390035 |
| Mustafa Ozan Aydın | 032390049 |
| Eren Boylu | 032390068 |
| Arda Berat Kosor | 032390048 |

## 02 Amaç, Problem Tanımı ve Proje Kapsamı

### Proje Amacı ve Problem Tanımı

**Amaç:** Otonom bir aracın, park etmiş araçlar arasındaki boşluğa güvenli biçimde yerleşmesini sağlayan bir planlama ve kontrol zinciri geliştirmek ve bunu sanal bir park alanında göstermek.

**Problem:** Araç yana kayamaz (nonholonomic kısıt) ve direksiyon açısı sınırlı olduğu için en küçük bir dönüş yarıçapı vardır. Bu yüzden dar yerlerde park ancak ileri-geri manevralarla yapılabilir. Kinematik bisiklet modeli (arka aks referanslı; `L` dingil mesafesi, `δ` direksiyon açısı):

```
ẋ = v·cos θ,   ẏ = v·sin θ,   θ̇ = (v/L)·tan δ,   |δ| ≤ δ_max  →  ρ_min = L / tan(δ_max)
```

**“Geometrik olarak mümkün ≠ izlenebilir”:** Çarpışmasız ve eğriliği sınır içinde kalan bir yol, gerçek araçta yürütülebilir olmak zorunda değildir. Örneğin Hybrid A\* yollarında eğrilik anlık olarak sıçrar; direksiyonu sonlu hızla dönen ve gecikmeli tepki veren bir araç bu sıçramayı izlerken yoldan sapar. Bu yüzden her plan **iki modelde** yürütülür: ideal kinematik model ve aktüatör dinamiği ile lastik kayması içeren fiziksel tesis.

**Başarı tanımı:** Araç gövdesi hiçbir engelle kesişmeden hedefe ulaşır; son konum hatası ≤ 0.25 m, son yönelim hatası ≤ 5° olur ve yürütme zaman aşımına uğramaz.

### Kapsam ve İş Paketleri

**Kapsam:** 2B park alanı; statik engeller ve yürütme sırasında eklenen, 2B lidar ile algılanan beklenmedik engel; yolu kesen yaya (dur-bekle-devam); ileri-geri manevralar; ölçüm gürültüsü, gecikmesi ve kaybı, lidar ışın kaybı, aktüatör gecikmesi, düşük sürtünme, eğimli zemin ve model hatası. **Kapsam dışı:** ROS2/Gazebo (her şey saf Python), gerçek araç, lokalizasyon, kamera ile algılama, hareketli engellerin algılanması ve hareketlerinin öngörülerek planlanması.

| İP | Başlık | Çıktı |
|----|--------|-------|
| İP1 | Literatür ve problem formülasyonu | [references.md](references/references.md) (50 doğrulanmış kaynak) |
| İP2 | Araç modeli ve simülasyon ortamı | kinematik model, dinamik tesis (eğim dahil), çarpışma denetimi, 19 senaryo |
| İP3 | Planlayıcılar | Hybrid A\*, State Lattice, RRT\*, TrajOpt (+ Reeds–Shepp / Dubins) |
| İP4 | İzleme denetleyicileri | Pure Pursuit, Stanley, LQR, MPC; ileri-geri geçiş yönetimi |
| İP5 | Entegrasyon ve simülasyon | yürütücü, izleyici, yeniden planlama, yayaya yol verme, 2B GUI, canlı 3B (karşılaştırma modu) |
| İP6 | Deneyler | D1–D11, denetleyici ayarı (T0), [results/](results) |
| İP7 | Rapor | [Teorik rapor (PDF)](docs/report/teorik_rapor.pdf) |

Gereksinim izlenebilirliği: [docs/PLAN.md](docs/PLAN.md), kanıtlar: [docs/izlenebilirlik_kanit.md](docs/izlenebilirlik_kanit.md).

## 03 Kullanılan Yöntemler ve Algoritmalar

**Planlayıcılar** (yalnızca kinematik modeli kullanır):

| Yöntem | Kısa teori | Güçlü yön | Zayıf yön |
|---|---|---|---|
| Hybrid A\* (+ Reeds–Shepp) | Sürekli pozlu A\*; ileri/geri sabit direksiyonlu yaylar; Reeds–Shepp analitik genişleme; hedeften geriye arama | Dar alanda hızlı ve güvenilir plan bulur | Eğrilik süreksiz; optimal değil |
| State Lattice | Kafes durumları + çevrim dışı üretilmiş kübik spiral ilkeller (16 yön) | Tekrarlanabilir, eğrilik sürekli | Ayrıklaştırma: dar alanda çözüm kaybı |
| RRT\* (Reeds–Shepp kenarlı) | Rastgele örnekleme, yeniden bağlama | Karmaşık geometride esnek | Dar geçitte zorlanır; sonuç rastgele |
| TrajOpt (CasADi + IPOPT) | Serbest zamanlı optimal kontrol; direksiyon hızı sınırı; kesin çarpışma kısıtları; Hybrid A\* sıcak başlangıcı | Eğrilik sürekli, izlenebilir yol | En pahalı adım; sıcak başlangıca bağımlı |

**İzleme denetleyicileri** (fiziksel tesis üzerinde çalışır):

| Denetleyici | Kısa teori | Güçlü yön | Zayıf yön |
|---|---|---|---|
| Pure Pursuit | İleride `L_d` uzaklıktaki noktaya giden yay | Basit, sağlam | Virajda köşe keser |
| Stanley | Ön aks hatası + yönelim hatası; geri viteste eğrilik ileri beslemesi | Düşük hızda iyi yakınsama | Geri viteste uyarlama gerekir |
| LQR | Arka aks hata modeli, her adımda ayrık Riccati | Tek tasarım iki vitesi kapsar | Kısıtları bilmez |
| MPC (OSQP) | Önizlemeli doğrusal model; `|δ|` ve `|δ̇|` kısıtları | Aktüatör sınırlarını bilir | Hesaplama yükü |

**Orijinal algoritmalarla farklar:** Algoritmalar kaynaklarındaki biçimleriyle gerçeklenmiştir; A\* tabanlı aramalar standart (ağırlıksız, w = 1) sezgiselle çalışır. Bilinçli farklar şunlardır:
- **Arama yönü:** Hybrid A\*, State Lattice ve RRT\* aramaya önce hedeften (park yerinden çıkış yönünde) başlar, bulamazsa başlangıçtan arar. Araç iki yönde de gidebildiği için hedeften bulunan yol ters çevrildiğinde geçerli bir park manevrasıdır; algoritmanın kendisi değişmez. Orijinal yön (başlangıçtan ileri) D6 deneyinde ayrıca ölçülmüştür: dar senaryolarda çözüm bulamaz (rapor 13.5).
- **Yumuşatma:** Hybrid A\*'ın orijinalinde aramadan sonra bir yol yumuşatma adımı vardır. Burada bu rolü TrajOpt üstlenir; tablolardaki “Hybrid A\*” yumuşatılmamış ham yoldur.
- **Geri vites:** Pure Pursuit ve Stanley'nin orijinal yasaları ileri sürüş içindir. Park geri vites gerektirdiği için geri viteste Pure Pursuit aynı geometriyi ters yönde uygular; Stanley ise arka aks hatası ve eğrilik ileri beslemesiyle çalışır.

**Çarpışma denetimi:** Araç gövdesi yönlendirilmiş dikdörtgendir; planlayıcılar Ayırıcı Eksen Teoremi (SAT) ile vektörize ve kesin test kullanır, açıklık ölçümleri shapely ile yapılır.

**Yürütme:** Plan sabit vitesli parçalara bölünür; her parçanın sonunda araç durur ve vites değiştirir. Bir izleyici çarpışmayı, izleme ıraksamasını ve dünyadaki değişiklikleri denetler; plan geçersizleşirse araç durur ve mevcut pozdan yeniden planlar. Bir yaya planın önümüzdeki 3 m'sinin süpüreceği alana yaklaşırsa (2 s ileriye öngörü, 0.5 m pay) araç durur, yol 1 s boyunca açık kalınca aynı planla devam eder; yayanın konumu doğrudan bilinir.

**Eğim ve algılayıcı bozulması:** Tesis, eğimli zeminde yerçekiminin boylamasına bileşenini hesaba katar; hız döngüsü bunu ileri beslemeyle karşılar (kapatılabilir), frenler aracı eğimde tutar. Konum ölçümüne gürültü, gecikme ve ölçüm kaybı, lidara ışın kaybı eklenebilir.

**Algılama:** Beklenmedik engeller 180 ışınlı, gürültülü ve menzili sınırlı bir 2B lidar ile algılanır; haritada açıklanamayan noktalar kümelenip engel olarak eklenir.

## 04 Yöntem Seçim Gerekçeleri ve Alternatifler

| Karar | Seçilen | Gerekçe | Seçilmeyen alternatifler |
|---|---|---|---|
| Ortam | Saf Python (numpy/scipy/shapely) | Windows'ta `pip install` ile kurulur; tüm modeller açık ve test edilebilir | ROS2 + Gazebo (Linux'a bağımlı, kurulumu ağır) |
| Planlama modeli | Kinematik bisiklet | Düşük hızda yeterli; Reeds–Shepp ile uyumlu | Dinamik modelle planlama (v→0 tekilliği) |
| Arama planlayıcısı | Hybrid A\* + Reeds–Shepp | İleri/geri, analitik genişleme; park literatüründe yaygın | Izgara A\* (nonholonomic değil), PRM |
| Optimizasyon | CasADi + IPOPT | Kesin çarpışma kısıtı, direksiyon hızı sınırı | OBCA, disk yaklaşımı, scipy SLSQP |
| Yürütme modeli | Kinematik/dinamik harmanlanmış tek izli model + aktüatörler | Geri vites ve durma ile uyumlu | Saf dinamik bisiklet (v→0'da tekil) |
| 2B görselleştirme | Matplotlib | Ek bağımlılık yok | pygame, Dear PyGui |
| 3B görselleştirme | three.js + yerel sunucu (standart kütüphane, SSE) | Fizik Python'da kalır; çevrimdışı çalışır | PyVista, plotly 3D, Open3D |
| Rapor | Markdown → pandoc → Typst PDF | Tüm sayılar veriden; LaTeX gerekmez | LaTeX |

## 05 Sistem Mimarisi ve Temel Çalışma Akışı

![Sistem mimarisi](docs/diagrams/mimari.png)

![Temel çalışma akışı](docs/diagrams/calisma_akisi.png)

Planlayıcı modülleri yürütme tesisini hiçbir zaman içe aktarmaz; bu ayrım bir birim testle korunur.

## 06 Geliştirme Araçları / Simülasyon Ortamı

- **Yazılım:** Python 3.11, numpy, scipy, shapely, pandas, CasADi (IPOPT, OSQP), matplotlib, three.js r158 (depoda gömülü), pandoc (`pypandoc_binary`) ve Typst, pytest.
- **Araç (sedan):** `L = 2.7 m`, `δ_max = 0.60 rad (≈ 34.4°)`, `4.6 × 1.85 m`, `ρ_min ≈ 3.95 m`, en fazla `1.5 m/s`, direksiyon hız sınırı `0.5 rad/s`. `compact` ve `van` profilleri de vardır.
- **Zaman adımı:** denetleyici `0.05 s` (20 Hz), tesis RK4 `0.005 s`.

### Senaryo kataloğu

| ID | Senaryo | Amaç |
|---|---|---|
| S01 / S02 | Paralel park, rahat (1.6 × araç boyu) / dar (1.25 ×) boşluk | Nominal durum / çok sayıda ileri-geri |
| S03 / S03b | Dik park, geri / ileri giriş | Farklı manevra |
| S04 / S04b | 45° / 60° açılı park | Açının etkisi |
| S05 | Dar koridorlu dik park (4.5 m) | Zorlanma |
| S06 / S06b | Araç boyundan kısa boşluk / araç boyu + 0.3 m | İmkânsız: planlayıcı plan üretmemeli |
| S07 | Yürütme sırasında yola engel eklenir | Algılama ve yeniden planlama |
| S08 | Rastgele başlangıç pozları | Başarı dağılımı |
| S09 / S09b | Van / compact araç | Araç boyutunun etkisi |
| S10 | Düşük sürtünme + gürültü + gecikme + model hatası | Dinamik koşullar |
| S11 | Dar şerit, sınırlı direksiyon hızı | Geometrik geçerli ama izlenemez |
| S12 | S03'te hedef pozu kaydırılmış | Hedef yerleşimi |
| S13 | Dik park sırasında aracın önünden yaya geçer | Dur-bekle-devam |
| S14 | S03 düzeni 8° eğimli zeminde | Eğim ve hız döngüsü |
| S15 | S07 düzeni bozulmuş algılayıcılarla (gürültü, gecikme, ölçüm ve ışın kaybı) | Algılayıcı bozulması |

Senaryolar parametriktir (`simulation/scenarios/*.yaml`).

## 07 Kurulum ve Projeyi Çalıştırma Adımları

### Hızlı Başlangıç

Python 3.11 kurulu bir Windows bilgisayarda, depo klasöründe:

```powershell
py -3.11 -m pip install -r requirements.txt     # bir kez: bağımlılıkları kur
py -3.11 -m autopark.sim --live3d               # canlı 3B simülasyon (tarayıcıda açılır)
py -3.11 -m autopark.sim                        # etkileşimli 2B simülasyon (masaüstü penceresi)
```

Her iki simülasyon da açılınca bekler: senaryo, planlayıcı, denetleyici ve yürütme modelini seçip **Planla + Yürüt** düğmesine basın. Ayrıntılar aşağıdadır.

### Kurulum (Windows)

Gereken tek şey **Python 3.11**. Derleme gerektiren bağımlılık yoktur. Komutlar depo klasöründe çalıştırılır.

```powershell
py -3.11 -m pip install -r requirements.txt
```

Sanal ortam isterseniz (başka projelerin paketleriyle çakışmayı önler):

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

Aşağıdaki komutlarda `python`, Python 3.11'dir: sanal ortam etkinse `python`, değilse `py -3.11` yazın. `requirements.txt` projeyi de kurar (`-e .`); yalnızca bağımlılıklar kuruluysa `python simulation/run_sim.py` aynı seçeneklerle çalışır.

### Canlı 3B simülasyon (tarayıcıda)

```powershell
python -m autopark.sim --live3d
```

1. Yerel bir sunucu açılır ve tarayıcı kendiliğinden `http://127.0.0.1:8765/` adresini açar. İnternet gerekmez.
2. Sayfada yalnızca senaryo yüklenir, hiçbir şey kendiliğinden başlamaz. Senaryo, planlayıcı, denetleyici ve yürütme modelini seçin.
3. **Planla + Yürüt** düğmesine basın. Önce planlayıcının araması (genişletilen düğümler veya ağaç; TrajOpt'ta ara çözümler), ardından bulunan yol çizilir. Araç sonra gerçek zamanlı hareket eder.
4. Yürütme sırasında **Engel ekle** kalan yola beklenmedik bir engel koyar: lidar algılar, plan geçersizleşir, araç durur ve yeniden planlar. **Yaya ekle** aracın 5 m önünden yolu kesen bir yaya gönderir: araç durur, bekler ve aynı planla devam eder. **Duraklat / Devam**, **Durdur**, hız (0.5×–4×) ve kamera (üstten / takip / serbest) seçilebilir.
5. **Karşılaştırma modu** kutusu işaretlenirse ikinci bir araç (B, mor ve yarı saydam) için planlayıcı, denetleyici ve yürütme modeli seçilir. İki araç aynı anda, aynı dünyanın kopyasında sürülür; A'nın dünyasına eklenen engel ve yayalar B'ninkine de aynı anda eklenir. Aynı planlayıcı seçilirse iki araç aynı planı izler; örneğin aynı plan ideal kinematik modelde ve dinamik tesiste yan yana yürütülerek “geometrik olarak mümkün ≠ izlenebilir” farkı doğrudan görülür. Bitince iki aracın sonuçları bir tabloda karşılaştırılır.
6. Kapatmak için terminalde `Ctrl+C`.

Aracın önü farlar, ön cam ve tavandaki sarı okla; lidar tavandaki mor sensörle gösterilir. Eğimli senaryolarda zemin eğik çizilir. Fizik Python'da adım adım çalışır, sayfa yalnızca gelen durumu çizer. Seçenekler: `--scenario S07`, `--port 9000`, `--no-browser`.

### Etkileşimli 2B simülasyon (masaüstü penceresi)

```powershell
python -m autopark.sim
```

1. Pencere ekranın ortasında açılır; yalnızca senaryo yüklenir.
2. Senaryo, planlayıcı, denetleyici ve yürütme modelini seçin. Boşluk/koridor genişliği, hedef kayması, sürtünme, gürültü, direksiyon gecikmesi, güvenlik payı ve zemin eğimi kaydırıcılarla değiştirilebilir.
3. **Planla + Yürüt** ile önce arama ve yol çizilir, sonra araç gerçek zamanlı hareket eder. **Engel ekle**, **Yaya ekle**, **Duraklat** ve **Baştan** düğmeleri vardır.

Ekranda ileri (mavi) ve geri (kırmızı) yol parçaları, aracın izi, güvenlik payı çerçevesi, lidar noktaları (mor) ve direksiyon, hız, çapraz iz hatası grafikleri görünür. Aracın önü sarı farlar ve koyu ön camla, arkası kırmızı stop lambalarıyla belirtilir.

### Diğer komutlar ve hazır kayıtlar

```powershell
python -m autopark.sim --list                                         # senaryoları listele
python -m autopark.sim --scenario S02 --planner trajopt --controller lqr
python -m autopark.sim --scenario S07 --headless --gif s07.gif --html3d s07.html
pytest                                                                # testler
```

`--html3d` bir koşuyu sunucu gerektirmeyen tek dosyalık bir 3B oynatıcıya aktarır. Hazır örnekler: [simulation/viewer3d](simulation/viewer3d) (HTML), [assets/media](assets/media) (GIF):

| Kayıt | Gösterdiği |
|---|---|
| [S02 – TrajOpt + LQR, dinamik](assets/media/S02_trajopt_lqr_dynamic.gif) / [S02 – Hybrid A\* + LQR, dinamik](assets/media/S02_hybrid_astar_lqr_dynamic.gif) | Aynı dar paralel park: izlenebilir plan başarılı, eğriliği süreksiz plan çarpışır |
| [S01 – Hybrid A\* + LQR, kinematik](assets/media/S01_hybrid_astar_lqr_kinematic.gif) | Paralel park, ileri-geri manevra |
| [S03 – TrajOpt + Stanley, dinamik](assets/media/S03_trajopt_stanley_dynamic.gif) | Dik park, geri giriş |
| [S04b – Hybrid A\* + Pure Pursuit](assets/media/S04b_hybrid_astar_pure_pursuit_kinematic.gif) | 60° açılı park |
| [S07 – Hybrid A\* + LQR](assets/media/S07_obs0.5_hybrid_astar_lqr_kinematic.gif) / [S07 – State Lattice + LQR, dinamik](assets/media/S07_obs0.3_state_lattice_lqr_dynamic.gif) | Beklenmedik engel → dur → yeniden planla |
| [S11 – Hybrid A\* + LQR](assets/media/S11_hybrid_astar_lqr_dynamic.gif) / [S11 – TrajOpt + LQR](assets/media/S11_trajopt_lqr_dynamic.gif), dinamik | Sınırlı direksiyon hızında izlenemeyen planlar |
| [S13 – TrajOpt + LQR, dinamik](assets/media/S13_trajopt_lqr_dynamic.gif) | Yaya geçişi: dur, bekle, devam et |
| [S02 – karşılaştırma](assets/media/S02_compare_hybrid_astar_lqr_kinematic_vs_lqr_dynamic.gif) | Aynı Hybrid A\* planı: ideal kinematik (yeşil) ve dinamik tesis (mor) yan yana |

## 08 Test, Deney, Metrik ve Örnek Çıktılar

### Testler

`pytest` model tutarlılığını, çarpışma denetiminin shapely ile uyumunu, Reeds–Shepp/Dubins doğruluğunu, her planlayıcının basit senaryoyu çözüp imkânsız düzeni doğru nedenle reddetmesini, denetleyicilerin yakınsamasını, lidar → yeniden planlama zincirini, yayaya yol vermeyi, eğimde tesis davranışını, algılayıcı bozulmasını, 2B GUI'yi ve canlı 3B sunucusunu (karşılaştırma modu dahil) doğrular. Son çıktı ve el ile GUI test kaydı: [results/tests](results/tests). Her `push` ve `pull request`'te GitHub Actions ([.github/workflows/ci.yml](.github/workflows/ci.yml)) Windows'ta tüm testleri, Linux'ta `ruff` kod denetimini çalıştırır.

### Deneyler ve metrikler

| Deney | Amaç |
|-------|------|
| D1 | Planlayıcı × denetleyici × yürütme modeli ana matrisi (12 senaryo; RRT\* 5 tohum) |
| D3 | Geometrik yol ile izlenebilir yol farkı: holonomik kestirme, yalnız ileri giden araç, direksiyon hız sınırı ve gecikme |
| D4 | Paralel boşluk uzunluğu ve dik park koridor genişliği taramaları |
| D5 | Sürtünme, gürültü, gecikme ve dingil mesafesi hatası; S10 birleşik koşullar |
| D6 | Hesaplama maliyeti ve arama yönü |
| D7 | Beklenmedik engel, lidar menzili ve yeniden planlama |
| D9 | Güvenlik payı taraması |
| D10 | Rastgele başlangıç pozları (20 tohum) |
| D11 | Yaya (yol veren / vermeyen araç), eğim (0–12°, ileri beslemeli / beslemesiz hız döngüsü) ve algılayıcı bozulması |
| T0 | Denetleyicilerin eşit bütçeli ayarı (deneylerde kullanılmayan ayrı bir ayar kümesinde) |

Metrikler: başarı ve başarısızlık nedeni, son konum/yönelim hatası, ileri-geri geçiş sayısı, yol uzunluğu, direksiyon eforu, en küçük açıklık, çapraz iz hatası, direksiyon (hızı) doyum oranı, planlama süresi. Rastgele olan her şey sabit tohumla üretilir.

### Sonuçlar

Aşağıdaki tablolar `python -m autopark.report build` ile deney verisinden otomatik üretilir. Ayrıntılı analiz: [teorik rapor](docs/report/teorik_rapor.pdf), bölüm 13.

<!-- RESULTS:START -->
**Ölçüm:** D1'deki çözülebilir 10 senaryonun her biri (RRT\*: 5 tohum) her planlayıcı–denetleyici çifti için bir denemedir. Başarı, plan bulunması ve aracın çarpmadan, toleranslar içinde (≤ 0.25 m, ≤ 5°) park etmesidir; plan bulunamayan deneme başarısız sayılır. Böylece tüm yöntemler aynı paydayla karşılaştırılır. Planlayıcı satırlarındaki başarı dört denetleyicinin, denetleyici ortalamaları dört planlayıcının eşit ağırlıklı ortalamasıdır. İmkânsız iki düzende (S06, S06b) doğru davranış plan üretmemektir ve ayrı sütunda verilir.

**Planlayıcılar:**

| Planlayıcı | Deneme (n) | Plan bulma | İmkânsız düzende doğru red | Uçtan uca başarı, ideal kinematik | Uçtan uca başarı, dinamik tesis | Medyan planlama süresi (s) |
|---|---|---|---|---|---|---|
| Hybrid A* | 10 | %100 | %100 | %70 | %22.5 | 1.32 |
| State Lattice | 10 | %60 | %100 | %37.5 | %22.5 | 1.06 |
| RRT* | 50 | %90 | %100 | %61.5 | %13.5 | 1.79 |
| TrajOpt | 10 | %100 | %100 | %95 | %97.5 | 10.93 |

**Denetleyiciler (dinamik tesis, uçtan uca başarı):**

| Denetleyici | Hybrid A* | State Lattice | RRT* | TrajOpt | Ortalama, dinamik tesis | Ortalama, ideal kinematik |
|---|---|---|---|---|---|---|
| Pure Pursuit | %50 | %20 | %22 | %90 | %45.5 | %53 |
| Stanley | %0 | %20 | %6 | %100 | %31.5 | %79 |
| LQR | %0 | %20 | %10 | %100 | %32.5 | %79 |
| MPC | %40 | %30 | %16 | %100 | %46.5 | %53 |

**Senaryo türüne göre (ideal kinematik / dinamik tesis):**

| Senaryo türü | Hybrid A* | State Lattice | RRT* | TrajOpt |
|---|---|---|---|---|
| Paralel, rahat (S01) | %100 / %50 | %100 / %75 | %60 / %0 | %100 / %100 |
| Paralel, dar (S02) | %75 / %0 | %0 / %0 | %0 / %0 | %75 / %75 |
| Dik, geri giriş (S03, S12) | %50 / %0 | %88 / %12 | %57 / %2 | %100 / %100 |
| Dik, ileri giriş (S03b) | %0 / %0 | %0 / %0 | %65 / %0 | %100 / %100 |
| Açılı 45° / 60° (S04, S04b) | %100 / %38 | %50 / %62 | %80 / %42 | %100 / %100 |
| Dar koridor (S05) | %50 / %0 | %0 / %0 | %60 / %5 | %100 / %100 |
| Van / compact (S09, S09b) | %88 / %50 | %0 / %0 | %78 / %20 | %88 / %100 |

Hücreler: ideal kinematik / dinamik tesis uçtan uca başarı (dört denetleyicinin ortalaması). **Hangi planlayıcı nerede güçlü?** Arama yapan üç planlayıcı arasında ideal kinematikte en başarılı olan: paralel, rahat: Hybrid A* ve State Lattice (%100); paralel, dar: Hybrid A* (%75); dik, geri giriş: State Lattice (%88); dik, ileri giriş: RRT* (%65); açılı 45° / 60°: Hybrid A* (%100); dar koridor: RRT* (%60); van / compact: Hybrid A* (%88). TrajOpt, Hybrid A\* yolunu başlangıç tahmini olarak alıp optimize eder ve dinamik tesiste her senaryo türünde en yüksek başarıyı vermiştir.

**Ana bulgu:** Aynı planlar ideal kinematik modelde başarılıyken fiziksel tesiste 128 plan–denetleyici çifti başarısız olmuştur; bunlar eğriliği süreksiz planlardan (Hybrid A*, RRT*, State Lattice) gelir. Direksiyon hızı sınırını planlamaya katan TrajOpt, iki modelde de en yüksek başarıyı vermiştir. İmkânsız düzenlerde (S06, S06b) tüm planlayıcılar plan üretmemiş ve nedeni kaydedilmiştir.

**Dinamik koşullar (D11):** Yolu kesen bir yayaya çarpma oranı yol veren araçta %0, yol vermeyen araçta %25 olmuştur; araç bir geçişte ortalama 3.5 s bekleyip aynı planla devam eder. 12° eğimde TrajOpt planları, hız döngüsü eğimi ileri beslemeyle karşıladığında %100, yalnız oransal döngüyle %0 başarıyla yürütülmüştür. Algılayıcı bozulması (gürültü, gecikme, ölçüm ve lidar ışın kaybı birlikte) altında başarı %28 yerine %19 olmuştur. Ayrıntı: rapor 13.10, [şekil F16](assets/figures/F16_dynamic_conditions.png).

Şekiller: [uçtan uca başarı](assets/figures/F15_overall_success.png), [yürütme matrisi](assets/figures/F04_execution_matrix.png), [S11 izleri](assets/figures/F07_S11_traces.png), [geometri taramaları](assets/figures/F09_geometry_sweeps.png).
<!-- RESULTS:END -->

### Deneylerin Tekrarı

```powershell
python -m autopark.experiments run --all      # tüm deneyler -> results/
python -m autopark.experiments figures        # şekiller + özet tablolar
python -m autopark.report build               # teorik rapor (PDF) + yukarıdaki sonuç tabloları
```

## 09 Yol Haritası ve İlerleme Günlüğü

Tarihli ayrıntılı günlük: [docs/ilerleme_gunlugu.md](docs/ilerleme_gunlugu.md).

| Tarih | Kilometre taşı |
|---|---|
| 2026-11-11 | Depo, README iskeleti, klasör yapısı, ekip CV'leri |
| 2026-12-18 | Plan ve izlenebilirlik; araç modeli, çarpışma, senaryolar; Reeds–Shepp/Dubins; dört planlayıcı; fiziksel tesis ve dört denetleyici |
| 2026-12-18 | Deneyler D1–D10, denetleyici ayarı, teorik rapor, 50 doğrulanmış kaynak; lidar algılama; 2B GUI ve canlı 3B simülasyon |
| 2026-12-19 | Standart A\*; uçtan uca başarı ölçüsü; yaya (dur-bekle-devam), eğimli zemin, algılayıcı bozulması (D11); canlı 3B karşılaştırma modu; README demo GIF'i |
| Planlandı | Kaynak PDF'leriyle atıfların rafine edilmesi; sunum |

## 10 Araştırma Kaynakları ve Referanslar

Doğrulanmış 50 kaynak (konuya göre gruplu, açık erişim bağlantılarıyla): [references/references.md](references/references.md). BibTeX: [references.bib](references/references.bib). Kaynak → rapor bölümü eşlemesi: [source_map.md](references/source_map.md).

Başlıca kaynaklar: Reeds & Shepp (1990), Dubins (1957), LaValle (2006), Dolgov ve ark. (2010), Pivtoraiko, Knepper & Kelly (2009), Karaman & Frazzoli (2011), Zhang, Liniger & Borrelli (2021), Kong ve ark. (2015), Coulter (1992), Hoffmann ve ark. (2007), Rawlings, Mayne & Diehl (2017), Paden ve ark. (2016).

## 11 Klasör Yapısı

| Klasör / dosya | İçerik |
|---|---|
| [src/autopark/](src/autopark) | Kaynak kodlar |
| [simulation/](simulation) | Simülasyon başlatıcı, senaryolar, canlı 3B sayfası ve 3B tekrar oynatıcı |
| [results/](results) | Deney çıktıları (CSV/JSON), özet tablolar, test çıktıları |
| [docs/](docs) | Plan, teorik rapor (PDF), diyagramlar, izlenebilirlik, ilerleme günlüğü |
| [references/](references) | Kaynak listesi, BibTeX, kaynak → bölüm eşlemesi |
| [assets/](assets) | Şekiller ve GIF'ler |
| [tests/](tests) | pytest testleri |
| [.github/workflows/](.github/workflows) | Sürekli entegrasyon (testler + kod denetimi) |
| [cv/](cv) | Grup üyelerinin CV'leri |
| [requirements.txt](requirements.txt) | Bağımlılıklar (sabitlenmiş sürümler) |

```
src/autopark/            Python paketi
    ├── geometry/        açı yardımcıları, Path, Reeds–Shepp, Dubins
    ├── vehicle/         araç profilleri, kinematik model, dinamik tesis
    ├── collision/       SAT çarpışma denetimi, shapely mesafe
    ├── planners/        Hybrid A*, State Lattice, RRT*, TrajOpt
    ├── controllers/     hız profili, Pure Pursuit, Stanley, LQR, MPC
    ├── sensors/         2B lidar ve engel haritalayıcı
    ├── sim/             senaryolar, yürütücü, plan → yürüt hattı, komut satırı
    ├── experiments/     deney tanımları, paralel koşucu, ayar, şekiller
    ├── viz/             2B GUI, canlı 3B sunucusu, GIF ve 3B HTML dışa aktarımı
    └── report/          kaynak doğrulama, diyagramlar, rapor üretimi
```

## 12 Sınırlılıklar

- Fiziksel tesis basitleştirilmiş bir tek izli modeldir (düz veya sabit eğimli zemin, `tanh` doymalı lastik); parametreler temsilîdir ve gerçek bir araçla doğrulanmamıştır.
- Park hızlarında lastik kayması küçüktür; izlenebilirlik farkı ağırlıkla aktüatör dinamiğinden (direksiyon hızı sınırı, gecikme) gelir.
- Denetleyiciler ayrı bir ayar kümesinde küçük, eşit bütçeli bir ızgarayla ayarlanmıştır; seçilen değerlerin bir kısmı ızgaranın kenarındadır. Planlayıcılar tek parametre setiyle ve 30 s bütçeyle değerlendirilmiştir.
- Deterministik planlayıcılar her senaryoda tek koşu üretir; oranlar küçük örneklemlerden (n = 10, RRT\*: 50) hesaplanmıştır. Süreler tek bir makinede ölçülmüştür.
- Plan geçersizleşince aynı planlayıcı yeniden çağrılır; TrajOpt'ta bu saniyeler sürer ve araç bu sırada durur.
- Algılama yalnızca 2B lidar ile statik engel tespitidir; lokalizasyon ve nesne takibi yoktur. Engeller dışbükey çokgendir.
- Yayanın konumu doğrudan bilinir ve yaya düz bir çizgide yürür; araç yalnızca durup bekleyerek tepki verir. Yayanın hareketini öngören planlama ve etrafından dolaşma kapsam dışıdır.
- TrajOpt en izlenebilir planları üretir, ancak planlaması saniyeler sürer (D1 medyanı rapor 13.5'te); canlı demoda bu süre boyunca “Planlanıyor” görünür.

## 13 Lisans ve Atıf

- Kod bu proje ekibine aittir. PythonRobotics (MIT) yalnızca Reeds–Shepp gerçeklemesini doğrulamak için karşılaştırma amaçlı kullanılmış, kodu kopyalanmamıştır.
- three.js r158 MIT lisansıyla `simulation/viewer3d/vendor/` altında dağıtılır ([lisans](simulation/viewer3d/vendor/THREE_LICENSE)).
- CasADi, IPOPT, OSQP, NumPy, SciPy, Shapely, Matplotlib, pandas ve pandoc kendi lisanslarıyla kullanılmıştır.
