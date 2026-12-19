# GUI ve 3B Görüntüleyici Test Kaydı

Tarih: 2026-12-18. Test, kod sürümü bu dosyanın commit'i ile aynıdır.

## 2B simülasyon (otomatik adım adım test)

Betik: [`tests/gui_walkthrough.py`](../../tests/gui_walkthrough.py) (pytest içinde de `tests/test_gui_walkthrough.py` olarak koşar).

Tıklama ve sürüklemeler, her denetimin piksel konumuna matplotlib fare olayı olarak gönderilmiştir. Bu, fiziksel bir fare tıklamasıyla aynı olay yolunu kullanır. Her adımdan sonra pencerenin görüntüsü kaydedilmiş ve görüntüler tek tek gözle incelenmiştir. Gerçek ekranda fare ile test yapılamadı, çünkü masaüstü kontrolü için kullanıcının bilgisayar başında onay vermesi gerekiyordu.

| Adım | Ad | Kontrol | Sonuç | Görüntü |
|---|---|---|---|---|
| 1 | acilis | pencere açılır, senaryo yüklenir, araç başlangıçta | ✔ | ![](gui/01_acilis.png) |
| 2 | planla_yurut_S01 | plan + yürütme biter, durum satırı sonuç gösterir | ✔ | ![](gui/02_planla_yurut_S01.png) |
| 3 | trajopt_stanley | planlayıcı/denetleyici seçimi uygulanır | ✔ | ![](gui/03_trajopt_stanley.png) |
| 4 | dar_bosluk | kaydırıcı ile boşluk daraltılınca plan bulunamaz veya manevra değişir | ✔ | ![](gui/04_dar_bosluk.png) |
| 5 | senaryo_S07 | senaryo düğmeleriyle S07'ye geçilir | ✔ | ![](gui/05_senaryo_S07.png) |
| 6 | S07_yurutme_ortasi | lidar noktaları ve olay günlüğü görünür | ✔ | ![](gui/06_S07_yurutme_ortasi.png) |
| 7 | S07_son | engel lidar ile algılandı → plan geçersiz → yeniden planlandı → park başarılı | ✔ | ![](gui/07_S07_son.png) |
| 8 | engel_ekle | Engel ekle düğmesi o anki zamanda yola yeni bir engel ekler ve yürütmeyi yeniden hesaplar | ✔ | ![](gui/08_engel_ekle.png) |
| 9 | duraklat_bastan | Duraklat ve Baştan düğmeleri çalışır | ✔ | ![](gui/09_duraklat_bastan.png) |

**Testte bulunan ve düzeltilen sorunlar**
- S07'nin varsayılan engel konumunda (kalan yolun %55'i) yeniden planlama başarısızdı ve araç t = 2 s'de duruyordu. İlk kontrol yalnızca yeniden planlamanın denenip denenmediğine baktığı için bu durumu yakalamadı; görüntü incelemesinde fark edildi. Varsayılan konum, D7'de kurtarmanın başarılı olduğu %50'ye alındı ve kontrol "yeniden planlama başarılı ve park tamamlandı" olarak sıkılaştırıldı. Başarısız konumlar D7 deneyinde ölçülmeye devam ediyor.
- Uzun senaryo açıklaması grafik başlığından taşıyordu; kısaltıldı.

## 2B GUI performansı ve pencere konumu (önce / sonra)

Ölçüm betiği: [`tests/gui_benchmark.py`](../../tests/gui_benchmark.py) (gerçek TkAgg penceresi, S01, Hybrid A* + LQR, dinamik tesis). Ham değerler: [gui_performans.json](gui_performans.json).

| Ölçüm | Önce (b16026e) | Sonra (2026-12-19) |
|---|---|---|
| Bir oynatma karesinin süresi (medyan) | 281.7 ms | 10.9 ms |
| Ekrana düşen kare hızı | en fazla 3.5 FPS (1 / kare süresi) | 16.0 FPS (Tk olay döngüsünde ölçüldü) |
| Oynatma hızı | kare süresine bağlı (zamanlayıcı 50 ms'de 2 kare ilerletiyordu, çizim yetişmediği için yavaşlıyordu) | duvar saatine bağlı, gerçek zamanlı (1×, ölçülen 0.98) |
| Planlama gösterimi karesi (aramanın büyüdüğü ilk saniyeler) | – | 44.1 ms (medyan) |
| Pencere | 1600 × 1000, konum +101+0 (sol üst) | 1445 × 918, konum +237+61 (1920 × 1080 ekranda ortada) |

İlk "sonra" ölçümü (2026-12-18) 8.2 ms ve 2× oynatmaydı. Planlama gösterimi eklendikten sonra arama ağacının binlerce çizgisi yürütme boyunca her karede yeniden çiziliyordu ve kare süresi 55 ms'ye çıkmıştı. Düzeltme: gösterim bitince arama ağacı sabit arka plana alınıyor. Kalan küçük fark araç gövdesindeki ayrıntılardan (kabin, camlar, lambalar) geliyor.

**Neden yavaştı:** Zamanlayıcı her 50 ms'de tüm figürü (4 eksen, 7 kaydırıcı, 3 seçim kutusu, 6 düğme) baştan çiziyor ve araç yamalarını silip yeniden oluşturuyordu. Profil, kalan sürenin büyük kısmının durum satırındaki yazının her karede yeniden çizilmesine gittiğini gösterdi (~24 ms).

**Düzeltme:** Statik sahne her koşuda bir kez çiziliyor ve arka plan önbelleğe alınıyor (blitting). Her karede yalnızca araç, iz, lidar noktaları, zaman imleçleri ve durum yazısı çiziliyor; araç yamaları yerinde güncelleniyor. Durum yazısı en fazla 0.15 s'de bir yeniden çiziliyor, arada piksel önbelleği kullanılıyor. Oynatma duvar saatine bağlandı. Pencere ekran çözünürlüğüne göre boyutlanıyor ve ortalanıyor (`screen_fit`, `tests/test_viz.py` dört çözünürlükte denetler). Betikli test (Agg arka ucu) aynı sanatçıları normal yoldan çizer ve tüm adımları yine geçer.

## Canlı 3B simülasyon (`python -m autopark.sim --live3d`)

Otomatik test: [`tests/test_live3d.py`](../../tests/test_live3d.py). Sunucu rastgele bir portta açılır, SSE akışı okunur. Test şunları doğrular: statik dosyalar ve seçenekler sunuluyor; bir koşunun her denetim adımı sırayla akıyor ve son poz hedefte; duraklatınca akış duruyor, devam edince sürüyor; "Engel ekle" yola engel koyuyor, plan geçersizleşiyor ve her yeniden planlama denemesi akışa düşüyor; adım kancası yürütme sonucunu bit düzeyinde değiştirmiyor (kinematik ve dinamik tesis).

Tarayıcı panelinde el ile test (2026-12-18, ekran görüntüleriyle doğrulandı):

| Kontrol | Sonuç |
|---|---|
| Sayfa çevrimdışı açılır (three.js yerelden), seçim kutuları sunucudan dolar, senaryo sahnesi çizilir | ✔ |
| S07 + Hybrid A* + LQR (dinamik): plan → t=2 s engel → lidar algılaması (5.95 m) → plan geçersiz → yeniden planlama (0.31 s) → yeni plan; olay listesi canlı güncellenir | ✔ |
| Duraklat: 1.5 s boyunca yeni durum mesajı gelmez, düğme "Devam" olur; Devam ile akış sürer | ✔ |
| Kamera: Üstten, Takip, Serbest; hız 0.5× / 1× / 2× / 4× | ✔ |
| S03 + kinematik: yürütme sırasında "Engel ekle" → t=5.1 s engel, plan geçersiz, yeniden planlama başarılı | ✔ |
| Sonuç satırı (ÇARPIŞMA / BAŞARILI), araç rengi ve olay günlüğü koşu sonunda güncellenir | ✔ |

**Testte bulunan ve düzeltilen sorunlar**
- Gerçekleşen iz ve lidar noktaları görünmüyordu: dinamik geometrilerin sınır küresi boşken hesaplandığı için three.js onları görüş alanı dışı sayıyordu. Bu nesnelerde ayıklama kapatıldı; iz koyu zeminde görünsün diye açık renge alındı.
- Yeniden planlama başarısız olduğunda son olaylar akışa gönderilmiyordu, çünkü yürütücü son adımdan sonra çıkıyordu. Otomatik test yakaladı; koşu bitince gönderilmemiş olaylar ve yollar da yayınlanıyor.
- Dar pencerede durum paneli ile lejant üst üste biniyordu; lejant sol alta taşındı.

**Sonradan düzeltilen bulgu:** İlk testte S07'de TrajOpt + LQR (dinamik tesis) yeniden planlamayı Hybrid A\* ile yapıyordu ve eğriliği süreksiz bu yol izlenemediği için araç çarpıyordu. Artık TrajOpt koşuları TrajOpt ile yeniden planlanıyor ve TrajOpt'un planladığı hız yürütmede üst sınır olarak kullanılıyor; bu koşu başarıyla park ediyor.

## Planlama gösterimi, aracın önü ve oynatma hızı (2B ve canlı 3B)

Otomatik test: [`tests/test_search_record.py`](../../tests/test_search_record.py). Dört planlayıcıda arama kaydı açıkken üretilen plan, kayıt kapalıyken üretilenle birebir aynıdır. Kayıt, arama kökünden başlayan bir ağaç ve TrajOpt'ta ara çözümler içerir.

El ile kontrol (2026-12-18; 2B gerçek TkAgg penceresi, 3B tarayıcı paneli; ekran görüntüleriyle):

| Kontrol | Sonuç |
|---|---|
| Açılışta yalnızca senaryo yüklenir; hiçbir şey kendiliğinden başlamaz (2B, canlı 3B; tekrar oynatıcı duraklatılmış açılır) | ✔ |
| **Planla + Yürüt** sonrası önce arama ağacı büyür (Hybrid A\*: genişletilen düğümler ve denenen Reeds–Shepp eğrileri; arama yönü yazılır), TrajOpt'ta ara çözümler (2B kahverengi, 3B pembe) ve kesikli Hybrid A\* başlangıç yolu gösterilir, sonra yol başlangıçtan hedefe çizilir; araç bu sırada bekler | ✔ |
| Yürütme gerçek zamanlıdır (S07: 3.5 s gösterim + 9 s duvar saati → t = 6.5 s yürütme) | ✔ |
| Yeniden planlanan yol ve beklenmedik engel ancak oluştukları anda görünür; zaman grafikleri imleçle birlikte ilerler | ✔ |
| Aracın önü: 2B'de kabin, koyu mavi ön cam, sarı farlar ve kırmızı stop lambaları (açılışta ve plan bulunamadığında da), harita başlığında açıklama. Kaputtaki ok 2026-12-19'da kaldırıldı; farlar ve ön cam önü belirtmeye yetiyor, araç ölçüleri değişmedi (sedan, compact, van ile kontrol edildi); 3B'de farlar, ön cam, tavanda sarı ok; tavanda mor lidar sensörü, lidar noktaları ve ışınları | ✔ |

**Testte bulunan ve düzeltilen sorunlar:** 3B'de bulunan yol ve TrajOpt ara çözümü 1 piksellik WebGL çizgileri olduğu için arama ağacının içinde kayboluyordu; kalın şerit olarak çiziliyor ve yol çizilirken arama soluklaşıyor. Koyu zeminde kahverengi ve gri seçilmiyordu; 3B'de pembe ve açık gri kullanılıyor. Üstten kamerada harita panellerin altında kalıyordu; görüntü kaydırıldı, lejant açılır kapanır yapıldı. RRT\* kaydında sıfır uzunluklu kenar bir hataya yol açıyordu; düzeltildi.

## 3B görüntüleyici (tarayıcı panelinde el ile test)

Dosyalar: `simulation/viewer3d/S07_obs0.5_hybrid_astar_lqr_kinematic.html`, `S11_hybrid_astar_lqr_dynamic.html`.

| Kontrol | Sonuç |
|---|---|
| Dosya çevrimdışı açılır, sahne (park yerleri, araçlar, yol, koni) çizilir | ✔ |
| Oynatma: araç hareket eder, HUD'da t, vites (İLERİ/GERİ renkli), v, δ ve ±δmax göstergesi güncellenir | ✔ |
| Takip kamerası ve 4× hız | ✔ |
| Duraklat + zaman çubuğunu sona çekme → “Sonuç: BAŞARILI — konum hatası 0.026 m, yönelim 0.4°” | ✔ |
| S11: dinamik tesiste çarpışma → kırmızı araç, “Sonuç: ÇARPIŞMA” | ✔ |
| Üstten kamera | ✔ (düzeltme sonrası) |

**Testte bulunan ve düzeltilen sorun:** Üstten kamera aracı ortaladığı için park alanı ekranın kenarına kayıyordu. Kamera artık bütün haritayı ortalıyor ve tüm 3B dosyaları yeniden üretildi.
