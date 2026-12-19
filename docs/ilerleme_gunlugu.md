# Yol Haritası ve İlerleme Günlüğü

Tarihler git geçmişinden alınmıştır (`git log --date=short`). Her girdi, o tarihte depoya giren işi ve doğrulama biçimini özetler.

## Yol haritası

| Faz | İş paketi | Çıktı | Durum |
|-----|-----------|-------|-------|
| F0 | Proje iskeleti, klasör yapısı, ekip CV'leri | README iskeleti, `cv/` | ✔ 2026-11-11 / 2026-11-15 |
| F0 | Altyapı ve bağımlılıklar | `requirements.txt`, `pyproject.toml`, plan | ✔ 2026-12-18 |
| F1 | Araç modeli, çarpışma denetimi, senaryo kataloğu | `vehicle/`, `collision/`, 16 senaryo | ✔ 2026-12-18 |
| F2 | Literatür ve kaynak doğrulama | 50 doğrulanmış kaynak, `.bib`, kaynak→bölüm eşlemesi | ✔ 2026-12-18 |
| F3 | Reeds–Shepp ve Dubins eğrileri | `geometry/`, PythonRobotics ile çapraz doğrulama | ✔ 2026-12-18 |
| F4 | Planlayıcılar | Hybrid A*, State Lattice, RRT*, TrajOpt | ✔ 2026-12-18 |
| F5 | Fiziksel tesis ve denetleyiciler | `plant.py`, Pure Pursuit, Stanley, LQR, MPC, yürütücü | ✔ 2026-12-18 |
| F6 | Simülasyon ve görselleştirme | 2B GUI, GIF, 3B görüntüleyici | ✔ 2026-12-18 |
| F7 | Deneyler | D1–D10, T0 ayarı, `results/` | ✔ 2026-12-18 |
| F8 | Teorik rapor | `docs/report/teorik_rapor.pdf` (md/docx yerel ara çıktı) | ✔ 2026-12-18 |
| F9 | Ders şablonuna uyum, lidar algılama, diyagramlar | `results/`, `cv/`, `sensors/lidar.py`, `docs/diagrams/` | ✔ 2026-12-18 |
| F9b | Dinamik koşullar ve karşılaştırma | yaya (S13), eğim (S14), algılayıcı bozulması (S15), D11, canlı 3B karşılaştırma modu | ✔ 2026-12-19 |
| F10 | Kaynak PDF'leriyle atıfların rafine edilmesi | `references/pdf/` + `source_map.md` | ⏳ planlandı |
| F11 | Ekip içi gözden geçirme ve sunum hazırlığı | sunum, demo videoları | ⏳ planlandı |

**Sonraki adımlar**
1. Kaynak PDF'leri `references/pdf/<anahtar>.pdf` adlarıyla eklenecek. `python -m autopark.report refs` komutu ve `source_map.md` dosyası ile her atıf PDF içeriğine göre yeniden kontrol edilecek.
2. Sunum (slaytlar) hazırlanacak.
3. Raporun 14. bölümündeki sınırlılıklar için olası genişletmeler: eğrilik sürekli Reeds–Shepp kenarlı RRT\*, daha zengin bir kafes ilkel kümesi, daha geniş bir denetleyici ayar ızgarası, diğer planlayıcılar için de hız planlaması.

## Günlük

### 2026-11-11
- Depo oluşturuldu. Proje README iskeleti eklendi: amaç, kapsam, iş paketleri, yöntem tablosu, deney planı, ilk kaynak listesi.
- Klasör iskeleti eklendi: `src/`, `simulation/`, `docs/`, `assets/`, `references/`.
- Ekip CV'leri yüklendi.

### 2026-11-15
- CV dosyalarından biri yeniden adlandırılarak güncellendi.

### 2026-12-18
- **Planlama.** Dört proje bloğu cümle cümle ayrıştırıldı ve gereksinim izlenebilirlik tablosu çıkarıldı (`docs/PLAN.md`). Teknoloji kararları, senaryo kataloğu, deney tasarımı ve faz planı yazıldı; plan onaylandı.
- **F0–F1.** Windows'ta yalnızca pip ile kurulabilen bağımlılıklar seçildi ve doğrulandı. Pandoc, `pypandoc_binary` ile geldi; CasADi, IPOPT ve Typst sınandı. Kinematik bisiklet modeli, SAT tabanlı kesin çarpışma denetimi (shapely ile 3000 rastgele pozda karşılaştırıldı) ve 16 parametrik senaryo eklendi.
- **F3.** Reeds–Shepp ve Dubins gerçeklendi. PythonRobotics ile 1000 sorguda yol uzunlukları aynı çıktı (en büyük fark ~1e-14 m).
- **F4.** Planlayıcılar eklendi. Bulgu: dar paralel parkta ileri yönde arama başarısız olurken hedeften geriye arama çözdü. Arama yönü bir parametre ve deney (D6) hâline getirildi.
- **F5.** Fiziksel tesis ve dört denetleyici eklendi. Hata ayıklama: Stanley'de ön aks yolunun teğeti düzeltildi ve geri vitese eğrilik ileri beslemesi eklendi. Geçiş noktalarındaki durma taşması orantılı bir hız profiliyle giderildi.
- **F6.** Etkileşimli 2B GUI, GIF üretici ve çevrimdışı çalışan 3B görüntüleyici (three.js r158, depoya gömülü) eklendi.
- **F7.** Deneyler koşuldu. Denetleyiciler eşit bütçeli bir ızgarayla ayarlandı (T0) ve deneyler ayarlı değerlerle yeniden koşuldu. Bellek taşması yaşandı: deney koşucusu ve ayar işi aynı anda çalıştırılınca bellek yetmedi; işler sıralı çalıştırılarak çözüldü.
- **F2/F8.** 50 kaynak Crossref ve web üzerinden doğrulandı. Teorik rapor üretildi: 126 OMML denklem, 14 şekil. Rapordaki tüm sayılar veriden otomatik geliyor.
- **F9.** Ders şablonuna uyum sağlandı: sonuçlar kök dizindeki `results/` klasörüne taşındı, `CV/` klasörü `cv/` oldu, README 10 maddelik şablona göre düzenlendi. 2B lidar algılaması eklendi: beklenmedik engel artık algılanınca öğreniliyor, D7'ye lidar menzil taraması eklendi. Mimari ve çalışma akışı diyagramları eklendi. GUI ve 3B görüntüleyici bilgisayar üzerinden uçtan uca test edildi (bkz. `results/tests/`).
- **Denetim ve iyileştirme.** Canlı 3B simülasyon eklendi: `python -m autopark.sim --live3d` yerel bir sunucu (standart kütüphane, SSE) başlatır, fizik Python'da adım adım çalışır ve her denetim adımı tarayıcıdaki three.js sahnesine akar. 2B GUI hızlandırıldı: kare süresi 282 ms'den 8 ms'ye indi (blitting, yerinde güncellenen araç yamaları); pencere ekrana göre boyutlanıp ortalanıyor. Tesiste geri viteste frenin `max_accel` ile sınırlandığı bir hata ve MPC'de direksiyon hızı kısıtının gecikmeli ölçülen açıya uygulandığı bir hata bulundu ve düzeltildi; tüm deneyler yeniden koşuldu. Denetleyici karşılaştırması ayar senaryoları dışında da raporlandı. Repo düzeni: depoya yalnızca rapor PDF'i giriyor, GIF'ler küçültüldü (18.4 → 9.9 MB), bağlantı denetimi testi eklendi, kullanılmayan kod temizlendi.
- **Planlama gösterimi ve kalan açıklar.** 2B ve canlı 3B simülasyonda planlayıcının kaydedilen araması, ardından yolun çizilmesi gösteriliyor; araç ancak sonra hareket ediyor. Hiçbir şey kendiliğinden başlamıyor, oynatma gerçek zamanlı. Aracın önü 2B'de kabin, ön cam, farlar ve stop lambalarıyla, 3B'de farlar, ön cam ve tavan okuyla işaretli. Denetleyici ayarı deneylerde kullanılmayan ayrı bir ayar kümesine taşındı. TrajOpt yeniden planlaması da TrajOpt ile yapılıyor ve TrajOpt'un planladığı hız yürütmede üst sınır olarak kullanılıyor. Bunun nedeni şuydu: yürütücü planlanan hızı yok saydığı için araç, yön değişiminden sonraki direksiyon geçişine plandan hızlı giriyor ve çarpıyordu. Tüm deneyler yeniden koşuldu.

### 2026-12-19
- **Başarı ölçümü.** Algoritmaların genel başarısı tek ve aynı ölçüyle raporlanıyor: çözülebilir senaryolardaki her deneme paydadadır, plan bulunamayan deneme başarısız sayılır (uçtan uca başarı). Önceden yürütme oranları yalnızca plan bulunan denemeler üzerinden hesaplanıyordu; bu, az plan bulan State Lattice'i olduğundan iyi gösteriyordu. D9 metni plan bulunamayan koşuyu başarısız saydığını söylüyordu ama kod bu koşuları dışarıda bırakıyordu; D4, D9 ve D10 düzeltildi. Rapora ve README'ye genel başarı tablosu ve F15 şekli eklendi.
- **Tutarlılık.** Rapordaki "8 paralel işçi" ifadesi deney kayıtlarındaki gerçek değerden (11) okunuyor. GitHub'a gitmesi gereksiz dosyalar (makine adını içeren JUnit çıktısı, dolu klasörlerdeki `.gitkeep`) çıkarıldı.
- **Görselleştirme.** 2B araçtaki kaput oku kaldırıldı (farlar, ön cam ve stop lambaları önü ve arkayı gösteriyor); GIF'ler yeniden üretildi. 2B GUI'de bir performans gerilemesi bulundu ve giderildi: planlama gösterimindeki arama ağacı yürütme boyunca her karede yeniden çiziliyordu (kare süresi 55 ms); artık gösterim bitince sabit arka plana alınıyor (10.9 ms, 16 FPS, gerçek zamanlı oynatma). README kısaltıldı, 2B ve 3B çalıştırma adımları netleştirildi.
- **Algoritmaların orijinal hâli.** Hybrid A\* ve State Lattice, hız için kullanılan ağırlıklı A\* (w = 2) yerine standart A\* (w = 1) ile çalışıyor. Ön ölçümde çözülen senaryolar değişmedi, yalnızca süreler uzadı. Hedeften başlayan arama korundu: araç iki yönde gidebildiği için bu, aynı algoritmanın ters çevrilmiş problemde çalıştırılmasıdır; orijinal ileri yön D6'da ayrıca ölçülüyor. Orijinalden bilinçli farklar README §03'te ve raporda listelendi. Senaryo türüne göre başarı tablosu ("hangi planlayıcı nerede güçlü") eklendi. Denetleyici ayarı (T0) ve tüm deneyler yeniden koşuldu.
- **Dinamik koşullar.** Üç yeni koşul eklendi ve D11 deneyiyle ölçüldü. *Yaya (S13):* aracın önünden yolu kesen bir yaya; araç yayanın şimdiki ve 2 s sonraki konumu planın önümüzdeki 3 m'sine yaklaşınca durur, yol açılınca aynı planla devam eder (dur-bekle-devam). İlk denenen gidip gelen yaya, araç ile yayanın birbirini beklediği bir kilitlenmeye yol açtı; tek geçişe dönüldü. *Eğim (S14):* tesis yerçekiminin boylamasına bileşenini hesaba katıyor. İlk sürümde eğim ileri beslemesi kapalıyken araç "dur" komutunda frenle durmak yerine yokuş aşağı sürünüyordu; frenler sürtünme elemanı olduğu için artık eğimi de karşılıyor. Kompanzasyonsuz yalnız oransal hız döngüsünün park sürünme hızlarında aracı yokuşta durdurduğu ya da yokuş aşağı taşırdığı ölçüldü. *Algılayıcı bozulması (S15):* konum ölçümünde gecikme ve ölçüm kaybı, lidarda ışın kaybı.
- **Karşılaştırma modu.** Canlı 3B simülasyonda ikinci bir araç (B) seçilebiliyor: iki araç aynı anda, aynı dünyanın kopyasında sürülüyor ve A'nın dünyasına eklenen engel ve yayalar B'ninkine aynı anda kopyalanıyor. Aynı planlayıcı seçilince iki araç aynı planı izliyor; ideal kinematik ve dinamik tesis yan yana görülebiliyor. 2B GUI'ye "Yaya ekle" düğmesi ve eğim kaydırıcısı, GIF üreticisine iki araçlı karşılaştırma eklendi; README'nin başına yaya geçişini gösteren demo GIF'i kondu.
- **Son denetim.** Deney kayıtları (`results/*/meta.json`) karşılaştırıldığında, standart A\*'a geçişten sonra yalnızca D1, D3 ve T0'ın yeniden koşulduğu, D4–D10'un ise önceki koddan (ağırlıklı A\*, eski denetleyici ayarı) kaldığı görüldü; yukarıdaki “tüm deneyler yeniden koşuldu” ifadesi bu yüzden eksikti. Ayrıca özet tablolar son D1 koşusundan sonra yeniden üretilmemişti. D4–D10 güncel kodla yeniden koşuldu, tüm özetler, rapor ve README tabloları yeniden üretildi. Temizlik: yarım kalmış deney günlüğü, eski bir karşılaştırma dosyası ve dolu klasörlerdeki `.gitkeep` dosyaları kaldırıldı. 2B ve 3B arayüzde arama ağacı yürütme sırasında gizleniyor. Lidar mesafe hesabı vektörleştirildi (aynı sonuç, ~4.5 kat hızlı). GitHub Actions ile her push'ta testler (Windows) ve `ruff` kod denetimi çalışıyor.
