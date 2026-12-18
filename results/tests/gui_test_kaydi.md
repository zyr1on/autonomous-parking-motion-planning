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
