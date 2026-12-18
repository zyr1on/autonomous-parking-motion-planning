---
title: Nonholonomic Hareket Planlama ile Otonom Park
subtitle: Teorik Rapor — Autonomous Driving & Optimal Control
author: Semih Özdemir (032390072) · Muhsin Yılmaz (032390035) · Mustafa Ozan Aydın
  (032390049) · Eren Boylu (032390068) · Arda Berat Kosor (032390048)
lang: tr-TR
---

> Bu rapor `python -m autopark.report build` ile üretilmiştir. Rapordaki tüm sayısal sonuçlar, tablolar ve şekiller `results/` altındaki deney verisinden otomatik olarak türetilmiştir.

# 1. Giriş ve Problem Tanımı

Otonom park, otonom sürüşün en kısıtlı alt problemlerinden biridir. Araç, park etmiş araçlar, kaldırım ve koridor duvarları arasında genellikle birkaç on santimetrelik bir pay ile hedef pozuna yerleşmelidir. Araba benzeri bir araç yanal yönde hareket edemez ve direksiyon açısı sınırlı olduğundan minimum bir dönüş yarıçapına sahiptir. Bu nedenle başlangıç ile hedef arasındaki düz bir geometrik yol, çarpışmasız olsa bile, araç tarafından genel olarak uygulanamaz. Dar alanlarda hedefe ulaşmak için ileri ve geri hareketlerin ardışık birleşimi (manevra) gerekir [1, 2].

Bu çalışmada problem iki katmanlı bir zincir olarak ele alınmıştır: (i) kinematik model üzerinde çarpışmasız ve kinematik olarak uygulanabilir bir yol üreten **planlayıcı**, (ii) bu yolu ayrı ve daha gerçekçi bir **fiziksel (dinamik) araç modeli** üzerinde yürüten **geri beslemeli izleme denetleyicisi**. Bu ayrım bilinçli olarak yapılmıştır. Planlayıcının kullandığı model ile yolu yürüten model aynı olursa, “geometrik olarak mümkün olan yol”, “araç denetimi tarafından izlenebilir yol” ile kendiliğinden özdeş görünür. İki modelin ayrılması, aradaki farkın ölçülebilmesini sağlar.

**Görev.** Başlangıç pozu $q_s=(x_s,y_s,\theta_s)$ ve hedef park pozu $q_g$ verildiğinde, aracın gövdesi hiçbir engelle kesişmeden, direksiyon ve hız sınırları içinde kalarak $q_g$'ye konum hatası $\le$ 0.25 m ve yönelim hatası $\le$ 5.0° ile ulaşması istenir. Başarı ölçütleri 12. bölümde tanımlanmıştır.

**Katkılar.** (1) Dört planlayıcı (Hybrid A\*, State Lattice, RRT\* ve Hybrid A\* sıcak başlangıçlı yörünge optimizasyonu) ile dört denetleyicinin (Pure Pursuit, Stanley, LQR, MPC) aynı çarpışma ve araç altyapısında gerçeklenmesi; (2) kinematik planlama modelinden ayrı, aktüatör dinamiği ve lastik kayması içeren bir yürütme tesisi; (3) aynı planın iki yürütme modelinde koşturulmasıyla “geometrik olarak geçerli ≠ izlenebilir” farkının nicel gösterimi; (4) park geometrisi, belirsizlik, güvenlik payı ve arama yönü üzerinde sistematik deneyler. Tüm tablo ve şekiller kayıtlı deney verisinden otomatik üretilmiştir.

Literatürdeki planlama ve kontrol yöntemlerinin genel derlemeleri için [3, 4, 5], otomatik vale park bağlamı için [6] incelenebilir.

# 2. Configuration Space

Rijit bir aracın düzlemdeki konfigürasyonu, arka aks orta noktasının konumu ve gövde yönelimi ile tanımlanır: $q=(x,y,\theta)\in\mathcal{C}=\mathbb{R}^2\times S^1$. Configuration Space (C-space) yaklaşımı [7, 8], gövde geometrisi ile engellerin etkileşimini tek bir uzaya taşır. $\mathcal{A}(q)\subset\mathbb{R}^2$ aracın $q$ konfigürasyonunda kapladığı bölge, $\mathcal{O}$ engellerin birleşimi olmak üzere:

$$\mathcal{C}_{obs}=\{\,q\in\mathcal{C}\;:\;\mathcal{A}(q)\cap\mathcal{O}\neq\emptyset\,\},\qquad \mathcal{C}_{free}=\mathcal{C}\setminus\mathcal{C}_{obs}.$$

Güvenlik payı $d$ ile çalışıldığında $\mathcal{A}(q)$ yerine her yönde $d$ kadar büyütülmüş dikdörtgen $\mathcal{A}_d(q)$ kullanılır. Bu büyütme köşelerde Minkowski toplamından ($\mathcal{A}\oplus B_d$) daha muhafazakârdır; yani $\mathcal{A}_d(q)\cap\mathcal{O}=\emptyset \Rightarrow \operatorname{dist}(\mathcal{A}(q),\mathcal{O})\ge d$ sağlanır, ancak tersi sağlanmaz. $\mathcal{C}_{obs}$, $\theta$'ya bağlı olduğundan her $\theta$ için farklı bir düzlemsel dilime sahiptir (Şekil 1). Dar bir paralel park boşluğunda, hedef yönelimine yakın dilimlerde serbest bölge dar bir şerit hâline gelir; farklı yönelimlerde ise tamamen kapanır. Planlama probleminin zorluğu, bu dilimler arasında geçişin yalnızca araç kinematiğine uygun eğrilerle yapılabilmesinden kaynaklanır.

![Şekil 1. C-space dilimleri (S02, dar paralel park): sabit $\theta$ için çarpışmalı arka aks konumları koyu renkte. Yeşil nokta hedef konumudur.](../../assets/figures/F01_cspace_slices.png){width=100%}


**Çarpışma denetimi.** Gerçeklemede araç gövdesi yönlendirilmiş bir dikdörtgendir. Engeller dışbükey çokgenlerdir. Planlayıcı iç döngülerinde Ayırıcı Eksen Teoremi (SAT) ile kesin ve vektörize bir dikdörtgen–çokgen testi kullanılır. Ölçüm amacıyla (açıklık, güvenlik payı) kesin mesafe shapely ile hesaplanır. Bu iki katmanın birbiriyle tutarlılığı rastgele 3000 pozda birim testle doğrulanmıştır (`tests/test_core.py`).

# 3. Nonholonomic Kısıtlar ve Türetilmesi

Kaymadan yuvarlanan bir tekerleğin hızı, tekerlek düzlemi doğrultusundadır. Arka aks orta noktası için bu koşul, hız vektörünün aracın yan ekseni üzerindeki bileşeninin sıfır olmasıdır:

$$\dot x\sin\theta-\dot y\cos\theta=0 \quad\Longleftrightarrow\quad A(q)\,\dot q=0,\qquad A(q)=\begin{bmatrix}\sin\theta & -\cos\theta & 0\end{bmatrix}.$$

Ön aks (konumu $x+L\cos\theta,\;y+L\sin\theta$) için aynı koşul, tekerlek açısı $\theta+\delta$ ile yazılır:

$$\frac{d}{dt}(x+L\cos\theta)\sin(\theta+\delta)-\frac{d}{dt}(y+L\sin\theta)\cos(\theta+\delta)=0 .$$

Arka aks kısıtı kullanıldığında $\dot x=v\cos\theta$, $\dot y=v\sin\theta$ olur ve ifade $v\sin\delta-L\dot\theta\cos\delta=0$ biçimine indirgenir. Buradan $\dot\theta=\frac{v}{L}\tan\delta$ elde edilir (Bölüm 4). Kısıt, hızlar üzerinde tanımlıdır ve konum düzeyinde bir eşitliğe integre edilemez; yani **nonholonomic** bir kısıttır. Bunu görmenin bir yolu, sistemi kontrol-afin biçimde yazmaktır:

$$\dot q = g_1(q)\,v+g_2(q)\,\omega,\qquad g_1=\begin{bmatrix}\cos\theta\\ \sin\theta\\ 0\end{bmatrix},\;g_2=\begin{bmatrix}0\\0\\1\end{bmatrix},\qquad [g_1,g_2]=\frac{\partial g_2}{\partial q}g_1-\frac{\partial g_1}{\partial q}g_2=\begin{bmatrix}\sin\theta\\-\cos\theta\\0\end{bmatrix}.$$

$\{g_1,g_2,[g_1,g_2]\}$ her $q$'da rank 3'tür. Chow teoremine göre sistem, yalnızca iki girişe rağmen $\mathcal{C}$'nin her noktasına ulaşabilir; Lie parantezi, “yana kayma” doğrultusunun ileri-geri ve dönme hareketlerinin ardışık birleşimiyle üretilebildiğini söyler [9, 10]. Paralel parktaki ileri-geri manevraların kuramsal açıklaması budur.

**Sınırlı eğrilik.** Gerçek araçta $|\delta|\le\delta_{max}$ olduğundan eğrilik $|\kappa|\le\kappa_{max}=\tan\delta_{max}/L$ ile sınırlıdır. Yalnızca ileri giden araç için (Dubins arabası) en kısa yollar CSC veya CCC tipindedir [11]. Bu araç yerel olarak kontrol edilebilir değildir: yanındaki bir konuma gitmek için büyük bir döngü yapması gerekir. Geri vitesin de kullanılabildiği Reeds–Shepp arabasında ise en kısa yol, en fazla beş parçadan ve en fazla iki yön değişiminden oluşan sonlu bir kelime ailesinden seçilir [1, 12]. Bu araç küçük zamanlı yerel kontrol edilebilirdir (STLC). Sonuç olarak, serbest uzayda holonomik bir robot için bir yol varsa, aynı topolojide araba benzeri araç için de bir manevra vardır; ancak dar alanda bu manevranın yön değişimi sayısı artar [2].

Bu çalışmada Reeds–Shepp yolları beş temel aileden (CSC, CCC, CCCC, CCSC, CCSCC) zaman ters çevirme, yansıtma ve geriye doğru simetrileri uygulanarak üretilmiş, her aday ileri integrasyonla doğrulanmıştır. Gerçekleme, PythonRobotics deposundaki bağımsız gerçeklemeyle [13] 1000 rastgele sorguda karşılaştırılmış ve en büyük uzunluk farkı 1.1e-14 m bulunmuştur. Ayrıca simetri ($d(a,b)=d(b,a)$), üçgen eşitsizliği ve Dubins'ten uzun olmama özellikleri birim testlerle doğrulanmıştır.

**Eğrilik süreksizliği.** Reeds–Shepp ve Dubins yollarında eğrilik, parçalar arasında $-\kappa_{max}$, $0$ ve $+\kappa_{max}$ değerleri arasında anlık olarak sıçrar. Bu, direksiyon açısının anlık değişmesini gerektirir ve sonlu hızlı bir direksiyon aktüatörüyle izlenemez. Bu durum, “geometrik olarak geçerli ≠ izlenebilir” ayrımının kaynaklarından biridir [14, 15].

**Neden planlayıcı + denetleyici?** Brockett'in zorunlu koşulu, bu tür nonholonomic sistemlerin bir dengeye sürekli ve zamandan bağımsız bir durum geri beslemesiyle asimptotik olarak kararlı kılınamayacağını gösterir [16]. Park problemi bu yüzden pratikte açık çevrimde bir manevra planlayıp ardından ona referans izleme geri beslemesi uygulayarak çözülür [3, 17].

# 4. Kinematik ve Dinamik Bisiklet Modeli

## 4.1 Kinematik bisiklet modeli (planlama modeli)

İki ön ve iki arka tekerlek, aks ortalarında birer sanal tekerlekle temsil edilir. Arka aks referanslı model:

$$\dot x=v\cos\theta,\qquad \dot y=v\sin\theta,\qquad \dot\theta=\frac{v}{L}\tan\delta,\qquad |\delta|\le\delta_{max},\qquad \rho_{min}=\frac{L}{\tan\delta_{max}} .$$

Sabit $(v,\delta)$ altında model dairesel yaylar üzerinde tam olarak integre edilebilir; gerçeklemede bu kapalı biçim kullanılmıştır. Çalışmada kullanılan araç profilleri Tablo 1'de verilmiştir. Değerler binek araçları temsil eden **modelleme varsayımlarıdır**, belirli bir üreticinin verisi değildir.

**Tablo 1.** Araç profilleri (modelleme varsayımları).

| Profil | L (m) | Boy × en (m) | δmax (°) | ρmin (m) | δ̇max (rad/s) | m (kg) | Cα (N/rad) |
|---|---|---|---|---|---|---|---|
| compact | 2.45 | 3.9 × 1.7 | 37.20 | 3.22 | 0.50 | 1100.00 | 60000.00 |
| sedan | 2.70 | 4.6 × 1.85 | 34.40 | 3.95 | 0.50 | 1500.00 | 80000.00 |
| van | 3.30 | 5.4 × 2.0 | 31.50 | 5.38 | 0.50 | 2300.00 | 100000.00 |


Kinematik model, lastiklerin kaymadığını varsayar. Bu varsayım düşük hızda ve küçük yanal ivmede geçerlidir [18, 19, 20].

## 4.2 Yürütme tesisi (fiziksel/dinamik model)

Planın “gerçekten” yürütüldüğü model, planlayıcının hiç görmediği ayrı bir modüldür (`vehicle/plant.py`). Bu ayrım bir birim testle korunur: hiçbir planlayıcı modülü tesisi içe aktarmaz. Tesisin durumu ağırlık merkezi (CoG) referanslıdır: $s=[X,Y,\psi,v_x,v_y,r,\delta,a]$.

**Gövde (tek izli model).** Gövde eksenlerinde Newton–Euler denklemleri:

$$m(\dot v_x-v_y r)=m\,a-F_{yf}\sin\delta,\qquad m(\dot v_y+v_x r)=F_{yr}+F_{yf}\cos\delta,\qquad I_z\dot r=l_fF_{yf}\cos\delta-l_rF_{yr}.$$

Kayma açıları, tekerlek düzlemindeki hız bileşenlerinden $\alpha=\operatorname{atan2}(v_{lat},|v_{long}|)$ biçiminde hesaplanır. Mutlak değer kullanımı, aynı tanımın geri viteste de lastik kuvvetinin yanal hızın tersine etki etmesini sağlar. Lastik kuvveti, doğrusal rijitlikle başlayıp sürtünme sınırında doyuma giden düzgün bir modeldir [20, 21]:

$$F_y=-\mu F_z\tanh\!\left(\frac{C_\alpha\,\alpha}{\mu F_z}\right),\qquad F_{zf}=mg\frac{l_r}{L},\;F_{zr}=mg\frac{l_f}{L}.$$

Bu dinamik model $v_x\to 0$ iken tekildir ve ileri-geri geçiş noktalarında araç durur. Bu yüzden $|v_x|<v_{lo}$ bölgesinde kaymasız kinematik kısıt, $|v_x|>v_{hi}$ bölgesinde dinamik model kullanılır; arada durum türevleri doğrusal olarak harmanlanır. Hıza bağlı harmanlama fikri otonom yarış aracı modellerinde kullanılmıştır [22]. Burada $v_{lo}$=0.5 m/s ve $v_{hi}$=1.0 m/s olarak seçilmiştir.

**Aktüatörler.** Direksiyon komutu $\delta_c$ önce saf zaman gecikmesi $\tau_d$'den, sonra birinci dereceden gecikmeden ($\tau_\delta$) geçer. Açı hızı ve açı ayrıca sınırlandırılır:

$$\dot\delta=\operatorname{sat}_{\pm\dot\delta_{max}}\!\left(\frac{\delta_c(t-\tau_d)-\delta}{\tau_\delta}\right),\qquad |\delta|\le\delta_{max}.$$

Boylamasına hareket, hız komutunu izleyen düşük seviyeli bir hız döngüsü ($a^{*}=\operatorname{sat}(k_v(v_c-v_x))$) ve birinci dereceden ivme gecikmesi ($\tau_a$) ile modellenir. İsteğe bağlı olarak ölçüm gürültüsü, tesisin gerçek dingil mesafesinde planlayıcıdan farklı bir değer (model hatası) ve “durarak direksiyon çevirememe” seçeneği eklenebilir. Varsayılan değerler Tablo 2'de verilmiştir. Çözüm RK4 ile 0.005 s adımıyla yapılır; denetleyici 20 Hz'de çalışır.

**Tablo 2.** Yürütme tesisinin varsayılan parametreleri (`PlantConfig`).

| Parametre | Değer |
|---|---|
| Sürtünme katsayısı μ | 0.90 |
| Direksiyon saf gecikmesi τd (s) | 0.05 |
| Direksiyon zaman sabiti τδ (s) | 0.08 |
| Direksiyon hız sınırı (rad/s) | araç profili (0.5) |
| İvme zaman sabiti τa (s) | 0.25 |
| Hız döngüsü kazancı kv (1/s) | 3.00 |
| Maks. fren (m/s²) | 3.00 |
| Harmanlama hızları vlo / vhi (m/s) | 0.5 / 1.0 |
| Entegrasyon adımı (s) | 0.01 |


Gecikmeler sıfıra, sürtünme büyük değerlere götürüldüğünde tesisin kinematik modele yakınsadığı (300 adımda < 5 cm) ve düşük sürtünmede yaw hızının azaldığı (yetersiz dönüş) birim testlerle doğrulanmıştır.

## 4.3 Algılama (2B lidar)

Beklenmedik engeller önceden bilinmez; araç onları simüle edilmiş bir 2B lidar ile algılar. Lidar, aracın geometrik merkezinden $n$=180 ışın gönderir. Her ışın $o+t\,d_i$ ($\lVert d_i\rVert=1$) için engel ve harita kenarlarıyla ($p+u\,e$, $u\in[0,1]$) kesişim, $2\times2$'lik doğrusal sistemin çözümüyle bulunur:

$$t_i=\min_{\text{kenarlar}}\left\{t>0\;:\;o+t\,d_i=p+u\,e,\;0\le u\le 1\right\},\qquad r_i=t_i+\varepsilon_i,\quad \varepsilon_i\sim\mathcal N(0,\sigma_r^2),\quad r_i\le r_{max}.$$

Bilinen haritadaki engellere ve sınıra $\tau$'dan daha uzak olan dönüş noktaları “açıklanamayan” noktalardır. Bu noktalar mesafeye göre kümelenir ve her küme (en az 3 nokta), dışbükey zarfının 0.15 m büyütülmüşü olarak haritaya eklenir. Lidar nesnenin yalnızca görünen yüzeyini gördüğünden, çıkarılan şekil yaklaşıktır. Bu basit model konum belirleme (lokalizasyon) ve nesne takibi içermez. Amacı, planın geçerliliğinin algılamaya bağlı olduğunu ölçülebilir kılmaktır (Bölüm 13.6).

# 5. Motion Primitives ve State Lattice

Motion primitive, aracın kinematiğine uygun kısa ve sabit bir hareket parçasıdır. **State lattice** ise durum uzayını düzenli bir kafes olarak örnekler ve kafes durumlarını yalnızca birbirine tam oturan ilkellerle bağlar. Böylece süreklilik ve kinematik uygunluk aramanın kendisinde garanti edilir [23, 24, 25].

Gerçeklemede kafes durumları $(i,j,h)$ biçimindedir: $(x,y)=(i\,r,\,j\,r)$ ($r$=0.25 m) ve 16 yönelim. Yönelimler, düz ilkellerin kafes noktalarında sona erebilmesi için ızgara doğrultularıyla hizalıdır ($0,\ \arctan\tfrac12,\ 45°,\ \arctan 2,\ 90°,\dots$). Dönüş ilkelleri, eğriliği kübik polinom olan spirallerdir. Eğrilik, dört eşit aralıklı düğümden geçen bir kübik olarak parametrelenir ve uçlarda sıfırdır [26]:

$$\kappa(s)\;:\;\kappa(0)=0,\;\kappa(\tfrac{s_f}{3})=k_1,\;\kappa(\tfrac{2s_f}{3})=k_2,\;\kappa(s_f)=0,\qquad \theta(s)=\theta_0+\int_0^s\kappa,\quad x(s_f)=\int_0^{s_f}\cos\theta,\;y(s_f)=\int_0^{s_f}\sin\theta .$$

Bilinmeyenler $(k_1,k_2,s_f)$, uç durumun hedef kafes durumuna eşit olması koşuluyla (üç denklem, üç bilinmeyen) en küçük kareler yöntemiyle çözülür. $|\kappa(s)|\le 0.98\,\kappa_{max}$ koşulunu sağlayan en kısa çözümler seçilir. İlk dört yönelim için çözülen ilkeller 90°'lik tam dönmelerle çoğaltılır. Geri ilkeller, ileri ilkellerin zamanda tersine çevrilmesidir. Sedan profili için küme 328 ilkel içerir. Uçlarda eğriliğin sıfır olması ardışık ilkellerin eğrilik sürekliliğini sağlar, ancak bir bedeli vardır: sınırlı mesafede bir yön adımını tamamlayan spiralin ortalama eğriliği $\kappa_{max}$'ın oldukça altında kalır. Bu durum kafesi, aracın gerçek dönüş kabiliyetinden daha “hantal” yapar (Bölüm 13). Kafes ile kesin başlangıç ve hedef pozları arasındaki bağlantı, kısa ve çarpışma denetimli Reeds–Shepp parçalarıyla kurulur; bu parçaların uzunluğu ayrıklaştırma bedeli olarak raporlanır.

# 6. Hybrid A\*

Hybrid A\* [27, 28], A\* aramasını [29] sürekli araç durumlarıyla birleştirir. Düğümler sürekli pozları saklar, kapalı küme ise ayrık $(x,y,\theta)$ hücreleri üzerinden tutulur. Her genişlemede ileri ve geri vitesle, $n_\delta$=5 farklı sabit direksiyon açısıyla, 0.6 m (ve dar alanlar için 0.15 m) uzunluğunda yaylar uygulanır. Maliyet:

$$g(\text{yay})=\ell\,(1+(c_r-1)[\text{geri}])+c_\delta\frac{|\delta|}{\delta_{max}}\ell+c_s[\text{vites değişimi}]+c_{\Delta}\frac{|\Delta\kappa|}{\kappa_{max}}.$$

Sezgisel, engelsiz Reeds–Shepp uzunluğu ile engelli holonomik Dijkstra mesafesinin en büyüğüdür, $h=\max(h_{RS},h_{hol})$ [28]. Holonomik ızgarada, arka aksın etrafında gövde içinde kalan en büyük daireden daha yakın hücreler kapatılır; böylece sezgisel alt sınır özelliğini korur. Her genişlemede analitik genişleme denenir: düğümden hedefe uzanan en kısa birkaç Reeds–Shepp yolu çarpışmasızsa arama biter. Hız için ağırlıklı A\* ($w$=2.0) kullanılmıştır. Bu seçim, bulunan maliyetin optimal maliyetin en fazla $w$ katı olmasını garanti eder.

**Arama yönü.** Kinematik model zaman tersinirdir: $(q(t),v(t),\delta(t))$, $t\in[0,T]$ uygun bir hareketse, $\tilde q(t)=q(T-t)$ ile $\tilde v(t)=-v(T-t)$ ve $\tilde\delta(t)=\delta(T-t)$ de uygundur. Çünkü $\dot{\tilde q}=-\dot q=g_1(q)(-v)+g_2(q)(-\omega)$ ve $\tilde\omega=\tilde v\tan\tilde\delta/L$ ilişkisi korunur. Dolayısıyla hedeften başlangıca doğru (“park yerinden çıkış”) aranıp bulunan yol ters çevrilerek park manevrası elde edilebilir. Dar bir park boşluğunda, boşluktan çıkmanın kısıtlı kısmı aramanın başına alınmış olur. Analitik genişleme ise açık alanda, başlangıç tarafında devreye girer. Gerçeklemede “otomatik” mod önce ters, sonra ileri yönde arar. Deney D6 bu seçimin etkisini ölçer.

# 7. Örnekleme Tabanlı Planlama

Örnekleme tabanlı yöntemler, $\mathcal{C}_{free}$'yi açıkça kurmak yerine rastgele örnekler ve bir çarpışma denetleyicisiyle yoklar. PRM [30] çok sorgulu bir yol haritası kurar. RRT [31, 32] ise başlangıçtan büyüyen bir ağaçla tek bir sorguyu yanıtlar. RRT\* [33], yeni düğümün ebeveynini bir komşuluk içinde en ucuz yoldan seçer ve komşuları yeniden bağlar (rewire). Bu yöntem asimptotik olarak optimaldir. Komşuluk yarıçapı

$$r_n=\min\!\left\{\gamma\left(\frac{\log n}{n}\right)^{1/d},\ \eta\right\},\qquad d=3$$

biçiminde küçülür. Araç için ağaç kenarları Reeds–Shepp yollarıdır: her kenar kinematik olarak uygulanabilirdir ve metrik, Reeds–Shepp uzunluğu artı ileri-geri geçiş cezasıdır. Bir ilk çözüm bulunduktan sonra ağaç belirli sayıda yineleme boyunca iyileştirilir (anytime kullanım [34, 35]). Örnekleme tabanlı planlayıcıların bilinen zayıflığı **dar geçit** problemidir. Dar bir park boşluğunun içindeki geçerli poz kümesinin hacmi çok küçük olduğundan, düzgün örneklemeyle bu bölgeye düşme olasılığı da küçüktür.

# 8. Trajectory Optimization

Yörünge optimizasyonu, planlamayı bir optimal kontrol problemi (OCP) olarak yazar [36, 37]. Bu çalışmada Hybrid A\* yolu sıcak başlangıç olarak kullanılmış, vites dizisi sabit tutulmuştur. Serbest son zamanlı problem şöyledir [38]:

$$\begin{aligned}
\min_{z,u,T_1..T_m}\;& \sum_{j}T_j+\sum_k \Delta t_k\big(w_a a_k^2+w_\omega\omega_k^2+w_\delta\delta_k^2\big)+w_{ref}\sum_k\|p_k-p_k^{ws}\|^2\\
\text{s.t.}\;& z=[x,y,\theta,v,\delta],\quad u=[a,\omega],\quad \dot z=\big[v\cos\theta,\;v\sin\theta,\;\tfrac{v}{L}\tan\delta,\;a,\;\omega\big]\\
& z_{k+1}=z_k+\tfrac{\Delta t_k}{2}\big(f(z_k,u_k)+f(z_{k+1},u_k)\big)\quad(\text{yamuk kolokasyon})\\
& |\delta|\le \eta_\delta\delta_{max},\;|\omega|\le\eta_\omega\dot\delta_{max},\;|a|\le a_{max},\;\sigma_j v\ge 0,\;v=0 \text{ (ileri-geri geçişlerde)}\\
& z_0=(q_s,0,\cdot),\quad (x,y,\theta)_N=q_g,\quad v_N=0 .
\end{aligned}$$

Burada $\sigma_j\in\{+1,-1\}$, $j$. parçanın vitesidir. $\delta$ bir durum değişkeni, hızı $\omega$ ise sınırlı bir giriş olduğundan, çözüm eğriliği sürekli ve direksiyon hızı sınırına uygun bir yörüngedir. Hybrid A\* ve Reeds–Shepp yollarında bu özellik yoktur.

**Kesin çarpışma kısıtı.** İki dışbükey küme ancak ve ancak bir ayırıcı doğru varsa kesişmez (ayırıcı hiperdüzlem teoremi). Her düğüm $k$ ve yakındaki her dışbükey engel $O$ için bir doğru $n(\phi)^\top p=b$ değişkeni eklenir:

$$n(\phi_{k,O})^\top c_i(z_k)\ \ge\ b_{k,O}+d_{safe}\quad(i=1..4\ \text{araç köşesi}),\qquad n(\phi_{k,O})^\top o_l\ \le\ b_{k,O}\quad(o_l\in\operatorname{köşe}(O)),$$

$n(\phi)=(\cos\phi,\sin\phi)$ birim olduğundan bu kısıtlar $\operatorname{dist}(\mathcal{A}(z_k),O)\ge d_{safe}$ ile eşdeğerdir. Formülasyon, mesafenin dual gösterimine dayanan OBCA yaklaşımıyla [39] aynı geometrik ilkeyi birincil (primal) değişkenlerle ifade eder. Başlangıç değerleri SAT ile en iyi ayırıcı eksenden alınır. Kısıtlar yalnızca düğümlerde uygulandığından, çözüm yoğun örneklenerek denetlenir. Düğümler arasında açıklık $d_{safe}/2$'nin altına inerse düğüm aralığı yarıya indirilip problem yeniden çözülür. NLP, CasADi [40] ile modellenir ve IPOPT [41] ile çözülür. Yöntemin bilinen zayıflıkları yerel minimumlar ve iyi bir başlangıç tahminine bağımlılıktır: sıcak başlangıç bulunamazsa ($\texttt{OPT\_NO\_WARMSTART}$) optimizasyon hiç denenmez.

# 9. Geri Besleme Denetimi

Tüm denetleyiciler aynı arayüzü kullanır. Plan sabit vitesli parçalara bölünür. Her parça için arka aksın referans yola izdüşümü, yanal hata $e_y$ ve yönelim hatası $e_\psi=\theta-\theta_{ref}$ hesaplanır. Hız, parça boyunca $v=\min\{v_{max},\sqrt{2a s}+v_{creep},\sqrt{2b\,s_{rem}},k_s s_{rem}\}$ profiliyle verilir. Son terim, gecikmeli boylamasına yanıtta geçiş noktasındaki taşmayı sınırlar. Her geçiş noktasında araç durur; durarak direksiyon çevirmeye izin varsa tekerlekler bir sonraki parçanın başlangıç açısına getirilir.

**Pure Pursuit** [42]. Yol üzerinde $L_d$ ileride bir hedef noktası seçilir. Arka akstan geçen ve hareket yönüne teğet olan çember yayının eğriliği:

$$\kappa=\frac{2\sin\alpha}{L_d},\qquad \delta=\sigma\arctan(L\kappa),\qquad L_d=\operatorname{sat}(k_v|v|+l_0).$$

Burada $\alpha$, hedef noktanın **hareket çerçevesindeki** açısıdır ve geri viteste çerçeve 180° döner. Geri giden ve önden dümenli araçta aynı direksiyon açısı ters yönde dönüş ürettiği için $\sigma=-1$ alınır.

**Stanley** [43, 44]. İleri viteste ön aksın, ön aks referans yoluna göre çapraz hatası $e_f$ ve bu yolun teğetine göre yönelim hatası $\psi$ kullanılır:

$$\delta=\psi+\arctan\frac{k\,e_f}{k_s+|v|}.$$

Geri viteste öncü aks dümenlenmeyen arka akstır ve klasik yasa durağan dönüşte direksiyon üretmez. Bu nedenle hareket çerçevesinde yazılmış yasaya bir eğrilik ileri beslemesi eklenmiştir: $\delta=\arctan(L\kappa_{ref})-\big(\psi+\arctan\frac{k_r e_y}{k_s+|v|}\big)$. Bu, bu çalışmaya özgü bir uyarlamadır.

**LQR** [20, 45]. Arka aks hata dinamiği, $\delta_{ff}=\arctan(L\kappa_{ref})$ etrafında doğrusallaştırılıp $\Delta t$ ile ayrıklaştırılır:

$$\begin{bmatrix}e_y\\e_\psi\end{bmatrix}_{k+1}=\begin{bmatrix}1&v\Delta t\\0&1\end{bmatrix}\begin{bmatrix}e_y\\e_\psi\end{bmatrix}_k+\begin{bmatrix}\frac{v^2\Delta t^2}{2L\cos^2\delta_{ff}}\\ \frac{v\Delta t}{L\cos^2\delta_{ff}}\end{bmatrix}(\delta-\delta_{ff}),\qquad \delta=\delta_{ff}-K_k e_k .$$

$K_k$, her adımda güncel hız için ayrık Riccati denklemi $P=A^\top PA-A^\top PB(R+B^\top PB)^{-1}B^\top PA+Q$ çözülerek bulunur. Model $v<0$ için de geçerlidir; bu sayede tek bir tasarım iki vitesi de kapsar.

**MPC** [46, 47]. Aynı hata modeli, ufuk boyunca referans eğriliği önizlenerek zamanla değişen biçimde kullanılır:

$$\min_{\delta_{0..N-1}}\sum_{k=1}^{N}e_k^\top Qe_k+\sum_{k=0}^{N-1}r(\delta_k-\delta_{ff,k})^2+r_d(\delta_k-\delta_{k-1})^2\quad\text{s.t.}\;|\delta_k|\le\delta_{max},\;|\delta_k-\delta_{k-1}|\le\dot\delta_{max}\Delta t .$$

QP, CasADi üzerinden OSQP [48] ile çözülür. MPC, direksiyon hızı sınırını açıkça bildiği için bu sınırı ihlal eden bir komut istemez. Bunun sonucu, eğriliği sıçrayan bir yolda MPC'nin sapmayı bilerek kabul etmesidir.

**Ayar.** Her denetleyiciye aynı bütçe verilmiştir: iki parametre üzerinde 3×3'lük bir ızgara. Izgara, yalnızca ayar senaryolarında (S01, S03, S04) Hybrid A\* ve TrajOpt planları ile dinamik tesiste değerlendirilmiştir. Ölçüt başarı oranıdır; eşitlik durumunda ortalama $|e_y|$ kullanılmıştır. Seçilen değerler Tablo 3'de verilmiştir.

**Tablo 3.** Eşit bütçeli ayar (T0) sonucu seçilen denetleyici parametreleri.

| Denetleyici | Seçilen parametreler | Ayar başarısı | Ort. \|e_y\| (m) |
|---|---|---|---|
| Pure Pursuit | l0=1, k_v=0.2 | %83 | 0.021 |
| Stanley | k=2.5, k_reverse=1.2 | %50 | 0.037 |
| LQR | q_psi=0.5, r=0.5 | %50 | 0.034 |
| MPC | r_d=0.2, q_psi=6 | %50 | 0.056 |


# 10. Planlayıcı–Denetleyici Etkileşimi

Planlayıcı ile denetleyici arasındaki arayüz, yoğun örneklenmiş bir pozlar dizisi, her poz için vites ve eğriliktir. Bu arayüzün taşıdığı bilgi, izlenebilirliği doğrudan belirler:

1. **Eğrilik sürekliliği.** Hybrid A\*, RRT\* ve Reeds–Shepp tabanlı yollarda eğrilik anlık sıçrar. Sınırlı $\dot\delta$ ile bu sıçrama ancak $\Delta\delta/\dot\delta_{max}$ sürede izlenebilir. Bu sürede araç $v\,\Delta\delta/\dot\delta_{max}$ kadar yol alır ve yoldan sapar. TrajOpt yolları bu kısıtı planlama aşamasında içerir.
2. **Geçiş noktaları.** Her ileri-geri geçişte araç durur; tekerleklerin yeniden yönlendirilmesi ve boylamasına taşma, geçiş noktasının çevresinde ek bir güvenlik payı ister.
3. **Güvenlik payı – izleme hatası ilişkisi.** Plan, engellere $d_{safe}$ mesafesini korur. Yürütmede çarpışmama koşulu yaklaşık olarak $\max_t|e_{\perp}(t)|<d_{safe}$'dir; burada $e_\perp$, gövdenin engele dik yöndeki sapmasıdır. Pay büyüdükçe plan bulmak zorlaşır, küçüldükçe izleme hatası tolere edilemez (Deney D9).
4. **Algılama ve yeniden planlama.** İzleyici (monitor), bilinen harita değiştiğinde kalan planı yeniden çarpışma denetiminden geçirir. Harita, lidar ile algılanan engellerle güncellenir. Plan geçersizleşirse araç durdurulur ve aynı planlayıcı mevcut pozdan yeniden çağrılır. Algılamanın gecikmesi, yeniden planlama için kalan mesafeyi azaltır (Deney D7).

# 11. Hesaplama Maliyeti ve Geometrik Uygulanabilirlik

Planlayıcıların maliyeti farklı kaynaklardan gelir. Hybrid A\*'ta maliyeti genişletilen düğüm sayısı ile düğüm başına çarpışma denetimi ve Reeds–Shepp sezgiseli belirler. State lattice'te ilkel kümesi bir kez çevrim dışı üretilir ve arama ucuzdur, ancak ayrıklaştırma çözüm uzayını daraltır. RRT\*'ta örnek başına komşuluk sorguları ve kenar denetimleri maliyetlidir; dar geçitlerde başarı olasılığı düşer. TrajOpt'ta NLP'nin boyutu düğüm ve ayırıcı doğru sayısıyla büyür, ve sıcak başlangıç maliyeti de eklenir. Geometrik uygulanabilirlik (çarpışmasız ve $|\kappa|\le\kappa_{max}$) tüm planlayıcılarda sağlanır, fakat bu, dinamik yürütülebilirliği garanti etmez. Bu iki kavram arasındaki boşluk Bölüm 13'te nicel olarak gösterilmiştir.


# 12. Deney Tasarımı ve Metrikler

**Başarı.** Bir koşu ancak şu üç koşul birlikte sağlanırsa başarılı sayılır: (i) yürütme boyunca aracın gerçek gövdesi (güvenlik payı olmadan) hiçbir engelle ve harita sınırıyla kesişmez, (ii) son durumda konum hatası $e_p=\lVert p_T-p_g\rVert\le 0.25$ m ve yönelim hatası $e_\theta=|\operatorname{wrap}(\theta_T-\theta_g)|\le 5°$ olur, (iii) zaman aşımı veya izleme ıraksaması ($|e_y|>1$ m) yaşanmaz. Başarısızlıklar şu sınıflardan biriyle kaydedilir: `GOAL_IN_COLLISION`, `SEARCH_EXHAUSTED`, `TIMEOUT`, `OPT_NO_WARMSTART`, `OPT_INFEASIBLE`, `PLAN_INVALIDATED`, `COLLISION_DURING_EXECUTION`, `TRACKING_DIVERGED`, `GOAL_TOLERANCE_NOT_MET`, `EXECUTION_TIMEOUT`.

**Metrikler.** Manevra karmaşıklığı; ileri-geri geçiş sayısı, yol uzunluğu, direksiyon eforu $\sum_k|\delta_{k+1}-\delta_k|$ ve $\int\delta^2dt$ ile ölçülür. Güvenlik payı, yürütülen iz boyunca shapely ile hesaplanan en küçük açıklıktır $\min_t\operatorname{dist}(\mathcal{A}(q_t),\mathcal{O})$. İzlenebilirlik; çapraz iz hatası (ortalama ve en büyük), direksiyon açısı doyum oranı ve direksiyon hızı doyum oranı (zamanın $|\dot\delta|\ge 0.98\,\dot\delta_{max}$ olan kesri) ile ölçülür. Hesaplama maliyeti için planlama süresi ve genişletilen düğüm sayısı (RRT\*'ta ağaç boyutu) kullanılır. Her planın en büyük eğrilik sıçraması $\max|\Delta\kappa|$ ayrıca kaydedilir.

**Geometrik geçerlilik ile izlenebilirliğin ayrılması.** Aynı plan iki kez yürütülür: (a) komutları anında ve tam uygulayan ideal kinematik modelde, (b) Bölüm 4.2'deki fiziksel tesiste. (a)'da başarılı olup (b)'de başarısız olan koşu “geometrik olarak geçerli fakat izlenemez” olarak sınıflandırılır.

**Tekrarlanabilirlik.** Rastgele olan her öğe (RRT\* örneklemesi, başlangıç pozu oynatması, ölçüm gürültüsü) sabit tohumlarla tanımlıdır. Sonuçlar koşu başına bir satır olarak CSV'ye yazılır. Bu raporda toplam 2912 koşu satırı kullanılmıştır. Deney verisinin üretildiği kod sürümü: a876b31, df156e5. Deneyler 8 paralel işçiyle tek bir makinede yürütülmüştür. Bu nedenle süreler, donanıma bağlı mutlak değerler olarak değil, göreli olarak yorumlanmalıdır.

**Tablo 4.** Deneyler ve üretilen veri satırı sayıları.

| Deney | İçerik | Satır |
|---|---|---|
| D1 (D2, D8) | 4 planlayıcı × 4 denetleyici × 2 yürütme modeli, 12 senaryo (RRT*: 5 tohum) | 593 |
| D3 | holonomik kestirme, yalnız-ileri araç, direksiyon hız sınırı/gecikme taramaları | 274 |
| D4 | paralel boşluk (4.9–8.3 m) ve dik park koridoru (3.5–8 m) taramaları | 417 |
| D5 | μ, konum gürültüsü (5 tohum), gecikme, dingil mesafesi hatası; S10 | 856 |
| D6 | arama yönü: ileri / ters / otomatik | 105 |
| D7 | beklenmedik engel ve yeniden planlama (S07) | 306 |
| D9 | güvenlik payı 0.05–0.3 m | 110 |
| D10 | 20 rastgele başlangıç pozu (S08) | 251 |


# 13. Sonuçlar ve Geometri Bazlı Analiz

## 13.1 Planlayıcı karşılaştırması (D1)

Tablo 5 ve Şekil 2, on iki senaryodaki planlama sonuçlarını özetler. Ortalamalar yalnızca başarılı planlar üzerinden alınmıştır.

**Tablo 5.** Planlayıcı özeti (D1). Süre: başarılı planların medyanı; TrajOpt için Hybrid A* sıcak başlangıç süresi dahildir.

| Planlayıcı | Planlama başarısı | Medyan süre (s) | Ort. uzunluk (m) | Ort. geçiş sayısı | Ort. plan açıklığı (m) | Ort. maks. \|Δκ\| (1/m) |
|---|---|---|---|---|---|---|
| Hybrid A* | %83 | 0.24 | 12.7 | 2.0 | 0.15 | 0.388 |
| State Lattice | %50 | 0.28 | 14.1 | 4.3 | 0.16 | 0.526 |
| RRT* | %75 | 2.38 | 14.3 | 1.7 | 0.23 | 0.461 |
| TrajOpt | %83 | 7.03 | 13.2 | 2.0 | 0.10 | 0.035 |


![Şekil 2. Senaryo × planlayıcı planlama başarısı ve medyan hesaplama süresi (logaritmik).](../../assets/figures/F02_planner_success_time.png){width=100%}


- **Çözümsüz düzenler.** S06'da (boşluk araç boyundan kısa) dört planlayıcının hepsi aramaya başlamadan `GOAL_IN_COLLISION` ile durur (4 kayıt): hedef pozunun kendisi $\mathcal{C}_{obs}$ içindedir. S06b'de (boşluk araç boyu + 0.3 m) araç geometrik olarak sığar, ancak hiçbir planlayıcı 30 s içinde bir manevra bulamaz (Hybrid A*: `TIMEOUT`, RRT*: `TIMEOUT`, State Lattice: `SEARCH_EXHAUSTED`, TrajOpt: `OPT_NO_WARMSTART`). 0.1 m güvenlik payıyla boşlukta her iki uçta yalnızca ~0.05 m hareket alanı kalır. Bu sonuç, araçta yeterince küçük ileri-geri hareketlerle kuramsal olarak bir çözüm bulunabileceğini (STLC, Bölüm 3) dışlamaz; gösterdiği şey, sınırlı zaman ve çözünürlükte pratik çözülebilirliğin kaybolduğudur.
- **State Lattice**, S02, S03b, S05, S09 senaryolarında çözüm bulamamıştır. Bunlar dar paralel park, ileri girişli dik park, dar koridor ve büyük dönüş yarıçaplı (van) durumlarıdır. Bunun nedeni Bölüm 5'te açıklanan ayrıklaştırma bedelidir: uçlarında eğriliği sıfır olan ilkeller aracın tam direksiyon kabiliyetini kullanamaz.
- **RRT\***, S02 senaryosunda beş tohumun hiçbirinde çözüm bulamamıştır (dar geçit problemi). Açık senaryolarda ise en büyük plan açıklığını vermiştir. Bunun nedeni, rastgele örneklemenin engellerden uzak bölgeleri daha sık temsil etmesidir.
- **TrajOpt**, sıcak başlangıç bulunduğu her durumda yakınsamıştır. En büyük eğrilik sıçraması Hybrid A\*'a göre yaklaşık 11 kat küçüktür; bu, izlenebilirlik farkının kaynağıdır (13.2). Bedeli, planlama süresinin bir mertebe artmasıdır.

![Şekil 3. Plan başına ileri-geri geçiş sayısı, yol uzunluğu ve plan açıklığı.](../../assets/figures/F03_plan_complexity.png){width=100%}


![Şekil 4. S02 (dar paralel park): planlanan yollar. Mavi ileri, kırmızı geri; daireler ileri-geri geçişleri gösterir.](../../assets/figures/F05_paths_S02.png){width=100%}


![Şekil 5. S03 (dik park, geri giriş): planlanan yollar.](../../assets/figures/F05_paths_S03.png){width=100%}


## 13.2 Geometrik olarak mümkün ≠ izlenebilir (D1, D2, D3)

Bu bölüm projenin ana sorusunu yanıtlar. D1'deki **aynı** planlar, hem ideal kinematik modelde hem de fiziksel tesiste, dört denetleyiciyle yürütülmüştür (Tablo 6, Şekil 6).

**Tablo 6.** Yürütme başarı oranları: aynı planlar, ideal kinematik (kin.) ve dinamik tesis (din.). Yalnızca planın bulunduğu koşular dahildir.

| Planlayıcı | Pure Pursuit kin. | Pure Pursuit din. | Stanley kin. | Stanley din. | LQR kin. | LQR din. | MPC kin. | MPC din. |
|---|---|---|---|---|---|---|---|---|
| Hybrid A* | %50 | %50 | %90 | %0 | %90 | %0 | %50 | %10 |
| State Lattice | %50 | %17 | %50 | %0 | %50 | %17 | %33 | %17 |
| RRT* | %47 | %24 | %96 | %7 | %96 | %9 | %38 | %4 |
| TrajOpt | %80 | %80 | %100 | %100 | %100 | %100 | %100 | %70 |


![Şekil 6. Planlayıcı × denetleyici yürütme başarısı: solda ideal kinematik yürütme, sağda dinamik tesis.](../../assets/figures/F04_execution_matrix.png){width=100%}


**Tablo 7.** Plan–denetleyici çiftlerinin izlenebilirlik sınıfları ve dinamik yürütmede sapma göstergeleri.

| Planlayıcı | İki modelde başarılı | Kinematikte başarılı / dinamikte başarısız | Ort. maks. \|e_y\| dinamik (m) | Direksiyon hızı doyum oranı (din.) | Ort. maks. \|Δκ\| (1/m) |
|---|---|---|---|---|---|
| Hybrid A* | 5 | 23 | 0.32 | %29 | 0.388 |
| State Lattice | 2 | 9 | 0.36 | %34 | 0.526 |
| RRT* | 15 | 109 | 0.60 | %33 | 0.461 |
| TrajOpt | 34 | 4 | 0.06 | %8 | 0.035 |


Bulgular şunlardır:

1. **Kinematik olarak uygulanabilir planlar fiziksel tesiste büyük ölçüde başarısız olur.** Hybrid A\* planları ideal kinematik yürütmede en iyi denetleyiciyle %90 başarıya ulaşırken, dinamik tesiste en fazla %50 başarıya ulaşır. Toplam 145 plan–denetleyici çifti “kinematikte başarılı / dinamikte başarısız” sınıfındadır. Bu çiftlerin büyük kısmı eğriliği süreksiz planlayıcılardan (Hybrid A\*, RRT\*, State Lattice) gelir.
2. **Fark, eğrilik süreksizliği ile direksiyon hızı sınırının etkileşiminden kaynaklanır.** Dinamik yürütmede direksiyon hızının doyumda geçirdiği süre Hybrid A\* planlarında %29, TrajOpt planlarında %8 düzeyindedir. En büyük çapraz iz hatası buna paralel olarak 0.32 m'den 0.06 m'ye düşer. Plan açıklığı yaklaşık 0.1 m olduğundan, birkaç santimetrelik sapmalar bile çarpışmaya dönüşür.
3. **Direksiyon hızı sınırını planlama aşamasında içeren TrajOpt yolları izlenebilirdir.** TrajOpt planları dinamik tesiste Stanley, LQR ile %100 başarıya ulaşmıştır. Optimizasyonun katkısı daha kısa yol değil, yürütülebilir yoldur.
4. **MPC'nin davranışı öğreticidir.** MPC direksiyon hızı sınırını bildiği için sıçrayan eğriliği izlemeye çalışmaz; doyuma girmez (dinamik yürütmede doyum oranı Hybrid A\* planlarında %0), ancak sapmayı kabul eder. Bu nedenle başarısı süreksiz yollarda düşük kalır. Kısıtların bilinmesi, plan izlenemez olduğunda başarıyı kendiliğinden artırmaz.
5. **Nonholonomic kısıtın kendisi.** Holonomik kestirme (önce şerit boyunca, ardından yana kayarak boşluğa girme) geometrik olarak çarpışmasızdır (`plan_geometric_collision` = 0). Ancak kısıt ihlal oranı 1.0'dir (saf yanal hareket) ve ideal kinematik araçla bile izlenemez: sonuçlar COLLISION_DURING_EXECUTION, GOAL_TOLERANCE_NOT_MET, son konum hatası 2.9–3.9 m (Şekil 7). Geri vitesi olmayan araç (Hybrid A\*, yalnız ileri) S04 senaryosunda çözüm bulmuş, S01, S02, S03, S03b, S05 senaryolarında 30 s içinde bulamamıştır. Paralel ve geri girişli park için geri manevra zorunludur.

![Şekil 7. Holonomik kestirme yol (turuncu) ve kinematik aracın bu yolu izleme girişimi (siyah).](../../assets/figures/F08_holonomic_shortcut.png){width=100%}


![Şekil 8. S11: aynı senaryoda Hybrid A\* ve TrajOpt planlarının ideal kinematik ve dinamik tesis izleri (üstte) ile direksiyon açısı zaman serileri (altta). Kırmızı kesikli çizgiler ±δmax sınırlarıdır.](../../assets/figures/F07_S11_traces.png){width=100%}


**Aktüatör taramaları.** Şekil 9, aynı geometrik planlar sabit tutulurken yalnızca direksiyon hız sınırı ve gecikmesi değiştirildiğinde başarının nasıl değiştiğini gösterir. TrajOpt planları, kendi planlama sınırına (0.45 rad/s) yakın veya ondan büyük direksiyon hızlarında izlenebilir kalır, 0.2 rad/s'de ise başarısız olur. Hybrid A\* planlarında başarı, direksiyon hızı arttıkça yalnızca sınırlı ölçüde iyileşir. Gecikme ise her iki plan türünde de başarıyı düşürür. İzlenebilirlik, plan ile araç arasındaki bir uyum özelliğidir: aynı yol bir araç için izlenebilir, başka bir araç için izlenemez olabilir.

![Şekil 9. Direksiyon hız sınırı (üstte) ve direksiyon gecikmesi (altta) taramaları; S01, S02 ve S11 üzerinden ortalama başarı.](../../assets/figures/F06_actuator_sweeps.png){width=100%}


## 13.3 Park geometrisinin etkisi (D4)

Paralel park boşluğu 4.9 m'den (araç boyu + 0.3 m) 8.2 m'ye, dik park koridoru 3.5 m'den 8.0 m'ye kadar taranmıştır. Paralel taramada şerit genişliği 5.0 m'dir ve diğer tüm parametreler S01 ile aynıdır (Şekil 10, Tablo 8). Araç boyu 4.6 m'dir.

**Tablo 8.** Geometri taramalarının özeti (RRT*: 3 tohum). “Tüm tohumlarda çözülen” değer, o değerde planlama başarısının %100 olduğu en küçük ölçüdür.

| Planlayıcı | Paralel: tüm tohumlarda çözülen en kısa boşluk (m) | Dik: tüm tohumlarda çözülen en dar koridor (m) | Paralel: en kısa boşlukta geçiş sayısı | Paralel: en uzun boşlukta geçiş sayısı |
|---|---|---|---|---|
| Hybrid A* | 6.10 | 4.50 | 3.0 | 0.0 |
| State Lattice | 6.70 | 4.50 | 5.0 | 5.0 |
| RRT* | 6.10 | 4.50 | 2.3 | 0.0 |
| TrajOpt | 6.10 | 4.50 | 3.0 | 0.0 |


![Şekil 10. Paralel boşluk uzunluğu (üstte) ve dik park koridor genişliği (altta) taramaları: planlama başarısı, ileri-geri geçiş sayısı ve medyan planlama süresi.](../../assets/figures/F09_geometry_sweeps.png){width=100%}


- **Çözülebilirlik eşiği.** Paralel taramada tüm tohumlarda çözülen en kısa boşluk 6.1 m'dir (Hybrid A*, RRT*, TrajOpt; araç boyunun 1.33 katı). Bunun altında 30 s içinde hiçbir planlayıcı çözüm bulamamıştır (Hybrid A\* ve RRT\* `TIMEOUT`, State Lattice `SEARCH_EXHAUSTED`, TrajOpt `OPT_NO_WARMSTART`). Dik park taramasında tüm tohumlarda çözülen en dar koridor 4.5 m'dir (Hybrid A*, State Lattice, RRT*, TrajOpt). Daha dar koridorda kısmi başarı: RRT* 4 m'de %67. Eşiğin altındaki başarısızlıklar zaman veya çözünürlük bütçesine bağlıdır; bir çözümün kuramsal olarak var olmadığını kanıtlamaz.
- **Başlangıç koşuluna duyarlılık.** S02'de boşluk 5.75 m olmasına rağmen (Hybrid A*, TrajOpt çözmüştür) bu taramada 5.8 m çözülememiştir. İki düzen arasındaki fark şerit genişliği (4.5 m / 5.0 m) ve başlangıç pozudur. Çözülebilirlik eşiği yalnızca boşluk uzunluğuna değil, aracın manevraya nereden başladığına ve aramanın sezgisel ile analitik genişleme davranışına da bağlıdır. Sınıra yakın düzenlerde planlayıcılar kırılgandır.
- **Ayrıklaştırma etkisi.** Monoton olmayan davranış: State Lattice (7 m) daha uzun bir boşlukta çözüm bulamamış, daha kısa bir boşlukta bulmuştur. Bu durum, kafes/ızgara noktalarının hedef pozuna göre konumunun boşluk uzunluğuyla değişmesinin bir sonucudur. Boşluk daraldıkça çözüm bulan planlayıcılarda ileri-geri geçiş sayısı artar (tablo).
- **Dinamik yürütme.** Geometri üzerinden ortalama dinamik yürütme başarısı (LQR ve MPC birlikte) paralel taramada TrajOpt için %94, Hybrid A\* için %0, State Lattice için %80 ve RRT\* için %0; dik park taramasında sırasıyla %81, %0, %38 ve %2 olmuştur. State Lattice'in ilkelleri uçlarda sıfır eğrilikle birleştiği için eğrilik süreklidir. Bu nedenle bulduğu planlar, Hybrid A\* ve RRT\* planlarına göre dinamik tesiste daha iyi izlenmiştir. Bu sonuç 13.2'deki eğrilik sürekliliği açıklamasını bağımsız olarak destekler.

## 13.4 Belirsizlik ve model hatası (D5)

TrajOpt planları sabit tutularak dört faktör tek tek değiştirilmiştir: sürtünme (bu taramada hız 2 katına çıkarılmıştır), ölçüm gürültüsü (5 tohum), direksiyon gecikmesi ve tesisin gerçek dingil mesafesindeki hata (Şekil 11, Tablo 9). Aşağıda verilen ortalamalar dört denetleyici ve üç senaryo (S01, S03, S04) üzerindendir.

**Tablo 9.** TrajOpt planlarıyla dinamik yürütme başarısı (S01, S03, S04).

| Faktör | Değer | Pure Pursuit | Stanley | LQR | MPC |
|---|---|---|---|---|---|
| μ | 0.1 | %67 | %33 | %67 | %33 |
| μ | 0.2 | %100 | %67 | %100 | %33 |
| μ | 0.3 | %100 | %67 | %100 | %33 |
| μ | 0.5 | %100 | %67 | %100 | %33 |
| μ | 0.9 | %100 | %67 | %100 | %33 |
| σ (m) | 0 | %100 | %100 | %100 | %67 |
| σ (m) | 0.02 | %100 | %93 | %87 | %67 |
| σ (m) | 0.05 | %73 | %73 | %93 | %67 |
| σ (m) | 0.1 | %53 | %67 | %67 | %40 |
| τd (s) | 0 | %100 | %100 | %100 | %100 |
| τd (s) | 0.1 | %100 | %100 | %100 | %67 |
| τd (s) | 0.2 | %67 | %100 | %67 | %33 |
| τd (s) | 0.3 | %100 | %67 | %67 | %33 |
| τd (s) | 0.4 | %67 | %33 | %67 | %33 |
| ΔL/L | -0.1 | %100 | %67 | %100 | %100 |
| ΔL/L | -0.05 | %100 | %100 | %100 | %67 |
| ΔL/L | 0 | %100 | %100 | %100 | %67 |
| ΔL/L | 0.05 | %67 | %100 | %67 | %67 |
| ΔL/L | 0.1 | %67 | %67 | %67 | %67 |


![Şekil 11. Belirsizlik taramaları: başarı oranı (üstte) ve ortalama en büyük çapraz iz hatası (altta).](../../assets/figures/F10_uncertainty.png){width=100%}


- **Sürtünme.** Ortalama başarı μ = 0.9 için %75, μ = 0.1 için %50'dir. Arka aksın en büyük yanal kayma hızı μ = 0.9'da 0.009 m/s iken μ = 0.1'da 0.054 m/s'ye çıkar. Lastik kayması bu tesiste ancak çok düşük sürtünme ve görece yüksek hızda belirginleşir. Park hızında izlenebilirliği belirleyen asıl etken aktüatör dinamiğidir.
- **Ölçüm gürültüsü.** Ortalama başarı σ = 0'da %92 iken σ = 0.1 m'de %57'e düşer. Gürültü, aracın santimetre düzeyindeki paylarla çalıştığı son yaklaşmada belirleyicidir.
- **Direksiyon gecikmesi.** Ortalama başarı τd = 0'da %100 iken τd = 0.4 s'de %50'e düşer. Bu, 13.2'deki aktüatör taramasıyla tutarlıdır.
- **Model hatası.** Tesisin dingil mesafesi planlayıcınınkinden %10 kısa veya uzun olduğunda ortalama başarı sırasıyla %92 ve %67'dir (hatasız durum: %92). Geri besleme, model hatasını kısmen telafi eder.
- **Hybrid A\* planları** aynı taramalarda en iyi ortalama sonucu Pure Pursuit ile vermiştir. Bu denetleyicinin ileri bakış (look-ahead) mesafesi, eğrilik sıçramalarını bir ölçüde yumuşatarak izler. Bu yorum, D1'de Hybrid A\* planlarıyla dinamik tesiste en yüksek başarının da Pure Pursuit'te görülmesiyle tutarlıdır (Tablo 6).
- **S10 (tüm olumsuz koşullar birlikte).** Dinamik tesiste başarı oranları şöyledir: Hybrid A* + LQR: %0; Hybrid A* + MPC: %0; Hybrid A* + Pure Pursuit: %0; Hybrid A* + Stanley: %0; TrajOpt + LQR: %0; TrajOpt + MPC: %0; TrajOpt + Pure Pursuit: %0; TrajOpt + Stanley: %0. Aynı planlar ideal kinematik yürütmede (aynı ölçüm gürültüsüyle) %100 başarılıdır. Etkiler birleştiğinde, tek tek ele alındığında tolere edilebilen bozulmalar birlikte izlenebilirliği tamamen ortadan kaldırabilir.

## 13.5 Hesaplama maliyeti ve arama yönü (D6)

Bölüm 6'daki zaman tersinirlik argümanı deneysel olarak sınanmıştır. Her planlayıcı, ileri (başlangıç→hedef), ters (hedef→başlangıç) ve otomatik (önce ters) modlarda çalıştırılmıştır (Tablo 10, Şekil 12).

**Tablo 10.** Arama yönünün etkisi (D6: S01, S02, S03, S03b, S05, S09, S06b; 30 s bütçe).

| Planlayıcı | İleri: başarı | İleri: medyan süre (s) | Ters: başarı | Ters: medyan süre (s) | Otomatik: başarı | Otomatik: medyan süre (s) |
|---|---|---|---|---|---|---|
| Hybrid A* | %57 | 12.29 | %86 | 0.35 | %86 | 0.39 |
| State Lattice | %29 | 5.85 | %29 | 0.14 | %29 | 8.28 |
| RRT* | %52 | 20.63 | %71 | 1.93 | %71 | 3.86 |


![Şekil 12. Arama yönü × senaryo planlama başarısı.](../../assets/figures/F11_search_direction.png){width=100%}


Hybrid A\* ileri yönde S02, S03b, S06b senaryosunda 30 s içinde çözüm bulamamış; ters yönde ise S01, S02, S03, S03b, S05, S09 senaryolarını çözmüştür. RRT\* için ileri yönde ortalama başarı %52, ters yönde %71 olmuştur. State Lattice'te ise ters arama, hedefin kafese güvenli bir bağlantısı bulunamadığında hemen başarısız olmuştur (bkz. 13.1). Dar park boşluğunda aramanın darboğazı, aracın boşluğa son girişidir. Ters arama bu kısıtlı kısmı aramanın başına alır; analitik Reeds–Shepp genişlemesi de açık şerit tarafında kolayca başarılı olur. Hesaplama maliyeti açısından D1'deki medyan süreler şöyledir: Hybrid A\* 0.24 s, State Lattice 0.28 s, RRT\* 2.38 s, TrajOpt (sıcak başlangıç dahil) 7.03 s. TrajOpt'un ek maliyeti, izlenebilirlik kazancıyla birlikte değerlendirilmelidir (13.2).

## 13.6 Beklenmedik engel, algılama ve yeniden planlama (D7)

S07'de araç hareket ederken (t = 2 s), kalan yolun %30, %50 veya %70'ine denk gelen noktaya 0.5 m'lik bir engel (koni) konur. Engel, aracın o anki gövdesinden en az 1 m uzakta olacak şekilde yerleştirilir. Engelin araç tarafından nasıl öğrenildiği iki biçimde modellenmiştir:

- **Tam bilgi (oracle):** Engel, eklendiği anda bilinen haritaya da eklenir. Bu, algılamanın kusursuz olduğu üst sınırdır.
- **Lidar:** Engel yalnızca gerçek dünyaya eklenir. Araç onu 2B lidar dönüşlerinden algılayıp haritasına ekler (Bölüm 4.3).

İki modda da izleyici, kalan planı bilinen haritaya göre denetler. Plan geçersizleşirse (`PLAN_INVALIDATED`) araç durur ve aynı planlayıcı mevcut pozdan yeniden çağrılır (TrajOpt'ta hız gerekçesiyle Hybrid A\*). Yeniden planlama da başarısız olursa koşu `PLAN_INVALIDATED` ile biter.

**Tablo 11.** Yeniden planlama başarısı (S07; üç engel konumu × LQR/MPC; RRT*: 3 tohum).

| Planlayıcı | tam bilgi, kinematik | tam bilgi, dinamik | lidar 12 m, kinematik | lidar 12 m, dinamik |
|---|---|---|---|---|
| Hybrid A* | %33 | %0 | %33 | %0 |
| State Lattice | %33 | %50 | %0 | %17 |
| RRT* | %33 | %0 | %33 | %0 |
| TrajOpt | %33 | %0 | %33 | %0 |


**Tablo 12.** Lidar menzilinin etkisi (yalnızca LQR; tüm planlayıcılar ve engel konumları üzerinden).

| Lidar menzili (m) | Algılanan (kinematik) | Başarı (kinematik) | Algılanan (dinamik) | Başarı (dinamik) | Ort. algılama gecikmesi (s) | Ort. algılama mesafesi (m) |
|---|---|---|---|---|---|---|
| 1.5 | %0 | %0 | %0 | %0 | – | – |
| 2.5 | %94 | %22 | %78 | %0 | 3.20 | 3.52 |
| 4 | %100 | %56 | %100 | %6 | 1.28 | 4.85 |
| 8 | %100 | %56 | %100 | %6 | 0.07 | 5.49 |
| 12 | %100 | %56 | %100 | %6 | 0.07 | 5.49 |


![Şekil 13. Lidar menziline göre engelin algılandığı koşu oranı (solda) ve park başarısı (sağda).](../../assets/figures/F14_lidar_range.png){width=100%}


![Şekil 14. S07: ilk plan (soluk), lidar ile algılanan engel sonrası yeniden planlanan manevra ve gerçekleşen iz.](../../assets/figures/F12_replanning.png){width=100%}


- **Yeniden planlama zorunludur.** Yeniden planlama kapalıyken 0 koşu başarılı olmuştur; sonuçlar şöyledir: `PLAN_INVALIDATED` (18).
- **Lidar ile tam bilgi karşılaştırması.** Ortalama başarı ideal kinematik yürütmede tam bilgiyle %33, 12 m lidarla %28; dinamik tesiste sırasıyla %8 ve %3'dir. Açık koridordaki bir engel 12 m menzilli lidarla neredeyse anında görülür. Bu nedenle bu senaryoda yeterli menzilli bir lidar, tam bilgiye yakın sonuç verir.
- **Menzil.** Menzil 1.5 m'ye indiğinde engelin algılandığı koşu oranı %0'e, park başarısı %0'e düşer (12 m'de sırasıyla %100 ve %31). Algılama gecikirse araç engele yaklaşmış olur: ya duramadan çarpar ya da elverişsiz bir pozda durup yeni plan bulamaz. Çevresel belirsizliğin planlamayı nasıl etkilediğini doğrudan gösteren sonuç budur: planın geçerliliği, algılamanın ne kadar erken ve doğru olduğuna bağlıdır.
- **Sınırlı kurtarma.** Yeni plan bulunsa bile 13.2'deki izlenebilirlik sorunu yeni plan için de geçerlidir. Dinamik tesisteki düşük oranlar bundan kaynaklanır. Yeniden planlama, planın izlenebilirliği güvence altına alınmadıkça tek başına yeterli bir güvenlik mekanizması değildir.

## 13.7 Güvenlik payı: planlanabilirlik ile izleme toleransı (D9)

Planlama güvenlik payı 0.05–0.30 m arasında değiştirilmiştir (Tablo 13, Şekil 15). Yürütme başarısı, planın bulunamadığı koşuları başarısız sayar.

**Tablo 13.** Güvenlik payı taraması (S01, S03, S04, S05; dinamik tesis).

| Güvenlik payı (m) | Hybrid A* plan | Hybrid A*+LQR yürütme | Hybrid A*+MPC yürütme | TrajOpt plan | TrajOpt+LQR yürütme | TrajOpt+MPC yürütme |
|---|---|---|---|---|---|---|
| 0.05 | %100 | %0 | %0 | %100 | %100 | %75 |
| 0.1 | %100 | %0 | %25 | %100 | %100 | %75 |
| 0.2 | %75 | %33 | %33 | %75 | %100 | %100 |
| 0.3 | %50 | %0 | %50 | %50 | %100 | %100 |


![Şekil 15. Güvenlik payının planlama başarısına (solda) ve dinamik yürütme başarısına (sağda) etkisi.](../../assets/figures/F13_margin_sweep.png){width=100%}


Bölüm 10'daki ödünleşim burada nicel olarak görülür. Pay arttıkça dar senaryolarda plan bulmak zorlaşır. Pay azaldıkça plan bulunur, ancak izleme hatasını tolere edecek boşluk kalmaz. Uygun pay, beklenen izleme hatasıyla birlikte seçilmelidir. İzleme hatası ise planın eğrilik sürekliliğine bağlıdır (13.2).

## 13.8 Farklı başlangıç pozları (D10)

S08'de başlangıç pozu sabit tohumlarla rastgele oynatılmıştır (20 tohum; konum σ = 0.8 m, yönelim σ = 8°). Yürütme oranları yalnızca planın bulunduğu koşular üzerinden hesaplanmıştır.

**Tablo 14.** Rastgele başlangıç pozları (S08).

| Planlayıcı | Planlama başarısı | n | Medyan süre (s) | Ort. geçiş | LQR din. yürütme | MPC din. yürütme |
|---|---|---|---|---|---|---|
| Hybrid A* | %95 | 20 | 0.41 | 1.0 | %0 | %0 |
| State Lattice | %0 | 20 | 17.29 | – | – | – |
| RRT* | %95 | 20 | 1.60 | 2.3 | %0 | %0 |
| TrajOpt | %95 | 20 | 6.93 | 1.0 | %95 | %84 |


Başlangıç pozu değiştiğinde planlayıcıların çözülebilirlik sıralaması D1 ile tutarlıdır. State Lattice bu düzende %0 planlama başarısı göstermiştir: başlangıç kafes dışı bir pozda olduğunda kafese çarpışmasız bağlantı ve kafes üzerinde dar boşluğa giriş birlikte zorlaşmaktadır. Yürütme tarafında TrajOpt planları dinamik tesiste LQR ile %95 başarıya ulaşmıştır. Hybrid A\* ve RRT\* planları ise ideal kinematik yürütmede başarılı olmalarına rağmen dinamik tesiste başarısızdır. Bu, 13.2'deki bulgunun farklı başlangıç koşullarında da geçerli olduğunu gösterir.

## 13.9 Geometriye göre güçlü ve zayıf yanlar

Tablo 15, D1 verisini geometri türlerine göre gruplayarak yöntemlerin güçlü ve zayıf yanlarını özetler. Her hücrede iki değer vardır: planlama başarısı ve en iyi denetleyiciyle dinamik tesiste yürütme başarısı. Yürütme başarısı yalnızca bulunan planlar üzerinden hesaplanmıştır.

**Tablo 15.** Geometri türüne göre planlama başarısı / en iyi dinamik yürütme başarısı (D1).

| Geometri | Hybrid A* | State Lattice | RRT* | TrajOpt |
|---|---|---|---|---|
| Rahat paralel (S01) | %100 / %100 | %100 / %100 | %100 / %0 | %100 / %100 |
| Dar paralel (S02) | %100 / %0 | %0 / – | %0 / – | %100 / %100 |
| Dik, geri giriş (S03, S12) | %100 / %0 | %100 / %0 | %100 / %10 | %100 / %100 |
| Dik, ileri giriş (S03b) | %100 / %0 | %0 / – | %100 / %0 | %100 / %100 |
| Açılı 45° / 60° (S04, S04b) | %100 / %100 | %100 / %50 | %100 / %40 | %100 / %100 |
| Dar koridor (S05) | %100 / %0 | %0 / – | %100 / %20 | %100 / %100 |
| Van / compact (S09, S09b) | %100 / %100 | %50 / %0 | %100 / %50 | %100 / %100 |
| İmkânsız (S06, S06b) | %0 / – | %0 / – | %0 / – | %0 / – |


Tablo üç gözlemi özetler. (i) Planlama başarısı açısından dar ve kısıtlı geometriler yöntemleri ayırt eder: State Lattice ayrıklaştırma, RRT\* dar geçit nedeniyle çözüm kaybeder. (ii) Yürütme başarısı açısından ayırıcı etken geometri değil, planın eğrilik sürekliliğidir: aynı geometride TrajOpt planları en iyi dinamik yürütme oranını verir. (iii) Hiçbir yöntem imkânsız düzenlerde (S06, S06b) plan üretmez ve başarısızlık nedeni her zaman kaydedilir.

# 14. Sınırlılıklar

- **Fiziksel model.** Yürütme tesisi düz zeminde, harmanlanmış kinematik/dinamik tek izli bir modeldir ve `tanh` doymalı basit bir lastik modeli kullanır. Model parametreleri temsilî varsayımlardır ve gerçek bir araçla doğrulanmamıştır. Süspansiyon, yük aktarımı ve Ackermann geometrisi modellenmemiştir.
- **Hız aralığı.** Park hızlarında lastik kaymasının etkisi küçüktür. Raporlanan izlenebilirlik farkı ağırlıkla aktüatör dinamiğinden (direksiyon hızı sınırı, gecikme, boylamasına gecikme) kaynaklanır. Kayma etkisi yalnızca düşük sürtünme ve iki kat hızda belirginleşmiştir (13.4).
- **Ayar ve değerlendirme kümesi.** Denetleyici ayarı (T0), değerlendirme kümesinde de yer alan S01, S03 ve S04 senaryolarında yapılmıştır. Bu senaryolardaki denetleyici sonuçları bu nedenle iyimser olabilir. Planlayıcılar tek bir parametre setiyle ve 30 s bütçeyle değerlendirilmiştir; farklı ayarlarla sıralama değişebilir.
- **Planlayıcı uyarlamaları.** Hybrid A\* ağırlıklı A\* (w = 2) kullanır ve optimal değildir. State Lattice 16 yönlü tek bir ilkel kümesiyle sınanmıştır; daha zengin bir küme sonuçlarını iyileştirebilir. RRT\* sabit yineleme ve zaman bütçesiyle çalıştırılmıştır. TrajOpt'ta çarpışma kısıtları düğümlerde uygulanır ve düğümler arası açıklık sonradan denetlenir (Bölüm 8).
- **Güvenlik payı.** Pay, dikdörtgenin her yönde büyütülmesiyle uygulanır. Bu yöntem köşelerde Minkowski toplamından daha muhafazakârdır (Bölüm 2).
- **İstatistik.** Deterministik planlayıcılar her senaryoda tek bir koşu üretir. Rastgelelik yalnızca RRT\* tohumlarında, başlangıç pozu oynatmasında ve ölçüm gürültüsünde vardır. Oranlar küçük örneklemlerden hesaplandığından kesin üstünlük iddiası olarak okunmamalıdır.
- **Kapsam.** Algılama, konum belirleme, hareketli engel öngörüsü ve 3B arazi kapsam dışıdır. Süre ölçümleri tek bir makinede alınmıştır.

# 15. Sonuç

Bu çalışmada nonholonomic kısıtlı bir aracın otonom parkı için planlama ve izleme zinciri kurulmuş, dört planlayıcı ve dört denetleyici ortak bir altyapıda karşılaştırılmıştır. Ana sonuçlar şunlardır:

1. Nonholonomic kısıt ve sınırlı dönüş yarıçapı nedeniyle dar alanlarda park ancak ileri-geri manevralarla mümkündür. Holonomik bir “kestirme” yol çarpışmasız olsa bile izlenemez; geri vitesi olmayan bir araç paralel ve geri girişli dik parkta çözüm bulamaz.
2. Kinematik olarak uygulanabilir ve çarpışmasız bir yol (geometrik geçerlilik), sonlu direksiyon hızı ve gecikmesi olan bir araç tarafından izlenebilir olmak zorunda değildir. Aynı Hybrid A\* planları ideal kinematik yürütmede büyük ölçüde başarılıyken dinamik tesiste en fazla %50 başarıya ulaşmıştır. Direksiyon hızı sınırını planlamaya dahil eden yörünge optimizasyonuyla bu oran %100'e çıkmıştır.
3. Dar alanlarda planlayıcıların güçlü ve zayıf yanları belirginleşir. Hybrid A\* (ters yönde arama ile) D1 kataloğundaki çözülebilir senaryoların tümünde plan bulmuştur. State Lattice ayrıklaştırma, RRT\* ise dar paralel boşlukta dar geçit nedeniyle çözüm kaybetmiştir. Buna karşılık en dar dik park koridorunda kısmi çözümü yalnızca RRT\* bulmuştur (13.3). Hiçbir planlayıcı tüm geometrilerde üstün değildir. TrajOpt en izlenebilir yolları üretmiş, ancak bir sıcak başlangıca bağımlıdır ve medyan maliyeti (7.03 s), Hybrid A\*'ınkinden (0.24 s) yüksektir.
4. Güvenlik payı, planlanabilirlik ile izleme toleransı arasında bir ödünleşim parametresidir ve planlayıcı ile denetleyici birlikte düşünülerek seçilmelidir.

Pratik bir park sistemi için deneyler şu zinciri desteklemektedir: hızlı bir kinematik arama (ters yönlü Hybrid A\*), ardından aktüatör sınırlarını içeren bir yörünge optimizasyonu ve son olarak bir model tabanlı izleyici (LQR veya Stanley), yeniden planlama izleyicisiyle birlikte. Gelecek çalışmalar için şu yönler önerilmektedir: eğrilik sürekli Reeds–Shepp varyantlarının [14] kafes ve örnekleme planlayıcılarına eklenmesi, izleme hatası öngörüsünün planlama payına bağlanması ve sonuçların daha ayrıntılı bir araç modeli veya gerçek araçla doğrulanması.

# Kaynakça

[1] James Reeds, Lawrence Shepp, “Optimal paths for a car that goes both forwards and backwards,” *Pacific Journal of Mathematics*, vol. 145, no. 2, pp. 367-393, 1990. DOI: [10.2140/pjm.1990.145.367](https://doi.org/10.2140/pjm.1990.145.367)

[2] J.-P. Laumond, P.E. Jacobs, M. Taix, R.M. Murray, “A motion planner for nonholonomic mobile robots,” *IEEE Transactions on Robotics and Automation*, vol. 10, no. 5, pp. 577-593, 1994. DOI: [10.1109/70.326564](https://doi.org/10.1109/70.326564)

[3] Brian Paden, Michal Cap, Sze Zheng Yong, Dmitry Yershov, Emilio Frazzoli, “A Survey of Motion Planning and Control Techniques for Self-Driving Urban Vehicles,” *IEEE Transactions on Intelligent Vehicles*, vol. 1, no. 1, pp. 33-55, 2016. DOI: [10.1109/TIV.2016.2578706](https://doi.org/10.1109/TIV.2016.2578706)

[4] David Gonzalez, Joshue Perez, Vicente Milanes, Fawzi Nashashibi, “A Review of Motion Planning Techniques for Automated Vehicles,” *IEEE Transactions on Intelligent Transportation Systems*, vol. 17, no. 4, pp. 1135-1145, 2016. DOI: [10.1109/TITS.2015.2498841](https://doi.org/10.1109/TITS.2015.2498841)

[5] Christos Katrakazas, Mohammed Quddus, Wen-Hua Chen, Lipika Deka, “Real-time motion planning methods for autonomous on-road driving: State-of-the-art and future research directions,” *Transportation Research Part C: Emerging Technologies*, vol. 60, pp. 416-442, 2015. DOI: [10.1016/j.trc.2015.09.011](https://doi.org/10.1016/j.trc.2015.09.011)

[6] Holger Banzhaf, Dennis Nienhuser, Steffen Knoop, J. Marius Zollner, “The future of parking: A survey on automated valet parking with an outlook on high density parking,” *2017 IEEE Intelligent Vehicles Symposium (IV)*, pp. 1827-1834, 2017. DOI: [10.1109/IVS.2017.7995971](https://doi.org/10.1109/IVS.2017.7995971)

[7] T. Lozano-Pérez, “Spatial Planning: A Configuration Space Approach,” *IEEE Transactions on Computers*, vol. C-32, no. 2, pp. 108-120, 1983. DOI: [10.1109/TC.1983.1676196](https://doi.org/10.1109/TC.1983.1676196)

[8] Jean-Claude Latombe, “Robot Motion Planning,” *Springer US*, 1991. DOI: [10.1007/978-1-4615-4022-9](https://doi.org/10.1007/978-1-4615-4022-9)

[9] (ed.) J. -P. Laumond, “Robot Motion Planning and Control,” *Lecture Notes in Control and Information Sciences*, 1998. DOI: [10.1007/BFb0036069](https://doi.org/10.1007/BFb0036069)

[10] R.M. Murray, S.S. Sastry, “Nonholonomic motion planning: steering using sinusoids,” *IEEE Transactions on Automatic Control*, vol. 38, no. 5, pp. 700-716, 1993. DOI: [10.1109/9.277235](https://doi.org/10.1109/9.277235)

[11] L. E. Dubins, “On Curves of Minimal Length with a Constraint on Average Curvature, and with Prescribed Initial and Terminal Positions and Tangents,” *American Journal of Mathematics*, vol. 79, no. 3, pp. 497, 1957. DOI: [10.2307/2372560](https://doi.org/10.2307/2372560)

[12] P. Soueres, J.-P. Laumond, “Shortest paths synthesis for a car-like robot,” *IEEE Transactions on Automatic Control*, vol. 41, no. 5, pp. 672-688, 1996. DOI: [10.1109/9.489204](https://doi.org/10.1109/9.489204)

[13] Atsushi Sakai, Daniel Ingram, Joseph Dinius, Karan Chawla, Antonin Raffin, Alexis Paques, “PythonRobotics: a Python code collection of robotics algorithms,” arXiv:1808.10703, 2018.

[14] T. Fraichard, A. Scheuer, “From Reeds and Shepp's to Continuous-Curvature Paths,” *IEEE Transactions on Robotics*, vol. 20, no. 6, pp. 1025-1035, 2004. DOI: [10.1109/TRO.2004.833789](https://doi.org/10.1109/TRO.2004.833789)

[15] F. Lamiraux, J.-P. Laumond, “Smooth motion planning for car-like vehicles,” *IEEE Transactions on Robotics and Automation*, vol. 17, no. 4, pp. 498-501, 2001. DOI: [10.1109/70.954762](https://doi.org/10.1109/70.954762)

[16] Roger W. Brockett, “Asymptotic Stability and Feedback Stabilization,” Differential Geometric Control Theory, 1983.

[17] C. Samson, “Control of chained systems application to path following and time-varying point-stabilization of mobile robots,” *IEEE Transactions on Automatic Control*, vol. 40, no. 1, pp. 64-77, 1995. DOI: [10.1109/9.362899](https://doi.org/10.1109/9.362899)

[18] Jason Kong, Mark Pfeiffer, Georg Schildbach, Francesco Borrelli, “Kinematic and dynamic vehicle models for autonomous driving control design,” *2015 IEEE Intelligent Vehicles Symposium (IV)*, pp. 1094-1099, 2015. DOI: [10.1109/IVS.2015.7225830](https://doi.org/10.1109/IVS.2015.7225830)

[19] Philip Polack, Florent Altche, Brigitte d'Andrea-Novel, Arnaud de La Fortelle, “The kinematic bicycle model: A consistent model for planning feasible trajectories for autonomous vehicles?,” *2017 IEEE Intelligent Vehicles Symposium (IV)*, pp. 812-818, 2017. DOI: [10.1109/IVS.2017.7995816](https://doi.org/10.1109/IVS.2017.7995816)

[20] Rajesh Rajamani, “Vehicle Dynamics and Control,” *Mechanical Engineering Series*, 2012. DOI: [10.1007/978-1-4614-1433-9](https://doi.org/10.1007/978-1-4614-1433-9)

[21] (ed.) , “Tire and Vehicle Dynamics,” *Elsevier*, 2012. DOI: [10.1016/C2010-0-68548-8](https://doi.org/10.1016/C2010-0-68548-8)

[22] Juraj Kabzan, Miguel I. Valls, Victor J. F. Reijgwart, Hubertus F. C. Hendrikx, Claas Ehmke, Manish Prajapat, Andreas Bühler, Nikhil Gosala, Mehak Gupta, Ramya Sivanesan, Ankit Dhall, Eugenio Chisari, Napat Karnchanachari, Sonja Brits, Manuel Dangel, Inkyu Sa, Renaud Dubé, Abel Gawel, Mark Pfeiffer, Alexander Liniger, John Lygeros, Roland Siegwart, “AMZ Driverless: The full autonomous racing system,” *Journal of Field Robotics*, vol. 37, no. 7, pp. 1267-1294, 2020. DOI: [10.1002/rob.21977](https://doi.org/10.1002/rob.21977)

[23] Mihail Pivtoraiko, Ross A. Knepper, Alonzo Kelly, “Differentially constrained mobile robot motion planning in state lattices,” *Journal of Field Robotics*, vol. 26, no. 3, pp. 308-333, 2009. DOI: [10.1002/rob.20285](https://doi.org/10.1002/rob.20285)

[24] M. Pivtoraiko, A. Kelly, “Generating near minimal spanning control sets for constrained motion planning in discrete state spaces,” *2005 IEEE/RSJ International Conference on Intelligent Robots and Systems*, pp. 3231-3237, 2005. DOI: [10.1109/IROS.2005.1545046](https://doi.org/10.1109/IROS.2005.1545046)

[25] Steven M. LaValle, “Planning Algorithms,” Cambridge University Press, 2006.

[26] Alonzo Kelly, Bryan Nagy, “Reactive Nonholonomic Trajectory Generation via Parametric Optimal Control,” *The International Journal of Robotics Research*, vol. 22, no. 7-8, pp. 583-601, 2003. DOI: [10.1177/02783649030227008](https://doi.org/10.1177/02783649030227008)

[27] Dmitri Dolgov, Sebastian Thrun, Michael Montemerlo, James Diebel, “Practical Search Techniques in Path Planning for Autonomous Driving,” Proceedings of the First International Symposium on Search Techniques in Artificial Intelligence and Robotics (STAIR-08), 2008.

[28] Dmitri Dolgov, Sebastian Thrun, Michael Montemerlo, James Diebel, “Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments,” *The International Journal of Robotics Research*, vol. 29, no. 5, pp. 485-501, 2010. DOI: [10.1177/0278364909359210](https://doi.org/10.1177/0278364909359210)

[29] Peter Hart, Nils Nilsson, Bertram Raphael, “A Formal Basis for the Heuristic Determination of Minimum Cost Paths,” *IEEE Transactions on Systems Science and Cybernetics*, vol. 4, no. 2, pp. 100-107, 1968. DOI: [10.1109/TSSC.1968.300136](https://doi.org/10.1109/TSSC.1968.300136)

[30] L.E. Kavraki, P. Svestka, J.-C. Latombe, M.H. Overmars, “Probabilistic roadmaps for path planning in high-dimensional configuration spaces,” *IEEE Transactions on Robotics and Automation*, vol. 12, no. 4, pp. 566-580, 1996. DOI: [10.1109/70.508439](https://doi.org/10.1109/70.508439)

[31] Steven M. LaValle, “Rapidly-Exploring Random Trees: A New Tool for Path Planning,” Computer Science Department, Iowa State University, TR 98-11, 1998.

[32] Steven M. LaValle, James J. Kuffner, “Randomized Kinodynamic Planning,” *The International Journal of Robotics Research*, vol. 20, no. 5, pp. 378-400, 2001. DOI: [10.1177/02783640122067453](https://doi.org/10.1177/02783640122067453)

[33] Sertac Karaman, Emilio Frazzoli, “Sampling-based algorithms for optimal motion planning,” *The International Journal of Robotics Research*, vol. 30, no. 7, pp. 846-894, 2011. DOI: [10.1177/0278364911406761](https://doi.org/10.1177/0278364911406761)

[34] Sertac Karaman, Matthew R. Walter, Alejandro Perez, Emilio Frazzoli, Seth Teller, “Anytime Motion Planning using the RRT*,” *2011 IEEE International Conference on Robotics and Automation*, pp. 1478-1483, 2011. DOI: [10.1109/ICRA.2011.5980479](https://doi.org/10.1109/ICRA.2011.5980479)

[35] Y. Kuwata, S. Karaman, J. Teo, E. Frazzoli, J.P. How, G. Fiore, “Real-Time Motion Planning With Applications to Autonomous Urban Driving,” *IEEE Transactions on Control Systems Technology*, vol. 17, no. 5, pp. 1105-1118, 2009. DOI: [10.1109/TCST.2008.2012116](https://doi.org/10.1109/TCST.2008.2012116)

[36] John T. Betts, “Survey of Numerical Methods for Trajectory Optimization,” *Journal of Guidance, Control, and Dynamics*, vol. 21, no. 2, pp. 193-207, 1998. DOI: [10.2514/2.4231](https://doi.org/10.2514/2.4231)

[37] Bai Li, Kexin Wang, Zhijiang Shao, “Time-Optimal Maneuver Planning in Automatic Parallel Parking Using a Simultaneous Dynamic Optimization Approach,” *IEEE Transactions on Intelligent Transportation Systems*, vol. 17, no. 11, pp. 3263-3274, 2016. DOI: [10.1109/TITS.2016.2546386](https://doi.org/10.1109/TITS.2016.2546386)

[38] Xiaojing Zhang, Alexander Liniger, Atsushi Sakai, Francesco Borrelli, “Autonomous Parking Using Optimization-Based Collision Avoidance,” *2018 IEEE Conference on Decision and Control (CDC)*, pp. 4327-4332, 2018. DOI: [10.1109/CDC.2018.8619433](https://doi.org/10.1109/CDC.2018.8619433)

[39] Xiaojing Zhang, Alexander Liniger, Francesco Borrelli, “Optimization-Based Collision Avoidance,” *IEEE Transactions on Control Systems Technology*, vol. 29, no. 3, pp. 972-983, 2021. DOI: [10.1109/TCST.2019.2949540](https://doi.org/10.1109/TCST.2019.2949540)

[40] Joel A. E. Andersson, Joris Gillis, Greg Horn, James B. Rawlings, Moritz Diehl, “CasADi: a software framework for nonlinear optimization and optimal control,” *Mathematical Programming Computation*, vol. 11, no. 1, pp. 1-36, 2019. DOI: [10.1007/s12532-018-0139-4](https://doi.org/10.1007/s12532-018-0139-4)

[41] Andreas Wächter, Lorenz T. Biegler, “On the implementation of an interior-point filter line-search algorithm for large-scale nonlinear programming,” *Mathematical Programming*, vol. 106, no. 1, pp. 25-57, 2006. DOI: [10.1007/s10107-004-0559-y](https://doi.org/10.1007/s10107-004-0559-y)

[42] R. Craig Coulter, “Implementation of the Pure Pursuit Path Tracking Algorithm,” Robotics Institute, Carnegie Mellon University, CMU-RI-TR-92-01, 1992.

[43] Sebastian Thrun, Mike Montemerlo, Hendrik Dahlkamp, David Stavens, Andrei Aron, James Diebel, Philip Fong, John Gale, Morgan Halpenny, Gabriel Hoffmann, Kenny Lau, Celia Oakley, Mark Palatucci, Vaughan Pratt, Pascal Stang, Sven Strohband, Cedric Dupont, Lars‐Erik Jendrossek, Christian Koelen, Charles Markey, Carlo Rummel, Joe van Niekerk, Eric Jensen, Philippe Alessandrini, Gary Bradski, Bob Davies, Scott Ettinger, Adrian Kaehler, Ara Nefian, Pamela Mahoney, “Stanley: The robot that won the DARPA Grand Challenge,” *Journal of Field Robotics*, vol. 23, no. 9, pp. 661-692, 2006. DOI: [10.1002/rob.20147](https://doi.org/10.1002/rob.20147)

[44] Gabriel M. Hoffmann, Claire J. Tomlin, Michael Montemerlo, Sebastian Thrun, “Autonomous Automobile Trajectory Tracking for Off-Road Driving: Controller Design, Experimental Validation and Racing,” *2007 American Control Conference*, pp. 2296-2301, 2007. DOI: [10.1109/ACC.2007.4282788](https://doi.org/10.1109/ACC.2007.4282788)

[45] Jarrod M. Snider, “Automatic Steering Methods for Autonomous Automobile Path Tracking,” Robotics Institute, Carnegie Mellon University, CMU-RI-TR-09-08, 2009.

[46] Paolo Falcone, Francesco Borrelli, Jahan Asgari, Hongtei Eric Tseng, Davor Hrovat, “Predictive Active Steering Control for Autonomous Vehicle Systems,” *IEEE Transactions on Control Systems Technology*, vol. 15, no. 3, pp. 566-580, 2007. DOI: [10.1109/TCST.2007.894653](https://doi.org/10.1109/TCST.2007.894653)

[47] James B. Rawlings, David Q. Mayne, Moritz M. Diehl, “Model Predictive Control: Theory, Computation, and Design,” Nob Hill Publishing, 2017.

[48] Bartolomeo Stellato, Goran Banjac, Paul Goulart, Alberto Bemporad, Stephen Boyd, “OSQP: an operator splitting solver for quadratic programs,” *Mathematical Programming Computation*, vol. 12, no. 4, pp. 637-672, 2020. DOI: [10.1007/s12532-020-00179-2](https://doi.org/10.1007/s12532-020-00179-2)

# Ek A. Proje Tanımı (birebir)

Project AREA: Autonomous Driving & Optimal Control

PROJECT / CASE STUDY TITLE: Autonomous Parking with Nonholonomic Motion Planning

CASE STUDY: Bir otonom araç, park etmiş araçlar ve dar manevra alanları arasında kendisine ayrılan park boşluğuna güvenli biçimde yerleşmelidir. Araç yanal hareket edemediğinden ve minimum dönüş yarıçapı bulunduğundan, düz bir geometrik yol her zaman uygulanabilir değildir. Öğrenciler Configuration Space, Nonholonomic Constraints, kinematik/dinamik model, çarpışma kontrolü, motion planning ve trajectory tracking problemlerini birlikte değerlendirmelidir. İleri-geri hareketler, sınırda dönüşler ve çevresel belirsizlikler planlamayı etkiler. Bir yolun geometrik olarak mümkün olması ile araç denetimi tarafından izlenebilir olması arasındaki farkı açıkça göstermeleri beklenir. Alternatif planlama ve kontrol yaklaşımlarının dar alanlarda yarattığı ödünleşimler araştırılmalıdır.

EXPECTED WORKING SIMILATION: Sanal park alanında aracın başlangıç konumundan hareket ederek çevredeki engellere çarpmadan hedef park pozuna ulaşması gösterilmelidir. Park alanı geometrisi, hedef yerleşimi ve dinamik koşullar değiştiğinde üretilen manevralar farklılaşmalıdır. İleri ve geri manevralar, hareket sınırlamaları ve yol izleme davranışı simülasyon üzerinde açıkça görülebilmelidir. Bazı düzenlerde çözüme ulaşmanın güçleşmesi veya planın geçersiz hâle gelmesi bilimsel olarak tartışılabilecek şekilde izlenebilir olmalıdır. Çalışma, planlanan hareketin aracın fiziksel modeliyle gerçekten yürütüldüğünü ortaya koymalıdır.

THEORECTIAL REPORT: Configuration Space, Nonholonomic Constraints, Kinematic Bicycle Model, Motion Primitives, State Lattice, Hybrid A*, Sampling-Based Motion Planning, Trajectory Optimization ve Feedback Control konularını araştırın. Planlayıcı ile izleme denetleyicisi arasındaki etkileşimi, hesaplama maliyeti ve geometrik uygulanabilirlik açısından sorgulayın. Başarı, konum/yönelim hatası, manevra karmaşıklığı ve güvenlik payı için anlamlı karşılaştırma tasarlayın. Farklı ortam geometrilerinin yöntemlerin güçlü ve zayıf yanlarını nasıl açığa çıkardığını analiz edin.


# Ek B. Yeniden Üretim

Tüm sonuçlar Windows üzerinde saf Python ile yeniden üretilebilir:

```
py -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
pytest
python -m autopark.experiments run --all
python -m autopark.experiments figures
python -m autopark.report build
```

Deney koşuları sabit tohumlarla tanımlıdır (`src/autopark/experiments/definitions.py`). Her deney klasöründeki `meta.json`, koşunun yapıldığı kod sürümünü (git commit), tarihi ve platformu kaydeder. Süre ölçümleri tek bir makinede ve paralel işçilerle alınmıştır. Bu nedenle mutlak süreler donanıma bağlıdır; karşılaştırmalar göreli olarak yorumlanmalıdır.
