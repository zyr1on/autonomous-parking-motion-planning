# 1. Giriş ve Problem Tanımı

Otonom park, otonom sürüşün en kısıtlı alt problemlerinden biridir. Araç, park etmiş araçlar, kaldırım ve koridor duvarları arasında genellikle birkaç on santimetrelik bir pay ile hedef pozuna yerleşmelidir. Araba benzeri bir araç yanal yönde hareket edemez ve direksiyon açısı sınırlı olduğundan minimum bir dönüş yarıçapına sahiptir. Bu nedenle başlangıç ile hedef arasındaki düz bir geometrik yol, çarpışmasız olsa bile, araç tarafından genel olarak uygulanamaz. Dar alanlarda hedefe ulaşmak için ileri ve geri hareketlerin ardışık birleşimi (manevra) gerekir [@reeds1990optimal; @laumond1994motion].

Bu çalışmada problem iki katmanlı bir zincir olarak ele alınmıştır: (i) kinematik model üzerinde çarpışmasız ve kinematik olarak uygulanabilir bir yol üreten **planlayıcı**, (ii) bu yolu ayrı ve daha gerçekçi bir **fiziksel (dinamik) araç modeli** üzerinde yürüten **geri beslemeli izleme denetleyicisi**. Bu ayrım bilinçli olarak yapılmıştır. Planlayıcının kullandığı model ile yolu yürüten model aynı olursa, “geometrik olarak mümkün olan yol”, “araç denetimi tarafından izlenebilir yol” ile kendiliğinden özdeş görünür. İki modelin ayrılması, aradaki farkın ölçülebilmesini sağlar.

**Görev.** Başlangıç pozu $q_s=(x_s,y_s,\theta_s)$ ve hedef park pozu $q_g$ verildiğinde, aracın gövdesi hiçbir engelle kesişmeden, direksiyon ve hız sınırları içinde kalarak $q_g$'ye konum hatası $\le$ <<tol_pos>> m ve yönelim hatası $\le$ <<tol_yaw>>° ile ulaşması istenir. Başarı ölçütleri 12. bölümde tanımlanmıştır.

**Katkılar.** (1) Dört planlayıcı (Hybrid A\*, State Lattice, RRT\* ve Hybrid A\* sıcak başlangıçlı yörünge optimizasyonu) ile dört denetleyicinin (Pure Pursuit, Stanley, LQR, MPC) aynı çarpışma ve araç altyapısında gerçeklenmesi; (2) kinematik planlama modelinden ayrı, aktüatör dinamiği ve lastik kayması içeren bir yürütme tesisi; (3) aynı planın iki yürütme modelinde koşturulmasıyla “geometrik olarak geçerli ≠ izlenebilir” farkının nicel gösterimi; (4) park geometrisi, belirsizlik, güvenlik payı ve arama yönü üzerinde sistematik deneyler. Tüm tablo ve şekiller kayıtlı deney verisinden otomatik üretilmiştir.

Literatürdeki planlama ve kontrol yöntemlerinin genel derlemeleri için [@paden2016survey; @gonzalez2016review; @katrakazas2015realtime], otomatik vale park bağlamı için [@banzhaf2017future] incelenebilir.

# 2. Configuration Space

Rijit bir aracın düzlemdeki konfigürasyonu, arka aks orta noktasının konumu ve gövde yönelimi ile tanımlanır: $q=(x,y,\theta)\in\mathcal{C}=\mathbb{R}^2\times S^1$. Configuration Space (C-space) yaklaşımı [@lozano1983spatial; @latombe1991robot], gövde geometrisi ile engellerin etkileşimini tek bir uzaya taşır. $\mathcal{A}(q)\subset\mathbb{R}^2$ aracın $q$ konfigürasyonunda kapladığı bölge, $\mathcal{O}$ engellerin birleşimi olmak üzere:

$$\mathcal{C}_{obs}=\{\,q\in\mathcal{C}\;:\;\mathcal{A}(q)\cap\mathcal{O}\neq\emptyset\,\},\qquad \mathcal{C}_{free}=\mathcal{C}\setminus\mathcal{C}_{obs}.$$

Güvenlik payı $d$ ile çalışıldığında $\mathcal{A}(q)$ yerine her yönde $d$ kadar büyütülmüş dikdörtgen $\mathcal{A}_d(q)$ kullanılır. Bu büyütme köşelerde Minkowski toplamından ($\mathcal{A}\oplus B_d$) daha muhafazakârdır; yani $\mathcal{A}_d(q)\cap\mathcal{O}=\emptyset \Rightarrow \operatorname{dist}(\mathcal{A}(q),\mathcal{O})\ge d$ sağlanır, ancak tersi sağlanmaz. $\mathcal{C}_{obs}$, $\theta$'ya bağlı olduğundan her $\theta$ için farklı bir düzlemsel dilime sahiptir (Şekil <<fig:cspace>>). Dar bir paralel park boşluğunda, hedef yönelimine yakın dilimlerde serbest bölge dar bir şerit hâline gelir; farklı yönelimlerde ise tamamen kapanır. Planlama probleminin zorluğu, bu dilimler arasında geçişin yalnızca araç kinematiğine uygun eğrilerle yapılabilmesinden kaynaklanır.

<<figure:F01_cspace_slices.png|C-space dilimleri (S02, dar paralel park): sabit $\theta$ için çarpışmalı arka aks konumları koyu renkte. Yeşil nokta hedef konumudur.>>

**Çarpışma denetimi.** Gerçeklemede araç gövdesi yönlendirilmiş bir dikdörtgendir. Engeller dışbükey çokgenlerdir. Planlayıcı iç döngülerinde Ayırıcı Eksen Teoremi (SAT) ile kesin ve vektörize bir dikdörtgen–çokgen testi kullanılır. Ölçüm amacıyla (açıklık, güvenlik payı) kesin mesafe shapely ile hesaplanır. Bu iki katmanın birbiriyle tutarlılığı rastgele 3000 pozda birim testle doğrulanmıştır (`tests/test_core.py`).

# 3. Nonholonomic Kısıtlar ve Türetilmesi

Kaymadan yuvarlanan bir tekerleğin hızı, tekerlek düzlemi doğrultusundadır. Arka aks orta noktası için bu koşul, hız vektörünün aracın yan ekseni üzerindeki bileşeninin sıfır olmasıdır:

$$\dot x\sin\theta-\dot y\cos\theta=0 \quad\Longleftrightarrow\quad A(q)\,\dot q=0,\qquad A(q)=\begin{bmatrix}\sin\theta & -\cos\theta & 0\end{bmatrix}.$$

Ön aks (konumu $x+L\cos\theta,\;y+L\sin\theta$) için aynı koşul, tekerlek açısı $\theta+\delta$ ile yazılır:

$$\frac{d}{dt}(x+L\cos\theta)\sin(\theta+\delta)-\frac{d}{dt}(y+L\sin\theta)\cos(\theta+\delta)=0 .$$

Arka aks kısıtı kullanıldığında $\dot x=v\cos\theta$, $\dot y=v\sin\theta$ olur ve ifade $v\sin\delta-L\dot\theta\cos\delta=0$ biçimine indirgenir. Buradan $\dot\theta=\frac{v}{L}\tan\delta$ elde edilir (Bölüm 4). Kısıt, hızlar üzerinde tanımlıdır ve konum düzeyinde bir eşitliğe integre edilemez; yani **nonholonomic** bir kısıttır. Bunu görmenin bir yolu, sistemi kontrol-afin biçimde yazmaktır:

$$\dot q = g_1(q)\,v+g_2(q)\,\omega,\qquad g_1=\begin{bmatrix}\cos\theta\\ \sin\theta\\ 0\end{bmatrix},\;g_2=\begin{bmatrix}0\\0\\1\end{bmatrix},\qquad [g_1,g_2]=\frac{\partial g_2}{\partial q}g_1-\frac{\partial g_1}{\partial q}g_2=\begin{bmatrix}\sin\theta\\-\cos\theta\\0\end{bmatrix}.$$

$\{g_1,g_2,[g_1,g_2]\}$ her $q$'da rank 3'tür. Chow teoremine göre sistem, yalnızca iki girişe rağmen $\mathcal{C}$'nin her noktasına ulaşabilir; Lie parantezi, “yana kayma” doğrultusunun ileri-geri ve dönme hareketlerinin ardışık birleşimiyle üretilebildiğini söyler [@laumond1998robot; @murray1993nonholonomic]. Paralel parktaki ileri-geri manevraların kuramsal açıklaması budur.

**Sınırlı eğrilik.** Gerçek araçta $|\delta|\le\delta_{max}$ olduğundan eğrilik $|\kappa|\le\kappa_{max}=\tan\delta_{max}/L$ ile sınırlıdır. Yalnızca ileri giden araç için (Dubins arabası) en kısa yollar CSC veya CCC tipindedir [@dubins1957curves]. Bu araç yerel olarak kontrol edilebilir değildir: yanındaki bir konuma gitmek için büyük bir döngü yapması gerekir. Geri vitesin de kullanılabildiği Reeds–Shepp arabasında ise en kısa yol, en fazla beş parçadan ve en fazla iki yön değişiminden oluşan sonlu bir kelime ailesinden seçilir [@reeds1990optimal; @soueres1996shortest]. Bu araç küçük zamanlı yerel kontrol edilebilirdir (STLC). Sonuç olarak, serbest uzayda holonomik bir robot için bir yol varsa, aynı topolojide araba benzeri araç için de bir manevra vardır; ancak dar alanda bu manevranın yön değişimi sayısı artar [@laumond1994motion].

Bu çalışmada Reeds–Shepp yolları beş temel aileden (CSC, CCC, CCCC, CCSC, CCSCC) zaman ters çevirme, yansıtma ve geriye doğru simetrileri uygulanarak üretilmiş, her aday ileri integrasyonla doğrulanmıştır. Gerçekleme, PythonRobotics deposundaki bağımsız gerçeklemeyle [@sakai2018pythonrobotics] 1000 rastgele sorguda karşılaştırılmış ve en büyük uzunluk farkı <<rs_maxdiff>> m bulunmuştur. Ayrıca simetri ($d(a,b)=d(b,a)$), üçgen eşitsizliği ve Dubins'ten uzun olmama özellikleri birim testlerle doğrulanmıştır.

**Eğrilik süreksizliği.** Reeds–Shepp ve Dubins yollarında eğrilik, parçalar arasında $-\kappa_{max}$, $0$ ve $+\kappa_{max}$ değerleri arasında anlık olarak sıçrar. Bu, direksiyon açısının anlık değişmesini gerektirir ve sonlu hızlı bir direksiyon aktüatörüyle izlenemez. Bu durum, “geometrik olarak geçerli ≠ izlenebilir” ayrımının kaynaklarından biridir [@fraichard2004continuous; @lamiraux2001smooth].

**Neden planlayıcı + denetleyici?** Brockett'in zorunlu koşulu, bu tür nonholonomic sistemlerin bir dengeye sürekli ve zamandan bağımsız bir durum geri beslemesiyle asimptotik olarak kararlı kılınamayacağını gösterir [@brockett1983asymptotic]. Park problemi bu yüzden pratikte açık çevrimde bir manevra planlayıp ardından ona referans izleme geri beslemesi uygulayarak çözülür [@samson1995control; @paden2016survey].

# 4. Kinematik ve Dinamik Bisiklet Modeli

## 4.1 Kinematik bisiklet modeli (planlama modeli)

İki ön ve iki arka tekerlek, aks ortalarında birer sanal tekerlekle temsil edilir. Arka aks referanslı model:

$$\dot x=v\cos\theta,\qquad \dot y=v\sin\theta,\qquad \dot\theta=\frac{v}{L}\tan\delta,\qquad |\delta|\le\delta_{max},\qquad \rho_{min}=\frac{L}{\tan\delta_{max}} .$$

Sabit $(v,\delta)$ altında model dairesel yaylar üzerinde tam olarak integre edilebilir; gerçeklemede bu kapalı biçim kullanılmıştır. Çalışmada kullanılan araç profilleri Tablo <<tab:vehicles>>'de verilmiştir. Değerler binek araçları temsil eden **modelleme varsayımlarıdır**, belirli bir üreticinin verisi değildir.

<<table:vehicles>>

Kinematik model, lastiklerin kaymadığını varsayar. Bu varsayım düşük hızda ve küçük yanal ivmede geçerlidir [@kong2015kinematic; @polack2017kinematic; @rajamani2012vehicle].

## 4.2 Yürütme tesisi (fiziksel/dinamik model)

Planın “gerçekten” yürütüldüğü model, planlayıcının hiç görmediği ayrı bir modüldür (`vehicle/plant.py`). Bu ayrım bir birim testle korunur: hiçbir planlayıcı modülü tesisi içe aktarmaz. Tesisin durumu ağırlık merkezi (CoG) referanslıdır: $s=[X,Y,\psi,v_x,v_y,r,\delta,a]$.

**Gövde (tek izli model).** Gövde eksenlerinde Newton–Euler denklemleri:

$$m(\dot v_x-v_y r)=m\,a-F_{yf}\sin\delta,\qquad m(\dot v_y+v_x r)=F_{yr}+F_{yf}\cos\delta,\qquad I_z\dot r=l_fF_{yf}\cos\delta-l_rF_{yr}.$$

Kayma açıları, tekerlek düzlemindeki hız bileşenlerinden $\alpha=\operatorname{atan2}(v_{lat},|v_{long}|)$ biçiminde hesaplanır. Mutlak değer kullanımı, aynı tanımın geri viteste de lastik kuvvetinin yanal hızın tersine etki etmesini sağlar. Lastik kuvveti, doğrusal rijitlikle başlayıp sürtünme sınırında doyuma giden düzgün bir modeldir [@pacejka2012tire; @rajamani2012vehicle]:

$$F_y=-\mu F_z\tanh\!\left(\frac{C_\alpha\,\alpha}{\mu F_z}\right),\qquad F_{zf}=mg\frac{l_r}{L},\;F_{zr}=mg\frac{l_f}{L}.$$

Bu dinamik model $v_x\to 0$ iken tekildir ve ileri-geri geçiş noktalarında araç durur. Bu yüzden $|v_x|<v_{lo}$ bölgesinde kaymasız kinematik kısıt, $|v_x|>v_{hi}$ bölgesinde dinamik model kullanılır; arada durum türevleri doğrusal olarak harmanlanır. Hıza bağlı harmanlama fikri otonom yarış aracı modellerinde kullanılmıştır [@kabzan2020amz]. Burada $v_{lo}$=<<v_lo>> m/s ve $v_{hi}$=<<v_hi>> m/s olarak seçilmiştir.

**Aktüatörler.** Direksiyon komutu $\delta_c$ önce saf zaman gecikmesi $\tau_d$'den, sonra birinci dereceden gecikmeden ($\tau_\delta$) geçer. Açı hızı ve açı ayrıca sınırlandırılır:

$$\dot\delta=\operatorname{sat}_{\pm\dot\delta_{max}}\!\left(\frac{\delta_c(t-\tau_d)-\delta}{\tau_\delta}\right),\qquad |\delta|\le\delta_{max}.$$

Boylamasına hareket, hız komutunu izleyen düşük seviyeli bir hız döngüsü ($a^{*}=\operatorname{sat}(k_v(v_c-v_x))$) ve birinci dereceden ivme gecikmesi ($\tau_a$) ile modellenir. Doyum sınırı yöne bağlıdır: mevcut hareketi yavaşlatan ivme ($a^{*}v_x<0$) en çok $a_{fren}$, hızlandıran ivme en çok $a_{max}$ olabilir. Böylece ileri ve geri viteste fren davranışı aynıdır. İsteğe bağlı olarak ölçüm gürültüsü, tesisin gerçek dingil mesafesinde planlayıcıdan farklı bir değer (model hatası) ve “durarak direksiyon çevirememe” seçeneği eklenebilir. Varsayılan değerler Tablo <<tab:plant>>'de verilmiştir. Çözüm RK4 ile <<plant_dt>> s adımıyla yapılır; denetleyici <<ctrl_hz>> Hz'de çalışır.

**Eğimli zemin.** Zemin, dünya çerçevesinde $\psi_s$ yönünde $\beta$ açısıyla yükselen bir düzlem olarak alınabilir. Yerçekiminin boylamasına bileşeni araç ivmesine eklenir; yanal bileşen ihmal edilir:

$$\dot v_x = a + a_g,\qquad a_g=-g\sin\beta\,\cos(\psi-\psi_s).$$

Hız döngüsü bir eğim algılayıcısı varmış gibi $a_g$'yi ileri beslemeyle karşılayabilir ($a^{*}\leftarrow a^{*}-a_g$). Bu kapatılırsa yalnız oransal döngü kalır ve sürekli hâlde $v_x=v_c+a_g/k_v$ olur: yokuş yukarı yavaş, yokuş aşağı hızlı. Park sürünme hızlarında ($v_c\approx0.2$–$0.3$ m/s) bu hata komutun kendisi kadar büyüyebilir. Ayrıca sürüş komutu konfor sınırı $a_{max}$ ile doyduğundan, $g\sin\beta>a_{max}$ olan eğimlerde ileri besleme olmadan araç yokuş yukarı hiç ilerleyemez. Durma komutunda frenler, eğim algılayıcısı gerektirmeyen bir sürtünme elemanı olarak yerçekimini de $a_{fren}$ sınırına kadar karşılar ve aracı durağan tutar.

<<table:plant>>

**Modelin varsayımları ve sınırları.** Tesis düzlemsel zeminde (düz veya sabit eğimli) çalışır; yük aktarımı (normal kuvvetler statik dağılımdan değişmez), birleşik kayma (boylamasına kuvvetin yanal kapasiteyi azaltması), yuvarlanma direnci, aerodinamik direnç ve süspansiyon modellenmemiştir. Ön ve arka aks aynı $\mu$ değerini paylaşır. Kinematik bölgede kaymasız kısıt, $v_y$ ve $r$ durumlarının kinematik değerlere 0.02 s zaman sabitiyle çekilmesiyle uygulanır. Kütle, atalet, kayma rijitliği ve aktüatör değerleri binek araçları temsil etmesi için seçilmiş model varsayımlarıdır; belirli bir aracın ölçülmüş verisi değildir ve böyle bir veriyle karşılaştırılmamıştır (doğrulanmadı). Park hızlarında ($v\le 1.5$ m/s) bu basitleştirmelerin etkisi küçüktür; izlenebilirlik farkını ağırlıkla aktüatör dinamiği belirler (§13.2).

Gecikmeler sıfıra, sürtünme büyük değerlere götürüldüğünde tesisin kinematik modele yakınsadığı (300 adımda < 5 cm) ve düşük sürtünmede yaw hızının azaldığı (yetersiz dönüş) birim testlerle doğrulanmıştır.

## 4.3 Algılama (2B lidar)

Beklenmedik engeller önceden bilinmez; araç onları simüle edilmiş bir 2B lidar ile algılar. Lidar, aracın geometrik merkezinden $n$=<<lidar_n>> ışın gönderir. Her ışın $o+t\,d_i$ ($\lVert d_i\rVert=1$) için engel ve harita kenarlarıyla ($p+u\,e$, $u\in[0,1]$) kesişim, $2\times2$'lik doğrusal sistemin çözümüyle bulunur:

$$t_i=\min_{\text{kenarlar}}\left\{t>0\;:\;o+t\,d_i=p+u\,e,\;0\le u\le 1\right\},\qquad r_i=t_i+\varepsilon_i,\quad \varepsilon_i\sim\mathcal N(0,\sigma_r^2),\quad r_i\le r_{max}.$$

Bilinen haritadaki engellere ve sınıra $\tau$'dan daha uzak olan dönüş noktaları “açıklanamayan” noktalardır. Bu noktalar mesafeye göre kümelenir ve her küme (en az <<lidar_minpts>> nokta), dışbükey zarfının <<lidar_inflate>> m büyütülmüşü olarak haritaya eklenir. Lidar nesnenin yalnızca görünen yüzeyini gördüğünden, çıkarılan şekil yaklaşıktır. Bu basit model konum belirleme (lokalizasyon) ve nesne takibi içermez. Amacı, planın geçerliliğinin algılamaya bağlı olduğunu ölçülebilir kılmaktır (Bölüm 13.6).

**Algılayıcı bozulması.** Bozulmuş algılama üç biçimde modellenir. Denetleyicinin gördüğü poz, gerçek poza eklenen Gauss gürültüsüdür ($\sigma_p$, $\sigma_\theta$). Ölçüm $\tau_m$ kadar gecikir: denetleyici $\hat q_k=q_{k-n}$, $n=\tau_m/\Delta t$ görür. Her ölçüm $p_m$ olasılıkla kaybolur ve yerine bir önceki ölçüm kullanılır. Lidarda her ışın $p_l$ olasılıkla dönüş vermez. Böylece daha az nokta görülür ve küme eşiğine daha geç ulaşılır.

**Hareketli engel (yaya).** Yaya, düz bir çizgide sabit hızla yürüyen kare bir engeldir. Aracın gövdesi önündeyse yaya bekler. Yayanın konumu araç tarafından doğrudan bilinir; algılanması ve izlenmesi kapsam dışıdır. Yol verme kuralı Bölüm 10'da verilmiştir.

# 5. Motion Primitives ve State Lattice

Motion primitive, aracın kinematiğine uygun kısa ve sabit bir hareket parçasıdır. **State lattice** ise durum uzayını düzenli bir kafes olarak örnekler ve kafes durumlarını yalnızca birbirine tam oturan ilkellerle bağlar. Böylece süreklilik ve kinematik uygunluk aramanın kendisinde garanti edilir [@pivtoraiko2009differentially; @pivtoraiko2005generating; @lavalle2006planning].

Gerçeklemede kafes durumları $(i,j,h)$ biçimindedir: $(x,y)=(i\,r,\,j\,r)$ ($r$=<<lat_res>> m) ve 16 yönelim. Yönelimler, düz ilkellerin kafes noktalarında sona erebilmesi için ızgara doğrultularıyla hizalıdır ($0,\ \arctan\tfrac12,\ 45°,\ \arctan 2,\ 90°,\dots$). Dönüş ilkelleri, eğriliği kübik polinom olan spirallerdir. Eğrilik, dört eşit aralıklı düğümden geçen bir kübik olarak parametrelenir ve uçlarda sıfırdır [@kelly2003reactive]:

$$\kappa(s)\;:\;\kappa(0)=0,\;\kappa(\tfrac{s_f}{3})=k_1,\;\kappa(\tfrac{2s_f}{3})=k_2,\;\kappa(s_f)=0,\qquad \theta(s)=\theta_0+\int_0^s\kappa,\quad x(s_f)=\int_0^{s_f}\cos\theta,\;y(s_f)=\int_0^{s_f}\sin\theta .$$

Bilinmeyenler $(k_1,k_2,s_f)$, uç durumun hedef kafes durumuna eşit olması koşuluyla (üç denklem, üç bilinmeyen) en küçük kareler yöntemiyle çözülür. $|\kappa(s)|\le 0.98\,\kappa_{max}$ koşulunu sağlayan en kısa çözümler seçilir. İlk dört yönelim için çözülen ilkeller 90°'lik tam dönmelerle çoğaltılır. Geri ilkeller, ileri ilkellerin zamanda tersine çevrilmesidir. Sedan profili için küme <<lat_nprims>> ilkel içerir. Uçlarda eğriliğin sıfır olması ardışık ilkellerin eğrilik sürekliliğini sağlar, ancak bir bedeli vardır: sınırlı mesafede bir yön adımını tamamlayan spiralin ortalama eğriliği $\kappa_{max}$'ın oldukça altında kalır. Bu durum kafesi, aracın gerçek dönüş kabiliyetinden daha “hantal” yapar (Bölüm 13). Kafes ile kesin başlangıç ve hedef pozları arasındaki bağlantı, kısa ve çarpışma denetimli Reeds–Shepp parçalarıyla kurulur; bu parçaların uzunluğu ayrıklaştırma bedeli olarak raporlanır.

# 6. Hybrid A\*

Hybrid A\* [@dolgov2008practical; @dolgov2010path], A\* aramasını [@hart1968formal] sürekli araç durumlarıyla birleştirir. Düğümler sürekli pozları saklar, kapalı küme ise ayrık $(x,y,\theta)$ hücreleri üzerinden tutulur. Her genişlemede ileri ve geri vitesle, $n_\delta$=<<ha_nsteer>> farklı sabit direksiyon açısıyla, <<ha_step>> m (ve dar alanlar için <<ha_short>> m) uzunluğunda yaylar uygulanır. Maliyet:

$$g(\text{yay})=\ell\,(1+(c_r-1)[\text{geri}])+c_\delta\frac{|\delta|}{\delta_{max}}\ell+c_s[\text{vites değişimi}]+c_{\Delta}\frac{|\Delta\kappa|}{\kappa_{max}}.$$

Sezgisel, engelsiz Reeds–Shepp uzunluğu ile engelli holonomik Dijkstra mesafesinin en büyüğüdür, $h=\max(h_{RS},h_{hol})$ [@dolgov2010path]. Holonomik ızgarada, arka aksın etrafında gövde içinde kalan en büyük daireden daha yakın hücreler kapatılır; böylece sezgisel alt sınır özelliğini korur. Her genişlemede analitik genişleme denenir: düğümden hedefe uzanan en kısa birkaç Reeds–Shepp yolu çarpışmasızsa arama biter. Sezgisel ağırlıklandırılmamıştır ($w$=<<ha_w>>, standart A\*). Sürekli pozlar ayrık hücrelerde birleştirildiği için bulunan yol yine de tam optimal olmak zorunda değildir. Orijinal yöntemde aramadan sonra uygulanan yol yumuşatma adımının yerini bu projede yörünge optimizasyonu (Bölüm 8) alır.

**Arama yönü.** Kinematik model zaman tersinirdir: $(q(t),v(t),\delta(t))$, $t\in[0,T]$ uygun bir hareketse, $\tilde q(t)=q(T-t)$ ile $\tilde v(t)=-v(T-t)$ ve $\tilde\delta(t)=\delta(T-t)$ de uygundur. Çünkü $\dot{\tilde q}=-\dot q=g_1(q)(-v)+g_2(q)(-\omega)$ ve $\tilde\omega=\tilde v\tan\tilde\delta/L$ ilişkisi korunur. Dolayısıyla hedeften başlangıca doğru (“park yerinden çıkış”) aranıp bulunan yol ters çevrilerek park manevrası elde edilebilir. Dar bir park boşluğunda, boşluktan çıkmanın kısıtlı kısmı aramanın başına alınmış olur. Analitik genişleme ise açık alanda, başlangıç tarafında devreye girer. Gerçeklemede “otomatik” mod önce ters, sonra ileri yönde arar. Deney D6 bu seçimin etkisini ölçer.

# 7. Örnekleme Tabanlı Planlama

Örnekleme tabanlı yöntemler, $\mathcal{C}_{free}$'yi açıkça kurmak yerine rastgele örnekler ve bir çarpışma denetleyicisiyle yoklar. PRM [@kavraki1996probabilistic] çok sorgulu bir yol haritası kurar. RRT [@lavalle1998rrt; @lavalle2001randomized] ise başlangıçtan büyüyen bir ağaçla tek bir sorguyu yanıtlar. RRT\* [@karaman2011sampling], yeni düğümün ebeveynini bir komşuluk içinde en ucuz yoldan seçer ve komşuları yeniden bağlar (rewire). Bu yöntem asimptotik olarak optimaldir. Komşuluk yarıçapı

$$r_n=\min\!\left\{\gamma\left(\frac{\log n}{n}\right)^{1/d},\ \eta\right\},\qquad d=3$$

biçiminde küçülür. Araç için ağaç kenarları Reeds–Shepp yollarıdır: her kenar kinematik olarak uygulanabilirdir ve metrik, Reeds–Shepp uzunluğu artı ileri-geri geçiş cezasıdır. Bir ilk çözüm bulunduktan sonra ağaç belirli sayıda yineleme boyunca iyileştirilir (anytime kullanım [@karaman2011anytime; @kuwata2009realtime]). Örnekleme tabanlı planlayıcıların bilinen zayıflığı **dar geçit** problemidir. Dar bir park boşluğunun içindeki geçerli poz kümesinin hacmi çok küçük olduğundan, düzgün örneklemeyle bu bölgeye düşme olasılığı da küçüktür.

# 8. Trajectory Optimization

Yörünge optimizasyonu, planlamayı bir optimal kontrol problemi (OCP) olarak yazar [@betts1998survey; @li2016time]. Bu çalışmada Hybrid A\* yolu sıcak başlangıç olarak kullanılmış, vites dizisi sabit tutulmuştur. Serbest son zamanlı problem şöyledir [@zhang2018autonomous]:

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

$n(\phi)=(\cos\phi,\sin\phi)$ birim olduğundan bu kısıtlar $\operatorname{dist}(\mathcal{A}(z_k),O)\ge d_{safe}$ ile eşdeğerdir. Formülasyon, mesafenin dual gösterimine dayanan OBCA yaklaşımıyla [@zhang2021optimization] aynı geometrik ilkeyi birincil (primal) değişkenlerle ifade eder. Başlangıç değerleri SAT ile en iyi ayırıcı eksenden alınır. Kısıtlar yalnızca düğümlerde uygulandığından, çözüm yoğun örneklenerek denetlenir. Düğümler arasında açıklık $d_{safe}/2$'nin altına inerse düğüm aralığı yarıya indirilip problem yeniden çözülür. NLP, CasADi [@andersson2019casadi] ile modellenir ve IPOPT [@wachter2006implementation] ile çözülür. Yöntemin bilinen zayıflıkları yerel minimumlar ve iyi bir başlangıç tahminine bağımlılıktır: sıcak başlangıç bulunamazsa ($\texttt{OPT\_NO\_WARMSTART}$) optimizasyon hiç denenmez.

# 9. Geri Besleme Denetimi

Tüm denetleyiciler aynı arayüzü kullanır. Plan sabit vitesli parçalara bölünür. Her parça için arka aksın referans yola izdüşümü, yanal hata $e_y$ ve yönelim hatası $e_\psi=\theta-\theta_{ref}$ hesaplanır. Hız, parça boyunca $v=\min\{v_{max},\sqrt{2a s}+v_{creep},\sqrt{2b\,s_{rem}},k_s s_{rem}\}$ profiliyle verilir. Son terim, gecikmeli boylamasına yanıtta geçiş noktasındaki taşmayı sınırlar. Her geçiş noktasında araç durur; durarak direksiyon çevirmeye izin varsa tekerlekler bir sonraki parçanın başlangıç açısına getirilir.

**Pure Pursuit** [@coulter1992implementation]. Yol üzerinde $L_d$ ileride bir hedef noktası seçilir. Arka akstan geçen ve hareket yönüne teğet olan çember yayının eğriliği:

$$\kappa=\frac{2\sin\alpha}{L_d},\qquad \delta=\sigma\arctan(L\kappa),\qquad L_d=\operatorname{sat}(k_v|v|+l_0).$$

Burada $\alpha$, hedef noktanın **hareket çerçevesindeki** açısıdır ve geri viteste çerçeve 180° döner. Geri giden ve önden dümenli araçta aynı direksiyon açısı ters yönde dönüş ürettiği için $\sigma=-1$ alınır.

**Stanley** [@thrun2006stanley; @hoffmann2007autonomous]. İleri viteste ön aksın, ön aks referans yoluna göre çapraz hatası $e_f$ ve bu yolun teğetine göre yönelim hatası $\psi$ kullanılır:

$$\delta=\psi+\arctan\frac{k\,e_f}{k_s+|v|}.$$

Geri viteste öncü aks dümenlenmeyen arka akstır ve klasik yasa durağan dönüşte direksiyon üretmez. Bu nedenle hareket çerçevesinde yazılmış yasaya bir eğrilik ileri beslemesi eklenmiştir: $\delta=\arctan(L\kappa_{ref})-\big(\psi+\arctan\frac{k_r e_y}{k_s+|v|}\big)$. Bu, bu çalışmaya özgü bir uyarlamadır.

**LQR** [@rajamani2012vehicle; @snider2009automatic]. Arka aks hata dinamiği, $\delta_{ff}=\arctan(L\kappa_{ref})$ etrafında doğrusallaştırılıp $\Delta t$ ile ayrıklaştırılır:

$$\begin{bmatrix}e_y\\e_\psi\end{bmatrix}_{k+1}=\begin{bmatrix}1&v\Delta t\\0&1\end{bmatrix}\begin{bmatrix}e_y\\e_\psi\end{bmatrix}_k+\begin{bmatrix}\frac{v^2\Delta t^2}{2L\cos^2\delta_{ff}}\\ \frac{v\Delta t}{L\cos^2\delta_{ff}}\end{bmatrix}(\delta-\delta_{ff}),\qquad \delta=\delta_{ff}-K_k e_k .$$

$K_k$, her adımda güncel hız için ayrık Riccati denklemi $P=A^\top PA-A^\top PB(R+B^\top PB)^{-1}B^\top PA+Q$ çözülerek bulunur. Model $v<0$ için de geçerlidir; bu sayede tek bir tasarım iki vitesi de kapsar.

**MPC** [@falcone2007predictive; @rawlings2017model]. Aynı hata modeli, ufuk boyunca referans eğriliği önizlenerek zamanla değişen biçimde kullanılır:

$$\min_{\delta_{0..N-1}}\sum_{k=1}^{N}e_k^\top Qe_k+\sum_{k=0}^{N-1}r(\delta_k-\delta_{ff,k})^2+r_d(\delta_k-\delta_{k-1})^2\quad\text{s.t.}\;|\delta_k|\le\delta_{max},\;|\delta_k-\delta_{k-1}|\le\dot\delta_{max}\Delta t .$$

Burada $\delta_{-1}$, bir önceki adımda gönderilen **komuttur**. Ölçülen direksiyon açısı, aktüatör gecikmesi nedeniyle komutun gerisinde kalır; onu kullanmak direksiyon hızını fiilen düşürür. Bu hata projenin ilk sürümünde vardı ve düzeltilmiştir (§14). QP, CasADi üzerinden OSQP [@stellato2020osqp] ile çözülür. MPC, direksiyon hızı sınırını açıkça bildiği için bu sınırı ihlal eden bir komut istemez. Bunun sonucu, eğriliği sıçrayan bir yolda MPC'nin sapmayı bilerek kabul etmesidir.

**PID ve boylamasına denetim.** Yanal izlemede ayrı bir PID denetleyicisi kullanılmamıştır. Yanal hata dinamiği hıza ve vitese bağlıdır: sabit kazançlı bir PID her hız ve her vites için yeniden ayar ister. LQR aynı hata modelinden kazancı her adımda güncel hıza göre hesaplar. Yasası $\delta=\delta_{ff}-k_1e_y-k_2e_\psi$ biçimindedir ve $e_\psi$, $e_y$'nin değişim hızıyla orantılı olduğundan hıza göre ayarlanan bir PD denetleyicisi olarak okunabilir. Ayrıca integral terimi, kısa ve sık yön değiştiren park parçalarında birikme (windup) ve taşma riski taşır. Boylamasına yönde tesisin düşük seviyeli hız döngüsü oransal (P) bir denetleyicidir ($a^{*}=k_v(v_c-v_x)$, §4.2). Hız profili, geçiş noktalarına yaklaşırken referansı sıfıra indirdiği için kalıcı hız hatası durma noktasını etkilemez.

**Ayar.** Her denetleyiciye aynı bütçe verilmiştir: iki parametre üzerinde 3×3'lük bir ızgara. Izgara, hiçbir deneyde kullanılmayan dört ayar senaryosunda (S01, S03, S03b ve S04 düzenlerinin farklı boşluk, koridor, açı ve başlangıç pozlu varyantları; `experiments/tuning.py`) Hybrid A\* ve TrajOpt planları ile dinamik tesiste değerlendirilmiştir. Böylece deneylerdeki denetleyici sonuçları ayar verisi üzerinde ölçülmemiş olur. Ölçüt başarı oranıdır; eşitlik durumunda ortalama $|e_y|$ kullanılmıştır. Seçilen değerler Tablo <<tab:tuning>>'de verilmiştir.

<<table:tuning>>

# 10. Planlayıcı–Denetleyici Etkileşimi

Planlayıcı ile denetleyici arasındaki arayüz, yoğun örneklenmiş bir pozlar dizisi, her poz için vites ve eğriliktir. Bu arayüzün taşıdığı bilgi, izlenebilirliği doğrudan belirler:

1. **Eğrilik sürekliliği.** Hybrid A\*, RRT\* ve Reeds–Shepp tabanlı yollarda eğrilik anlık sıçrar. Sınırlı $\dot\delta$ ile bu sıçrama ancak $\Delta\delta/\dot\delta_{max}$ sürede izlenebilir. Bu sürede araç $v\,\Delta\delta/\dot\delta_{max}$ kadar yol alır ve yoldan sapar. TrajOpt yolları bu kısıtı planlama aşamasında içerir.
2. **Geçiş noktaları.** Her ileri-geri geçişte araç durur; tekerleklerin yeniden yönlendirilmesi ve boylamasına taşma, geçiş noktasının çevresinde ek bir güvenlik payı ister.
3. **Güvenlik payı – izleme hatası ilişkisi.** Plan, engellere $d_{safe}$ mesafesini korur. Yürütmede çarpışmama koşulu yaklaşık olarak $\max_t|e_{\perp}(t)|<d_{safe}$'dir; burada $e_\perp$, gövdenin engele dik yöndeki sapmasıdır. Pay büyüdükçe plan bulmak zorlaşır, küçüldükçe izleme hatası tolere edilemez (Deney D9).
4. **Algılama ve yeniden planlama.** İzleyici (monitor), bilinen harita değiştiğinde kalan planı yeniden çarpışma denetiminden geçirir. Harita, lidar ile algılanan engellerle güncellenir. Plan geçersizleşirse araç durdurulur ve aynı planlayıcı mevcut pozdan yeniden çağrılır. Algılamanın gecikmesi, yeniden planlama için kalan mesafeyi azaltır (Deney D7).
5. **Hareketli engele yol verme.** Yaya için yeniden planlamak yerine plan korunur ve yalnızca hız değiştirilir (dur, bekle, devam et). Kalan planın önümüzdeki $\ell$ metresinde gövdenin süpüreceği alan $A_\ell$ ile yayanın şimdiki ve $T_p$ saniye sonraki konumunu kapsayan bölgenin $d_y$ kadar büyütülmüşü $Z$ kesişirse araç durur. Yol $T_c$ boyunca açık kalınca ($A_\ell\cap Z=\emptyset$) aynı plana devam eder. Bu, yolun geometrisini değil zamanlamasını değiştiren bir hız planlamasıdır. Yaya hareketini sürdürdüğü sürece yeniden planlamaya göre daha ucuzdur; yaya yolda durursa araç da bekler (Deney D11).

# 11. Hesaplama Maliyeti ve Geometrik Uygulanabilirlik

Planlayıcıların maliyeti farklı kaynaklardan gelir. Hybrid A\*'ta maliyeti genişletilen düğüm sayısı ile düğüm başına çarpışma denetimi ve Reeds–Shepp sezgiseli belirler. State lattice'te ilkel kümesi bir kez çevrim dışı üretilir ve arama ucuzdur, ancak ayrıklaştırma çözüm uzayını daraltır. RRT\*'ta örnek başına komşuluk sorguları ve kenar denetimleri maliyetlidir; dar geçitlerde başarı olasılığı düşer. TrajOpt'ta NLP'nin boyutu düğüm ve ayırıcı doğru sayısıyla büyür, ve sıcak başlangıç maliyeti de eklenir. Geometrik uygulanabilirlik (çarpışmasız ve $|\kappa|\le\kappa_{max}$) tüm planlayıcılarda sağlanır, fakat bu, dinamik yürütülebilirliği garanti etmez. Bu iki kavram arasındaki boşluk Bölüm 13'te nicel olarak gösterilmiştir.
