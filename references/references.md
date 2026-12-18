# Kaynaklar

Bu dosya `python -m autopark.report.refbuild` ile `sources.yaml`, `crossref_cache.json` ve `notes.yaml` dosyalarından otomatik üretilir; elle düzenlemeyin.

**Doğrulama yöntemi.** DOI'si olan her kayıt Crossref API'sinden sorgulanmış, dönen başlık/yazar/yıl/yayın bilgisi `crossref_cache.json` dosyasına kaydedilmiştir (`python -m autopark.report.refcheck`). DOI'si olmayan kayıtlar (kitap, teknik rapor, arXiv) yayıncı veya kurum sayfasından web aramasıyla doğrulanmıştır. Bir kaydın *içeriğine* ilişkin her iddia, PDF'ler okunduktan sonra yeniden kontrol edilecektir (bkz. `source_map.md`).

Toplam 50 kaynak; doğrulanamayan kaynak: 0.

## Configuration Space

- **[latombe1991robot]** Jean-Claude Latombe, “Robot Motion Planning,” *Springer US*, 1991. DOI: [10.1007/978-1-4615-4022-9](https://doi.org/10.1007/978-1-4615-4022-9)  
  *Neden önemli:* Robot hareket planlaması ders kitabı; C-space, engellerin C-space'e taşınması ve nonholonomic planlama.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R2 (Configuration Space), R3 (Nonholonomic kısıtlar)
- **[lavalle2006planning]** Steven M. LaValle, “Planning Algorithms,” Cambridge University Press, 2006.  
  *Neden önemli:* Planlama algoritmaları ders kitabı: C-space, örnekleme tabanlı planlama, diferansiyel kısıtlar; ücretsiz çevrimiçi sürüm mevcut.  
  *Durum:* doğrulandı (web: yayıncı/kurum sayfası) — Açık erişim/PDF: <https://lavalle.pl/planning/>  
  *Raporda:* R2 (Configuration Space), R3 (Nonholonomic kısıtlar), R5 (Motion primitives ve state lattice), R7 (Örnekleme tabanlı planlama)
- **[lozano1983spatial]** T. Lozano-P{\'e}rez, “Spatial Planning: A Configuration Space Approach,” *IEEE Transactions on Computers*, vol. C-32, no. 2, pp. 108-120, 1983. DOI: [10.1109/TC.1983.1676196](https://doi.org/10.1109/TC.1983.1676196)  
  *Neden önemli:* Configuration Space kavramını robot planlamasına kazandıran temel çalışma.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R2 (Configuration Space)

## Nonholonomic kısıtlar, Reeds–Shepp ve Dubins eğrileri

- **[dubins1957curves]** L. E. Dubins, “On Curves of Minimal Length with a Constraint on Average Curvature, and with Prescribed Initial and Terminal Positions and Tangents,” *American Journal of Mathematics*, vol. 79, no. 3, pp. 497, 1957. DOI: [10.2307/2372560](https://doi.org/10.2307/2372560)  
  *Neden önemli:* Yalnızca ileri giden aracın en kısa yolları; geri vites olmadan paralel parkın neden zorlaştığının karşılaştırma tabanı.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R3 (Nonholonomic kısıtlar), R6 (Hybrid A*)
- **[fraichard2004continuous]** T. Fraichard, A. Scheuer, “From Reeds and Shepp's to Continuous-Curvature Paths,” *IEEE Transactions on Robotics*, vol. 20, no. 6, pp. 1025-1035, 2004. DOI: [10.1109/TRO.2004.833789](https://doi.org/10.1109/TRO.2004.833789)  
  *Neden önemli:* Reeds-Shepp yollarındaki eğrilik süreksizliğinin izlenebilirliği bozduğunu ve sürekli eğrilikli yolları önerir; 'geometrik ≠ izlenebilir' tartışmasının ana kaynağı.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R3 (Nonholonomic kısıtlar), R10 (Planlayıcı–denetleyici etkileşimi), R11 (Hesaplama maliyeti ve geometrik uygulanabilirlik)
- **[lamiraux2001smooth]** F. Lamiraux, J.-P. Laumond, “Smooth motion planning for car-like vehicles,” *IEEE Transactions on Robotics and Automation*, vol. 17, no. 4, pp. 498-501, 2001. DOI: [10.1109/70.954762](https://doi.org/10.1109/70.954762)  
  *Neden önemli:* Araç benzeri robotlar için pürüzsüz (eğriliği sürekli) hareket planlama. (Crossref kaydında ikinci yazar adı 'Lammond' olarak yazım hatalıdır; doğru yazar J.-P. Laumond.)  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R3 (Nonholonomic kısıtlar), R11 (Hesaplama maliyeti ve geometrik uygulanabilirlik)
- **[laumond1994motion]** J.-P. Laumond, P.E. Jacobs, M. Taix, R.M. Murray, “A motion planner for nonholonomic mobile robots,” *IEEE Transactions on Robotics and Automation*, vol. 10, no. 5, pp. 577-593, 1994. DOI: [10.1109/70.326564](https://doi.org/10.1109/70.326564)  
  *Neden önemli:* Nonholonomic mobil robotlar için iki aşamalı (holonomik yol + Reeds-Shepp ile yaklaşık) planlama; kısıtlı kontrol edilebilirlik argümanı.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R3 (Nonholonomic kısıtlar)
- **[laumond1998robot]** (ed.) J. -P. Laumond, “Robot Motion Planning and Control,” *Lecture Notes in Control and Information Sciences*, 1998. DOI: [10.1007/BFb0036069](https://doi.org/10.1007/BFb0036069)  
  *Neden önemli:* Nonholonomic hareket planlama ve kontrol üzerine derleme kitap (LNCIS 229); Chow teoremi, STLC ve araç benzeri robotlar.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R3 (Nonholonomic kısıtlar)
- **[murray1993nonholonomic]** R.M. Murray, S.S. Sastry, “Nonholonomic motion planning: steering using sinusoids,” *IEEE Transactions on Automatic Control*, vol. 38, no. 5, pp. 700-716, 1993. DOI: [10.1109/9.277235](https://doi.org/10.1109/9.277235)  
  *Neden önemli:* Zincirli (chained) formdaki nonholonomic sistemler için sinüzoidlerle yönlendirme; kontrol teorik bakış.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R3 (Nonholonomic kısıtlar)
- **[reeds1990optimal]** James Reeds, Lawrence Shepp, “Optimal paths for a car that goes both forwards and backwards,” *Pacific Journal of Mathematics*, vol. 145, no. 2, pp. 367-393, 1990. DOI: [10.2140/pjm.1990.145.367](https://doi.org/10.2140/pjm.1990.145.367)  
  *Neden önemli:* İleri-geri hareket eden, eğriliği sınırlı aracın en kısa yollarını (CSC, CCC, ... kelimeleri) türetir; planlayıcılardaki analitik genişlemenin temeli.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R3 (Nonholonomic kısıtlar), R6 (Hybrid A*)
- **[soueres1996shortest]** P. Soueres, J.-P. Laumond, “Shortest paths synthesis for a car-like robot,” *IEEE Transactions on Automatic Control*, vol. 41, no. 5, pp. 672-688, 1996. DOI: [10.1109/9.489204](https://doi.org/10.1109/9.489204)  
  *Neden önemli:* Reeds-Shepp en kısa yollarının tam sentezi; hangi kelimenin hangi bölgede optimal olduğunu verir.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R3 (Nonholonomic kısıtlar)

## Kinematik ve dinamik araç (bisiklet) modelleri, lastik modeli

- **[kabzan2020amz]** Juraj Kabzan, Miguel I. Valls, Victor J. F. Reijgwart, Hubertus F. C. Hendrikx, Claas Ehmke, Manish Prajapat, Andreas Bühler, Nikhil Gosala, Mehak Gupta, Ramya Sivanesan, Ankit Dhall, Eugenio Chisari, Napat Karnchanachari, Sonja Brits, Manuel Dangel, Inkyu Sa, Renaud Dubé, Abel Gawel, Mark Pfeiffer, Alexander Liniger, John Lygeros, Roland Siegwart, “AMZ Driverless: The full autonomous racing system,” *Journal of Field Robotics*, vol. 37, no. 7, pp. 1267-1294, 2020. DOI: [10.1002/rob.21977](https://doi.org/10.1002/rob.21977)  
  *Neden önemli:* Düşük hızda kinematik, yüksek hızda dinamik modeli hıza bağlı harmanlayan (blend) yaklaşımın uygulandığı tam otonom yarış sistemi; yürütme tesisimizdeki harmanlamanın dayanağı.  
  *Durum:* doğrulandı (Crossref DOI kaydı) — Açık erişim/PDF: <https://arxiv.org/abs/1905.05150>  
  *Raporda:* R4 (Kinematik ve dinamik bisiklet modeli)
- **[kong2015kinematic]** Jason Kong, Mark Pfeiffer, Georg Schildbach, Francesco Borrelli, “Kinematic and dynamic vehicle models for autonomous driving control design,” *2015 IEEE Intelligent Vehicles Symposium (IV)*, pp. 1094-1099, 2015. DOI: [10.1109/IVS.2015.7225830](https://doi.org/10.1109/IVS.2015.7225830)  
  *Neden önemli:* Kinematik ve dinamik bisiklet modellerini MPC tasarımı için karşılaştırır; düşük hızda kinematik modelin yeterliliği.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R4 (Kinematik ve dinamik bisiklet modeli), R9 (Geri besleme denetimi)
- **[pacejka2012tire]** (ed.) , “Tire and Vehicle Dynamics,” *Elsevier*, 2012. DOI: [10.1016/C2010-0-68548-8](https://doi.org/10.1016/C2010-0-68548-8)  
  *Neden önemli:* Lastik ve araç dinamiği temel kitabı; kayma açısı ve doymalı lastik kuvveti modelleri.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R4 (Kinematik ve dinamik bisiklet modeli)
- **[polack2017kinematic]** Philip Polack, Florent Altche, Brigitte d'Andrea-Novel, Arnaud de La Fortelle, “The kinematic bicycle model: A consistent model for planning feasible trajectories for autonomous vehicles?,” *2017 IEEE Intelligent Vehicles Symposium (IV)*, pp. 812-818, 2017. DOI: [10.1109/IVS.2017.7995816](https://doi.org/10.1109/IVS.2017.7995816)  
  *Neden önemli:* Kinematik bisiklet modelinin hangi yanal ivme sınırlarında tutarlı olduğunu inceler.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R4 (Kinematik ve dinamik bisiklet modeli), R11 (Hesaplama maliyeti ve geometrik uygulanabilirlik)
- **[rajamani2012vehicle]** Rajesh Rajamani, “Vehicle Dynamics and Control,” *Mechanical Engineering Series*, 2012. DOI: [10.1007/978-1-4614-1433-9](https://doi.org/10.1007/978-1-4614-1433-9)  
  *Neden önemli:* Araç dinamiği ve kontrolü ders kitabı; bisiklet modeli, lastik kuvvetleri ve yanal kontrol (hata dinamiği).  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R4 (Kinematik ve dinamik bisiklet modeli), R9 (Geri besleme denetimi)

## Hybrid A* ve arama tabanlı planlama

- **[dolgov2008practical]** Dmitri Dolgov, Sebastian Thrun, Michael Montemerlo, James Diebel, “Practical Search Techniques in Path Planning for Autonomous Driving,” Proceedings of the First International Symposium on Search Techniques in Artificial Intelligence and Robotics (STAIR-08), 2008.  
  *Neden önemli:* Hybrid A*'ın ilk sunumu (STAIR-08); Junior aracının Urban Challenge park/manevra planlayıcısı.  
  *Durum:* doğrulandı (web: yayıncı/kurum sayfası) — Açık erişim/PDF: <https://cdn.aaai.org/Workshops/2008/WS-08-10/WS08-10-006.pdf>  
  *Raporda:* R6 (Hybrid A*)
- **[dolgov2010path]** Dmitri Dolgov, Sebastian Thrun, Michael Montemerlo, James Diebel, “Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments,” *The International Journal of Robotics Research*, vol. 29, no. 5, pp. 485-501, 2010. DOI: [10.1177/0278364909359210](https://doi.org/10.1177/0278364909359210)  
  *Neden önemli:* Hybrid A* algoritmasının dergi makalesi: sürekli durumlu A*, Reeds-Shepp analitik genişleme, holonomik/nonholonomik sezgiseller ve yol düzleştirme.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R6 (Hybrid A*)
- **[hart1968formal]** Peter Hart, Nils Nilsson, Bertram Raphael, “A Formal Basis for the Heuristic Determination of Minimum Cost Paths,” *IEEE Transactions on Systems Science and Cybernetics*, vol. 4, no. 2, pp. 100-107, 1968. DOI: [10.1109/TSSC.1968.300136](https://doi.org/10.1109/TSSC.1968.300136)  
  *Neden önemli:* A* algoritması ve kabul edilebilir sezgisel ile optimallik.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R6 (Hybrid A*)

## Motion primitives ve State Lattice

- **[kelly2003reactive]** Alonzo Kelly, Bryan Nagy, “Reactive Nonholonomic Trajectory Generation via Parametric Optimal Control,” *The International Journal of Robotics Research*, vol. 22, no. 7-8, pp. 583-601, 2003. DOI: [10.1177/02783649030227008](https://doi.org/10.1177/02783649030227008)  
  *Neden önemli:* Polinom eğrilik spiralleriyle parametrik sınır değer problemi çözümü; kafes ilkellerimizin üretim yöntemi.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R5 (Motion primitives ve state lattice)
- **[mcnaughton2011motion]** Matthew McNaughton, Chris Urmson, John M. Dolan, Jin-Woo Lee, “Motion planning for autonomous driving with a conformal spatiotemporal lattice,” *2011 IEEE International Conference on Robotics and Automation*, pp. 4889-4895, 2011. DOI: [10.1109/ICRA.2011.5980223](https://doi.org/10.1109/ICRA.2011.5980223)  
  *Neden önemli:* Yol düzlemine uyumlu uzay-zaman kafesi ile otonom sürüş planlaması.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R5 (Motion primitives ve state lattice)
- **[pivtoraiko2005generating]** M. Pivtoraiko, A. Kelly, “Generating near minimal spanning control sets for constrained motion planning in discrete state spaces,” *2005 IEEE/RSJ International Conference on Intelligent Robots and Systems*, pp. 3231-3237, 2005. DOI: [10.1109/IROS.2005.1545046](https://doi.org/10.1109/IROS.2005.1545046)  
  *Neden önemli:* Kafes için asgari yayılan kontrol kümesi (motion primitive seti) üretimi.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R5 (Motion primitives ve state lattice)
- **[pivtoraiko2009differentially]** Mihail Pivtoraiko, Ross A. Knepper, Alonzo Kelly, “Differentially constrained mobile robot motion planning in state lattices,” *Journal of Field Robotics*, vol. 26, no. 3, pp. 308-333, 2009. DOI: [10.1002/rob.20285](https://doi.org/10.1002/rob.20285)  
  *Neden önemli:* State lattice planlamanın ana dergi makalesi: düzenli durum kafesi, motion primitives, kontrol kümeleri.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R5 (Motion primitives ve state lattice)

## Örnekleme tabanlı planlama (RRT, RRT*, PRM)

- **[karaman2011anytime]** Sertac Karaman, Matthew R. Walter, Alejandro Perez, Emilio Frazzoli, Seth Teller, “Anytime Motion Planning using the RRT*,” *2011 IEEE International Conference on Robotics and Automation*, pp. 1478-1483, 2011. DOI: [10.1109/ICRA.2011.5980479](https://doi.org/10.1109/ICRA.2011.5980479)  
  *Neden önemli:* RRT*'ın her an iyileşen (anytime) kullanımı ve araçlarda uygulanması.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R7 (Örnekleme tabanlı planlama)
- **[karaman2011sampling]** Sertac Karaman, Emilio Frazzoli, “Sampling-based algorithms for optimal motion planning,” *The International Journal of Robotics Research*, vol. 30, no. 7, pp. 846-894, 2011. DOI: [10.1177/0278364911406761](https://doi.org/10.1177/0278364911406761)  
  *Neden önemli:* RRT* ve PRM*: asimptotik optimallik ve komşuluk yarıçapı analizi.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R7 (Örnekleme tabanlı planlama)
- **[kavraki1996probabilistic]** L.E. Kavraki, P. Svestka, J.-C. Latombe, M.H. Overmars, “Probabilistic roadmaps for path planning in high-dimensional configuration spaces,” *IEEE Transactions on Robotics and Automation*, vol. 12, no. 4, pp. 566-580, 1996. DOI: [10.1109/70.508439](https://doi.org/10.1109/70.508439)  
  *Neden önemli:* Olasılıksal yol haritası (PRM); örnekleme tabanlı planlamanın temel taşı.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R7 (Örnekleme tabanlı planlama)
- **[kuwata2009realtime]** Y. Kuwata, S. Karaman, J. Teo, E. Frazzoli, J.P. How, G. Fiore, “Real-Time Motion Planning With Applications to Autonomous Urban Driving,” *IEEE Transactions on Control Systems Technology*, vol. 17, no. 5, pp. 1105-1118, 2009. DOI: [10.1109/TCST.2008.2012116](https://doi.org/10.1109/TCST.2008.2012116)  
  *Neden önemli:* Kapalı çevrim RRT ile otonom kent içi sürüşte gerçek zamanlı planlama (MIT Urban Challenge).  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R7 (Örnekleme tabanlı planlama), R10 (Planlayıcı–denetleyici etkileşimi)
- **[lavalle1998rrt]** Steven M. LaValle, “Rapidly-Exploring Random Trees: A New Tool for Path Planning,” Computer Science Department, Iowa State University, TR 98-11, 1998.  
  *Neden önemli:* RRT'yi tanıtan teknik rapor.  
  *Durum:* doğrulandı (web: yayıncı/kurum sayfası) — Açık erişim/PDF: <https://cs.brown.edu/courses/cs1951r/assignments/motionplanning/rrtpaper.pdf>  
  *Raporda:* R7 (Örnekleme tabanlı planlama)
- **[lavalle2001randomized]** Steven M. LaValle, James J. Kuffner, “Randomized Kinodynamic Planning,” *The International Journal of Robotics Research*, vol. 20, no. 5, pp. 378-400, 2001. DOI: [10.1177/02783640122067453](https://doi.org/10.1177/02783640122067453)  
  *Neden önemli:* Kinodinamik kısıtlı sistemler için randomize (RRT tabanlı) planlama.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R7 (Örnekleme tabanlı planlama)

## Trajectory optimization ve optimizasyon tabanlı çarpışma kaçınma

- **[andersson2019casadi]** Joel A. E. Andersson, Joris Gillis, Greg Horn, James B. Rawlings, Moritz Diehl, “CasADi: a software framework for nonlinear optimization and optimal control,” *Mathematical Programming Computation*, vol. 11, no. 1, pp. 1-36, 2019. DOI: [10.1007/s12532-018-0139-4](https://doi.org/10.1007/s12532-018-0139-4)  
  *Neden önemli:* CasADi yazılım çerçevesi; OCP ve MPC'lerimizin modelleme aracı.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R8 (Trajectory optimization), R9 (Geri besleme denetimi)
- **[betts1998survey]** John T. Betts, “Survey of Numerical Methods for Trajectory Optimization,” *Journal of Guidance, Control, and Dynamics*, vol. 21, no. 2, pp. 193-207, 1998. DOI: [10.2514/2.4231](https://doi.org/10.2514/2.4231)  
  *Neden önemli:* Yörünge optimizasyonu için sayısal yöntemler (doğrudan/dolaylı, kolokasyon) derlemesi.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R8 (Trajectory optimization)
- **[li2016time]** Bai Li, Kexin Wang, Zhijiang Shao, “Time-Optimal Maneuver Planning in Automatic Parallel Parking Using a Simultaneous Dynamic Optimization Approach,” *IEEE Transactions on Intelligent Transportation Systems*, vol. 17, no. 11, pp. 3263-3274, 2016. DOI: [10.1109/TITS.2016.2546386](https://doi.org/10.1109/TITS.2016.2546386)  
  *Neden önemli:* Paralel parkta zaman-optimal manevranın eşzamanlı dinamik optimizasyonla çözümü.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R8 (Trajectory optimization)
- **[wachter2006implementation]** Andreas Wächter, Lorenz T. Biegler, “On the implementation of an interior-point filter line-search algorithm for large-scale nonlinear programming,” *Mathematical Programming*, vol. 106, no. 1, pp. 25-57, 2006. DOI: [10.1007/s10107-004-0559-y](https://doi.org/10.1007/s10107-004-0559-y)  
  *Neden önemli:* IPOPT iç nokta çözücüsü; TrajOpt NLP'sinin çözücüsü.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R8 (Trajectory optimization)
- **[werling2010optimal]** Moritz Werling, Julius Ziegler, Sören Kammel, Sebastian Thrun, “Optimal trajectory generation for dynamic street scenarios in a Fren{'e}t Frame,” *2010 IEEE International Conference on Robotics and Automation*, pp. 987-993, 2010. DOI: [10.1109/ROBOT.2010.5509799](https://doi.org/10.1109/ROBOT.2010.5509799)  
  *Neden önemli:* Frenet çerçevesinde optimal yörünge üretimi; optimizasyon tabanlı yerel planlama örneği.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R8 (Trajectory optimization)
- **[zhang2018autonomous]** Xiaojing Zhang, Alexander Liniger, Atsushi Sakai, Francesco Borrelli, “Autonomous Parking Using Optimization-Based Collision Avoidance,” *2018 IEEE Conference on Decision and Control (CDC)*, pp. 4327-4332, 2018. DOI: [10.1109/CDC.2018.8619433](https://doi.org/10.1109/CDC.2018.8619433)  
  *Neden önemli:* OBCA'nın Hybrid A* sıcak başlangıcıyla otonom parka uygulanması; TrajOpt hattımızın yakın karşılığı.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R8 (Trajectory optimization), R10 (Planlayıcı–denetleyici etkileşimi)
- **[zhang2021optimization]** Xiaojing Zhang, Alexander Liniger, Francesco Borrelli, “Optimization-Based Collision Avoidance,” *IEEE Transactions on Control Systems Technology*, vol. 29, no. 3, pp. 972-983, 2021. DOI: [10.1109/TCST.2019.2949540](https://doi.org/10.1109/TCST.2019.2949540)  
  *Neden önemli:* Optimizasyon tabanlı çarpışma kaçınma (OBCA): dışbükey kümeler arası mesafenin dual formülasyonu; ayırıcı-düzlem kısıtlarımızın kuramsal arka planı.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R8 (Trajectory optimization)

## Geri beslemeli yol izleme (Pure Pursuit, Stanley, LQR, MPC)

- **[brockett1983asymptotic]** Roger W. Brockett, “Asymptotic Stability and Feedback Stabilization,” Differential Geometric Control Theory, 1983.  
  *Neden önemli:* Nonholonomic sistemlerin pürüzsüz, zamandan bağımsız geri beslemeyle bir noktaya kararlı kılınamayacağını gösteren zorunlu koşul; park probleminin planlayıcı+izleyici olarak ayrıştırılmasının kuramsal gerekçesi.  
  *Durum:* doğrulandı (web: yayıncı/kurum sayfası)  
  *Raporda:* R3 (Nonholonomic kısıtlar), R9 (Geri besleme denetimi)
- **[coulter1992implementation]** R. Craig Coulter, “Implementation of the Pure Pursuit Path Tracking Algorithm,” Robotics Institute, Carnegie Mellon University, CMU-RI-TR-92-01, 1992.  
  *Neden önemli:* Pure Pursuit izleme algoritmasının geometrik türetimi ve uygulaması.  
  *Durum:* doğrulandı (web: yayıncı/kurum sayfası) — Açık erişim/PDF: <https://apps.dtic.mil/sti/tr/pdf/ADA255524.pdf>  
  *Raporda:* R9 (Geri besleme denetimi)
- **[falcone2007predictive]** Paolo Falcone, Francesco Borrelli, Jahan Asgari, Hongtei Eric Tseng, Davor Hrovat, “Predictive Active Steering Control for Autonomous Vehicle Systems,” *IEEE Transactions on Control Systems Technology*, vol. 15, no. 3, pp. 566-580, 2007. DOI: [10.1109/TCST.2007.894653](https://doi.org/10.1109/TCST.2007.894653)  
  *Neden önemli:* Aktif direksiyon için model öngörülü kontrol (MPC) ve doğrusallaştırılmış zamanla değişen MPC.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R9 (Geri besleme denetimi)
- **[hoffmann2007autonomous]** Gabriel M. Hoffmann, Claire J. Tomlin, Michael Montemerlo, Sebastian Thrun, “Autonomous Automobile Trajectory Tracking for Off-Road Driving: Controller Design, Experimental Validation and Racing,” *2007 American Control Conference*, pp. 2296-2301, 2007. DOI: [10.1109/ACC.2007.4282788](https://doi.org/10.1109/ACC.2007.4282788)  
  *Neden önemli:* Stanley kontrol yasasının tasarımı, kararlılık analizi ve deneysel doğrulaması.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R9 (Geri besleme denetimi)
- **[rawlings2017model]** James B. Rawlings, David Q. Mayne, Moritz M. Diehl, “Model Predictive Control: Theory, Computation, and Design,” Nob Hill Publishing, 2017.  
  *Neden önemli:* MPC ders kitabı (2. baskı); kararlılık, kısıtlı optimal kontrol ve sayısal optimal kontrol.  
  *Durum:* doğrulandı (web: yayıncı/kurum sayfası) — Açık erişim/PDF: <https://engineering.ucsb.edu/~jbraw/mpc/MPC-book-2nd-edition-1st-printing.pdf>  
  *Raporda:* R9 (Geri besleme denetimi)
- **[samson1995control]** C. Samson, “Control of chained systems application to path following and time-varying point-stabilization of mobile robots,” *IEEE Transactions on Automatic Control*, vol. 40, no. 1, pp. 64-77, 1995. DOI: [10.1109/9.362899](https://doi.org/10.1109/9.362899)  
  *Neden önemli:* Zincirli sistemler ve mobil robotlarda yol izleme ve zamanla değişen nokta kararlılığı.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R9 (Geri besleme denetimi)
- **[snider2009automatic]** Jarrod M. Snider, “Automatic Steering Methods for Autonomous Automobile Path Tracking,” Robotics Institute, Carnegie Mellon University, CMU-RI-TR-09-08, 2009.  
  *Neden önemli:* Pure Pursuit, Stanley ve modele dayalı/optimal izleyicilerin karşılaştırmalı incelemesi.  
  *Durum:* doğrulandı (web: yayıncı/kurum sayfası) — Açık erişim/PDF: <https://www.ri.cmu.edu/publications/automatic-steering-methods-for-autonomous-automobile-path-tracking>  
  *Raporda:* R9 (Geri besleme denetimi)
- **[stellato2020osqp]** Bartolomeo Stellato, Goran Banjac, Paul Goulart, Alberto Bemporad, Stephen Boyd, “OSQP: an operator splitting solver for quadratic programs,” *Mathematical Programming Computation*, vol. 12, no. 4, pp. 637-672, 2020. DOI: [10.1007/s12532-020-00179-2](https://doi.org/10.1007/s12532-020-00179-2)  
  *Neden önemli:* OSQP karesel program çözücüsü; MPC QP'lerinin çözücüsü.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R9 (Geri besleme denetimi)
- **[thrun2006stanley]** Sebastian Thrun, Mike Montemerlo, Hendrik Dahlkamp, David Stavens, Andrei Aron, James Diebel, Philip Fong, John Gale, Morgan Halpenny, Gabriel Hoffmann, Kenny Lau, Celia Oakley, Mark Palatucci, Vaughan Pratt, Pascal Stang, Sven Strohband, Cedric Dupont, Lars‐Erik Jendrossek, Christian Koelen, Charles Markey, Carlo Rummel, Joe van Niekerk, Eric Jensen, Philippe Alessandrini, Gary Bradski, Bob Davies, Scott Ettinger, Adrian Kaehler, Ara Nefian, Pamela Mahoney, “Stanley: The robot that won the DARPA Grand Challenge,” *Journal of Field Robotics*, vol. 23, no. 9, pp. 661-692, 2006. DOI: [10.1002/rob.20147](https://doi.org/10.1002/rob.20147)  
  *Neden önemli:* DARPA Grand Challenge kazanan aracı Stanley; Stanley yanal kontrol yasasının ilk bağlamı.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R9 (Geri besleme denetimi)

## Derlemeler (survey)

- **[banzhaf2017future]** Holger Banzhaf, Dennis Nienhuser, Steffen Knoop, J. Marius Zollner, “The future of parking: A survey on automated valet parking with an outlook on high density parking,” *2017 IEEE Intelligent Vehicles Symposium (IV)*, pp. 1827-1834, 2017. DOI: [10.1109/IVS.2017.7995971](https://doi.org/10.1109/IVS.2017.7995971)  
  *Neden önemli:* Otomatik vale park sistemleri ve yüksek yoğunluklu park üzerine derleme.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R1 (Giriş ve problem tanımı)
- **[gonzalez2016review]** David Gonzalez, Joshue Perez, Vicente Milanes, Fawzi Nashashibi, “A Review of Motion Planning Techniques for Automated Vehicles,” *IEEE Transactions on Intelligent Transportation Systems*, vol. 17, no. 4, pp. 1135-1145, 2016. DOI: [10.1109/TITS.2015.2498841](https://doi.org/10.1109/TITS.2015.2498841)  
  *Neden önemli:* Otomatik araçlar için hareket planlama tekniklerinin derlemesi.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R1 (Giriş ve problem tanımı)
- **[katrakazas2015realtime]** Christos Katrakazas, Mohammed Quddus, Wen-Hua Chen, Lipika Deka, “Real-time motion planning methods for autonomous on-road driving: State-of-the-art and future research directions,” *Transportation Research Part C: Emerging Technologies*, vol. 60, pp. 416-442, 2015. DOI: [10.1016/j.trc.2015.09.011](https://doi.org/10.1016/j.trc.2015.09.011)  
  *Neden önemli:* Yol üstü otonom sürüş için gerçek zamanlı hareket planlama yöntemleri derlemesi.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R1 (Giriş ve problem tanımı), R11 (Hesaplama maliyeti ve geometrik uygulanabilirlik)
- **[paden2016survey]** Brian Paden, Michal Cap, Sze Zheng Yong, Dmitry Yershov, Emilio Frazzoli, “A Survey of Motion Planning and Control Techniques for Self-Driving Urban Vehicles,” *IEEE Transactions on Intelligent Vehicles*, vol. 1, no. 1, pp. 33-55, 2016. DOI: [10.1109/TIV.2016.2578706](https://doi.org/10.1109/TIV.2016.2578706)  
  *Neden önemli:* Kent içi otonom araçlarda planlama ve kontrol tekniklerinin kapsamlı derlemesi.  
  *Durum:* doğrulandı (Crossref DOI kaydı)  
  *Raporda:* R1 (Giriş ve problem tanımı), R10 (Planlayıcı–denetleyici etkileşimi), R12 (Deney tasarımı ve metrikler)

## Yazılım ve referans kod

- **[sakai2018pythonrobotics]** Atsushi Sakai, Daniel Ingram, Joseph Dinius, Karan Chawla, Antonin Raffin, Alexis Paques, “PythonRobotics: a Python code collection of robotics algorithms,” arXiv:1808.10703, 2018.  
  *Neden önemli:* PythonRobotics kod derlemesinin makalesi; Reeds-Shepp gerçeklememizi karşılaştırmak (yalnızca doğrulama) için kullanılan referans depo. MIT lisanslı; kod kopyalanmadı.  
  *Durum:* doğrulandı (web: yayıncı/kurum sayfası) — Açık erişim/PDF: <https://arxiv.org/abs/1808.10703>  
  *Raporda:* R12 (Deney tasarımı ve metrikler)

## Referans depo: PythonRobotics

- Depo: <https://github.com/AtsushiSakai/PythonRobotics> — Lisans: MIT (LICENSE dosyası okunarak doğrulandı: “Copyright (c) 2016 - now Atsushi Sakai and other contributors”).
- Kullanım biçimi: kod **kopyalanmadı**. Yalnızca `PathPlanning/ReedsSheppPath/reeds_shepp_path_planning.py` geçici bir klasöre indirilip kendi Reeds–Shepp gerçeklememizle 1000 rastgele sorguda uzunluk karşılaştırması yapıldı (`tests/dev/compare_pythonrobotics_rs.py`, sonuç: `docs/verification/reeds_shepp_vs_pythonrobotics.json`).
- İlgili algoritma sayfaları (URL'lerin erişilebilirliği doğrulandı):
  - Hybrid A*: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/HybridAStar> — ilgili makale: [dolgov2010path]
  - State Lattice: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/StateLatticePlanner> — ilgili makaleler: [pivtoraiko2009differentially], [kelly2003reactive]
  - RRT* + Reeds–Shepp: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/RRTStarReedsShepp> — ilgili makale: [karaman2011sampling]
  - Reeds–Shepp: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/ReedsSheppPath> — ilgili makale: [reeds1990optimal]
  - Dubins: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/DubinsPath> — ilgili makale: [dubins1957curves]
  - Pure Pursuit: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/pure_pursuit> — ilgili rapor: [coulter1992implementation]
  - Stanley: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/stanley_control> — ilgili makaleler: [thrun2006stanley], [hoffmann2007autonomous]
  - LQR direksiyon kontrolü: <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/lqr_steer_control>
  - MPC (hız + direksiyon): <https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/model_predictive_speed_and_steer_control>
- Makale: [sakai2018pythonrobotics].

## Diğer yazılım bağımlılıkları

- three.js r158 (3B görüntüleyici, MIT lisansı, `simulation/viewer3d/vendor/THREE_LICENSE`).
- CasADi [andersson2019casadi], IPOPT [wachter2006implementation], OSQP [stellato2020osqp], NumPy, SciPy, Shapely, Matplotlib, pandas, pandoc (pypandoc_binary).
