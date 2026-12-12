# Ray-Cast RF Yayılım Modeli (FR7) ve FR4 Referans Uygulaması

Kod: `src/RelaySim.Core/Rf`.

## Link bütçesi

```
PL   = PL0 + 10·n·log10(d/d0) + L_engel + Xσ                               [11]
RSSI = P_tx − 2·L_kablo + G_tx(ψ) + G_rx(ψ) − PL
N    = −174 dBm/Hz + 10·log10(BW) + NF          (BW125, NF 6 → −117.0 dBm)
SNR  = RSSI − N
marj = SNR − SNR_limit(SF)                       (SF9: −12.5 dB → hassasiyet ≈ −129.5 dBm)
```

| Terim | Varsayılan | Not |
|---|---|---|
| Profil | 868.1 MHz, BW 125 kHz, CR 4/5, SF9, +14 dBm | Kontrollü kör nokta testi için SF7 ve düşük güç config'den seçilir |
| PL0 (d0 = 1 m) | 31.2 dB | 868 MHz'de serbest uzay kaybı |
| n | 2.7 | Kalibrasyonla fit edilir |
| L_bina | 14 dB / bina | Kalibrasyonla fit edilir; sahnede bina bazında `lossDb` ile ezilebilir. Yalnızca hat binanın içinden geçtiğinde, kırınımla karşılaştırılarak kullanılır |
| L_engel | geometriden (0 – ~60 dB) | Birinci Fresnel bölgesi açıklığı + ITU-R P.526 bıçak sırtı kırınımı, aşağıda. Kalibre edilecek parametresi yoktur |
| σ | 4 dB, korelasyon süresi 3 s | Log-normal gölgelenme: dB cinsinden sıfır ortalamalı Gauss. ("AWGN" değildir.) |

## Engel tespiti: Slab Method [12]
Binalar **yönlendirilmiş kutu** (OBB) olarak tutulur: merkez, uzunluk × genişlik × yükseklik ve uzun eksenin pusula açısı (kampüs CSV'sindeki `yon_derece`, kuzeyden saat yönünde). Işın testi için doğru parçasının uçları binanın kendi çerçevesine döndürülür; orada Slab Method uygulanır. Bu dönüşüm rijit olduğu için parça parametresi `t` korunur. Kampüs binalarının çoğu ~70° ve ~160° döndürülmüş durumda; eksene hizalı kutu (AABB) kullanılsaydı binalar olduklarından çok daha geniş görünürdü. Bir `a→b` doğru parçası her eksende iki düzlem (slab) arasındaki `t` aralıklarının kesişimiyle test edilir. Eksene paralel ışınlar ayrıca ele alınır. Kesilen her bina bir engel sayılır. Arazi ızgarası tanımlıysa ışın boyunca en fazla 5 m aralıkla örneklenir. Herhangi bir noktada zemin ışının üstüne çıkarsa bağlantı NLOS sayılır. Zemin, 3D görünümde çizilen üçgenlerle aynı yüzeydir (SRTM'den 20 m ızgara, hücre başına iki üçgen). Slab testi yalnızca "hat hangi binaların içinden geçiyor" sorusunu yanıtlar; kayıp bir sonraki bölümdeki gibi geometriden hesaplanır.

## Engel kaybı: Fresnel açıklığı ve bıçak sırtı kırınımı (RF modeli v4)
868 MHz'de sinyal ince bir çizgi değil, çizginin etrafında geniş bir bölge kullanır. Birinci Fresnel bölgesinin link ortasındaki yarıçapı 200 m'de ~4,2 m, 500 m'de ~6,6 m, 1 km'de ~9,3 m'dir. Bir çatı ya da tepe çizginin birkaç metre altında kalsa bile sinyali zayıflatır. Hesap `KnifeEdge` sınıfındadır ve rapordaki yöntemi (SRS FR7, System Architecture 5.3) izler:

1. **Profil:** Link boyunca 2 m'de bir (`profileStepM`) ve hattın altındaki her binanın giriş/çıkış noktasında örnek alınır. Her noktadaki engel yüksekliği, oradaki en yüksek bina çatısı ile araziden büyük olanıdır. h, bu yüksekliğin iki anteni birleştiren çizgiye göre farkıdır (engel çizginin altındaysa negatif).
2. **Kırınım parametresi:** ν = h·√(2/λ·(1/d₁ + 1/d₂)). d₁ ve d₂ noktanın iki uca uzaklığıdır, λ ≈ 0,345 m. En büyük ν'li nokta baskın engeldir.
3. **Ek kayıp (ITU-R P.526, tek bıçak sırtı):** J(ν) = 6,9 + 20·log10(√((ν−0,1)²+1) + ν − 0,1) dB, ν > −0,78 için; aksi halde 0 dB.
4. **Fresnel açıklığı:** Baskın noktadaki açıklık −h / r₁ = −ν/√2'dir (r₁ = √(λ·d₁·d₂/(d₁+d₂))). "En az %60 açık" koşulu ν ≤ −0,85 demektir; bu, formülde kaybın sıfıra indiği yerdir.

| Durum | ν | Ek kayıp |
|---|---|---|
| Birinci Fresnel bölgesinin ≥ %60'ı açık | ≤ −0,85 | 0 dB |
| Yalnızca %35'i açık | −0,5 | ~2 dB |
| Çatı kenarı tam çizginin üstünde | 0 | ~6 dB |
| Çizgi kapalı | 1 | ~14 dB |
| Çizgi derinden kapalı | 2 | ~19 dB |

**Bina kaybı ile birleştirme:** Hat bir binanın içinden geçiyorsa sinyal ya binanın içinden geçer ya da çatı kenarından kırınır. Aynı engel iki kez sayılmasın diye küçük olan kullanılır: `L_engel = min(L_kırınım, Σ L_bina + L_kırınım,arazi)`. İkinci terimdeki arazi kırınımı şundan gelir: binanın içinden geçen sinyal yine de yoldaki tepeyi aşmak zorundadır. Hat hiçbir binanın içinden geçmiyorsa `L_engel = L_kırınım`.

### Rapora göre iki ekleme
Rapordaki yöntem yalnızca baskın engeli kullanır. Simülasyonda varsayılan olarak iki şey eklendi; ikisi de `obstacleModel` ayarıyla kapatılabilir:

- **Çoklu engel (Deygout).** Yalnızca baskın engel kullanıldığında kayıp ~30 dB'yi geçmiyor ve varsayılan katsayılarla (n = 2,7) kampüsteki konum çiftlerinin yalnızca %0,1'inde link kopuyordu. Arka arkaya gelen tepe ve binaların her biri sinyali ayrıca zayıflatır. Bu yüzden baskın engelin (p) iki yanında birer engel daha aranır: verici→p ve p→alıcı aralıklarında en büyük ν'li nokta. L = J(ν_p) + T·(J(ν_t) + J(ν_r)), T = 1 − exp(−J(ν_p)/6). İkincil engelin ayrı bir engel olması gerekir: baskın engel ile arasında profil en az bir kez alt yolun Fresnel bölgesinden çıkmalıdır (ν ≤ −0,78). Böylece geniş bir çatı ya da tek bir yayvan tepe tek kenar sayılır. Tek engelli linkte sonuç rapordaki J(ν) ile aynıdır.
- **Yanal açıklık.** Rapordaki profil yalnızca hattın altındaki çatılara bakar. Hattın yanında kalan bir binanın duvar ya da çatı köşesi birinci Fresnel bölgesine giriyorsa, köşenin hatta uzaklığı kadar "çizginin altında" bir engel gibi profile eklenir. Onsuz FR4, hattın bir duvarı santimetrelerle sıyırdığı noktaları temiz sayıp seçebiliyordu.

| `obstacleModel` | Anlamı |
|---|---|
| `multiEdge` (varsayılan) | v4 + Deygout (en fazla 3 engel) |
| `knifeEdge` | Rapordaki haliyle v4: yalnızca baskın engel |
| `buildingCount` | Eski v3 kuralı: bina başına sabit L_bina, arazi sırtı bir bina sayılır |

Örnek (Çankaya DEM'i, 2,6 m antenler, n = 2,7):

| Durum | ν | Fresnel | Tek kenar J(ν) | L_engel (`multiEdge`) | Marj |
|---|---|---|---|---|---|
| A (−49, 332) ↔ B (−87, 227), 112 m | −1,73 | %122 açık | 0 dB | 0 dB | +60,3 dB |
| A (48, 582) ↔ B (−87, 227), 380 m, tek tepe | 2,04 | kesik | 19,2 dB | 19,2 dB | +26,8 dB |
| A (48, 582) ↔ B (−213, −438), 1055 m, 3 engel | 4,21 | kesik | 25,3 dB | 55,3 dB | −21,3 dB |
| Varsayılan A (−310, 10) ↔ B (250, 25), 4 bina + tepe | 6,29 | kesik | 28,8 dB | 55,8 dB | −14,4 dB |

**Bilinen sınırlamalar:** Yansımalar modellenmez. Düz zeminde alçak antenlerle uzun linklerde zemin de Fresnel bölgesine girer ve birkaç dB ekler (800 m'de ~2,4 dB). Geniş çatı tek kenar sayıldığı için çatı üstünden kırınım biraz iyimserdir; çoğu durumda bina içinden geçiş kaybı zaten daha küçüktür. Kalibrasyon (`RfCalibration.Fit`) kırınımı geometriden hesaplayıp ölçümden düşer, kalan farktan PL0, n ve L_bina'yı fit eder.

**Çıktılar (FR7):** Her link için Fresnel durumu, Fresnel açıklığı (%), kırınım kaybı ve uygulanan engel kaybı link sonucunda, kanal tablosunda, `channel.csv` dosyasında (`fresnel`, `fresnel_clearance_pct`, `diffraction_loss_db`, `obstacle_loss_db`) ve arayüzde görünür. 3D link rengi ise link marjını gösterir: yeşil = marj ≥ 10 dB, sarı = 0–10 dB (zayıf), kırmızı = 0 dB'nin altı (sinyal yok); ince çizgi = hat engelli. Rapordaki FR7 çıktısı renkleri Fresnel durumuna bağlar (yeşil/turuncu/kırmızı); simülasyonda Fresnel durumu renk yerine kanal satırlarında yazıyla ("açık %…", "kısmi %…", "kesik") gösterilir, çünkü kırmızı çizginin "sinyal yok" anlamına gelmesi istendi.

## Anten modeli
Antenler yarım dalga dipoldür: `G(ψ) = 2.15 dBi + 20·log10|cos(π/2·cosψ)/sinψ|`, alt sınır −20 dBi. Saha düğümlerinin anteni dikeydir. Röle anteni drone'un gövde z ekseni boyunca durur; dolayısıyla roll ve pitch açıları her düğüme doğru kazancı değiştirir (FR6 → FR7 bağlantısı). Örneğin 25° pitch, yatay yöndeki kazancı yaklaşık 1.2 dB düşürür.

## Paket başarı eğrisi
`p(SNR)` iki şekilde tanımlanabilir:
- **Varsayılan:** Lojistik eğri. %50 başarı noktası SNR_limit − 1 dB, eğim 0.6 dB.
- **Saha verisinden:** `packetSuccessCurveCsv` ile verilen `snr_db,p_success` tablosu. Değerler doğrusal enterpolasyonla okunur ve eğri monoton hale getirilir.

Bu eğri firmware'deki kanal emülasyon katmanında da aynen kullanılır. Model, tek tek paketleri değil PDR'ı istatistiksel olarak tahmin eder.

## Kanal tablosu
`ChannelTableGenerator` yaklaşık 5 Hz'de A↔B, A↔Röle ve Röle↔B için RSSI, SNR, p_success, marj, LOS durumu, engel sayısı ve mesafe üretir. Her linkin gölgelenme terimi ayrı ve tohumludur. Bu terim Gauss-Markov süreciyle zamanla yumuşak değişir; testlerde ortalamanın 0 ve standart sapmanın σ olduğu doğrulanır.

## Kalibrasyon ve doğrulama
`RfCalibration` sınıfı iki adımda çalışır:
1. **Fit:** `cal` örnekleri üzerinde `PL_ölçülen = PL0 + n·10log10(d) + L_bina·N_bina` için en küçük kareler çözülür. σ artıklardan hesaplanır. Veride engelli ve engelsiz örnekler birlikte yoksa ya da fit negatif bina kaybı verirse, bina kaybı sabit tutulup yalnızca PL0 ve n fit edilir.
2. **Validate:** Ayrı `val` örnekleri üzerinde RMSE ve ortalama hata hesaplanır (tahmin − ölçüm, dB). KPI: RMSE ≤ 8 dB.

Komut satırından:

```powershell
dotnet run --project tools/GcsStub -- calibrate docs/example-rssi.csv
```

`docs/example-rssi.csv` **sentetik** örnek veridir; yalnızca iş akışını göstermek içindir. Havadaki RSSI drone olmadan ölçülemez. Bu yüzden doğrulama zemin, çatı ve direk noktalarında yapılır.

## FR4 röle konumu (referans uygulama)
FR4 aslında GCS'in görevidir. Algoritma, GCS ekibiyle tek ve test edilmiş bir uygulama paylaşılsın diye burada `RelayPlanner` olarak duruyor:
- **Arama alanı:** A–B dikdörtgeni + 80 m pay; 10 m ızgara; zeminden 10–120 m arası, 5 m adımla irtifa katmanları. Bina içindeki noktalar elenir.
- **Uygunluk:** İki düğüme doğru birinci Fresnel bölgesinin en az %60'ı açık olmalı (kırınım kaybı yok); ayrıca iki linkte de ortalama marj ≥ 10 dB olmalı.
- **Seçim:** Uygun noktası olan en alçak irtifa katmanındaki en iyi marjlı nokta seçilir. Hiç uygun nokta yoksa en kötü linki en iyi olan nokta seçilir ve "degraded" olarak işaretlenir.
- **Erişilebilir noktalar:** Aynı kurallar, operatörün işaretlediği zemin, çatı, pencere ve direk noktalarına ayrıca uygulanır.

Fresnel şartı şu yüzden var: Onsuz algoritma, ışının bir bina köşesini ya da çatı kenarını teğet geçtiği noktaları seçebiliyordu. Bu durumda drone'un birkaç santimetrelik hover hatası bile linki NLOS'a düşürüyordu.
