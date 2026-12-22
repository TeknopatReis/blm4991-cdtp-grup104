# ÇDTP 2026-2027 Güz · İki Tekerlekli Ev İçi Hasta Destek Robotu
# PROJE DEVİR BELGESİ (yapay zeka asistanı için hazırlandı)

> **Bu belgeyi okuyan yapay zekaya not:**
> Bu belge, bir ekip üyesinin (Kontrol ve Otomasyon Mühendisliği öğrencisi) bir yapay zeka asistanıyla
> yürüttüğü uzun bir proje konuşmasının özetidir. İçinde projenin şartnamesi, alınan malzemeler,
> gövde tasarımı, kablolama, test kodları, denge kodu ve verilen kararların hepsi var.
> Belgeyi sana veren kişi bu projede **başka bir ekip üyesi** ve işin bir kısmını devralıyor.
> Lütfen:
> 1. Belgenin tamamını oku ve projeyi analiz et.
> 2. Kullanıcıya **hangi bölümden olduğunu ve neyi devraldığını** sor (Bölüm 2'deki iş bölümüne bak).
> 3. **Bölüm 11'deki "Durum" listesini** kullanıcıyla birlikte güncelle: neyin bittiği belgede kesin değil.
> 4. Belirsiz ya da doğrulanmamış diye işaretlenen her şeyi (⚠️) kullanıcıya hatırlat.
> 5. Ölçüler, pin numaraları ve kod sabitleri birbiriyle tutarlı. Birini değiştirirsen diğerlerini de güncelle.

---

## İçindekiler
1. Proje şartnamesi (özet)
2. Ekip ve iş bölümü
3. Malzemeler: alınanlar, alınacaklar, kim alacak
4. Mekanik tasarım (3D baskı gövde)
5. Tekerlek çözümü (3D baskı jant)
6. Mekanik montaj adımları
7. Elektronik: kart yerleşimi, pin tablosu, kablolama, güç
8. Yazılım: kurulum, testler (A–E), denge kodu (F)
9. PID ayar rehberi
10. Diğer modüller için notlar (şarj istasyonu, eldiven, mobil uygulama)
11. Mevcut durum (kullanıcıyla güncellenecek)
12. Açık sorular ve riskler
13. Dosya listesi
EK: Denge kodunun tamamı (F_denge.ino)

---

## 1. Proje şartnamesi (özet)

**Kurum:** YTÜ Elektrik-Elektronik Fakültesi, Çok Disiplinli Tasarım Projesi (ÇDTP), 2026-2027 Güz.
**Hazırlayanlar:** Bilgisayar Mühendisliği Bölümü öğretim üyeleri ve araştırma görevlileri.

**Senaryo:** Evde bakım gören kişilere, kapalı bir ilaç kutusunu ev içinde taşıyan, görev bitince kendi şarj
istasyonuna giden, iki tekerlekli, kendini dengeleyen bir destek robotu. Telefon uygulaması görevi izler ve raporlar.
Robot ilaç seçmez, doz belirlemez.

**Temel ilke:** "Yöntem değil, sonuç değerlendirilir." Kontrol yöntemi, donanım, mekanik tasarım serbest.
Pahalı donanım ya da ek özellik puan getirmez.

### 1.1 Beş zorunlu modül
| Modül | İçerik | Minimum isterler |
|---|---|---|
| **A · Denge robotu** | İki teker üzerinde aktif denge ve hareket | 30 s statik denge · ~1 m ileri ve geri, her birinde 3 s dur · ±10° eğimden 10 s içinde toparlanma · kutu yüklüyken de kararlı |
| **B · Giyilebilir komut eldiveni** | 5 komut: ileri, geri, sola dön, sağa dön, dur | Komutlar yalnız eldivenden, kablosuz · robot 2 s içinde tepki verir ve dengesini korur · ileri/geri ~0,5 m, dönüş ~90° · finalde eşik/algoritma değişmez · biyosinyal (EMG) varsa yalnız bataryalı, şebekeden yalıtılmış düzenek |
| **C · Otomatik şarj istasyonu** | Otonom yerleşme ve şarj | Robot 30 cm yarıçaplı, 90°'lik yaklaşma bölgesine konur · sonra insan/eldiven komutu yok · istasyonu IR ile bulur, hizalanır · dock'a yerleşir, **motorlar durur** · enerji aktarımı temas pedi/yaylı kontak/endüktif, elle kablo takılmaz · yerleşince **en geç 5 s** içinde gösterge yanar, robot çekilince **en geç 2 s** içinde söner, yeniden yerleşince **en geç 5 s** içinde tekrar yanar · gösterge **donanımsal şarj sinyaliyle (CHG/STAT)** yanmalı, yazılımla yakılamaz |
| **D · Mobil izleme uygulaması** | Telefon uygulaması | Şarj + eğim verisi 1 Hz, bağlantı kopması en fazla 2 s · görev seçimi (denge, yönlendirme, şarj, tam görev) · zaman damgası, kamera kaydı · kamerayla hareket ve yön takibi · otomatik geçti/kaldı · değiştirilemez rapor |
| **E · İlaç kutusu taşıma** | Kutuyu düşürmeden hedefe götürmek | Kutu kapalı, kuru, kırılmaz; görevde sabit kalır ama **gövdeye monte edilmez** |

### 1.2 Değişmez kurallar
- **Yalnız iki teker.** Üçüncü teker, ayak ya da zemine değen destek yok.
- **Aktif denge.** Robot enerjisizken ±10°'den bırakılınca 5 s içinde kendiliğinden dik durmamalı (pasif denge yasak).
- **En fazla 24 V DC.** Robot kendi bataryasıyla çalışır, şarjda elle kablo takılmaz.
- **Zorunlu güvenlik:** acil durdurma butonu, BMS'li lityum paket, motor hattında sigorta.
- **Hazır komple denge robotu kiti yasak.** Genel amaçlı parçalar serbest.

### 1.3 Bütünleşik görev (Ö5)
Kutuyla başlar, 5 s dengede bekler → eldivenle ~1 m gider, döner → kutuyu düşürmeden hedefte 5 s bekler →
şarj yaklaşma bölgesine gelir → istasyona otonom yerleşir → şarj kendiliğinden başlar → uygulama sonucu kaydeder.
**4 tekrar, her biri 5 puan.** Kutu düşerse test başarısız.

### 1.4 Puanlama: 100 puan = 5 ölçüt × 4 alt test, her alt test GEÇTİ = 5 / KALDI = 0 (ara puan yok)
| Ölçüt (20 puan) | Alt test 1 | Alt test 2 | Alt test 3 | Alt test 4 |
|---|---|---|---|---|
| **Ö1 Denge ve hareket** | 30 s statik denge | 1 m ileri, 3 s dur | 1 m geri, 3 s dur | ±10°'den toparlanma |
| **Ö2 Eldivenle komut** | İleri 0,5 m + dur | Geri 0,5 m + dur | Sola 90° + dur | Sağa 90° + dur |
| **Ö3 Otomatik şarj** | İstasyonu algılama | Otonom yerleşme, motorlar durur | 5 s içinde şarj ve gösterge | Çekince gösterge söner, dönünce yanar |
| **Ö4 Mobil ölçüm** | 1 Hz şarj + eğim verisi | Kameradan hareket ve yön tespiti | Otomatik değerlendirme | Değiştirilemez rapor |
| **Ö5 Bütünleşik görev** | Tam görev 1 | Tam görev 2 | Tam görev 3 | Tam görev 4 |

**Final test protokolü:** Düz, sert, kuru, yatay iç mekân zemin. Kutu düşerse alt test başarısız. Teker dışı zemin
teması ya da dokunuşla denge kaybı testi düşürür. Komuta tepki en geç 2 s. Süre jüri kronometresiyle, mesafeyi uygulama ölçer.

### 1.5 Bütçe ve takvim
- **Takım başına hedef bütçe: 9.500 TL** (aralık 6.150 – 13.400 TL). İsteyen gruplara Raspberry Pi Model B / Pi 2 ve adaptör hibe edilebilir.
- Şartnamedeki gerekli malzeme listesi: mikrodenetleyici kartı, 2 × redüktörlü motor, tekerlek/göbek/kaplin, BMS/regülatör/sigorta, eldiven (MCU + IMU/EMG + pil), şasi ve gövde, kablo/konektör/PCB, IMU, çift yönlü motor sürücü, batarya paketi, şarj istasyonu + IR + gösterge, 2 × kablosuz modül, yük taşıyıcı + ilaç kutusu.
- **Önerilen 13 haftalık takvim:** ekip/roller/mimari → parça seçimi/tasarım → **ilk denge ve prototipler (~4.–6. hafta)** → hareket, komutlar, mobil → bütünleşik görev → prova ve hata giderme → Final / Proje Pazarı (canlı 5×20 değerlendirme + ekip sunumu).

---

## 2. Ekip ve iş bölümü

Şartnamedeki önerilen iş bölümü (danışman değiştirebilir; her öğrencinin katkısı raporda görünmeli):

| Bölüm | Ana sorumluluk | Somut teslimatlar |
|---|---|---|
| **Kontrol ve Otomasyon** | Denge, hareket ve istasyona yaklaşma kontrolü | Durum kestirimi, denge denetleyicisi, ileri/geri ve dönüş, yükle kararlılık, istasyona yaklaşma |
| **Elektrik** | Enerji, güç dağıtımı, otomatik şarj istasyonu | Batarya ve güç mimarisi, koruma, istasyon güç katı, robot–istasyon enerji bağlantısı, şarj göstergesi |
| **Elektronik ve Haberleşme** | Giyilebilir elektronik ve kablosuz haberleşme | Eldiven MCU/sensör elektroniği, kablosuz bağlantı, robot tarafı alıcı, haberleşme güvenilirliği |
| **Biyomedikal** | İnsan-makine arayüzü, giyilebilir sensör | IMU/EMG seçimi ve yerleşimi, kalibrasyon, sinyal işleme, beş komuta dönüştürme, ergonomi |
| **Bilgisayar** | Mobil değerlendirme uygulaması ve sistem yazılımı | Robotla iletişim, şarj/eğim görselleştirme, kamerayla hareket tespiti, görev takibi, raporlama |

### 2.1 Bu belgeyi hazırlatan kişinin (Kontrol ve Otomasyon) üstlendiği kapsam
Kendi ifadesiyle: **"Robot gövdesini mekanik olarak kuracağım ve kontrol kısmını halledeceğim, başka bir şey yapmayacağım."**
- Gövdenin 3D baskısı Elektrik bölümündeki ekip arkadaşının 3D yazıcısıyla (**Creality CR-10 Max**) yapıldı.
- Bu kişi montajın **bir kısmını** yaptı, **geri kalanını ekip arkadaşlarına devrediyor** (hangi adımların bittiği Bölüm 11'de kullanıcıyla netleştirilmeli).
- Ekip içinde anlaşma: **ESP32 ve motor sürücüyü bu kişi alacak** (aldığı varsayılıyor, Bölüm 3).
- Batarya, BMS, sigorta, acil stop, buck dönüştürücü, şarj istasyonu → **Elektrik**.
- IR alıcılar, IR LED'ler, mesafe sensörü, micro switch'ler bu kişi tarafından alındı ama **istasyonu bulma/yerleşme işini kimin yapacağı netleşmedi.** ⚠️ Şartnamede "istasyona yaklaşma kontrolü" Kontrol ve Otomasyon'un görevleri arasında yazıyor. Ekipte konuşulmalı.

---

## 3. Malzemeler

### 3.1 Alınanlar
| Parça | Adet | Tutar | Kullanım yeri | Not |
|---|---|---|---|---|
| JGB37-520 12V 333 RPM enkoderli redüktörlü DC motor | 2 | 1.278,58 TL | Modül A, tahrik | Dişli oranı ~1:30, mil **6 mm D tipi, eksantrik** (dişli kutusu merkezinden kaçık). Üretici verisi (1:30, 12V): yükte ~0,65 A, sıkışma ~2,4 A, sıkışma torku ~4 kgf·cm. Hall enkoder ~11 PPR motor milinde → teker başına ~1320 sayım (4x quadrature) – **Test C ile doğrulanmalı** |
| MPU6050 (GY-521) | 2 | (fiyat bilinmiyor) | 1 robot (denge), 1 eldiven | |
| TSOP4038 IR alıcı | 3 | 148,20 TL | Modül C, istasyonu bulma | Sürekli IR sinyaline uygun seri (beacon için doğru seçim) |
| LTE-4208 IR LED 5 mm (940 nm) | 4 | 31,24 TL | Modül C, istasyon işaretçisi | 38 kHz'de modüle edilmeli |
| GY-530 (VL53L0X) ToF mesafe sensörü | 1 | 116,24 TL | Modül C, son yaklaşma mesafesi | |
| DC171 micro switch | 2 | 56,50 TL | Modül C, "yerleşti" algılama | |
| **ESP32 WROOM 32D Geliştirme Kartı** (Robotistan, ürün kodu 24198) | 1 | 464,63 TL | Robotun ana kontrol kartı | ⚠️ Satın alındığı varsayılıyor, teyit edilmeli. Pin sayısı (30/38) ve USB tipi kartın üstünden kontrol edilmeli |
| **BTS7960B 40 A motor sürücü kartı** (Robotistan, ürün kodu 11781) | 2 | 532,58 TL | Her motor için bir sürücü | ⚠️ Satın alındığı varsayılıyor. 5–28 V, 20 A sürekli. Lojik VCC'si ESP32'nin **3V3**'üne bağlanacak (5 V'a değil) |
| 3D basılmış gövde parçaları | 1 set | (filament) | Bölüm 4 | Basıldı |

**Ara toplam (bilinen fiyatlar):** ~2.628 TL + MPU6050'ler.

### 3.2 Eldeki ama KULLANILMAYACAK parçalar
- **Sarı TT motor ("BO motor")** ve **sarı 65 mm TT tekerlek**: TT motor bu proje için uygun değil (enkoder yok, güç yetersiz). TT tekerin jantı JGB37'nin 6 mm D miline **takılmaz**. **Ama sarı tekerin siyah kauçuk lastiği**, 3D baskı jantla birlikte kullanılacak (Bölüm 5).

### 3.3 Alınacaklar
| Malzeme | Adet | Kim | Not |
|---|---|---|---|
| M4 dişli çubuk 1 m (4 × 250 mm kesilecek) | 1 | Montaj yapan | Katları bağlıyor |
| M4 somun / M4 pul | ~40 / ~40 | Montaj yapan | |
| M3 × 16 cıvata + somun | 4 + 4 | Montaj yapan | Motor kelepçesi → alt plaka |
| M3 × 20 cıvata + somun | 2 + 2 | Montaj yapan | Kelepçeyi sıkıp motoru tutar |
| M3 × 10 cıvata + somun | ~12 + 12 | Montaj yapan | Kartları plakaya vidalamak (ve ileride sensör paneli) |
| **M3 × 6 setskur (başsız alyan vida) + M3 somun + 1,5 mm alyan** | 2 + 2 + 1 | Montaj yapan | 3D baskı jantı mile sıkmak için (Bölüm 5) |
| Mini breadboard (170 delikli) | 1 | Kontrol | 3V3 ve GND dağıtımı |
| Jumper kablo dişi-dişi 20 cm / dişi-erkek 20 cm | 40'lık / 40'lık | Kontrol | |
| Çift taraflı köpük bant, kablo bağı | 1 / 1 paket | Kontrol | |
| Veri aktaran USB kablo (ESP32'nin girişine uygun) | 1 | Kontrol | |
| 3S Li-ion (3 × 18650) + 3S BMS + yuva | 1 | **Elektrik** | Malzeme tablosunda ~700 TL "alınacak" |
| Sigorta (~5 A) + yuvası, acil stop butonu (22 mm panel tipi), açma/kapama anahtarı | 1'er | **Elektrik** | |
| Buck dönüştürücü 12 V → 5 V (ESP32 VIN için, final sürüm) | 1 | **Elektrik** | |
| CHG/STAT çıkışlı 3S şarj modülü, istasyon besleme adaptörü (~15–19 V), temas pedleri/pogo pin | — | **Elektrik** | Gösterge donanımsal olmalı |
| İlaç kutusu | 1 | ⚠️ Belirsiz | Danışmana sorulmalı (ölçüsü tepsiyi etkiler) |

### 3.4 Malzeme tablosundaki (raporun "2.3.2 Economic feasibility" bölümü) düzeltmeler
- MPU6050 satırı "4 adet mevcut" yazıyor ama **2 adet** alındı.
- Motor satırında 650/1.300 TL yazıyor; gerçek alım **2 adet toplam 1.278,58 TL**.
- ESP32 ve motor sürücü satırları ("mevcut/alınacak?") → bu kişi aldı (yukarıdaki fiyatlarla).
- "Wheel, motor bracket and coupling set" → teker 3D baskı jant + eldeki lastiklerle çözülüyor, ek olarak sadece setskur/somun.
- TSOP4038, IR LED, VL53L0X, micro switch tabloda yoksa "mevcut" olarak eklenmeli.

---

## 4. Mekanik tasarım (3D baskı gövde)

OpenSCAD ile parametrik tasarlandı (`denge_robotu_govde.scad`). Yazıcı Creality CR-10 Max (450 × 450 × 470 mm).

### 4.1 Genel yapı: 4 katlı, M4 dişli çubuklarla bağlı
| Kat | Parça | İçerik |
|---|---|---|
| 1 (en alt) | **Alt plaka** | Altında 2 motor kelepçesi + motorlar, üstünde tam ortada MPU6050 |
| 2 | **Elektronik plaka** | ESP32 (önde ortada), 2 × BTS7960 (arkada sağ/sol), mini breadboard |
| 3 | **Kutu tepsisi** | İlaç kutusu cebi, teker ekseninin tam üstünde |
| 4 (en üst) | **Üst plaka** | Batarya (cırt-cırt kayışla), acil stop deliği (22,5 mm) |

**Ana ölçüler:**
- Plaka: **150 mm (eksen yönü) × 100 mm (ön-arka)**, 5 mm kalınlık.
- Çubuk delikleri: köşelerde, kenardan 8 mm içeride, Ø4,5 mm (M4).
- Kat aralıkları (plakanın üstünden bir sonrakinin altına): **alt→elektronik 60 mm**, **elektronik→tepsi 50 mm**, **tepsi→üst 75 mm**.
- Plaka z konumları (alt plakanın altı = 0): alt 0–5, elektronik 65–70, tepsi 120–125, üst 200–205 mm.
- Motor kelepçesi: iç çap 37,4 mm (JGB37 dişli kutusu 37 mm), 20 mm kalın, yarıklı sıkıştırma kulağı (M3 × 20), düz flanş alt plakaya 2 × M3 × 16 ile bağlanıyor. Kelepçe merkezi plaka merkezinden ±70 mm.
- Motor dişli kutusunun ön yüzü merkezden ±82 mm (plaka kenarından ~7 mm dışarı taşıyor).
- Teker ekseni alt plakanın altından ~26 mm aşağıda (mil eksantrik, aşağı çevrilirse ~33 mm).
- Teker arası toplam genişlik ~22 cm, robot yüksekliği ~30 cm.
- İlaç kutusu cebi varsayılan kutu ölçüsü **90 × 60 × 45 mm** (⚠️ gerçek ölçü bilinmiyor), her kenarda 1,5 mm boşluk, 18 mm duvar, yan duvarlarda parmak oyukları.
- Plakaların ortasında 10 mm aralıklı M3 delik ızgarası (alt plakada 9×5, elektronik plakada 13×7) → kart montajı.
- **Robotun ÖN kenarı:** alt ve elektronik plakada kenara yakın **iki tek delik** olan kenar (ön sensör paneli delikleri, y = −40 mm). Montajda iki plakanın ön kenarı aynı tarafa bakmalı.

**Tasarım kararları (kontrol açısından):**
- Ağırlık merkezi yüksek (batarya en üstte) → devrilme yavaşlar, kontrol kolaylaşır.
- Kütle sağ-sol ve ön-arka simetrik, teker ekseninin üstünde.
- Kutu eksenin tam üstünde → kutu takılınca ağırlık merkezi sadece yukarı-aşağı kayar.
- IMU teker eksenine yakın ve ortada → ivmelenmenin açı ölçümüne etkisi az.
- Dişli çubuk + somun → kat yükseklikleri sonradan ayarlanabilir.

### 4.2 Basılan parçalar
`alt_plaka` ×1, `motor_kelepcesi` ×2, `elektronik_plaka` ×1, `kutu_tepsisi` ×1, `ust_plaka` ×1, `on_sensor_paneli` ×1
(sensör paneli: 3 TSOP4038 için ±25° açılı siper tüpleri, VL53L0X penceresi, 2 micro switch yarığı, temas pedi için M3 delikleri;
alt ve elektronik plaka arasına ön kenara bağlanıyor; **Modül C'yi yapacak kişi kullanacak**).
**Baskı ayarları:** PETG önerilir (235/80 °C), 0,2 mm katman, 4 duvar, %40 gyroid, 5 mm brim, destek gerekmez.

---

## 5. Tekerlek çözümü: 3D baskı jant

Türkiye'deki sitelerde (Robotistan, direnc.net, Motorobit) JGB37'ye doğrudan uyan hazır 65 mm teker bulunamadı.
(Robotistan'da 6 mm altıgen kaplin var ama uyan altıgen yuvalı 65 mm teker yok; 125–140 mm arazi tekerleri var ama bu robot için çok büyük ve ağır.)

**Karar:** Sarı TT tekerlerin **siyah kauçuk lastikleri** (dış çap 65 mm) çıkarılıp **3D baskı jantın** üstüne takılacak.
- Dosya: `jant.scad`, kullanılacak STL: **`jant_lastik_ic_52mm.stl` (2 adet)** + önce **`mil_test.stl`**.
- Jant: lastik oturma çapı 52 mm (lastik iç çapı tahmini; 50 ve 54 mm seçenekleri de var), genişlik 27 mm, kenar dudakları.
- Göbek: Ø22 × 18 mm, **6 mm D şeklinde mil deliği** (Ø6,2, düz yüz mesafesi 5,6 mm), motor tarafında 4 mm disk + 6 kaburga.
- Sabitleme: göbeğin yanından milin düz yüzüne basan **M3 × 6 setskur**, üstten takılan **M3 somun yuvası** (z = 11 mm).
- Baskı: disk (motor tarafı) tablada, destek yok, PETG, 4 duvar, %50 dolgu.
- `mil_test.stl`: 3 halka (1/2/3 çentik = Ø6,1/6,2/6,3). Jant, 1 çentikli toleransa yakın. Mile en iyi oturan halkaya göre `mil_cap`/`mil_duz` ayarlanabilir.

---

## 6. Mekanik montaj adımları

**Aletler:** yıldız tornavida, pense / 7 mm anahtar, cetvel, gerekirse 3,5 / 4,5 mm matkap ucu.

1. **Parçaları tanı:** alt plaka (küçük ızgara, yanlarda kelepçe delikleri, bir kenarda iki yatay yarık), elektronik plaka (büyük ızgara, yanlarda dikey yarıklar).
2. **Delikleri kontrol et:** M3/M4 rahat girmiyorsa matkap ucuyla **elle** çevirerek genişlet.
3. **Dişli çubuğu 4 × 250 mm kes**, uçlarını eğele.
4. **Kelepçeleri bağla:** alt plaka ters; kelepçe flanşı sağ/sol kenardaki iki tek deliğe; M3 × 16 + somun. İki kelepçenin sıkıştırma kulakları aynı yöne. Aşırı sıkma.
5. **Motorları tak:** dişli kutusu halkaya, mil dışarı, ön yüz plakadan ~7 mm dışarı. **Mil aşağıda** olacak şekilde çevir (iki motor aynı). Kelepçeyi **M3 × 20** ile sık (motor elle dönmeyecek kadar). Gevşekse dişli kutusuna bir tur elektrik bandı.
6. **Tekerleri tak:** M3 somunu jant göbeğindeki yuvaya it, lastiği janta geçir, jantı (disk tarafı motora) mile it, ~1 mm boşluk, setskuru milin düz yüzüne sık. Teker sürtmemeli.
7. **Çubuklar:** her köşede plakanın altında ~1 cm; alttan somun+pul, üstten pul+somun.
8. **Elektronik plaka:** alt plakanın üst yüzünden **6 cm** yukarı (dört köşe eşit), ön kenarlar aynı tarafta, pul+somunla sabitle.
9. **Kutu tepsisi ve üst plaka kablolama bitene kadar takılmaz.** Sonra tepsi elektronik plakanın 5 cm, üst plaka tepsinin 7,5 cm üstüne.
10. **Kontrol:** tekerler serbest dönüyor, plakalar yere paralel. Robot bırakılınca düşer, normal.

(Görselli tam anlatım: `Denge_Robotu_Tam_Kilavuz.pdf`, 41 sayfa.)

---

## 7. Elektronik

### 7.1 Kart yerleşimi
- **MPU6050:** alt plakanın **tam ortasına**, çift taraflı köpük bantla. **X oku robotun önüne**, çip yukarı. Pinler **yukarı** lehimli olmalı.
- **ESP32:** elektronik plakanın önüne ortaya, **ters (pinler yukarı)** köpük bantla. Önce üst yüzün fotoğrafı çekilir (pin etiketleri). Alternatif: ESP32 genişletme kartı.
- **2 × BTS7960:** elektronik plakanın arkasında sağ ve sol, soğutucular yukarı, "SOL"/"SAĞ" etiketli (robotun arkasında durup önüne bakarken). Vida ya da ızgaradan geçirilen kablo bağıyla.
- **Mini breadboard:** ESP32'nin yanına; sadece 3V3 ve GND dağıtımı.

### 7.2 Pin tablosu (ESP32 GPIO numaraları)
| ESP32 | Bağlantı |
|---|---|
| 3V3 | Breadboard 3V3 sırası → MPU VCC, 2 enkoder VCC, 2 BTS7960 VCC + R_EN + L_EN |
| GND | Breadboard GND sırası → MPU GND, 2 enkoder GND, 2 BTS7960 GND |
| 21 / 22 | MPU6050 SDA / SCL (I2C, adres 0x68) |
| 32 / 33 | Sol enkoder A (C1) / B (C2) |
| 25 / 26 | Sağ enkoder A (C1) / B (C2) |
| 16 / 17 | Sol BTS7960 RPWM / LPWM |
| 18 / 19 | Sağ BTS7960 RPWM / LPWM |
| 2 | Kart üstü LED (denge aktifken yanar) |
| **İleride (Modül C, kimin yapacağı belirsiz)** | 3 × TSOP4038 → 27, 14, 13 · 2 × micro switch → 4, 23 (INPUT_PULLUP) · VL53L0X → aynı I2C (21/22) · batarya gerilimi → 36 (100k/27k bölücü) |

**Kullanılmayacak pinler:** 0, 12, 15 (açılışı etkiler); 2 sadece LED için. 34–39 sadece giriş, iç pull-up yok.
BTS7960'ların **R_IS, L_IS** pinleri boş.

### 7.3 Motor ve güç bağlantıları
- Her motorun M1 → kendi BTS7960'ının **M+**, M2 → **M−** (vidalı klemens). Ters dönerse kodda düzeltilir.
- JGB37'nin 6 kablosu: M1, M2 (motor), VCC, GND, C1 (A), C2 (B). **Renk değil, karttaki yazıya göre bağla.**
- **Enkoder VCC'si 3V3'e** (5 V'a değil; ESP32 pinleri 5 V'a dayanıklı değil).
- BTS7960 **B+ / B−** → batarya hattı (Elektrik: BMS → sigorta → acil stop → anahtar). Ters bağlamak sürücüyü yakar.
- **Geliştirme sırasında:** ESP32 USB'den (bilgisayar), motorlar bataryadan; GND'ler breadboard üzerinden ortak.
- **Final:** Elektrik bataryadan 5 V üretip ESP32 **VIN**'e bağlar. **USB ve VIN aynı anda bağlanmamalı.**
- 3V3 regülatörü yükü: MPU + 2 enkoder + 2 BTS7960 lojik → yeterli.

---

## 8. Yazılım

### 8.1 Kurulum
- **Arduino IDE 2.x**. Ek kart URL'si: `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
- Boards Manager → **"esp32 by Espressif Systems" 3.x** (kod `ledcAttach(pin, freq, res)` ve `ledcWrite(pin, duty)` kullanıyor; 2.x'te derlenmez).
- Library Manager → **"ESP32Encoder" (Kevin Harrington)**.
- Kart: **"ESP32 Dev Module"**. Port görünmüyorsa CP210x ya da CH340 sürücüsü (karttaki USB çipine göre).
- Seri monitör **115200**, satır sonu **"New Line"**. Yükleme takılırsa BOOT düğmesine basılı tut.

### 8.2 Test sırası (kodlar.zip içinde, her biri ayrı .ino)
| Test | Amaç | Gerekenler | Bulunacak değer |
|---|---|---|---|
| **A_kart_testi** | Kod yükleniyor, seri monitör çalışıyor | USB | — |
| **B_imu_testi** | Eğim açısı, işaret kontrolü, denge açısı | USB + MPU | `IMU_YAN` (0: X oku önde, 1: Y oku önde), `ACI_ISARET`, `GYRO_ISARET`, **denge açısı** |
| **C_enkoder_testi** | Teker elle 1 tur çevrilir | USB + enkoderler | `SOL/SAG_ENC_ISARET`, `TUR_BASINA_SAYIM` (~1320) |
| **D_motor_testi** | Motor yönleri (robot havada!) | + batarya | `SOL/SAG_MOTOR_YON` |
| **E_motor_enkoder_testi** | Motor-enkoder uyumu, ölü bölge otomatik ölçümü | hepsi | `OLU_BOLGE` |
| **F_denge** | Denge kodu | hepsi | Kp, Ki, Kd, Kv, Kx |

**İşaret kuralı (tüm kodlarda):** Robot **öne** yatınca açı **pozitif**, gyro hızı **pozitif**; "ileri" PWM'de tekerin üstü robotun önüne döner; ileri dönüşte enkoder **artar**.

### 8.3 Denge kodu (F_denge) yapısı
- **200 Hz** döngü (5 ms), `micros()` ile.
- MPU6050 doğrudan register okumasıyla (kütüphane yok): DLPF ~44 Hz, gyro ±250 °/s (131 LSB/°/s), ivme ±2 g. Açılışta 3 s gyro ofset kalibrasyonu (robot hareketsiz).
- **Tamamlayıcı filtre**, α = 0,98: `aci = α(aci + gyro·dt) + (1−α)·atan2(−ax, az)`.
- **PID (eğim):** `cikis = Kp·hata + Ki·∫hata + Kd·gyroHiz`, `hata = aci − (hedefAci + disHedef)`, integral ±40 sınırlı.
- **Dış döngü (50 Hz):** enkoderlerden konum (cm) ve süzülmüş hız (cm/s); `disHedef = −(Kv·hiz + Kx·konum)`, ±8° sınırlı.
- **Motor çıkışı:** ölü bölge telafisi (`OLU_BOLGE + |u|`), `maxPwm` sınırı (başta 130), 20 kHz PWM, 8 bit.
- **Güvenlik:** motorlar açılışta KAPALI (`a` komutuyla açılır); denge, açı hedefe ±3° yaklaşınca başlar; ±35°'yi geçerse motorlar durur.
- **Seri komutlar:** `a` motor aç/kapat · `o` şu anki açıyı denge açısı yap · `p/i/d <değer>` · `t <açı>` · `v/x <değer>` · `m <pwm>` · `g` canlı veri (Seri Çizici) · `r` konum sıfırla · `s` ayarları göster.
- ⚠️ **Kodlar gerçek ESP32'de denenmedi.** Sadece taklit (mock) başlık dosyalarıyla C++ sözdizimi kontrol edildi. İlk derlemede küçük düzeltmeler gerekebilir.

---

## 9. PID ayar rehberi (özet)
1. Robot yatık + reset (kalibrasyon) → dik tut → `o` → `p 15`, `d 0.5` → `a`. Öne yatırınca tekerler **öne** dönmeli; ters ise hemen `a` ve Test B/D'ye dön.
2. **Kp:** 5'er artır; hızlı sert salınım başladığı değerin %20 altı.
3. **Kd:** 0,3'ten 0,2'şer artır; salınım söner, çok artarsa titreme/vızıltı.
4. **Ki:** yavaş kayma varsa 0,5'ten başla; büyük yavaş salınımda azalt.
5. `m 200` → `m 255`.
6. **Dış döngü:** `r`, `v 0.03` (robot daha hızlı kaçıyorsa işaret ters: `v -0.03`), sonra `x 0.01`.
7. Kutulu durumda `o` ile denge açısını yeniden al, tekrar dene.
8. İyi değerleri `s` ile göster, kodun "3) KONTROL AYARLARI" kısmına yaz, yeniden yükle (reset seri ayarları siler).
9. **Sonraki aşama (henüz yazılmadı):** 1 m ileri/geri + 3 s dur, 0,5 m eldiven komutları, 90° dönüş (enkoder farkıyla yön kontrolü), istasyona IR ile yaklaşma, eldiven komutlarının kablosuz alınması, telefona 1 Hz telemetri.

---

## 10. Diğer modüller için notlar (konuşmada verilen öneriler)

**Modül C · Şarj istasyonu (Elektrik + yaklaşma kontrolü):**
- Robotun **önü** istasyona baksın; IR alıcılar, VL53L0X, temas pedleri, micro switch'ler hep ön yüzde (ön sensör paneli bunun için tasarlandı).
- **"Motorlar durur" şartı:** iki tekerli robot motor durunca devrilir → istasyon robotu **mekanik olarak tutmalı** (V şeklinde yönlendirici + yuva; V küçük hizalama hatalarını da düzeltir). Temas pedi ve micro switch yüksekliği istasyondakilerle aynı olmalı.
- **IR yöntemi:** istasyondaki LED'leri sol/sağ iki grup yapıp farklı kod göndermek (Roomba yöntemi): iki kod birlikte görülüyorsa robot ortada. LED'ler 38 kHz modüle (küçük MCU ya da 555). VL53L0X'in 940 nm darbeleri TSOP'ları nadiren etkileyebilir.
- Şarj göstergesi şarj entegresinin **CHG/STAT** pininden.
- ⚠️ "Robot çekilir" adımında robotu jürinin mi çekeceği, robotun kendisinin mi ayrılacağı belirsiz (otomatik ayrılma ek özellik). Danışmana sorulmalı.

**Modül B · Eldiven:** ikinci MPU6050 + küçük bir ESP32 (ESP32-C3 mini yeterli) + Li-po + şarj modülü. Robot tarafı alıcı bu ESP32'de (ESP-NOW ya da Bluetooth uygun). Tepki ≤ 2 s.

**Modül D · Mobil uygulama:** robottan 1 Hz şarj yüzdesi + eğim açısı (Wi-Fi ya da BLE). Kamera ile hareket/yön tespiti için robota ArUco marker ya da renkli işaret koymak işi kolaylaştırır. Rapor değiştirilemez olmalı.

**Raspberry Pi hibesi:** Pi 1/2'nin Wi-Fi/Bluetooth'u yok, Linux gerçek zamanlı değil → denge için ESP32 kullanılıyor. Pi gerekli değil.

---

## 11. Mevcut durum (⚠️ kullanıcıyla birlikte doldurulmalı)
Belgeyi hazırlayan kişi montajın "bir kısmını" yaptı. Aşağıdakilerin hangisinin bittiğini yeni kişiye sor:

- [ ] Gövde parçaları basıldı (✓ biliniyor: alt plaka ve elektronik plaka kesin basıldı, fotoğrafı var)
- [ ] Mil test parçası ve 2 jant basıldı
- [ ] Hırdavat alındı (M4 çubuk/somun/pul, M3 vidalar, setskur)
- [ ] Motor kelepçeleri alt plakaya bağlandı
- [ ] Motorlar kelepçelere takıldı (mil aşağıda)
- [ ] Tekerler takıldı
- [ ] Çubuklar + elektronik plaka takıldı
- [ ] MPU6050, ESP32, BTS7960'lar, breadboard yerleştirildi
- [ ] Kablolama yapıldı
- [ ] Arduino IDE kuruldu
- [ ] Test A / B / C / D / E yapıldı (değerler kayıt tablosuna yazıldı)
- [ ] Batarya hattı (Elektrik) hazır
- [ ] İlk denge denemesi
- [ ] Kutu tepsisi ve üst plaka takıldı

**Değer kayıt tablosu (testlerden):** IMU_YAN = __ · ACI_ISARET = __ · GYRO_ISARET = __ · denge açısı = __ ·
SOL/SAG_ENC_ISARET = __/__ · TUR_BASINA_SAYIM = __ · SOL/SAG_MOTOR_YON = __/__ · OLU_BOLGE = __ · TEKER_CAPI_CM = __ ·
Kp/Ki/Kd = __ · Kv/Kx = __

---

## 12. Açık sorular ve riskler
1. ⚠️ **İlaç kutusunun gerçek ölçüsü** bilinmiyor (tepsi 90×60×45 mm'ye göre). Kim sağlayacak? Danışmana sorulmalı. Farklıysa `kutu_x/y/z` değişip tepsi yeniden basılır.
2. ⚠️ Şartnamede eldiven ileri/geri **0,5 m**, mobil uygulama tablosunda yönlendirme başarı ölçütü **0,8–1,2 m**. Tutarsız; danışmana sorulmalı.
3. ⚠️ Şarj doğrulamasında "robot çekilir" adımını kim yapıyor?
4. ⚠️ İstasyona yaklaşma kontrolünü kimin yapacağı netleşmedi.
5. ⚠️ Kodlar gerçek donanımda test edilmedi.
6. ⚠️ ESP32 ve BTS7960'ların alındığı varsayıldı; ESP32'nin pin sayısı ve USB tipi kontrol edilmeli.
7. ⚠️ Jant 52 mm lastik iç çapı tahminine göre (lastik dış çapı 65 mm ölçüldü). Oturmazsa 50/54 mm sürümleri var.
8. JGB37 dişlilerinde boşluk (backlash) var → dik konum civarında küçük salınım olabilir.
9. BTS7960 kartları büyük (50×50×43 mm); elektronik kat 50 mm, sığıyor ama sıkışık.
10. Kritik yol: **ilk dengenin 4.–6. haftada çalışması.** Ö5 (20 puan) bütün modüllerin birlikte güvenilir çalışmasını istiyor → güvenilirlik hızdan önemli.

---

## 13. Dosya listesi (konuşmada üretilenler)
| Dosya | İçerik |
|---|---|
| `2026-2027_Güz_ÇDTP_Tanıtım.pdf` | Resmi proje şartnamesi (19 slayt) |
| `denge_robotu_govde_v1.zip` | Gövde STL'leri + `denge_robotu_govde.scad` + `BASKI_REHBERI.txt` + önizlemeler |
| `jant_52mm.zip` | `jant_lastik_ic_52mm.stl`, `mil_test.stl`, `BASKI_VE_MONTAJ.txt` |
| `jant_dosyalari.zip` | 50/52/54 mm jantlar + `jant.scad` |
| `kodlar.zip` | A–E test kodları + F_denge.ino |
| `Denge_Robotu_Tam_Kilavuz.pdf` | 41 sayfalık görselli adım adım kılavuz (montaj, kablolama şemaları, kurulum, testler, ayar, sorun giderme) |
| `Denge_Robotu_Adim1_Mekanik_Montaj.pdf` | Sadece mekanik montaj (8 sayfa) |
| `robot_bitmis_hali.png` | Montaj bitince robotun görünümü (3 açı) |

---

## EK: F_denge.ino (denge kodunun tamamı)

```cpp
// ============================================================
//  F - DENGE KODU (Iki tekerlekli kendini dengeleyen robot)
//  Kontrol: Tamamlayici filtre + PID (egim) + dis dongu (hiz/konum)
//  Gerekli kutuphane: ESP32Encoder
//  Seri monitor hizi: 115200  (satir sonu: "Yeni Satir" / Newline)
//
//  SERI MONITOR KOMUTLARI (yaz + Enter):
//    a        -> motorlari AC / KAPAT (baslangicta KAPALI)
//    o        -> su anki aciyi denge acisi yap (robotu dengede tutarken)
//    p 20     -> Kp = 20          i 0.5 -> Ki = 0.5      d 0.8 -> Kd = 0.8
//    t 1.5    -> denge acisi = 1.5 derece
//    v 0.05   -> Kv (hiz geri beslemesi)   x 0.02 -> Kx (konum geri beslemesi)
//    m 180    -> en buyuk PWM siniri
//    g        -> canli veri yazdirmayi ac/kapat (Seri Cizici icin)
//    r        -> konumu sifirla
//    s        -> butun ayarlari goster
// ============================================================
#include <Wire.h>
#include <ESP32Encoder.h>

// =============== 1) PINLER =====================================
const int SDA_PIN = 21, SCL_PIN = 22;
const int SOL_ENC_A = 32, SOL_ENC_B = 33;
const int SAG_ENC_A = 25, SAG_ENC_B = 26;
const int SOL_RPWM = 16, SOL_LPWM = 17;
const int SAG_RPWM = 18, SAG_LPWM = 19;
const int LED_PIN = 2;

// =============== 2) TESTLERDEN GELEN DEGERLER ==================
const int   IMU_YAN        = 0;     // Test B
const float ACI_ISARET     = 1.0;   // Test B
const float GYRO_ISARET    = 1.0;   // Test B
const int   SOL_ENC_ISARET = 1;     // Test C / E
const int   SAG_ENC_ISARET = 1;     // Test C / E
const float TUR_BASINA_SAYIM = 1320;// Test C (bir teker turu)
const int   SOL_MOTOR_YON  = 1;     // Test D
const int   SAG_MOTOR_YON  = 1;     // Test D
const int   OLU_BOLGE      = 30;    // Test E
const float TEKER_CAPI_CM  = 6.5;   // tekerinin capi (cm)

// =============== 3) KONTROL AYARLARI ===========================
// (Seri monitorden degistirilebilir. Iyi degerleri bulunca buraya yaz.)
float Kp = 0.0;
float Ki = 0.0;
float Kd = 0.0;
float hedefAci = 0.0;      // denge acisi (Test B'de olctugun)
float Kv = 0.0;            // dis dongu: hiz
float Kx = 0.0;            // dis dongu: konum
float maxPwm = 130;        // ilk denemeler icin sinirli. Sonra 255'e cikar.
const float DUSME_ACISI = 35;   // bundan fazla egilirse motorlar durur
const float BASLAMA_PAYI = 3;   // robot dengeye bu kadar yaklasinca motorlar devreye girer
const float ALFA = 0.98;        // tamamlayici filtre
const float DIS_SINIR = 8;      // dis dongunun ekleyebilecegi en buyuk aci
const unsigned long DONGU_US = 5000;   // 5 ms = 200 Hz
// ===============================================================

const uint8_t MPU_ADRES = 0x68;
ESP32Encoder solEnc, sagEnc;

float aci = 0, gyroHiz = 0, gyroOfset = 0;
float integral = 0, cikis = 0;
float konumCm = 0, hizCm = 0, sonKonum = 0, disHedef = 0;
bool motorIzni = false;   // "a" komutuyla acilir
bool aktif = false;       // robot su an dengeleniyor mu
bool canliVeri = false;
unsigned long sonDongu = 0, sonYazma = 0;
int sayac = 0;
String komut = "";

// ---------------- MPU6050 ----------------
void mpuYaz(uint8_t reg, uint8_t deger) {
  Wire.beginTransmission(MPU_ADRES); Wire.write(reg); Wire.write(deger); Wire.endTransmission();
}
int16_t oku16() {
  int16_t yuksek = Wire.read(); int16_t dusuk = Wire.read();
  return (int16_t)((yuksek << 8) | (dusuk & 0xFF));
}
bool mpuOku(float &ax, float &ay, float &az, float &gx, float &gy) {
  Wire.beginTransmission(MPU_ADRES); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADRES, (uint8_t)14) != 14) return false;
  ax = oku16(); ay = oku16(); az = oku16(); oku16();
  gx = oku16(); gy = oku16(); oku16();
  return true;
}
float ivmeAcisi(float ax, float ay, float az) {
  float ileri = (IMU_YAN == 0) ? ax : ay;
  return ACI_ISARET * atan2(-ileri, az) * 57.2958;
}
float hamGyroHizi(float gx, float gy) {
  float g = (IMU_YAN == 0) ? gy : -gx;
  return GYRO_ISARET * g / 131.0;
}

// ---------------- MOTORLAR ----------------
void tekMotor(int rpwm, int lpwm, int deger) {
  deger = constrain(deger, -255, 255);
  if (deger >= 0) { ledcWrite(rpwm, deger); ledcWrite(lpwm, 0); }
  else            { ledcWrite(rpwm, 0);     ledcWrite(lpwm, -deger); }
}
// Kontrol cikisini PWM'e cevirir: olu bolgeyi atlar, siniri uygular
int pwmYap(float u) {
  if (fabs(u) < 0.5) return 0;
  float m = OLU_BOLGE + fabs(u);
  if (m > maxPwm) m = maxPwm;
  return (u > 0) ? (int)m : -(int)m;
}
void motorSur(float sol, float sag) {
  tekMotor(SOL_RPWM, SOL_LPWM, SOL_MOTOR_YON * pwmYap(sol));
  tekMotor(SAG_RPWM, SAG_LPWM, SAG_MOTOR_YON * pwmYap(sag));
}
void motorDurdur() {
  tekMotor(SOL_RPWM, SOL_LPWM, 0);
  tekMotor(SAG_RPWM, SAG_LPWM, 0);
}

// ---------------- ENKODERLER ----------------
float ortalamaKonumCm() {
  float s = SOL_ENC_ISARET * (float)solEnc.getCount();
  float r = SAG_ENC_ISARET * (float)sagEnc.getCount();
  return ((s + r) / 2.0) / TUR_BASINA_SAYIM * PI * TEKER_CAPI_CM;
}
void konumSifirla() {
  solEnc.clearCount(); sagEnc.clearCount();
  konumCm = 0; sonKonum = 0; hizCm = 0; disHedef = 0;
}

// ---------------- SERI KOMUTLAR ----------------
void ayarlariGoster() {
  Serial.println("------ AYARLAR ------");
  Serial.print("Kp="); Serial.print(Kp, 2); Serial.print("  Ki="); Serial.print(Ki, 2);
  Serial.print("  Kd="); Serial.println(Kd, 3);
  Serial.print("Denge acisi (t)="); Serial.print(hedefAci, 2);
  Serial.print("  Kv="); Serial.print(Kv, 3); Serial.print("  Kx="); Serial.println(Kx, 3);
  Serial.print("maxPwm="); Serial.print(maxPwm, 0);
  Serial.print("  motorlar="); Serial.println(motorIzni ? "ACIK" : "KAPALI");
  Serial.print("Su anki aci="); Serial.println(aci, 2);
  Serial.println("---------------------");
}
void komutIsle(String k) {
  k.trim();
  if (k.length() == 0) return;
  char c = k.charAt(0);
  float deger = k.substring(1).toFloat();
  switch (c) {
    case 'a': motorIzni = !motorIzni; aktif = false; motorDurdur();
              if (motorIzni) Serial.println(">> Motorlar ACIK. Robotu dengeye getir.");
              else           Serial.println(">> Motorlar KAPALI.");
              break;
    case 'o': hedefAci = aci;
              Serial.print(">> Denge acisi = "); Serial.println(hedefAci, 2); break;
    case 'p': Kp = deger; Serial.print(">> Kp = "); Serial.println(Kp, 2); break;
    case 'i': Ki = deger; integral = 0; Serial.print(">> Ki = "); Serial.println(Ki, 2); break;
    case 'd': Kd = deger; Serial.print(">> Kd = "); Serial.println(Kd, 3); break;
    case 't': hedefAci = deger;
              Serial.print(">> Denge acisi = "); Serial.println(hedefAci, 2); break;
    case 'v': Kv = deger; Serial.print(">> Kv = "); Serial.println(Kv, 3); break;
    case 'x': Kx = deger; Serial.print(">> Kx = "); Serial.println(Kx, 3); break;
    case 'm': maxPwm = constrain(deger, 0, 255);
              Serial.print(">> maxPwm = "); Serial.println(maxPwm, 0); break;
    case 'g': canliVeri = !canliVeri; break;
    case 'r': konumSifirla(); Serial.println(">> Konum sifirlandi"); break;
    case 's': ayarlariGoster(); break;
    default:  Serial.println("Bilinmeyen komut. Komut listesi kodun en ustunde.");
  }
}
void seriOku() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { komutIsle(komut); komut = ""; }
    else komut += c;
  }
}

// ---------------- KURULUM ----------------
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  ledcAttach(SOL_RPWM, 20000, 8); ledcAttach(SOL_LPWM, 20000, 8);
  ledcAttach(SAG_RPWM, 20000, 8); ledcAttach(SAG_LPWM, 20000, 8);
  motorDurdur();

  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  solEnc.attachFullQuad(SOL_ENC_A, SOL_ENC_B);
  sagEnc.attachFullQuad(SAG_ENC_A, SAG_ENC_B);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  mpuYaz(0x6B, 0x00); mpuYaz(0x1A, 0x03); mpuYaz(0x1B, 0x00); mpuYaz(0x1C, 0x00);
  delay(100);

  float ax, ay, az, gx, gy;
  if (!mpuOku(ax, ay, az, gx, gy)) {
    Serial.println("HATA: MPU6050 bulunamadi! Kablolari kontrol et.");
    while (true) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(100); }
  }
  Serial.println("Gyro kalibrasyonu: 3 saniye robota DOKUNMA...");
  float toplam = 0; int n = 0;
  unsigned long bas = millis();
  while (millis() - bas < 3000) {
    if (mpuOku(ax, ay, az, gx, gy)) { toplam += hamGyroHizi(gx, gy); n++; }
    delay(3);
  }
  gyroOfset = toplam / n;
  mpuOku(ax, ay, az, gx, gy);
  aci = ivmeAcisi(ax, ay, az);
  konumSifirla();
  Serial.println("Hazir. Motorlar KAPALI. Acmak icin 'a' yaz.");
  ayarlariGoster();
  sonDongu = micros();
}

// ---------------- ANA DONGU ----------------
void loop() {
  seriOku();

  unsigned long simdi = micros();
  if (simdi - sonDongu < DONGU_US) return;
  float dt = (simdi - sonDongu) / 1000000.0;
  sonDongu = simdi;

  // 1) Egim acisini hesapla (tamamlayici filtre)
  float ax, ay, az, gx, gy;
  if (!mpuOku(ax, ay, az, gx, gy)) return;
  gyroHiz = hamGyroHizi(gx, gy) - gyroOfset;
  aci = ALFA * (aci + gyroHiz * dt) + (1 - ALFA) * ivmeAcisi(ax, ay, az);

  // 2) Dis dongu: 50 Hz'de hiz ve konumdan hedef aciyi kaydir
  if (++sayac >= 4) {
    sayac = 0;
    konumCm = ortalamaKonumCm();
    float yeniHiz = (konumCm - sonKonum) / (dt * 4);
    sonKonum = konumCm;
    hizCm = 0.7 * hizCm + 0.3 * yeniHiz;
    disHedef = constrain(-(Kv * hizCm + Kx * konumCm), -DIS_SINIR, DIS_SINIR);
  }

  // 3) Guvenlik ve baslatma
  if (!motorIzni) { motorDurdur(); aktif = false; }
  else if (!aktif) {
    motorDurdur();
    if (fabs(aci - hedefAci) < BASLAMA_PAYI) {      // robot dik tutuldu -> basla
      aktif = true; integral = 0; konumSifirla();
      Serial.println(">> DENGE BASLADI");
    }
  } else if (fabs(aci - hedefAci) > DUSME_ACISI) {   // dustu -> dur
    aktif = false; motorDurdur();
    Serial.println(">> DUSTU, motorlar durdu. Robotu tekrar dik tut.");
  }

  // 4) PID
  if (aktif) {
    float hata = aci - (hedefAci + disHedef);
    integral = constrain(integral + hata * dt, -40, 40);
    cikis = Kp * hata + Ki * integral + Kd * gyroHiz;
    motorSur(cikis, cikis);
  } else {
    cikis = 0;
  }
  digitalWrite(LED_PIN, aktif);

  // 5) Canli veri (Araclar > Seri Cizici ile grafik olarak izlenebilir)
  if (canliVeri && millis() - sonYazma > 50) {
    sonYazma = millis();
    Serial.print("aci:");      Serial.print(aci, 2);
    Serial.print(" hedef:");   Serial.print(hedefAci + disHedef, 2);
    Serial.print(" cikis:");   Serial.print(cikis / 10.0, 2);
    Serial.print(" konum:");   Serial.print(konumCm, 1);
    Serial.print(" hiz:");     Serial.println(hizCm / 10.0, 2);
  }
}
```
