# BLM4991 (ÇDTP) Grup 104 — İki Tekerlekli Ev İçi Hasta Destek Robotu

**YTÜ Elektrik-Elektronik Fakültesi · 2026–2027 Güz · Danışman: Doç. Dr. Sakip Önder**  
**Kapsam:** WP4 (Kablosuz Haberleşme, Eldiven Elektroniği, BLE v1, Güvenlik) + Devralınan Core 1 `200 Hz` Denge PID & Hareket Kontrolü *(Salih Furkan Aydın — EHM)*

> Bu depo, projenin **22 Aralık 2026** itibarıyla doğrulanmış donanım/yazılım durumunu, tüm kaynak kodlarını, adım adım kurulum ve kalibrasyon adımlarını, yaşanmış arızaların çözümlerini ve kalan işleri **hiçbir ayrıntıyı atlamadan** ekip arkadaşlarına devretmek amacıyla hazırlanmıştır.

> **Hızlı El Kitabı (PDF):** Tüm devre/bağlantı şemaları, pin haritaları, `3S` güç/BMS, eldiven, kalan sensörler, `38 kHz` şarj istasyonu, PID şeması ve `CDTP-PID` web panel bilgileri tek dosyada: **[BLM4991_Sistem_ve_Baglanti_El_Kitabi.pdf](BLM4991_Sistem_ve_Baglanti_El_Kitabi.pdf)** *(14 sayfa, v2.0 — 22.12.2026)*.

---

## 1. Hızlı Durum Özeti (`Ö1`–`Ö5`)

| Modül | Başlık | Durum (22.12.2026) | Kanıt / Not |
| :--- | :--- | :--- | :--- |
| **Ö1** | Denge ve Hareket (`200 Hz` PID + `K_yaw`) | **Doğrulandı (Çekirdek)** | `44 sn` kablosuz statik denge + `6–7` kez `±10°+` itme toparlanması + `77 sn` odada düz gidiş/180° dönüş/durma videosu |
| **Ö2** | Giyilebilir Eldiven Komutu (`ESP-NOW`) | **Haberleşme Doğrulandı, Canlı Sürüş Aşamasında** | `3864/3864` paket (`%0,00` kayıp), ort. `13.9 ms` / max `53 ms` RTT; klasik ESP32 eldiven ↔ `robot_esp32.ino` `20 Hz` ACK aktif |
| **Ö3** | Otomatik Şarj İstasyonu (`IR` + `ToF` + Dock) | **Kalan İş** | `TSOP4038`, `VL53L0X`, `DC171` (dock), `GPIO34` şarj algılama, `38 kHz NE555 + LTE-4208` ve V-yuva henüz bağlanmadı |
| **Ö4** | Mobil İzleme (`BLE v1`, `CDTP-ROBOT`) | **Entegrasyon Doğrulandı** | `1 Hz` `16 B` binary telemetri (`TelemetryCodec` 1:1), max kopma `~1.2 s ≤ 2.0 s`; `CDTP-Izleme-0.3.0` APK ile canlı sürüş testi sıradaki adım |
| **Ö5** | İlaç Kutusu Taşıma & Bütünleşik Görev | **Kalan İş** | `DC171` kutu sensörü (`GPIO13`), `5A` motor sigortası, kablo toplama ve 4 tekrar tam görev provası bekliyor |

---

## 2. Kritik Tarihler

- **25 Aralık 2026 (Cuma), `23:59` *(OBS: `17:00`)*:** ÇDTP Sonuç Raporu PDF (`%30`) + Danışmana Sunum (`Doç. Dr. Sakip Önder`)
- **06 Ocak 2027 (Çarşamba), `09:00–12:00`:** ÇDTP Proje Pazarı — Canlı `5×20 = 100` puan kabul testi (`%40`, **ZORUNLU**)

---

## 3. Depo Haritası

```text
blm4991-cdtp-repo/
├── README.md                              # Ana giriş ve hızlı başlangıç
├── BLM4991_Sistem_ve_Baglanti_El_Kitabi.pdf # 14 sf. güncel (v2.0, 22.12) SVG bağlantı şemalı PDF el kitabı
├── .gitignore                             # Derleme / IDE / OS geçici dosyaları
├── rapor/
│   └── BLM4991_SALIH_CALISMA_RAPORU.md    # 25 Aralık Sonuç Raporu için tam teknik rapor
├── docs/
│   ├── 01_DONANIM_VE_PIN_HARITASI.md      # Robot & Eldiven pin haritaları, güç/BMS/MP1584/Acil Stop şeması
│   ├── 02_YAZILIM_MIMARISI_VE_KODLAR.md   # Core 0/1, ESP-NOW, BLE v1, PID + K_yaw + 2 aşamalı fren, NVS & Web Panel
│   ├── 03_KURULUM_VE_TEST_REHBERI.md      # Arduino IDE (Huge APP 3MB!), kalibrasyon sabitleri, yükleme ve test sırası
│   ├── 04_KRONOLOJI_VE_SORUN_GIDERME.md   # 08–22.12 kronoloji, test metrikleri ve yaşanmış arıza/çözüm kataloğu
│   └── 05_KALAN_ISLER_VE_EKIP_DEVIR.md    # Kalan sensörler, şarj istasyonu, güvenlik ve ekip bazlı görev listesi
├── firmware/
│   ├── robot_esp32/                       # Ana entegre Robot firmware (ESP-NOW + BLE v1 + Web/NVS + 200 Hz PID)
│   │   ├── config.h                       # Tüm pinler, kilit bayrakları ve PID/hareket sabitleri
│   │   ├── protokol.h                     # Ortak 9B/6B ESP-NOW + 16B BLE v1 paketleri ve CRC-8
│   │   ├── shared_state.h                 # Core 0 ↔ Core 1 mutex korumalı durum sözleşmesi
│   │   ├── robot_esp32.ino                # Çift çekirdek ana yazılım
│   │   └── diagram.json                   # Wokwi sanal test şeması
│   ├── eldiven_esp32/                     # Eldiven firmware (klasik ESP32 & ESP32-C3 çift destekli)
│   │   ├── eldiven_esp32.ino              # 50 Hz IMU WP5 sınıflandırma + 20 Hz ESP-NOW TX + ACK RTT
│   │   ├── protokol.h                     # robot_esp32/protokol.h ile birebir özdeş
│   │   └── diagram.json                   # Wokwi sanal eldiven şeması
│   ├── denge_pid_ayar/
│   │   └── denge_pid_ayar.ino             # Bağımsız RC kumandalı + canlı grafikli PID ayar aracı
│   └── donanim_test/
│       └── donanim_test.ino               # Ek kütüphanesiz Test B–E donanım kalibrasyon kodu
└── referans/
    ├── ble-protokol.md                    # BLM ekibi BLE Protokolü v1 kesin sözleşmesi
    ├── PROJE_DEVIR_BELGESI.md             # KOM (Yağız) orijinal devir belgesi (şasi/jant/şartname)
    └── BLM4991_Baglanti_El_Kitabi.pdf     # 18.12 tarihli ilk sürüm PDF el kitabı (arşiv referansı)
```

---

## 4. 60 Saniyede Hızlı Başlangıç

1. **Robot Firmware (`firmware/robot_esp32/robot_esp32.ino`):**
   - **Önce Acil Stop'a bas (veya `VIN` kablosunu çek)** — `MP1584 5.00 V` ile PC USB aynı anda **bağlanmaz**.
   - Arduino IDE: **`ESP32 Dev Module`** · **`Partition Scheme: Huge APP (3MB No OTA/1MB SPIFFS)`**.
   - Kütüphaneler: `esp32 by Espressif 3.3.12` + `NimBLE-Arduino 2.x`.
   - Canlı açı/PID ayarı için Wi-Fi: **`CDTP-PID`** (şifre: `12345678`) → **`http://192.168.4.1`** *(ESP-NOW ve BLE ile aynı `Kanal 1`'de eşzamanlı çalışır)*.
2. **Eldiven Firmware (`firmware/eldiven_esp32/eldiven_esp32.ino`):**
   - Arduino IDE: **`ESP32 Dev Module`** · **`Default 4MB`** *(klasik ESP32: `SDA=GPIO21`, `SCL=GPIO22`, `ENABLE_CALIB_BTN=0`)*.
   - Açılışta `0.5 sn` sabit tut → `[WP5] Notr konum onaylandi` → robotla `20 Hz` `ACK` akar.
3. **Mobil Uygulama (`CDTP-Izleme-0.3.0-arm64.apk`):**
   - Android 13+ (`minSdk 33`) telefonla **`CDTP-ROBOT`** (`4c1d0001-7a5e-4c8b-9e10-cd7b20261040`) cihazına bağlan.

---

## 5. Ekip ve İletişim Özeti (Grup 104)

| Bölüm / İsim | Ana Sorumluluk |
| :--- | :--- |
| **Salih Furkan Aydın (EHM)** | WP4 (Eldiven elektroniği, ESP-NOW, BLE v1, güvenlik) + devralınan Core 1 `200 Hz` PID ve hareket kontrolü |
| **Yağız Gülsen (KOM)** | İlk şasi/3D baskı tasarımı (`denge_robotu_govde.scad`, `jant_52mm`), başlangıç referans şablonları (`12.12`'de parçaları devretti) |
| **Esma & Oussama (BME)** | WP5 eldiven sensör yerleşimi, hareket sınıflandırma algoritması ve ergonomi (kutu/eldiven CAD devam ediyor) |
| **Yiğit Tan (ELM)** | WP2 & WP6 batarya/güç mimarisi, `5A` sigorta, otomatik şarj istasyonu güç/kontak katı |
| **Ahmet Nuri & Ömerhan (BLM)** | WP7 Kotlin Android uygulaması (`CDTP-Izleme` v0.2.1/v0.3.0), BLE v1, ArUco kamera takibi, SHA-256 rapor |

---

## 6. Önemli Güvenlik Kuralları (Değiştirmeden Önce Oku!)

- **`VIN` (`MP1584 5.00 V`) ile PC USB'yi aynı anda ASLA takma.**
- **Acil Stop** mutlaka **`BMS P+` (`+12V`)** hattını **`NC`** kontaklarıyla keser; **`GND` (`BMS P-`)** kesilmez.
- **Yedek Robot `ESP32-WROOM-32D` YOKTUR.** Kablolamadan önce `3V3 ↔ GND` kısa devre kontrolü yap.
- **Eldiven `400 mAh` Li-Po uyarısı:** `HW-373` (`TP4056`) üzerindeki `R3` direnci fabrika çıkışında `122` (`1.2 kΩ = 1 A`)'dir. `R3 ≥ 4.7 kΩ` yapılmadan veya `1000+ mAh` pile geçilmeden `USB-C` ile şarja takılmaz.
- **Motor akımı breadboard'dan geçirilmez** — `B+/B-` dağıtımı `BTS7960B` yeşil vidalı klemenslerinden yapılır.
- **Pil yuvası:** Düşüşte piller yerinden çıkıp BMS'i korumaya alabiliyor; pil yuvasını sıkı bant/cırt-cırtla sabitle.
