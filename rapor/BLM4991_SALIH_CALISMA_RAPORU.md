# BLM4991 (ÇDTP) Grup 104 — Teknik Çalışma, Doğrulama ve Devir Raporu

- **Proje:** İki Tekerlekli Ev İçi Hasta Destek Robotu *(Giyilebilir Komut · Otomatik Şarj · Mobil Değerlendirme)*
- **Kurum:** Yıldız Teknik Üniversitesi, Elektrik-Elektronik Fakültesi — `2026–2027 Güz`
- **Danışman:** Doç. Dr. Sakip Önder
- **Raporu Hazırlayan:** Salih Furkan Aydın *(EHM — `22014094`, WP4 + Core 1 PID Devralma)*
- **Tarih:** `22 Aralık 2026`

> Bu rapor, `25 Aralık 2026` ÇDTP Sonuç Raporu'nun **WP4 (Kablosuz Haberleşme, Eldiven Elektroniği, Güvenlik)** ve **WP3 (200 Hz Denge PID & Hareket Kontrolü)** bölümleri için doğrulanmış ölçümler, mimari kararlar ve kalan iş planını eksiksiz özetler.

---

## 1. Kapsam ve Sorumluluk Gelişimi

Proje başında **WP4** (eldiven elektroniği, `ESP-NOW` kablosuz bağlantı, `1 Hz` `BLE` telemetri ve güvenlik sınırları) üstlenilmiştir. `12 Aralık 2026`'da robot mekanik/elektronik parçalarının devralınmasının ardından `19 Aralık 2026` itibarıyla **Core 1 `200 Hz` denge PID, yön kilidi (`K_yaw`) ve hareket kontrolü** geliştirme ve kalibrasyon çalışmaları da Salih Furkan Aydın tarafından yürütülmüştür.

---

## 2. Sistem Mimarisi ve Tasarım Kararları

### 2.1 Donanım ve Pin Standardizasyonu
- **Robot:** `ESP32-WROOM-32D` (`38-pin Micro-USB`, `MAC: A4:F0:0F:77:94:80`), `2× BTS7960B (HW-039)`, `2× JGB37-520` enkoderli motor (`1:30`, `Ø65 mm` lastik, teker merkezleri arası `19.5 cm`), `MPU6050 (GY-521, 0x68)`.
- **Pin Çakışması Düzeltmesi:** Başlangıç referans şablonlarında motor PWM (`16/17`, `18/19`) ve sabit `3V3` motor enable kullanıldığından yazılımla motor kesme ve `GPIO18` dock switch mümkün değildi. Tüm sistem `config.h` pin haritasına (`27/14` sol, `16/17` sağ, **`GPIO4` ortak enable + `10 kΩ` pull-down**, `32/33` & `25/26` enkoder, `21/22` I2C, `35/34` ADC1, `36/39` IR, `13/18` DC171) standardize edilmiştir.
- **Güç & Koruma:** `3× ORION INR18650P 2000 mAh` (`3S`) + `3S 40A` balanslı BMS + `MP1584` ayarlı Buck (`5.00 V` → `ESP32 VIN`) + `BMS P+` hattına `NC` seri bağlı **Acil Stop** + `100 kΩ / 27 kΩ + 47 nF` batarya ADC bölücüsü (`BAT_DIV_RATIO = 4.55f`, `< 9.6 V` düşük pil kilidi). Motor akımı `BTS7960B` vidalı klemenslerinden dağıtılır, breadboard'dan geçirilmez.
- **Eldiven:** Aktif sistem **`ESP32-S3 SuperMini`** (`MAC: E0:72:A1:E9:F8:78`, `GPIO12=SDA / GPIO13=SCL`) + IMU (`GY-87`/`GY-521`, `0x68`) + butonsuz otomatik kalibrasyon (`ENABLE_CALIB_BTN = 0`) yapısındadır. Aynı yazılımda önceki testlerde doğrulanan klasik `ESP32 Dev Kit` (`68:09:47:57:EB:0C`, `GPIO21/22`) ve `ESP32-C3 SuperMini` (`GPIO3/4`) desteği de mevcuttur.

### 2.2 Çift Çekirdek Gerçek Zamanlı Yazılım (`robot_esp32.ino`)
- **Core 0 (`100 Hz`, `8192 B`):** `WiFi.mode(WIFI_AP_STA)` ile aynı **`Kanal 1`** üzerinde `ESP-NOW` (`20 Hz` RX / ACK) + `CDTP-PID` Wi-Fi Web/NVS ayar paneli + `NimBLE 2.x` GATT (`CDTP-ROBOT`, `1 Hz` `16 B` v1) + `ADC1` + `DC171` + `0.5 s` failsafe.
- **Core 1 (`200 Hz`, `6144 B`):** `MPU6050` okuma (`400 kHz`), `2 sn` açılış gyro kalibrasyonu, tamamlayıcı filtre (`α = 0.98`), `±40° FALLEN LATCH`, `50 Hz` dış döngü (`K_yaw` + 2 aşamalı frenleme), `200 Hz` iç PID ve `20 kHz` LEDC PWM.
- **Güvenlik ve Kalıcılık:** Çekirdekler arası veri paylaşımı `portMUX_TYPE g_stateMux` ile korunur; `STRICT_GLOVE_MAC = 1` ile başka cihaz karışması önlenir; `Preferences (NVS)` ile canlı kalibre edilen denge açısı/PID kalıcı saklanabilir.

### 2.3 Ortak Protokoller ve Kontrol Parametreleri
- **ESP-NOW (`9 B` TX / `6 B` ACK):** `0xC7`/`0xA7` başlıklı, Little-Endian, CRC-8/SMBUS (`0x07`) doğrulamalı; `500 ms` kesintide robot otomatik `CMD_DUR` moduna geçer.
- **BLM BLE Protokolü v1 (`16 B` Notify @ `1 Hz`):** `4c1d0001/02/03-7a5e-4c8b-9e10-cd7b20261040`, `version = 1`, `tilt_cdeg` (göreli eğim, `0.00° = dik`), `battery_mv`, `battery_pct`, `mode (0..5)`, `last_cmd`, binary komutlar `0x01/0x02/0x03/0x10`.
- **Doğrulanmış Kontrol Sabitleri:** `Kp = 38.0`, `Ki = 30.0`, `Kd = 1.2`, `Kv = 0.14`, `Kx = 0.02`, `oluBolge = 30.0`, `maxPwm = 255`, `Kyaw = 1.5`, `K_YAW_D = 0.06`, `DRIVE_CRUISE_CMS = 20.0 cm/s`, `TURN_RATE_DPS = 55.0 °/s`, `MAX_ACCEL_CMS2 = 25.0 cm/s²`, `DIS_SINIR_DEG = 4.5°`.

### 2.4 Wi-Fi Web Kontrol ve Kalibrasyon Paneli (`CDTP-PID`)
Robot, ek bir bilgisayar veya USB kablosu gerektirmeden telefon/dizüstü tarayıcısından ayar ve canlı kontrol yapılabilmesi için dahili bir Wi-Fi erişim noktası (`SoftAP`) ve web sunucusu yayınlar:

| Bilgi | Değer |
| :--- | :--- |
| **Wi-Fi Ağ Adı (SSID)** | `CDTP-PID` |
| **Wi-Fi Şifresi** | `12345678` |
| **Web Panel Adresi (URL)** | `http://192.168.4.1` |
| **Wi-Fi Kanalı / Modu** | `Kanal 1` (`WIFI_AP_STA` — `ESP-NOW` ve `BLE` ile aynı anda aktif) |

| Yazılım | Panel İçeriği ve Başlıca İşlevler |
| :--- | :--- |
| **`robot_esp32.ino`** *(Ana Entegre Yazılım)* | `ACİL DURDUR / DEVAM ET`, **`Denge Açısı Al (o)`**, **`Konum / Yaw Sıfırla`**, **`Kalıcı Kaydet (Flash / NVS)`**, **`Kod Varsayılanı`**; canlı `Ham Pitch`, `Göreli Eğim`, `hedefAci`, `Konum`, `Hız`, `Yaw`, `Batarya`, `Eldiven (ESP-NOW)`, `BLE / NVS` kartları; `hedefAci`, `Kp`, `Kd`, `Ki`, `Kv`, `Kx`, `oluBolge`, `maxPwm`, `Kyaw`, `Hız cm/s` ince ayarı (`250 ms` yenileme). |
| **`denge_pid_ayar.ino`** *(RC Test & Grafik)* | Yukarıdaki PID ayarlarına ek olarak **`Motor İzni (a)`**, **`Gyro Kalibre (c)`**, basılı tutmalı RC yön tuşları (**`WASD` / Ok / `Space` acil stop**), `+50cm / +1m / ±90°` hazır manevra butonları ve **2 adet canlı `10 Hz` `<canvas>` grafiği** (`Açı / Hedef / Çıkış÷10` ve `Hız / İvme÷3`, `Son 12 sn`, `Duraklat / Temizle`). |

**Hızlı Kullanım:** Telefon veya bilgisayardan `CDTP-PID` ağına `12345678` şifresiyle bağlanın → tarayıcıda `http://192.168.4.1` adresini açın → robotu dik tutup **`Denge Açısı Al (o)`** tuşuna basın → değerden memnunsanız **`Kalıcı Kaydet (Flash)`** ile kalıcı hale getirin *(mobil veri açıksa telefonun "İnternet yok" uyarısında bu ağda kal seçeneğini onaylayın)*.

> Not: `CDTP-PID` / `12345678` yalnızca yerel lab/demo kullanımı içindir (`config.h` → `WIFI_AP_SSID` / `WIFI_AP_PASS`). Kalıcı şifre değişikliği gerekirse `config.h` dosyasından güncellenir.

---

## 3. Doğrulanmış Test Sonuçları ve Başarım Ölçütleri

| Test / Ölçüt | Şartname Hedefi | Ölçülen Sonuç | Durum |
| :--- | :--- | :--- | :--- |
| **Wokwi Sanal Doğrulama (`08.12`)** | Mimari & failsafe | `451/451` paket/ACK, `%0` drop, `Core1: 844 µs` | Geçti |
| **Core 1 Gerçek Döngü Süresi (`13.12`)** | `< 5000 µs` (`200 Hz`) | `565 µs` (`%11,3` bütçe) | Geçti |
| **`>40° FALLEN` Koruma & Kurtarma (`13.12`)** | Motor enable kesme | Anlık `GPIO4 LOW`, `<15° 2 s` otomatik kalkış | Geçti |
| **BLM Android APK (`v0.2.1`) Kopma (`13.12`)** | `≤ 2.0 s` | Max kopma **`~1.2 s`**, `TelemetryCodec` 1:1 | Geçti |
| **Eldiven ↔ Robot `ESP-NOW` (`14.12`)** | Kayıp `< %1`, RTT `≤ 200 ms` | **`3864/3864 (%0,00 kayıp)`**, ort. **`13.9 ms`**, max **`53 ms`**, `>200ms=0` | Geçti |
| **`3S` Pil ADC Kalibrasyonu (`21.12`)** | `< 9.6 V` kilidi | `11.47 V` → `2.47 V` (`GPIO35=2521 mV`), `BAT_DIV_RATIO=4.55f` | Geçti |
| **Kablosuz Statik Denge (`22.12`)** | `30 s` denge, `±10°` toparlama | **`44 sn` kesintisiz**, `6–7× ±10°+` itmeden **`~1–1.5 sn`** toparlanma | Geçti |
| **Kablosuz Sürüş & Yön Kontrolü (`22.12`)** | Düz gidiş, dönüş, durma | **`77 sn` düşmeden** ileri/geri, durma (2 aşamalı fren) ve `180°` dönüş | Geçti |
| **Entegre `robot_esp32` ↔ Eldiven (`22.12`)** | `20 Hz` canlı komut/ACK | `20 Hz` kesintisiz `ACK` doğrulandı | Geçti |

---

## 4. Karşılaşılan Teknik Sorunlar ve Mühendislik Çözümleri

1. **Durma Salınımı:** Konum kilidinin sürüş biter bitmez aktifleşmesi lastik etkisi yaratıyordu → **2 aşamalı frenleme** (önce `Kv` saf hız freni, `150 ms` sakinlik sonrası `Kx` konum kilidi) ile çözüldü.
2. **Yüklü Sürüşte Kaçma:** `DIS_SINIR_DEG = 8°` üstte yük varken aşırı yatmaya yol açıyordu → `4.5°` tavan ve `25 cm/s²` yumuşak ivme rampasıyla sınırlandı.
3. **Kendi Kendine Sağa/Sola Dönme:** `JGB37-520` motorlarının düşük PWM sürtünme farkı (`-91` vs `-70` @ `PWM 40`) → sol–sağ enkoder farkı tabanlı `K_yaw` yön kilidiyle çözüldü.
4. **BMS Koruma Kilidi:** Düşüşte pilin yerinden çıkması sonucu `3S 40A` BMS kendini kilitledi (`P+/P-` `5.7 V` hayalet voltaj); robot yükü bağlıyken `USB-C` şarj kartı çöküyordu → Acil Stop ile yük ayrılıp BMS tek başına şarj edilerek uyandırıldı.
5. **Donanım & Protokol İyileştirmeleri:** `NimBLE 2.x` reklam/scan response `31 B` ayrımı, `BTS7960B (HW-039)` soğutucu yön düzeltmesi, `12V` teması sonrası yedek `MPU6050` değişimi ve Wi-Fi `AP+STA` üzerinden **Flash'a (NVS) canlı `hedefAci` kaydetme** özelliği geliştirildi.

---

## 5. Kalan İşler ve Proje Pazarı (`06.01.2027`) Yol Haritası

- **Güvenlik & Mekanik:** Motor hattına **`5 A` sigorta**, pil yuvasına sabitleme bandı/cırt-cırt, sarkan kabloların toplanması.
- **3'lü Canlı Entegrasyon (`Ö2` + `Ö4`):** `CDTP-Izleme-0.3.0-arm64.apk` ve klasik `ESP32` eldivenle dengede giden robot üzerinde kamera/ArUco ve SHA-256 rapor testi.
- **Eldiven Güç & Kutu:** `HW-373 (TP4056)` `R3 ≥ 4.7 kΩ` (veya `1000+ mAh` pil), `OUT+` kesici anahtar/jumper; `S3 Mini` kutu CAD'i tamamlanırsa yeni MAC eşlemesi.
- **Modül C (`Ö3`):** `2× TSOP4038` (`GPIO36/39`, opsiyonel orta `GPIO19`), `VL53L0X` (`GPIO21/22` non-blocking), `2× DC171` (`GPIO13` kutu → `BOX_SENSOR_PRESENT=1`, `GPIO18` dock), `GPIO34` şarj algılama (`5V` için `100k/100k`!), `38 kHz NE555 + LTE-4208` istasyon vericisi ve mekanik V-yuva.
- **Tam Görev Provası (`Ö5`):** Gövdeye monte edilmemiş ilaç kutusuyla `4` tekrar uçtan uca prova.
