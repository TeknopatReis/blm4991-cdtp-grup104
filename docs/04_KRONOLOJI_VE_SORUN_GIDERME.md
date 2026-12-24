# 04 — Geliştirme Kronolojisi, Test Metrikleri ve Sorun Giderme Kataloğu

Bu belge, `08–22 Aralık 2026` arasında yapılan tüm doğrulanmış testleri, karşılaşılan gerçek donanım/yazılım arızalarını ve **bir sonraki ekip üyesinin aynı hataya düşmemesi için** kesin çözümlerini içerir.

---

## 1. Doğrulanmış Test Sonuçları Özeti

| Tarih | Test | Doğrulanan Sonuç / Metrik |
| :--- | :--- | :--- |
| `08.12.2026` | `WOKWI_SIM=1` Sanal Robot | `451/451` paket/ACK, `%0` drop, `CRC err: 2`, `Core1 loop: 844 µs` |
| `12.12.2026` | `WOKWI_SIM=0` İlk Derleme | `esp32 3.3.12 + NimBLE 2.x` · Flash `1.185.596 / 1.310.720 B (%90)`, RAM `57.420 B (%17)` |
| `13.12.2026` | Fiziksel `ESP32 + BLE v1 + MPU6050` | `MAC: A4:F0:0F:77:94:80` · `Core1 loop: 565 µs (%11,3 bütçe)` · `>40° FALLEN` + `<15° 2 s` toparlanma · `TelemetryCodec` 1:1 |
| `13.12.2026` | BLM Android APK (`v0.2.1`) Canlı Test | Otomatik bağlantı, `1 Hz` akış, `Start/End` komutları, **en uzun kopma `~1.2 s` (`≤ 2.0 s` geçti)** |
| `14.12.2026` | 3'lü Canlı Test (`Eldiven ↔ Robot ↔ APK`) | `3 dk 13 sn @ 20 Hz`: **`TX=3864, ACK_RX=3864 (%0,00 kayıp)`**, **`RTT ort=13.9 ms / max=53 ms (>200ms=0)`**, `CRC err=0` |
| `19.12.2026` | Breadboard `Test B–E` (`donanim_test.ino`) | 9 sabit ölçüldü (`IMU_YAN=0`, `ACI/GYRO=-1`, `ENC=+1/-1`, `MOTOR=-1/+1`, `OLU_BOLGE=40`) |
| `20–21.12.2026` | İlk Zemin Dengesi & `3S` Güç/ADC | 2 katlı şasi `8+ sn` denge (`+28.1 cm` enkoder teyidi) · `BMS P+/P- = 11.47 V` · `GPIO35=2521 mV` · `MP1584=5.00 V` |
| `22.12.2026 03:40` | `%100` Kablosuz `3S` Denge & İtme | **`44 sn` kesintisiz kablosuz denge** + `6–7` kez `±10°+` üstten itmeden `~1–1.5 sn`'de toparlanma |
| `22.12.2026 16:14` | Kumandalı `RC` Sürüş + `K_yaw` + 2 Aşamalı Fren | **`77 sn` düşmeden** düz gidiş, durma, yerinde `180°` dönüş ve geri dönüş videosu |
| `22.12.2026 19:22` | `robot_esp32.ino` + Eldiven `20 Hz` ACK | `ESP-NOW + BLE v1 + 200 Hz PID` tek yazılımda birleştirildi; **`ack` saniyede `20` artıyor** |

---

## 2. Kronolojik Dönüm Noktaları

- **`08.12`:** WP4 iskeleti (`robot_esp32` / `eldiven_esp32`) kuruldu, Wokwi doğrulandı; Yağız'ın (KOM) `kodlar.zip` arşivi incelenip pin çakışmaları (`16/17`, `18/19`, sabit `3V3` enable) yakalandı.
- **`12.12`:** Robot parçalarının tamamı teslim alındı (`ESP32-WROOM-32D` 38-pin Micro-USB, `2× BTS7960B`, `2× JGB37-520`, 3D baskılar). `4× M4` çapakları temizlendi.
- **`13.12`:** Robot BLE + `MPU6050` doğrulandı; BLM `CDTP-Izleme-0.2.1` kesin BLE v1 sözleşmesi uyarlandı ve APK ile canlı test geçti.
- **`14.12`:** Eldiven teslim alındı (klasik `ESP32`, `GPIO21/22`), 3'lü test `%0,00` kayıpla geçti. İlk 2 kat kuruldu; `BTS7960B (HW-039)` soğutucuların alta bakacağı düzeltildi.
- **`18.12`:** Eldiven güç kiti (`PX502535 400mAh Li-Po`, `HW-373 TP4056`, `9816 5V Boost`) teslim alındı; `18 sf.` SVG şemalı `BLM4991_Baglanti_El_Kitabi.pdf` oluşturuldu.
- **`19.12`:** Salih Core 1 PID kısmını devraldı; `donanim_test.ino` ve `denge_pid_ayar.ino` yazıldı, `Test B–E` sabitleri ölçüldü.
- **`20–21.12`:** IR/switch montajı PID sonrasına bırakıldı; breadboard küçültüldü; ilk zemin dengesi alındı; `denge_pid_ayar.ino`'ya Wi-Fi Web Panel (`CDTP-PID` / `12345678` → `http://192.168.4.1`, `Kanal 1`) ve `GPIO35` ADC eklendi; `3S` BMS uyandırıldı, `100k/27k+47nF` ve `MP1584 5.00 V` doğrulandı.
- **`21.12` (Eldiven):** `ESP32-C3 SuperMini` lehim sırasında küçük SMD direnç kaybettiği için geçici olarak klasik `ESP32 Dev Kit` (`68:09:47:57:EB:0C`) ile devam edildi.
- **`24.12` (Eldiven):** `ESP32-S3 SuperMini` (`SDA=GPIO12`, `SCL=GPIO13`, `MAC: E0:72:A1:E9:F8:78`) üzerine geçirilip denendi ancak aşırı ısınma ve çalışma sonrası donma yaptığı için kararlı çalışan **klasik `ESP32 Dev Kit`'e (`68:09:47:57:EB:0C`, `GPIO21/22`) geri dönüldü**.
- **`22.12` (Gece–Akşam):** Acil stop `P+ NC` bağlandı, kablosuz `44 sn` denge + itme testi geçti; `K_yaw` ve 2 aşamalı fren eklendi. İlk `MPU6050` `12V` temasıyla yandı (ESP32 kurtuldu), yedek `MPU6050` takıldı (`PID_TARGET_DEG = 6.30°`). RC kumandalı grafikli panelde `77 sn` tam sürüş geçti. `robot_esp32.ino` + `config.h` + Wi-Fi/NVS tek yazılımda birleştirildi; `CDTP-Izleme-0.3.0-arm64.apk` alındı.

---

## 3. Yaşanmış Arızalar ve Kesin Çözümleri (Sorun Giderme Kataloğu)

| Belirti / Hata | Gerçek Kök Neden | Kesin Çözüm |
| :--- | :--- | :--- |
| **`BMS P+/P-` `5.7 V` veriyor veya güç kesik (şarj takınca motor ışığı cılız titriyor, Wi-Fi açılmıyor)** | `3S 40A` BMS pil çıkarılıp takıldığında veya aşırı akımda kendini uyku/koruma kilidine alır; küçük `USB-C` şarj kartı robot yükü bağlıyken BMS'i uyandıramaz | **Acil Stop'a bas (yükü tamamen ayır)** → USB-C şarj kablosunu `10–15 sn` tak *(veya yüksüzken `12.6 V, 0.5 A` güç kaynağını `P+/P-`'ye `1 sn` dokundur)* → `P+/P-` sabit `11+ V` olunca yükü aç |
| **Acil Stop bağlıyken sistem hiç açılmıyor** | `GND` (`P-`) hattı kesilmiş veya buton yanlış blokta (`NO`) / basılı kilitli kalmış | Acil Stop mantarını ok yönünde çevirip çıkar; multimetreyle açıkken `~0 Ω`, basınca açık devre olan **`NC`** vidalarını **`BMS P+` (`+12V`)** hattına seri bağla (`P-` kesilmez) |
| **İlk PID denemesinde robot sürekli tek yöne hızlı kaçıyor** | `hedefAci` yük/pil eklenince değişti (veya kalibrasyon sırasında robot hareket etti) | Robotu sabit yaslayıp `c` (gyro kalibre) → dik tutup `o` (`hedefAci` al) → Web Panelden `Kalıcı Kaydet (Flash)` |
| **Hareket bitince dururken ileri–geri salınım yapıyor** | Sürüş sonrası konum hedefinin geride kalması (`Kx` lastik etkisi) | 2 aşamalı fren: önce `Kv` ile saf hız freni (`hedef_konum = konum`), `|v| ≤ 4 cm/s` `150 ms` sürünce konum kilidi |
| **Üstte cisim/kutu varken birden gaz açıp devriliyor** | `DIS_SINIR_DEG` çok geniş (`8°`), aşırı eğilip toparlayamıyor + yük kayıyor | `DIS_SINIR_DEG = 4.5°`, `MAX_ACCEL_CMS2 = 25 cm/s²`, hızı `15–20 cm/s` bandına çek ve yükle yeniden `o` al |
| **Dengede dururken yavaşça sağa/sola dönüyor** | İki motorun sürtünme farkı (`PWM 40`'ta sol `-91` / sağ `-70`) | Sol–sağ enkoder farkından `K_yaw` (`1.5`, `K_YAW_D = 0.06`, `±45 PWM`) yön kilidi eklendi |
| **Düşünce `hedefAci` kayıyor / robot afallıyor** | `MPU6050` sadece gevşek bantla duruyorsa darbede açı değiştirir | Alt plaka ortasına köpük bant **+ ince kablo bağı/vida** ile sıfır oynama yapacak şekilde sabitle |
| **Düşüşte `12V` kablosu `MPU6050`'ye değdi** | `12V` teması ilk `MPU6050`'yi yaktı | Yedek `MPU6050` takıldı; `12V` açık ped/klemens uçlarını makaron ve elektrik bandıyla yalıt |
| **`GPIO35` `3155 mV` / `14.84 V` veya `3.85 V` gösteriyor** | `3155 mV`: doyum/yanlış nokta · `3.85 V`: pil hattı kesik veya `100 kΩ` ucu gevşek *(düşük pil kilidi komutları keser)* | `GPIO35` kablosunu söküp ESP32 `GND`'ye göre orta düğümde `~2.47 V` doğrula; oran `BAT_DIV_RATIO = 4.55f` |
| **Derleme: `'g_stateMux' was declared 'extern' and later 'static'`** | `shared_state.h` `extern` tanımı ile `robot_esp32.ino` `static` çakıştı | `static` anahtar kelimesi kaldırıldı (`robot_esp32.ino` satır 37) |
| **Derleme: Flash `%100+` dolu** | `NimBLE + Wi-Fi + ESP-NOW + Web` `1.3 MB` varsayılan bölümü aşar | Arduino IDE → **`Tools → Partition Scheme → Huge APP (3MB No OTA/1MB SPIFFS)`** |
| **Derleme: `expected unqualified-id before numeric constant` (`denge_pid_ayar`)** | En üst yorum satırı `20\n0 Hz` olarak bölünmüştü | Tek satır yorum olarak birleştirildi |
| **`ESP32-C3` / `S3 SuperMini` eldiven sorunu** | C3'te direnç koptu · S3 SuperMini ısınıp bir süre sonra donuyor | Aktif eldiven güvenilir **klasik `ESP32 Dev Kit`** (`GPIO21/22`, `68:09:47:57:EB:0C`) ile sürüyor |
| **`ESP32-S3` sadece `ESP-ROM:...` yazıyor / `exit status 2`** | Kart yükleme modunda değil veya `USB CDC` / `Flash Mode` yanlış | `BOOT` basılı tut + `RST` bas bırak + yeni `COM` port seç; **`USB CDC On Boot: Enabled`**, `DIO 80MHz`, `PSRAM: Disabled` |
| **`TP4056` `400 mAh` pilde aşırı ısınma riski** | `HW-373` `R3 = 122` (`1.2 kΩ = 1 A`) | `R3 ≥ 4.7 kΩ` (`~255 mA`) yapılmadan veya `1000+ mAh` pile geçilmeden şarj etme |
| **Android `ScanFilter` robotu bulamıyor (`NimBLE 2.x`)** | `31 B` reklam paketinde hem isim hem 128-bit UUID sığmıyor | Birincil reklamda `Service UUID`, `ScanResponse`'ta `CDTP-ROBOT` adı yayınlanır (`robot_esp32.ino`) |
