# 05 — Kalan İşler, Modül C Sensör Planı ve Ekip Devir Listesi

Bu belge, `22 Aralık 2026` itibarıyla henüz tamamlanmamış donanım, sensör, şarj istasyonu ve test adımlarını ekip bazında listeler.

---

## 1. Hemen Yapılacak Güvenlik ve Mekanik İyileştirmeler (Kritik — `Ö1` & `Ö5`)

1. **`5A` Motor Hattı Sigortası *(Değişmez Şartname Kuralı #4)*:**
   - `BMS P+` ile `Acil Stop NC` arasına **`5 A`** bıçak/cam sigorta ve yuvası eklenecek.
2. **Pil Yuvası Sabitleme:**
   - Düşüşte piller yerinden fırlayıp BMS'i korumaya alıyor; yuvanın etrafı **cırt-cırt veya sıkı elektrik bandıyla** sabitlenecek.
3. **Kablo Toplama:**
   - Alt plakadan tekerlerin dibine sarkan ince kablolar ve uzun jumper demetleri kablo bağıyla gövde içine alınacak.
4. **3'lü Canlı Sürüş & `CDTP-Izleme-0.3.0` APK Doğrulaması (`Ö2` + `Ö4`):**
   - `CDTP-Izleme-0.3.0-arm64.apk` ile gerçek dengede giden robot + eldiven sürüş testi + telefon kamerasıyla ArUco/hareket takibi ve SHA-256 rapor çıktısı alınacak.
5. **Eldiven Kutu & Şarj Güvenliği:**
   - Aktif eldiven **`ESP32-S3 SuperMini`** (`GPIO12/13`, `MAC: E0:72:A1:E9:F8:78`) ile güncellendi; robot (`Şakir`) Yiğit'teyken güncel `robot_esp32/config.h` robot ESP'sine yeniden yüklenmeli.
   - `HW-373 (TP4056)` `R3` direnci **`≥ 4.7 kΩ`** yapılmalı (veya **`1000+ mAh` pil** kullanılmalı).
   - `TP4056 OUT+` ile `9816 Boost VIN+` arasına **kesici anahtar veya sök-tak jumper** eklenecek.
   - *(Tekrar yedek klasik `ESP32`'ye dönülürse `config.h` → `GLOVE_MAC_BYTES` `68:09:47:57:EB:0C` olarak geri alınır.)*

---

## 2. Kalan Sensör Bağlantıları (Robot Tarafı — `config.h` Hazır!)

> Aşağıdaki pinler **`robot_esp32/config.h`** içinde **zaten ayrılmış ve kodda hazırdır**; bağlandıktan sonra yalnızca ilgili yazılım kancaları açılır.

### 2.1 İlaç Kutusu & İstasyon Anahtarları (`2× DC171`)
- **Bacak teyidi (multimetre BIP):** Basmadan öten `COM–NC` (boş kalır); **basınca öten `COM–NO`** kullanılır. **Kesinlikle `3V3` bağlama!**
- **`DC171 #1` — İlaç Kutusu (`kutu_tepsisi`):** `COM → Ortak GND`, `NO → GPIO13` (`PIN_SW_BOX`).
  - **Kod kilidi:** Bağlanınca `config.h` içinde **`BOX_SENSOR_PRESENT 0 → 1`** yapılır *(BLM uygulamasında `bit1=1` ve kutu takılıyken `bit2=1` gider)*.
- **`DC171 #2` — Şarj İstasyonu Yerleşme (`on_sensor_paneli`):** `COM → Ortak GND`, `NO → GPIO18` (`PIN_SW_DOCK`).

### 2.2 Infrared İstasyon Bulma Alıcıları (`TSOP4038`)
- **Bacak sırası (lens sana bakarken, soldan sağa):** `1=OUT` · `2=GND` · `3=VS (3V3)`.
- **Robot bağlantıları:**
  - Sol `TSOP4038 OUT` → **`GPIO36 (VP)`**
  - Sağ `TSOP4038 OUT` → **`GPIO39 (VN)`**
  - *(3. orta göz takılacaksa)* → **`GPIO19`** *(**`GPIO18` DEĞİL**, o pin Dock switch'in!)*
- **Gürültü önlemi:** Her `TSOP4038`'in `VS` hattına seri `100 Ω` + `VS–GND` arasına `100 nF` önerilir (`20 kHz` BTS7960 parazitine karşı). Çıplak ince bacaklar mutlaka makaronla yalıtılmalıdır.
- **Hızlı test:** TV/klima kumandasıyla tuşa basınca `OUT` pini `1 → 0` düşer.

### 2.3 Mesafe Sensörü (`GY-530 / VL53L0X` ToF)
- **Header lehimlenecek** (şu an lehimsiz).
- `VCC → 3V3`, `GND → Ortak GND`, `SDA → GPIO21`, `SCL → GPIO22` (`MPU6050` `0x68` ile ortak I2C hattı, `VL53L0X` adresi `0x29`).
- **Yazılım uyarısı:** `200 Hz` PID döngüsünü (`5 ms`) bloklamaması için **non-blocking** (continuous/async) okuma kullanılmalıdır (`Core 0` veya seyrek state machine).

### 2.4 Şarj Algılama (`GPIO34` — `PIN_ADC_CHG`)
- Eldeki `USB-C 3S 2A` şarj modülünün beyaz `VIN` girişi `15 V` değil **`3–6 V` (`5 V`)** ile besleniyor!
- **Dikkat:** `GPIO34` için `config.h`'ta şu an `CHG_DIV_RATIO = 127/27` (`10.5 V / 9.0 V` eşiği) tanımlıdır. `5 V` şarj hattı bağlanırken **`100 kΩ / 100 kΩ + 100 nF`** bölücü kurulmalı ve `config.h` güncellenmelidir:
  - `CHG_DIV_RATIO = 2.0f`, `CHG_ON_MV = 4000U`, `CHG_OFF_MV = 3000U`.

---

## 3. Otomatik Şarj İstasyonu (Modül C — `Ö3`, `20 Puan`)

1. **`38 kHz` IR Verici Devresi (`LTE-4208` LED'ler):**
   - **Kritik:** `LTE-4208` LED'lere düz `5V` verilirse **`TSOP4038` hiçbir şey algılamaz!**
   - **`NE555` + direnç/kondansatör + `BC337`** (veya küçük MCU) ile **`38 kHz`** modüle edilmelidir.
   - Roomba yöntemi önerisi: Sol ve sağ LED grupları farklı darbe/yönle sürülerek robotun `30 cm / 90°` bölgede istasyona ortalanması sağlanır.
2. **Mekanik Tutucu (V-Yuva):**
   - Şartname gereği *"dock'a yerleşince motorlar durur"*. İki tekerli robot motor durunca devrileceği için istasyon robotu **mekanik olarak dik tutacak V şeklinde yönlendirici/yuvaya** sahip olmalıdır.
3. **Temas Pedleri & Ters Akım Koruması:**
   - Yaylı kontak / pogo pin + bakır şerit + **`≥ 3A` Schottky diyot** (`SR5100` / `1N5822`).
   - İstasyon tarafı `5V` adaptör (mevcut `USB-C 3S 2A` kartının `VIN` girişi `3–6 V` olduğu için — `15 V` bağlama, kartı yakar!).
4. **Donanımsal `CHG/STAT` Göstergesi:**
   - Şartname gereği gösterge **yazılımla yakılamaz**. Mevcut `USB-C 3S 2A` şarj modülünün üzerindeki donanımsal **`CR / OK` LED'leri** bu şartı doğrudan karşılar *(dışarıdan net görünür konuma taşınmalıdır)*.
   - Kabul süreleri: Yerleşince **`≤ 5 s`** yanar, çekilince **`≤ 2 s`** söner, dönünce **`≤ 5 s`** tekrar yanar.
5. **Otonom Yanaşma Kontrol Yazılımı:**
   - `taskCore1Control` / `pid_step_200hz()` içinde `MODE_DOCKING` (`st.active_task == 'C' && st.test_running`) dalına `TSOP4038 + VL53L0X + DC171 (GPIO18)` durum makinesi eklenecek.

---

## 4. Proje Pazarı (`06 Ocak 2027, 09:00–12:00`) `5×20 = 100 Puan` Son Kontrol

- [ ] **Ö1 (20p):** `30 s` statik denge · `1 m` ileri + `3 s` dur · `1 m` geri + `3 s` dur · `±10°`'den toparlanma
- [ ] **Ö2 (20p):** Eldivenle `0,5 m` ileri/geri + `±90°` dönüş + dur (`≤ 2 s` tepki)
- [ ] **Ö3 (20p):** `30 cm / 90°` bölgede IR algılama · otonom yerleşme & motor durması · `≤ 5 s` donanımsal şarj LED · çekince `≤ 2 s` söner / dönünce `≤ 5 s` yanar
- [ ] **Ö4 (20p):** `1 Hz` BLE (`≤ 2 s` kopma) · kameradan hareket/yön takibi · otomatik geçti/kaldı · değiştirilemez SHA-256 rapor
- [ ] **Ö5 (20p):** İlaç kutusu (gövdeye monte **edilmeden**) + `4` tekrar tam görev provası
