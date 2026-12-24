# 01 — Donanım, Pin Haritası ve Güç Dağıtımı

Bu belge, `22 Aralık 2026` itibarıyla fiziksel olarak kurulmuş ve doğrulanmış **Robot** ve **Eldiven** donanım mimarisini tek gerçeklik kaynağı olarak açıklar (`firmware/robot_esp32/config.h` ile %100 birebir uyumludur).

---

## 1. Robot Ana Kartı ve Kesin Pin Haritası (`ESP32-WROOM-32D`, 38-Pin Micro-USB)

> **Önemli Not:** Yağız'ın eski devir belgesinde (`referans/PROJE_DEVIR_BELGESI.md`) farklı motor/TSOP/switch pinleri (`16/17`, `18/19`, sabit `3V3` enable) geçmektedir. Robot bu depodaki **`config.h` haritasına göre** kablolanıp test edilmiştir; **kod değiştirirken aşağıdaki tabloyu esas al.**

| Alt Sistem | Donanım Parçası / Pin | Robot ESP32 Pini | Durum (`22.12`) | Kritik Elektronik Not |
| :--- | :--- | :--- | :--- | :--- |
| **I2C Sensörler** | `MPU6050 (GY-521, 0x68)` + *(kalan `VL53L0X, 0x29`)* | `GPIO21 (SDA)` / `GPIO22 (SCL)` | `MPU6050` **Aktif** (`VL53L0X` bekliyor) | `3.3V` besleme; `Wire.setClock(400000)`, `setTimeOut(5)` |
| **IMU Kesme** | Opsiyonel `MPU6050 INT` / 3. IR gözü için rezerv | `GPIO19` | Rezerv (boş) | Strapping/boot çakışması yok |
| **Sol Motor** | `BTS7960B #1 (HW-039)` `RPWM / LPWM` | `GPIO27` / `GPIO14` | **Aktif** | `VCC = 3.3V`; `R_IS / L_IS` boş; `20 kHz` PWM |
| **Sağ Motor** | `BTS7960B #2 (HW-039)` `RPWM / LPWM` | `GPIO16 (RX2)` / `GPIO17 (TX2)` | **Aktif** | `VCC = 3.3V`; `R_IS / L_IS` boş; `20 kHz` PWM |
| **Ortak Enable** | `2× BTS7960B` (`R_EN + L_EN` — toplam 4 pin) | `GPIO4` | **Aktif** | Breadboard adasında **`10 kΩ` pull-down → `GND`** şart! |
| **Sol Enkoder** | `JGB37-520` Hall `C1 (A) / C2 (B)` | `GPIO32` / `GPIO33` | **Aktif** | **`3.3V` besleme** (`5V` değil!); `INPUT_PULLUP` + `4x` ISR |
| **Sağ Enkoder** | `JGB37-520` Hall `C1 (A) / C2 (B)` | `GPIO25` / `GPIO26` | **Aktif** | **`3.3V` besleme**; kablo rengine değil kart yazısına bak |
| **Batarya ADC** | `3S` pil `P+` → `100 kΩ / 27 kΩ` + `47 nF (473)` | `GPIO35 (ADC1_CH7)` | **Aktif** | Multimetre kalibrasyonu: **`BAT_DIV_RATIO = 4.55f`** |
| **Şarj Algılama** | İstasyon `+` şarj hattı → bölücü + `100 nF` | `GPIO34 (ADC1_CH6)` | Kalan İş | Input-only; `IN 3–6V` şarj girişi için `100k/100k` gerekir! |
| **IR Alıcılar** | Sol / Sağ `TSOP4038` `OUT` | `GPIO36 (VP)` / `GPIO39 (VN)` | Kalan İş | Input-only; dahili `~33 kΩ` pull-up var; **`3.3V`** besle *(3. göz olursa `GPIO19`, **`GPIO18` değil!**)* |
| **Micro Switchler** | `DC171 #1` (Kutu) / `DC171 #2` (Dock) | `GPIO13` / `GPIO18` | Kalan İş | `INPUT_PULLUP`, `COM → GND`, `NO → GPIO`, `NC` boş *(asla `3V3` bağlama!)* |
| **Durum LED'i** | Opsiyonel LED + `220 Ω` | `GPIO23` | Opsiyonel | Fallen=sabit · Charging=çift blink · Failsafe=hızlı · Normal=yavaş |

### Wi-Fi Açıkken ADC Uyarısı
`config.h` içinde derleme zamanı (`#error`) koruması vardır: Wi-Fi / ESP-NOW açıkken `ADC2` kullanılamaz. Batarya ve şarj ölçümleri yalnızca **`ADC1` (`GPIO32–39`)** üzerinde olmalıdır.

---

## 2. Breadboard Üzerindeki 3 Bağımsız Düğüm

Robot şasisinde mini breadboard sığmadığı için küçültülmüş breadboard üzerinde yalnızca **3 küçük hat** tutulur (yüksek motor akımı breadboard'dan **geçmez!**):

1. **`3V3` Rayı:** `ESP32 3V3` → `2× BTS7960B VCC` + `2× Enkoder VCC` + `MPU6050 VCC` *(ileride `VL53L0X` ve `TSOP4038`)*
2. **Ortak `GND` Rayı:** `ESP32 GND` + `Sağ BTS7960B B-` (köprü) + `MP1584 OUT-` + `2× BTS7960B GND` + `2× Enkoder GND` + `MPU6050 GND` + `10 kΩ` alt ucu + `27 kΩ` alt ucu + `47 nF` alt ucu
3. **`GPIO4` Enable Adası:** `ESP32 GPIO4` + `Sol R_EN` + `Sol L_EN` + `Sağ R_EN` + `Sağ L_EN` + `10 kΩ` üst ucu *(diğer ucu `GND` rayında)*

---

## 3. Robot Güç Mimarisi (`3S` Li-Ion + BMS + Acil Stop + `MP1584`)

**Kullanılan Gerçek Güç Parçaları:**
- `3× ORION INR18650P` (`2000 mAh`, seri `3S`: `9.0–12.6 V`)
- `3S 40A` Balanslı BMS (`B-`, `B1`, `B2`, `B+`, ortak çıkış `P+ / P-`)
- `USB-C 3S 2A` Boost Şarj Kartı (`IN 3–6 V`, arka lehim köprüsü `3S 2A` seçili, donanımsal `CR/OK` LED'li)
- `MP1584` Ayarlı Buck Dönüştürücü (`4R7` bobin ve gümüş trimpot tarafı **`OUT+/-`**, karşı taraf **`IN+/-`** — boşta **`5.00 V`** ayarlı!)
- Panel Tipi Acil Stop Butonu (**`NC`** kontak bloğu)

### Klemens Tabanlı Güç Dağıtım Şeması

```text
  [3x 18650 Seri Pil]
     ├── B-, B1 (~3.8V), B2 (~7.6V), B+ (~11.5V) ──► [3S 40A BMS]
     │                                                    ├── P+ ──► [5A Sigorta (EKLENECEK!)] ──► [Acil Stop NC] ──► Sol BTS7960B B+
     │                                                    └── P- ────────────────────────────────────────────────────► Sol BTS7960B B-
     │
  [Sol BTS7960B (HW-039)] ──(Kalın Köprü B+/B-)──► [Sağ BTS7960B (HW-039)]
                                                        ├── B+ (ince) ──► MP1584 IN+
                                                        ├── B+ (ince) ──► 100 kΩ (ADC Bölücü üst ucu)
                                                        ├── B- (ince) ──► MP1584 IN-
                                                        └── B- (ince) ──► Breadboard Ortak GND Rayı

  [MP1584 OUT+ (5.00 V)] ──► ESP32 VIN (5V)   [DİKKAT: USB takılıyken VIN ÇEKİLİ OLMALI!]
  [MP1584 OUT-]          ──► Breadboard Ortak GND Rayı

  [100 kΩ] ──► Orta Düğüm (2.47 V @ 11.47 V) ──► ESP32 GPIO35
                  ├── [27 kΩ] ──► Ortak GND
                  └── [47 nF (473)] ──► Ortak GND
```

### Kritik Montaj Düzeltmeleri
- **`BTS7960B (HW-039)` Yönü:** Alüminyum soğutucu **ALTA** (plakaya oturur), yeşil vidalı klemens + kondansatör + 8'li pin sırası **YUKARI** bakar.
- **Acil Stop Bağlantısı:** Kesinlikle **`GND` (`P-`) değil `P+` (`+12V`)** hattı **`NC`** (mantar yukarıdayken ileten, basınca kesen) kontaklarından geçirilir.
- **`MPU6050 (GY-521)` Yönü:** Alt plakanın tam ortasında, **çip yukarı**, **pinler yukarı**, **`X` oku robotun önüne** bakacak şekilde çift taraflı köpük bant **+ ince kablo bağı** ile sıfır oynama yapacak biçimde sabitlenmelidir.
- **Kat Aralıkları (M4 × 250 mm saplama):** `alt_plaka` → `+60 mm` `elektronik_plaka` → `+60 mm` (jumper payı için) `kutu_tepsisi` → `+75 mm` `ust_plaka`.
- **Tekerlekler:** `2× JGB37-520` (`12V 333 RPM`, `~1:30`, `6 mm D` mil) + `3D baskı 52 mm` jant (`M3×6` setskur) + sarı TT lastik (`Ø65 mm`). Merkezler arası mesafe (`TEKER_ARASI_CM`): **`19.5 cm`**.

---

## 4. Eldiven Donanımı (`ESP32-S3 SuperMini` — Aktif · Klasik `ESP32`/`C3` Uyumlu)

### 4.1 Aktif Çalışan Eldiven: `ESP32-S3 SuperMini` (`MAC: E0:72:A1:E9:F8:78`)
| IMU Pini (`GY-87` veya `GY-521`) | `ESP32-S3 SuperMini` Pini | Klasik `ESP32` (Yedek) | Not |
| :--- | :--- | :--- | :--- |
| `VCC` (`GY-87`'de `VCC_IN`) | **`3V3`** | `3V3` | Kesinlikle `3.3V` (`5V` değil!) |
| `GND` | **`GND`** | `GND` | Ortak toprak |
| `SDA` | **`GPIO12`** | `GPIO21` | `eldiven_esp32.ino` `CONFIG_IDF_TARGET_ESP32S3` dalı *(strapping dışı)* |
| `SCL` | **`GPIO13`** | `GPIO22` | `eldiven_esp32.ino` `CONFIG_IDF_TARGET_ESP32S3` dalı |
| *(Opsiyonel)* Durum LED'i | Kapalı (`ENABLE_STATUS_LED=0`) | `GPIO23 + 220 Ω` | `S3 SuperMini` LED'i `WS2812 GPIO48` olduğu için S3'te kapalı |
| *(Opsiyonel)* Pil ADC | `GPIO1` (`ADC1`) | `GPIO34` (`100k/100k`) | Şu an `ENABLE_BAT_ADC = 0` |
| Buton | Yok | Yok | `ENABLE_CALIB_BTN = 0` (açılışta `0.5 sn` oto-kalibrasyon) |

### 4.2 `GY-87` (10-DOF) Yön Kuralı (Sağ El Sırtı)
- **Çipler YUKARI**, **`X` oku parmak uçlarına**, **8'li pin sırası bileğe** bakar (`Y` oku başparmağa).
- Bu duruşta `PITCH_SIGN = +1.0f`, `ROLL_SIGN = +1.0f` ile 4 yön birebir eşleşir:
  - Parmak aşağı (`+pitch`) → **`ILERI`**
  - Parmak yukarı (`-pitch`) → **`GERI`**
  - Sola yatır (`-roll`) → **`SOLA`**
  - Sağa yatır (`+roll`) → **`SAGA`**
- `GY-87` üzerindeki `3.3V`, `FSYNC`, `INTA`, `DRDY` pinleri **boş** kalır; MPU6050 adresi aynıdır (`0x68`).

### 4.3 Eldiven Güç Katı (`Power-Xtra PX502535 3.7V 400mAh Li-Po` + `HW-373 TP4056` + `9816 5V Boost`)
- `Li-Po (+)` → `TP4056 B+` · `Li-Po (-)` → `TP4056 B-`
- `TP4056 OUT+` → **Kesici Anahtar / 2'li Sök-Tak Jumper** → `9816 Boost VIN+` *(yoksa Boost boşta `~1–2 mA` çeker!)*
- `TP4056 OUT-` → `9816 Boost VIN-`
- `9816 USB-A` (`5.0–5.25 V` regüleli) → kısa USB kablo → `ESP32 Micro-USB`
- **KRİTİK ŞARJ UYARISI:** `HW-373` kartında `R3 = 122` (`1.2 kΩ = 1 A`) lehimlidir. **`400 mAh` pil `1 A` (`2.5C`) ile şarj edilmez!** `R3 ≥ 4.7 kΩ` (`~255 mA`) yapılmadan veya `1000+ mAh` pile geçilmeden şarj kablosu takılmamalıdır.
- Pertinaks altı pilin yumuşak kılıfına değmeden önce **en az 2 kat elektrik/köpük bantla** yalıtılmalıdır.

### 4.4 Kart Notları (`Klasik ESP32` & `ESP32-C3 SuperMini`)
- `eldiven_esp32.ino` içinde **üç kart dalı** da aynı dosyada desteklenir: `ESP32-S3 SuperMini` (aktif, `GPIO12/13`), `ESP32-C3 SuperMini` (`G · 3V3 · GPIO4=SCL · GPIO3=SDA`, `LED=GPIO8`) ve klasik `ESP32` (`GPIO21/22`, önceki test MAC `68:09:47:57:EB:0C`).
- `21.12`'de lehim sırasında `C3 SuperMini` üzerinde küçük bir SMD direnç kaybolmuş, `14–22.12` arası klasik `ESP32` ile sürülmüş, `24.12`'de ise aktif eldiven **`ESP32-S3 SuperMini` (`E0:72:A1:E9:F8:78`)** ile doğrulanmıştır.
- Tekrar kart değiştirilirse yeni Wi-Fi MAC okunup `robot_esp32/config.h → GLOVE_MAC_BYTES` güncellenmelidir.
