# 02 — Yazılım Mimarisi, Protokoller ve Kontrol Algoritması

Bu belge, `firmware/` altındaki 4 yazılımın çalışma mantığını, çekirdek ayrımını, paket yapılarını ve kontrol denklemlerini açıklar.

---

## 1. Firmware Dosyaları Ne İşe Yarar?

| Klasör / Dosya | Amaç | Ne Zaman Kullanılır? |
| :--- | :--- | :--- |
| **`firmware/robot_esp32/`** | **Ana üretim yazılımı:** Core 0 (`ESP-NOW` + `BLE v1` + `Wi-Fi AP Web/NVS` + `ADC` + `DC171`) + Core 1 (`200 Hz` PID + `K_yaw` + 2 aşamalı fren + eldiven sürüşü) | Normal çalışma, eldiven sürüşü, BLM APK ve Proje Pazarı |
| **`firmware/eldiven_esp32/`** | Eldiven vericisi: `50 Hz` IMU WP5 hareket sınıflandırma + `20 Hz` `ESP-NOW` TX + `ACK` RTT ölçümü (klasik `ESP32` & `ESP32-C3` uyumlu) | Eldiven ESP32 kartına yüklenir |
| **`firmware/denge_pid_ayar/`** | Bağımsız ayar/test aracı: RC kumandalı D-Pad (`WASD`/Ok/`Space`), `10 Hz` canlı `Açı / Hedef / Çıkış / Hız / İvme` grafikleri, `go <cm>`, `tr <deg>`, `hold` | Sadece PID veya mekanik değişimde grafikli ince ayar gerektiğinde |
| **`firmware/donanim_test/`** | Ek kütüphanesiz `Test B–E`: IMU ekseni, `4x` enkoder sayımı, motor yön pulse (`L+/R+`) ve otomatik ölü bölge (`DEADZONE`) taraması | Motor/kablo/IMU değiştiğinde sabitleri yeniden doğrulamak için |

---

## 2. Çift Çekirdek Ayrımı (`robot_esp32.ino`)

ESP32'nin iki çekirdeği **mutex (`portMUX_TYPE g_stateMux`)** korumalı `SharedState`, `RuntimePidCfg` ve `C1DiagSnap` yapılarıyla birbirini bloklamadan çalışır:

- **Core 0 (`taskCore0Comms`, `8192 B` stack, öncelik `2`, `10 ms` / `100 Hz`):**
  1. `WiFi.mode(WIFI_AP_STA)` — **aynı `Kanal 1`** üzerinde hem `ESP-NOW` (`STA`, MAC: `A4:F0:0F:77:94:80`) hem Web Panel (`SoftAP`: `CDTP-PID` / `12345678`, `http://192.168.4.1`) çalışır.
  2. `NimBLE-Arduino 2.x` GATT sunucusu (`CDTP-ROBOT`) ile `1 Hz` `16 B` Notify ve binary Write komutları.
  3. `ADC1` okumaları: `GPIO35` (`3S` batarya, `8` örnek ortalama, `BAT_DIV_RATIO = 4.55f`, `< 9.6 V` kilidi `300 ms` debounce + `10.0 V` histerezis), `GPIO34` (şarj plakası histerezis `10.5 V / 9.0 V`).
  4. `DC171` microswitch okuma (`GPIO13` kutu, `GPIO18` dock, `40 ms` debounce).
  5. **`0.5 s` (`500 ms`) Failsafe:** Geçerli eldiven paketi gelmezse otomatik `CMD_DUR`.
  6. `ESP-NOW ACK` gönderimi (`< 15–25 ms` hedef, şartname `≤ 200 ms`).
  7. `Preferences` (`NVS`, namespace `"cdtp_pid"`, `ver = 2`) ile canlı PID/denge açısı kaydetme ve sıfırlama.
  8. Seri Monitör CLI (`115200` baud) + `GPIO23` durum LED'i.

- **Core 1 (`taskCore1Control`, `6144 B` stack, öncelik `3`, `5 ms` / `200 Hz`, `vTaskDelayUntil`):**
  1. Saf `Wire.h` (`400 kHz`, `setTimeOut(5)`) ile `MPU6050` okuma (`±250 dps`, `±2 g`, `DLPF ~44 Hz`) ve açılışta `2 sn` gyro bias kalibrasyonu.
  2. Tamamlayıcı filtre: `pitch = 0.98 * (pitch + gyro * dt) + 0.02 * accel_pitch`.
  3. Göreli eğim: `rel_pitch = eff_pitch - cfg.target_deg` (`0.00°` = robot tam dik!).
  4. `> 40°` `FALLEN LATCH` koruması (`motorStopAll()`, `GPIO4 = LOW`, `< 15°` konumunda `2 sn` bekleyince otomatik kalkar).
  5. Otomatik devreye girme: `|rel_pitch| <= 4.0°` aralığında **`0.5 sn`** dik tutulunca `balance_armed = true` ve motorlar aktifleşir.
  6. `200 Hz` iç PID döngüsü + `50 Hz` dış konum/hız/yaw döngüsü + `20 kHz` `8-bit` LEDC PWM.

---

## 3. Haberleşme Protokolleri (`protokol.h`)

### 3.1 Eldiven → Robot `ESP-NOW` (`EldivenPaket`, `9 B`, `20 Hz`, Little-Endian)
| Bayt | Alan | Açıklama |
| :--- | :--- | :--- |
| `0` | `header` | Sabit `0xC7` |
| `1` | `cmd` | `0=DUR`, `1=ILERI`, `2=GERI`, `3=SOLA`, `4=SAGA` |
| `2..3` | `seq` | Sıra numarası (`u16`) — paket kaybı (`drop`) hesabı için |
| `4..5` | `glove_mv` | Eldiven pil gerilimi (`mV`) |
| `6` | `glove_pct` | Eldiven pil yüzdesi (`0–100`) |
| `7` | `flags` | `bit0=LOW_BAT`, `bit1=AUTO_IMU` |
| `8` | `crc8` | Bayt `0..7` üzerinde CRC-8/SMBUS (polinom `0x07`) |

### 3.2 Robot → Eldiven `ESP-NOW ACK` (`RobotAckPaket`, `6 B`, Little-Endian)
| Bayt | Alan | Açıklama |
| :--- | :--- | :--- |
| `0` | `header` | Sabit `0xA7` |
| `1..2` | `ack_seq` | Onaylanan eldiven `seq` numarası |
| `3` | `robot_mode` | `0=IDLE..5=FALLEN` |
| `4` | `status_flags` | `b0=FAILSAFE`, `b1=LOW_BAT`, `b2=CHARGING`, `b3=FALLEN`, `b4=CMD_REJECTED` |
| `5` | `crc8` | Bayt `0..4` üzerinde CRC-8/SMBUS |

### 3.3 Robot ↔ Android APK `BLE v1` (`referans/ble-protokol.md`)
- **Reklam Adı:** `CDTP-ROBOT` *(reklam paketinde Service UUID, scan response'da cihaz adı — `NimBLE 2.x` `31 B` sınırı için ayrılmıştır)*
- **Service UUID:** `4c1d0001-7a5e-4c8b-9e10-cd7b20261040`
- **Telemetri (`Notify`, `16 B`, `1 Hz`):** `4c1d0002-7a5e-4c8b-9e10-cd7b20261040`
  - `0: version(1)` · `1: flags (b0=şarj, b1=kutu sensör var, b2=kutu ok)` · `2..3: seq` · `4..7: t_ms` · `8..9: tilt_cdeg (i16, ×100)` · `10..11: battery_mv` · `12: battery_pct` · `13: mode (0..5)` · `14: last_cmd` · `15: reserved(0)`
- **Komut (`Write`, `1–2 B`):** `4c1d0003-7a5e-4c8b-9e10-cd7b20261040`
  - `0x01 <'A'|'B'|'C'|'E'>` (görev seç) · `0x02` (Testi Başlat) · `0x03` (Testi Bitir) · `0x10` (Ping)

---

## 4. Kontrol Algoritması (`200 Hz` PID + `K_yaw` + 2 Aşamalı Fren)

### 4.1 İç Döngü (`200 Hz` — Eğim Denge)
$$\text{hedef\_toplam} = \text{target\_deg} + \text{dis\_hedef\_deg}$$
$$\text{hata} = \text{pitch} - \text{hedef\_toplam}$$
$$u = K_p \cdot \text{hata} + K_i \cdot \text{clamp}\!\left(\int \text{hata}\,dt,\; \pm 35\right) + K_d \cdot \dot{\theta}_{\text{gyro}}$$

- **Sürekli (`C0`) yumuşak ölü bölge telafisi (`pwmYap`):** `|u| < 0.3 → 0`; `|u| < 3.0 → |u| · (deadzone/3 + 1)`; aksi halde `deadzone + |u|`, tavan `max_pwm`. Sıfır geçişinde dişli boşluğu titremesini önler.

### 4.2 Dış Döngü (`50 Hz` — Konum, Hız, Yön Kilidi ve 2 Aşamalı Fren)
- **Enkoder kinematiği:** `sol_cm = SOL_ENC_ISARET * encL * (π * 6.5 / 1320)`, `sag_cm = SAG_ENC_ISARET * encR * (π * 6.5 / 1320)`.
  - `konum_cm = 0.5 * (sol_cm + sag_cm)` · `yaw_deg = ((sol_cm - sag_cm) / 19.5) * 57.2958`
- **Hız & konum açısı kaydırma:** `dis_hedef_deg = clamp(-(Kv * (hiz - hedef_hiz) + Kx * (konum - hedef_konum)), ±4.5°)`
  - `DIS_SINIR_DEG = 4.5°` sınırı, üstte ilaç kutusu/yük varken aşırı öne yatıp kaçmayı engeller.
- **Yön kilidi (`K_yaw`):** `yaw_out = clamp(-(Kyaw * (yaw - hedef_yaw) + 0.06 * yaw_hiz), ±45 PWM)`
  - İki motor arasındaki sürtünme farkından doğan kendi kendine sağa/sola dönmeyi sıfırlar.
  - Motor çıkışı: `motorSur(u + yaw_out, u - yaw_out)`.
- **2 Aşamalı Yumuşak Frenleme (Salınım Önleyici):**
  - Sürüş sırasında (`CMD_ILERI / CMD_GERI`) `hedef_konum = konum` tutulur (geri çekme yapılmaz).
  - Komut bırakıldığında (`cur_lin == 0`):
    1. **Aşama 1 (`braking = true`):** `hedef_konum = konum` tutulup yalnızca `Kv` ile saf hız freni yapılır (lastik gibi geri zıplama yok).
    2. **Aşama 2 (`|hiz| ≤ 4 cm/s` ve `|hedef_hiz| ≤ 1 cm/s`, `150 ms`):** `braking = false` olur ve `Kx` robotu durduğu noktaya kilitler.

---

## 5. `robot_esp32/config.h` İçindeki Önemli Anahtarlar ve Kilitler

| Sembol | Şu Anki Değer (`22.12`) | Anlamı |
| :--- | :--- | :--- |
| `WOKWI_SIM` | `0` | Gerçek donanım (`ESP-NOW + BLE + Web` aktif) |
| `USE_NIMBLE` / `NIMBLE_LIB_MAJOR` | `1` / `2` | `NimBLE-Arduino 2.x` |
| `ENABLE_PID_STUB` | **`0`** | Gerçek `200 Hz` PID aktif |
| `STRICT_GLOVE_MAC` | **`1`** | Sadece klasik `ESP32 Dev Kit` (`68:09:47:57:EB:0C`) kabul edilir *(yeni eldiven gelirse `GLOVE_MAC_BYTES` güncellenir)* |
| `BAT_DIVIDER_CONNECTED` | **`1`** | `< 9.6 V` hareket kilidi aktif |
| `BAT_DIV_RATIO` | **`4.55f`** | `21.12` multimetre kalibrasyonu (`11.47 V / 2.521 V`) |
| `BOX_SENSOR_PRESENT` | **`0`** | `DC171` (`GPIO13`) takılınca **`1`** yapılacak! |
| `PID_TARGET_DEG` | **`6.30f`** | Yedek IMU varsayılan açısı *(Web Panel `Kalıcı Kaydet` ile NVS'ye yazılabilir)* |

---

## 6. Eldiven WP5 Hareket Sınıflandırma Mantığı (`eldiven_esp32.ino`)
- **Açılışta:** `500 ms` (`25 × 20 ms`) ivmeölçer ofset kalibrasyonu yapılır (`CMD_DUR` gider).
- **Nötr Kilit:** `|pitch| < 15°` ve `|roll| < 15°` sağlanınca `g_armed = true` (hareket izni aktif).
- **Histerezis & Debounce:** Giriş eşiği **`25°`**, çıkış eşiği **`15°`**, kararlılık **`DEBOUNCE_N = 4`** (`80 ms`).
