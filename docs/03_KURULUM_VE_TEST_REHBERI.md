# 03 — Arduino IDE Kurulumu, Kalibrasyon Sabitleri ve Adım Adım Test Rehberi

Bu rehber, sıfırdan gelen bir ekip üyesinin kodu derleyip yüklemesini, donanım sabitlerini doğrulamasını ve `Ö1/Ö2/Ö4` canlı testini çalıştırmasını adım adım anlatır.

---

## 1. Arduino IDE 2.x Kurulumu

1. **Board URL:** `File → Preferences → Additional Boards Manager URLs`:
   ```text
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```
2. **Boards Manager:** `esp32 by Espressif Systems` — doğrulanan sürüm: **`3.3.12`** *(kodlar hem Core 3.x hem 2.x uyumludur)*.
3. **Library Manager:**
   - Robot (`robot_esp32`) için: **`NimBLE-Arduino` `2.x`** *(tek harici kütüphane!)*.
   - `eldiven_esp32`, `denge_pid_ayar` ve `donanim_test` için **ek kütüphane gerekmez**.
4. **Seri Monitör:** `115200` baud, satır sonu: **`New Line`** *(Yeni Satır)*.

### Kart Seçimi (Çok Önemli!)
| Firmware | Board | Partition Scheme | Ek Ayar |
| :--- | :--- | :--- | :--- |
| **`robot_esp32`** | `ESP32 Dev Module` | **`Huge APP (3MB No OTA/1MB SPIFFS)`** *(ZORUNLU — %90 Flash sınırı!)* | Upload Speed `921600` (sorun olursa `115200`) |
| **`eldiven_esp32` (`ESP32-S3 SuperMini` — Aktif)** | `ESP32S3 Dev Module` | `Default 4MB with spiffs` | **`USB CDC On Boot: Enabled`**, `DIO 80MHz`, `PSRAM: Disabled` *(ilk yüklemede `BOOT+RST`)* |
| **`eldiven_esp32` (Klasik ESP32 — Yedek)** | `ESP32 Dev Module` | `Default 4MB` | — |
| **`eldiven_esp32` (ESP32-C3 Mini)** | `ESP32C3 Dev Module` | `Default 4MB` | **`USB CDC On Boot: Enabled`** |
| **`denge_pid_ayar` / `donanim_test`** | `ESP32 Dev Module` | `Default 4MB` | — |

---

## 2. Doğrulanmış Donanım Kalibrasyon Sabitleri (`19–22.12.2026`)

| Sabit | Değer | Ölçüm Kaynağı / Anlamı |
| :--- | :--- | :--- |
| `IMU_YAN` | `0` | `MPU6050` `X` ekseni ön–arka doğrultuda |
| `ACI_ISARET` | `-1.0f` | Robot öne yatınca açı (`pitch`) pozitif (`+`) |
| `GYRO_ISARET` | `-1.0f` | Robot öne yatınca `gyroHiz` pozitif (`+`) |
| `SOL_ENC_ISARET` | `+1` | Sol teker 1 tur öne → `ENC_L = +1216` |
| `SAG_ENC_ISARET` | `-1` | Sağ teker 1 tur öne → `ENC_R = -1298` |
| `TUR_BASINA_SAYIM` | `1320.0f` | `1:30` redüktör × `4x` quadrature (teorik) |
| `SOL_MOTOR_YON` | `-1` | `+` komut sol tekeri öne döndürür (`L+` testte `-2910` geriydi) |
| `SAG_MOTOR_YON` | `+1` | `+` komut sağ tekeri öne döndürür (`R+` testte `-3118` ileriydi) |
| `OLU_BOLGE` (kalkış / PID) | `40` / `30.0f` | İki motorda da kalkış eşiği `PWM 40`; yumuşak rampada `30.0f` |
| `TEKER_CAPI_CM` | `6.5f` | Sarı TT dış lastik çapı (`Ø65 mm`) |
| `TEKER_ARASI_CM` | `19.5f` | `22 cm` dış genişlik / `2.7 cm` lastik → merkezler arası |
| `BAT_DIV_RATIO` | `4.55f` | `11.47 V` (multimetre) / `2.521 V` (`GPIO35` ADC) |
| **Robot Wi-Fi MAC** | `A4:F0:0F:77:94:80` | `eldiven_esp32.ino` → `kRobotMac` |
| **Eldiven Wi-Fi MAC (`S3 SuperMini`)** | `E0:72:A1:E9:F8:78` | `robot_esp32/config.h` → `GLOVE_MAC_BYTES` *(eski klasik: `68:09:47:57:EB:0C`)* |

### Doğrulanmış Başlangıç PID & Hareket Seti (`22.12.2026`)
- **`Kp = 38.0`** · **`Ki = 30.0`** · **`Kd = 1.2`** · **`Kv = 0.14`** · **`Kx = 0.02`**
- **`oluBolge = 30.0`** · **`maxPwm = 255`** · **`Kyaw = 1.5`** · **`K_YAW_D = 0.06`**
- **`DRIVE_CRUISE_CMS = 20.0 cm/s`** · **`TURN_RATE_DPS = 55.0 °/s`** · **`MAX_ACCEL_CMS2 = 25.0 cm/s²`** · **`DIS_SINIR_DEG = 4.5°`**
- **`PID_TARGET_DEG = 6.30°`** *(yeni yedek `MPU6050` montaj açısı; Web Panel `o` + `Kalıcı Kaydet` ile değiştirilebilir)*

---

## 3. Adım Adım Yükleme ve Güvenlik Kontrol Listesi

### Enerji Vermeden Önce (Multimetre BIP)
- `3V3` rayı ↔ `Ortak GND` rayı: **Sessiz** (kısa devre yok).
- `GPIO4` adası ↔ `Ortak GND` rayı: **`~10 kΩ`** (`9.5–10.5 kΩ`).
- `Sol/Sağ BTS7960B B-` ↔ `Ortak GND` rayı ↔ `ESP32 GND`: **Kesintisiz BİP**.
- `MP1584 OUT+ ↔ OUT-` *(ESP32'ye takmadan boşta)*: **`5.00 V`** (`4.95–5.05 V`).
- `100 kΩ / 27 kΩ` Orta Düğüm ↔ `GND` *(`GPIO35`'e takmadan önce)*: **`≤ 2.7 V`** (`11.47 V` pilde `~2.47 V`).

### Robot Yükleme & Canlı Açı Ayarı
1. **Acil Stop'a bas** *(veya `VIN` kablosunu çıkar)* → PC USB'yi Robot ESP32'ye tak.
2. `firmware/robot_esp32/robot_esp32.ino` dosyasını **`Huge APP (3MB)`** ile yükle.
3. Seri Monitör'de **`[INIT] ESP-NOW hazir | Kanal=1 | Robot MAC=A4:F0:0F:77:94:80`** ve **`[INIT] NimBLE GATT hazir (BLM BLE v1: CDTP-ROBOT)`** satırlarını gör.
4. USB'yi çıkar, robotu sabit yaslayıp Acil Stop'u aç (ilk `2 sn` gyro kalibrasyonu — dokunma).
5. Telefondan **`CDTP-PID`** (`12345678`) → **`http://192.168.4.1`** aç.
6. Robotu düz zeminde tam dik tut, **`Ham Pitch (°)`** değerini gör → gerekirse **`Denge Açısı Al (o)`** ve **`Kalıcı Kaydet (Flash)`** bas.

### Eldiven Yükleme & 4 Yön Kontrolü
1. `firmware/eldiven_esp32/eldiven_esp32.ino` dosyasını **`ESP32S3 Dev Module`** (`USB CDC On Boot: Enabled`, `DIO 80MHz`, `PSRAM: Disabled`) ile yükle *(gerekirse `BOOT` basılı tut + `RST` bas bırak)*.
2. Eldiveni düz tutarak `RST` bas → **`[WP5] Notr konum onaylandi -> hareket izni AKTIF`**.
3. Öne/arkaya/sola/sağa eğerek `ILERI / GERI / SOLA / SAGA / DUR` çıktısını doğrula *(ters eksen olursa `PITCH_SIGN` / `ROLL_SIGN` `-1.0f`)*.
4. Robot açıkken (yatık olsa bile) eldiven Seri Monitör'de `ack` sayacının **`~20/sn`** arttığını ve `STATS` yazınca **`Kayip=0.00%`** olduğunu doğrula.

### 3'lü Canlı Sürüş & APK Testi
1. Eldiveni düz tut (`cmd=DUR`).
2. Robotu düz zeminde dik tut → `2 sn` (`FALLEN` kalkar) + `0.5 sn` (`|rel_pitch| ≤ 4°`) → motorlar otomatik devreye girer (`BALANCE`).
3. Telefonda **`CDTP-Izleme-0.3.0`** uygulamasını açıp **`CDTP-ROBOT`**'a bağlan (`1 Hz` eğim `~0°`, pil `%` görünür).
4. Eldivenle ileri/geri/sola/sağa komutları verip modun `DRIVE ↔ BALANCE` geçişini ve durma tepkisini test et.
