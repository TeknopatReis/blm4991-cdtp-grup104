#pragma once

// ============================================================================
// BLM4991 (CDTP) — Grup 104 — Robot ESP32-WROOM-32D Konfigurasyonu (WP4)
// ============================================================================
// Kartsiz gelistirme anahtari:
//   1 = Wokwi sanal simulasyon (Wi-Fi / ESP-NOW / BLE devre disi, Serial test aktif)
//   0 = Gercek ESP32-WROOM-32D (ESP-NOW + BLE coexistence aktif)
#define WOKWI_SIM               0

// BLE kutuphane secimi (yalnizca WOKWI_SIM == 0 iken kullanilir):
//   1 = NimBLE-Arduino (onerilen, dusuk RAM ve ESP-NOW ile iyi uyum)
//   0 = ESP32 yerlesik BLEDevice.h (NimBLE kurulu degilse yedek / fallback)
#define USE_NIMBLE              1

// NimBLE-Arduino surumu (USE_NIMBLE == 1 iken):
//   2 = NimBLE-Arduino 2.x (Arduino Library Manager'daki guncel 2.x)
//   1 = NimBLE-Arduino 1.4.x
#define NIMBLE_LIB_MAJOR        2

// Core 1 PID durumu:
//   1 = Guvenli WP4 stub (IMU okur, fallen/charging/failsafe uygular, motor PWM surmez)
//   0 = 200 Hz denge PID + K_yaw + eldiven surus kontrolu pid_step_200hz() icinde aktif
#define ENABLE_PID_STUB         0

// ============================================================================
// ESP-NOW Ag ve Eslesme Ayarlari
// ============================================================================
// Robot ve Eldiven ESP32 ayni Wi-Fi kanalinda sabit kalmalidir.
#define ESPNOW_CHANNEL          1

// 0 = Gecerli eldiven paketi geldiginde kaynak MAC otomatik peer olarak eklenir (ilk test)
// 1 = Yalnizca asagidaki GLOVE_MAC_BYTES adresinden gelen paketler kabul edilir (Proje Pazari)
#define STRICT_GLOVE_MAC        1

// 14.12.2026 fiziksel klasik ESP32 Dev Kit eldiven WiFi MAC: 68:09:47:57:EB:0C
// (24.12'de denenen ESP32-S3 SuperMini isinma/donma yaptigi icin klasik ESP32'ye donuldu: E0:72:A1:E9:F8:78)
#define GLOVE_MAC_BYTES         { 0x68, 0x09, 0x47, 0x57, 0xEB, 0x0C }

// ============================================================================
// Kesin Robot ESP32-WROOM-32D Pin Haritasi (dersler/BLM4991-cdtp.md ile eslesik)
// ============================================================================
#define PIN_I2C_SDA             21
#define PIN_I2C_SCL             22
#define PIN_MPU_INT             19  // Opsiyonel IMU kesme pini

#define PIN_MOTOR_L_RPWM        27
#define PIN_MOTOR_L_LPWM        14
#define PIN_MOTOR_R_RPWM        16
#define PIN_MOTOR_R_LPWM        17
#define PIN_MOTOR_ENABLE        4   // 2x BTS7960B (R_EN + L_EN); GND'ye 10 kOhm pull-down sart

#define PIN_ENC_L_A             32
#define PIN_ENC_L_B             33
#define PIN_ENC_R_A             25
#define PIN_ENC_R_B             26

#define PIN_IR_LEFT             36  // VP (input-only) — Sol TSOP4038 OUT
#define PIN_IR_RIGHT            39  // VN (input-only) — Sag TSOP4038 OUT

#define PIN_SW_BOX              13  // DC171 #1 (box_flag), INPUT_PULLUP (LOW = kutu var)
#define PIN_SW_DOCK             18  // DC171 #2 (dock_switch), INPUT_PULLUP (LOW = istasyonda)

#define PIN_ADC_BAT             35  // ADC1_CH7: 3S pil -> 100k / 27k bolucu + 100 nF
#define PIN_ADC_CHG             34  // ADC1_CH6: + sarj plakasi -> bolucu + 100 nF

#define PIN_STATUS_LED          23  // Durum LED'i + 220 Ohm

// Compile-time donanim guvenlik korumasi
#if (PIN_I2C_SDA == 8) || (PIN_I2C_SDA == 9) || (PIN_I2C_SCL == 8) || (PIN_I2C_SCL == 9)
#error "GPIO8/GPIO9 klasik ESP32'de dahili SPI Flash pinidir! I2C icin GPIO21/22 kullanin."
#endif

#if (PIN_ADC_BAT < 32) || (PIN_ADC_BAT > 39) || (PIN_ADC_CHG < 32) || (PIN_ADC_CHG > 39)
#error "Wi-Fi/ESP-NOW acikken ADC2 calismaz! Batarya ve sarj olcumu ADC1 (GPIO32-39) olmalidir."
#endif

// ============================================================================
// ADC Gerilim Boluculer & Guvenlik Esikleri
// ============================================================================
// 21.12.2026 multimetre kalibrasyonu (11.47 V / 2.521 V) -> 100k / 27k gercek oran
#define BAT_DIV_RATIO           4.55f

// Sarj hatti bolucu orani (Yigit'in gercek direnclerine gore gerekirse guncelleyin)
#define CHG_DIV_RATIO           (127.0f / 27.0f)

#define ADC_AVG_SAMPLES         8

// 3S Li-Ion guvenlik ve yuzde esikleri
#define BAT_MIN_MV              9600U   // < 9.6 V: yeni hareket komutu reddedilir
#define BAT_RECOVER_MV          10000U  // Histerezis toparlanma esigi
#define BAT_EMPTY_MV            9000U   // %0 referansi
#define BAT_FULL_MV             12600U  // %100 referansi (3 x 4.2 V)
#define BAT_LOW_DEBOUNCE_MS     300UL
// 0 = 3S pil bolucusu henuz takili degil (USB masa testinde GPIO35 bosta low_bat kilitlemez)
// 1 = Gercek 3S batarya + 100k/27k bolucu bagli (< 9.6V koruma aktif)
#define BAT_DIVIDER_CONNECTED   1

// Sarj plakasi algilama histerezisi
#define CHG_ON_MV               10500U
#define CHG_OFF_MV              9000U

// Denge dusme korumasi
#define PITCH_FALLEN_DEG        40.0f   // |pitch| > 40 deg -> GPIO4 LOW & MODE_FALLEN
#define PITCH_RECOVER_DEG       15.0f   // Kurtarma icin dik araligi
#define FALLEN_RECOVER_HOLD_MS  2000UL  // Dik pozisyonda bekleme suresi

// Zamanlama sabitleri
#define FAILSAFE_TIMEOUT_MS     500UL   // 0.5 s gecerli eldiven paketi gelmezse DUR
#define TELEMETRY_PERIOD_MS     1000UL  // 1 Hz BLE Notify
#define CORE0_LOOP_MS           10UL    // 100 Hz Core 0 servis dongusu (ACK < 15 ms + Web HTTP)
#define CORE1_LOOP_MS           5UL     // 200 Hz Core 1 PID dongusu
#define SWITCH_DEBOUNCE_MS      40UL
#define BOX_SENSOR_PRESENT      0   // 1 = DC171 (GPIO13) takili, 0 = henuz takili degil (BLM bit1=0)
#define MOTOR_PWM_FREQ_HZ       20000UL
#define MOTOR_PWM_RES_BITS      8

// ============================================================================
// 19.12–22.12.2026 Fiziksel Donanim & PID Kalibrasyon Sabitleri
// ============================================================================
#define IMU_YAN                 0       // X ekseni on-arka
#define ACI_ISARET              -1.0f   // One yatinca pitch pozitif (+)
#define GYRO_ISARET             -1.0f   // One yatinca gyroHiz pozitif (+)
#define SOL_ENC_ISARET          1       // One donuste +1216 sayim/tur
#define SAG_ENC_ISARET          -1      // One donuste +1298 sayim/tur
#define TUR_BASINA_SAYIM        1320.0f // 1:30 reduktor x 4x quadrature
#define SOL_MOTOR_YON           -1      // + komut sol tekeri ONE dondurur
#define SAG_MOTOR_YON           1       // + komut sag tekeri ONE dondurur
#define TEKER_CAPI_CM           6.5f
#define TEKER_ARASI_CM          19.5f

#define PID_KP                  38.0f
#define PID_KI                  30.0f
#define PID_KD                  1.2f
#define PID_KV                  0.14f
#define PID_KX                  0.02f
#define PID_TARGET_DEG          6.30f   // 22.12.2026 yeni MPU6050 denge acisi (Web/NVS ile canli degisir)
#define PID_DEADZONE            30.0f
#define PID_MAX_PWM             255.0f
#define PID_KYAW                1.5f
#define PID_KYAW_D              0.06f
#define DRIVE_CRUISE_CMS        20.0f   // Eldiven komutu surus hizi (cm/s)
#define TURN_RATE_DPS           55.0f   // Sola/saga donus hizi (deg/s)
#define MAX_ACCEL_CMS2          25.0f   // Yumusak hizlanma/frenleme ivmesi
#define MAX_TURN_PWM            45.0f
#define DIS_SINIR_DEG           4.5f
#define INTEGRAL_SINIR          35.0f
#define BASLAMA_PAYI_DEG        4.0f
#define BASLAMA_BEKLE_MS        500UL
#define BRAKE_SETTLE_MS         150UL
#define GYRO_CAL_MS             2000UL

// Wi-Fi AP Web Ayar Paneli (ESP-NOW ile ayni Kanal 1 uzerinde calisir)
#define WIFI_AP_SSID            "CDTP-PID"
#define WIFI_AP_PASS            "12345678"

// ============================================================================
// BLE GATT UUID'leri (BLM Ekibi Kesin Sozlesme: BLE Protokolu v1)
// Kaynak: CDTP-Izleme-0.2.1/docs/ble-protokol.md & BleSpec.kt
// ============================================================================
#define BLE_DEVICE_NAME         "CDTP-ROBOT"
#define BLE_SERVICE_UUID        "4c1d0001-7a5e-4c8b-9e10-cd7b20261040"
#define BLE_CHAR_TELEM_UUID     "4c1d0002-7a5e-4c8b-9e10-cd7b20261040"  // Notify (16 B, v1)
#define BLE_CHAR_CMD_UUID       "4c1d0003-7a5e-4c8b-9e10-cd7b20261040"  // Write / WriteNR (1-2 B)
