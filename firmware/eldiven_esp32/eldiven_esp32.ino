// ============================================================================
// BLM4991 (CDTP) — Grup 104 — Eldiven ESP32 Firmware (WP4 + BME WP5)
// 50 Hz IMU Okuma + Kalibrasyon/Notr Kilidi + Histerezis/Debounce
// 20 Hz EldivenPaket (9 B) ESP-NOW TX + RobotAckPaket (6 B) RTT Olcumu
// Uyumluluk: ESP32-S3 SuperMini (ESP32S3 Dev Module), ESP32-C3 Mini ve Klasik ESP32
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <math.h>
#include <string.h>

#include "protokol.h"

// ============================================================================
// Kullanici ve Donanim Anahtarlari (Yarin eldiven gelince buradan ayarlanir)
// ============================================================================
#define WOKWI_SIM           0   // 0 = Gercek ESP32 + ESP-NOW aktif | 1 = Wokwi simulasyon
#define ESPNOW_CHANNEL      1

// 13.12.2026 fiziksel Robot ESP32-WROOM-32D WiFi MAC: A4:F0:0F:77:94:80
static const uint8_t kRobotMac[6] = { 0xA4, 0xF0, 0x0F, 0x77, 0x94, 0x80 };

#define START_IN_AUTO_IMU   1   // 1 = Acilista kalibrasyon + notr kilidi sonrasi otomatik calis
#define ENABLE_BAT_ADC      0   // 0 = Pil/bolucu netlesene kadar sabit %80 (sahte LOW_BAT onler)
#define ENABLE_CALIB_BTN    0   // 0 = Buton yok; acilista otomatik kalibrasyon yapilir
#define C3_TX_POWER_FIX     1   // 1 = ESP32-C3 SuperMini seramik anten icin 8.5 dBm TX duzeltmesi

// ============================================================================
// Kart Turune Gore Otomatik Pin Haritasi
// Arduino IDE -> Tools -> Board -> ESP32S3 / ESP32C3 / ESP32 Dev Module secilirse
// CONFIG_IDF_TARGET_ESP32S3 veya CONFIG_IDF_TARGET_ESP32C3 otomatik tanimlanir.
// ============================================================================
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  #define PIN_I2C_SDA       12  // ESP32-S3 SuperMini: SDA=GPIO12, SCL=GPIO13 (strapping disi)
  #define PIN_I2C_SCL       13
  #define PIN_CALIB_BTN     5
  #define PIN_ADC_GLOVE_BAT 1   // ESP32-S3 ADC1: GPIO1..GPIO10
  #define ENABLE_STATUS_LED 0   // S3 SuperMini'de yerlesik LED WS2812 RGB (GPIO48); GPIO23 yok
  #define PIN_STATUS_LED    48

  #if (PIN_I2C_SDA >= 26 && PIN_I2C_SDA <= 37) || (PIN_I2C_SCL >= 26 && PIN_I2C_SCL <= 37)
    #error "ESP32-S3'te GPIO26-37 dahili Flash/PSRAM pinleridir!"
  #endif
  #if ENABLE_BAT_ADC && ((PIN_ADC_GLOVE_BAT < 1) || (PIN_ADC_GLOVE_BAT > 10))
    #error "ESP32-S3'te Wi-Fi/ESP-NOW acikken yalnizca ADC1 (GPIO1-10) okunabilir!"
  #endif
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
  #define PIN_I2C_SDA       3   // G, 3V3, 4, 3 ayni sirada ardışık ve strapping disi
  #define PIN_I2C_SCL       4
  #define PIN_CALIB_BTN     5
  #define PIN_ADC_GLOVE_BAT 0   // ESP32-C3 ADC1: GPIO0..GPIO4
  #define ENABLE_STATUS_LED 1   // Dahili mavi LED (GPIO8, active-LOW)
  #define PIN_STATUS_LED    8

  #if (PIN_I2C_SDA >= 12 && PIN_I2C_SDA <= 17) || (PIN_I2C_SCL >= 12 && PIN_I2C_SCL <= 17)
    #error "ESP32-C3'te GPIO12-17 dahili SPI Flash pinleridir!"
  #endif
  #if ENABLE_BAT_ADC && (PIN_ADC_GLOVE_BAT > 4)
    #error "ESP32-C3'te Wi-Fi/ESP-NOW acikken yalnizca ADC1 (GPIO0-4) okunabilir!"
  #endif
  #if ENABLE_STATUS_LED && ((PIN_STATUS_LED == PIN_I2C_SDA) || (PIN_STATUS_LED == PIN_I2C_SCL))
    #error "PIN_STATUS_LED I2C pinleriyle cakisiyor!"
  #endif
#else
  #define PIN_I2C_SDA       21
  #define PIN_I2C_SCL       22
  #define PIN_CALIB_BTN     5
  #define PIN_ADC_GLOVE_BAT 34  // Klasik ESP32 ADC1: GPIO32..GPIO39
  #define ENABLE_STATUS_LED 1
  #define PIN_STATUS_LED    23

  #if (PIN_I2C_SDA == 8) || (PIN_I2C_SDA == 9) || (PIN_I2C_SCL == 8) || (PIN_I2C_SCL == 9)
    #error "GPIO8/GPIO9 klasik ESP32'de dahili SPI Flash pinidir! I2C icin GPIO21/22 kullanin."
  #endif
  #if ENABLE_BAT_ADC && ((PIN_ADC_GLOVE_BAT < 32) || (PIN_ADC_GLOVE_BAT > 39))
    #error "Wi-Fi/ESP-NOW acikken ADC2 okunamaz! Eldiven pil ADC'si ADC1 (GPIO32-39) olmalidir."
  #endif
#endif

// Pil bolucu & esikler (ENABLE_BAT_ADC == 1 yapildiginda pil tipine gore guncelleyin)
// Ornek: 1S Li-Ion (3.0-4.2V) -> 100k / 100k bolucu (ratio = 2.0f), min ~3300 mV
#define GLOVE_DIV_RATIO     2.0f
#define ADC_AVG_SAMPLES     8
#define GLOVE_BAT_MIN_MV    3300U
#define GLOVE_BAT_EMPTY_MV  3200U
#define GLOVE_BAT_FULL_MV   4200U

// BME WP5 Hareket Siniflandirma Sabitleri (ters yon cikarsa -1.0f yapin)
static constexpr float PITCH_SIGN      = 1.0f;
static constexpr float ROLL_SIGN       = 1.0f;
static constexpr float ENTER_DEG       = 25.0f;
static constexpr float EXIT_DEG        = 15.0f;
static constexpr int   DEBOUNCE_N      = 4;
static constexpr float kRadToDeg       = 57.2957795f;
static constexpr float kDegToRad       = 0.0174532925f;

#define IMU_PERIOD_MS       20UL   // 50 Hz IMU / debounce dongusu (BME LOOP_MS = 20)
#define TX_PERIOD_MS        50UL   // 20 Hz ESP-NOW paket hizi
#define ACK_TIMEOUT_MS      200UL  // Robot -> Eldiven ACK <= 200 ms hedefi
#define CALIB_TOTAL_STEPS   25U    // 25 x 20 ms = 500 ms non-blocking kalibrasyon
#define CALIB_MIN_VALID     22U

#if !WOKWI_SIM
#include <WiFi.h>
#if __has_include(<esp_idf_version.h>)
#include <esp_idf_version.h>
#endif
#include <esp_now.h>
#include <esp_wifi.h>
#endif

// ============================================================================
// Paylasilan ACK & RTT Takip Durumu (Wi-Fi Task <-> Arduino Loop)
// ============================================================================
struct TxSlot {
  uint16_t seq;
  uint32_t tx_ms;
  bool     active;
};

static portMUX_TYPE g_gloveMux = portMUX_INITIALIZER_UNLOCKED;

static constexpr size_t kAckWindow = 16;
static TxSlot   g_txSlots[kAckWindow] = {};
static uint32_t g_txTotal             = 0U;
static uint32_t g_txSendFail          = 0U;
static uint32_t g_ackRxCount          = 0U;
static uint32_t g_ackCrcErr           = 0U;
static uint32_t g_ackOver200Count     = 0U;
static uint32_t g_rttSumMs            = 0U;
static uint32_t g_rttLastMs           = 0U;
static uint32_t g_rttMaxMs            = 0U;
static uint8_t  g_lastAckMode         = MODE_BALANCE;
static uint8_t  g_lastAckFlags        = 0U;
static bool     g_ackAlertPending     = false;

static void trackerRecordTx(uint16_t seq, uint32_t now_ms) {
  portENTER_CRITICAL(&g_gloveMux);
  const size_t idx = seq % kAckWindow;
  g_txSlots[idx].seq    = seq;
  g_txSlots[idx].tx_ms  = now_ms;
  g_txSlots[idx].active = true;
  g_txTotal += 1U;
  portEXIT_CRITICAL(&g_gloveMux);
}

static void handleIncomingAckBytes(const uint8_t* data, int len) {
  if (data == nullptr || len != static_cast<int>(sizeof(RobotAckPaket))) {
    portENTER_CRITICAL(&g_gloveMux);
    g_ackCrcErr += 1U;
    portEXIT_CRITICAL(&g_gloveMux);
    return;
  }
  RobotAckPaket ack;
  memcpy(&ack, data, sizeof(RobotAckPaket));
  if (!proto_validate_ack(ack)) {
    portENTER_CRITICAL(&g_gloveMux);
    g_ackCrcErr += 1U;
    portEXIT_CRITICAL(&g_gloveMux);
    return;
  }

  const uint32_t now_ms = millis();
  portENTER_CRITICAL(&g_gloveMux);
  const size_t idx = ack.ack_seq % kAckWindow;
  if (g_txSlots[idx].active && g_txSlots[idx].seq == ack.ack_seq) {
    const uint32_t rtt = (now_ms >= g_txSlots[idx].tx_ms) ? (now_ms - g_txSlots[idx].tx_ms) : 0U;
    g_txSlots[idx].active = false;
    g_rttLastMs = rtt;
    g_rttSumMs += rtt;
    if (rtt > g_rttMaxMs) {
      g_rttMaxMs = rtt;
    }
    if (rtt > ACK_TIMEOUT_MS) {
      g_ackOver200Count += 1U;
    }
  }
  g_ackRxCount += 1U;
  if (ack.status_flags != g_lastAckFlags && ack.status_flags != 0U) {
    g_ackAlertPending = true;
  }
  g_lastAckMode  = ack.robot_mode;
  g_lastAckFlags = ack.status_flags;
  portEXIT_CRITICAL(&g_gloveMux);
}

#if !WOKWI_SIM
#if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
static void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  (void)info;
  handleIncomingAckBytes(data, len);
}
#else
static void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
  (void)mac;
  handleIncomingAckBytes(data, len);
}
#endif

#if defined(ESP_IDF_VERSION_MAJOR) && \
    ((ESP_IDF_VERSION_MAJOR > 5) || (ESP_IDF_VERSION_MAJOR == 5 && ESP_IDF_VERSION_MINOR >= 5))
static void onEspNowSend(const wifi_tx_info_t* tx_info, esp_now_send_status_t status) {
  (void)tx_info;
  if (status != ESP_NOW_SEND_SUCCESS) {
    portENTER_CRITICAL(&g_gloveMux);
    g_txSendFail += 1U;
    portEXIT_CRITICAL(&g_gloveMux);
  }
}
#else
static void onEspNowSend(const uint8_t* mac_addr, esp_now_send_status_t status) {
  (void)mac_addr;
  if (status != ESP_NOW_SEND_SUCCESS) {
    portENTER_CRITICAL(&g_gloveMux);
    g_txSendFail += 1U;
    portEXIT_CRITICAL(&g_gloveMux);
  }
}
#endif
#endif  // !WOKWI_SIM

// ============================================================================
// MPU6050 Okuma (Saf Wire.h) ve BME WP5 Hareket Siniflandirma
// ============================================================================
static bool mpu6050Init() {
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x00);
  if (Wire.endTransmission(true) != 0) {
    return false;
  }
  Wire.beginTransmission(0x68);
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission(true);
  return true;
}

static bool mpu6050ReadAccel(float* ax, float* ay, float* az) {
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  const uint8_t got = Wire.requestFrom(static_cast<uint8_t>(0x68), static_cast<uint8_t>(6), static_cast<uint8_t>(true));
  if (got != 6U) {
    return false;
  }
  const int16_t raw_x = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  const int16_t raw_y = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  const int16_t raw_z = static_cast<int16_t>((Wire.read() << 8) | Wire.read());

  *ax = static_cast<float>(raw_x) / 16384.0f;
  *ay = static_cast<float>(raw_y) / 16384.0f;
  *az = static_cast<float>(raw_z) / 16384.0f;
  return true;
}

static void computeAccelAngles(float ax, float ay, float az, float* pitch_deg, float* roll_deg) {
  *pitch_deg = atan2f(-ax, sqrtf(ay * ay + az * az)) * kRadToDeg;
  *roll_deg  = atan2f(ay, az) * kRadToDeg;
}

// +/-180 derece sinirinda sicrama onleyici aci farki
static float wrapDeg180(float deg) {
  while (deg > 180.0f)  deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

// BME WP5 siniflandirma mantigi: 25 deg giris / 15 deg cikis histerezis
static uint8_t classifyGesture(float pitch_deg, float roll_deg, uint8_t current_cmd) {
  const float ap = fabsf(pitch_deg);
  const float ar = fabsf(roll_deg);

  if (ap < EXIT_DEG && ar < EXIT_DEG) {
    return CMD_DUR;
  }
  if (ap >= ENTER_DEG || ar >= ENTER_DEG) {
    if (ap >= ar) {
      return (pitch_deg > 0.0f) ? CMD_ILERI : CMD_GERI;
    }
    return (roll_deg > 0.0f) ? CMD_SAGA : CMD_SOLA;
  }
  return current_cmd;
}

// ============================================================================
// Pil Olcumu, WP5 Durumu & Seri Monitor Yardimcilari
// ============================================================================
static void readGloveBattery(uint16_t* out_mv, uint8_t* out_pct, bool* out_low) {
#if ENABLE_BAT_ADC
  uint32_t acc = 0U;
  for (uint8_t i = 0; i < ADC_AVG_SAMPLES; ++i) {
  #if WOKWI_SIM
    acc += static_cast<uint32_t>(analogRead(PIN_ADC_GLOVE_BAT)) * 3300UL / 4095UL;
  #else
    acc += analogReadMilliVolts(PIN_ADC_GLOVE_BAT);
  #endif
  }
  const uint16_t adc_mv = static_cast<uint16_t>(acc / ADC_AVG_SAMPLES);
  const uint16_t mv     = static_cast<uint16_t>(lroundf(static_cast<float>(adc_mv) * GLOVE_DIV_RATIO));
  uint8_t pct = 0U;
  if (mv >= GLOVE_BAT_FULL_MV) {
    pct = 100U;
  } else if (mv > GLOVE_BAT_EMPTY_MV) {
    pct = static_cast<uint8_t>((static_cast<uint32_t>(mv - GLOVE_BAT_EMPTY_MV) * 100UL) /
                               (GLOVE_BAT_FULL_MV - GLOVE_BAT_EMPTY_MV));
  }
  *out_mv  = mv;
  *out_pct = pct;
  *out_low = (mv < GLOVE_BAT_MIN_MV);
#else
  // Yeni pil/bolucu takilana kadar sabit guvenli referans (sahte LOW_BAT onlenir)
  *out_mv  = 3850U;
  *out_pct = 80U;
  *out_low = false;
#endif
}

static void printHexBytes(const uint8_t* buf, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    if (buf[i] < 0x10U) Serial.print('0');
    Serial.print(buf[i], HEX);
    if (i + 1U < len) Serial.print(' ');
  }
}

// WP5 Hareket & Kalibrasyon Durumu
static bool     g_autoImuMode    = (START_IN_AUTO_IMU != 0);
static uint8_t  g_manualCmd      = CMD_DUR;
static bool     g_hexDumpOn      = false;
static uint16_t g_seq            = 0U;
static bool     g_imuOk          = false;
static bool     g_calibrated     = false;
static bool     g_calibrating    = false;
static bool     g_armed          = false;
static bool     g_lastCalibBtn   = HIGH;

static float    g_pitchOff       = 0.0f;
static float    g_rollOff        = 0.0f;
static float    g_pitchF         = 0.0f;
static float    g_rollF          = 0.0f;

static float    g_calSumPitch    = 0.0f;
static float    g_calSumRollSin  = 0.0f;
static float    g_calSumRollCos  = 0.0f;
static uint16_t g_calSteps       = 0U;
static uint16_t g_calValid       = 0U;

static uint8_t  g_stableCmd      = CMD_DUR;
static uint8_t  g_candidateCmd   = CMD_DUR;
static int      g_candCount      = 0;
static uint8_t  g_activeCmd      = CMD_DUR;

static void startCalibration() {
  g_stableCmd     = CMD_DUR;
  g_candidateCmd  = CMD_DUR;
  g_candCount     = 0;
  g_calibrated    = false;
  g_armed         = false;
  g_calibrating   = true;
  g_calSumPitch   = 0.0f;
  g_calSumRollSin = 0.0f;
  g_calSumRollCos = 0.0f;
  g_calSteps      = 0U;
  g_calValid      = 0U;
  Serial.println(F("[WP5] Kalibrasyon basladi (500 ms — elinizi sabit tutun, DUR gonderiliyor)."));
}

static void printStats() {
  uint32_t tx_tot, tx_fail, ack_rx, ack_err, over200, rtt_sum, rtt_last, rtt_max;
  uint8_t  rmode, rflags;
  portENTER_CRITICAL(&g_gloveMux);
  tx_tot   = g_txTotal;
  tx_fail  = g_txSendFail;
  ack_rx   = g_ackRxCount;
  ack_err  = g_ackCrcErr;
  over200  = g_ackOver200Count;
  rtt_sum  = g_rttSumMs;
  rtt_last = g_rttLastMs;
  rtt_max  = g_rttMaxMs;
  rmode    = g_lastAckMode;
  rflags   = g_lastAckFlags;
  portEXIT_CRITICAL(&g_gloveMux);

  const float loss_pct = (tx_tot > 0U && tx_tot >= ack_rx)
                             ? (100.0f * static_cast<float>(tx_tot - ack_rx) / static_cast<float>(tx_tot))
                             : 0.0f;
  const float rtt_avg = (ack_rx > 0U) ? (static_cast<float>(rtt_sum) / static_cast<float>(ack_rx)) : 0.0f;

  Serial.println(F("=== WP4+WP5 ELDIVEN STATS ==="));
  Serial.print(F("Mod: ")); Serial.print(g_autoImuMode ? F("AUTO_IMU") : F("MANUEL"));
  Serial.print(F(" | Komut: ")); Serial.print(proto_cmd_name(g_activeCmd));
  Serial.print(F(" | IMU: ")); Serial.print(g_imuOk ? F("OK") : F("YOK"));
  Serial.print(F(" | Cal: ")); Serial.print(g_calibrated ? F("OK") : F("YOK"));
  Serial.print(F(" | Izin: ")); Serial.println(g_armed ? F("AKTIF") : F("PASIF"));
  Serial.print(F("Aci pitch=")); Serial.print(g_pitchF, 1);
  Serial.print(F(" deg | roll=")); Serial.print(g_rollF, 1);
  Serial.print(F(" deg | I2C SDA=")); Serial.print(PIN_I2C_SDA);
  Serial.print(F(" SCL=")); Serial.println(PIN_I2C_SCL);
  Serial.print(F("TX=")); Serial.print(tx_tot);
  Serial.print(F(" | SendFail=")); Serial.print(tx_fail);
  Serial.print(F(" | ACK_RX=")); Serial.print(ack_rx);
  Serial.print(F(" | Kayip=")); Serial.print(loss_pct, 2); Serial.println(F("%"));
  Serial.print(F("RTT son=")); Serial.print(rtt_last);
  Serial.print(F(" ms | ort=")); Serial.print(rtt_avg, 1);
  Serial.print(F(" ms | max=")); Serial.print(rtt_max);
  Serial.print(F(" ms | >200ms=")); Serial.println(over200);
  Serial.print(F("ACK CRC err=")); Serial.print(ack_err);
  Serial.print(F(" | Robot Mod=")); Serial.print(proto_mode_name(rmode));
  Serial.print(F(" | Flags=0x")); Serial.println(rflags, HEX);
#if !WOKWI_SIM
  Serial.print(F("Eldiven WiFi MAC: ")); Serial.println(WiFi.macAddress());
#else
  Serial.println(F("Ortam: WOKWI_SIM = 1 (sanal simulasyon)"));
#endif
  Serial.println(F("============================="));
}

static void printHelp() {
  Serial.println(F("Eldiven Komutlari: w(ILERI) s(GERI) a(SOLA) d(SAGA) x(DUR) | auto | CALIB | HEX:1|0 | STATS"));
}

static void processSerialLine(const char* line) {
  if (line[0] == '\0') return;
  if (strcasecmp(line, "w") == 0) {
    g_autoImuMode = false; g_manualCmd = CMD_ILERI;
  } else if (strcasecmp(line, "s") == 0) {
    g_autoImuMode = false; g_manualCmd = CMD_GERI;
  } else if (strcasecmp(line, "a") == 0) {
    g_autoImuMode = false; g_manualCmd = CMD_SOLA;
  } else if (strcasecmp(line, "d") == 0) {
    g_autoImuMode = false; g_manualCmd = CMD_SAGA;
  } else if (strcasecmp(line, "x") == 0) {
    g_autoImuMode = false; g_manualCmd = CMD_DUR;
  } else if (strcasecmp(line, "auto") == 0) {
    g_autoImuMode = true;
    Serial.println(F("[ELDIVEN] AUTO_IMU modu acildi."));
  } else if (strcasecmp(line, "CALIB") == 0) {
    if (g_imuOk) {
      startCalibration();
    } else {
      Serial.println(F("[HATA] IMU bagli degil, kalibrasyon baslatilamadi!"));
    }
  } else if (strcasecmp(line, "HEX:1") == 0) {
    g_hexDumpOn = true;
    Serial.println(F("[ELDIVEN] 9B hex cikti acildi."));
  } else if (strcasecmp(line, "HEX:0") == 0) {
    g_hexDumpOn = false;
    Serial.println(F("[ELDIVEN] 9B hex cikti kapatildi."));
  } else if (strcasecmp(line, "STATS") == 0) {
    printStats();
  } else if (strcasecmp(line, "HELP") == 0 || strcmp(line, "?") == 0) {
    printHelp();
  } else {
    Serial.println(F("[?] Bilinmeyen komut. HELP yazin."));
  }
}

void setup() {
#if ENABLE_STATUS_LED
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW);
#endif
#if ENABLE_CALIB_BTN
  pinMode(PIN_CALIB_BTN, INPUT_PULLUP);
#endif
#if ENABLE_BAT_ADC
  pinMode(PIN_ADC_GLOVE_BAT, INPUT);
#endif

  Serial.begin(115200);
#if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32S3)
  delay(1200);  // Native USB CDC acilisi icin bekleme
#else
  delay(200);
#endif

  Serial.println();
  Serial.println(F("========================================================="));
  Serial.println(F(" BLM4991 (CDTP) Grup 104 — Eldiven WP4 + WP5 Firmware    "));
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  Serial.println(F(" Hedef Kart: ESP32-S3 SuperMini | I2C=GPIO12/13          "));
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
  Serial.println(F(" Hedef Kart: ESP32-C3 SuperMini | I2C=GPIO3/4 | LED=GPIO8 "));
#else
  Serial.println(F(" Hedef Kart: Klasik ESP32  | I2C=GPIO21/22               "));
#endif
#if WOKWI_SIM
  Serial.println(F(" Mod: WOKWI_SIM = 1 (Kartsiz Simulasyon Aktif)           "));
#else
  Serial.println(F(" Mod: WOKWI_SIM = 0 (Gercek ESP-NOW -> Robot Aktif)      "));
#endif
  Serial.println(F("========================================================="));

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000UL);
  Wire.setTimeOut(5);

  g_imuOk = mpu6050Init();
  if (g_imuOk) {
    Serial.println(F("[IMU] MPU6050 bulundu."));
    startCalibration();
  } else {
    Serial.println(F("[UYARI] MPU6050 bulunamadi! CMD_DUR gonderilerek 500 ms'de bir tekrar denenecek."));
  }

#if !WOKWI_SIM
  #if ENABLE_BAT_ADC
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_ADC_GLOVE_BAT, ADC_11db);
  #endif

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  #if defined(CONFIG_IDF_TARGET_ESP32C3) && C3_TX_POWER_FIX
    WiFi.setTxPower(WIFI_POWER_8_5dBm);
  #endif
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_ps(WIFI_PS_MIN_MODEM);

  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onEspNowRecv);
    esp_now_register_send_cb(onEspNowSend);
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, kRobotMac, 6);
    peerInfo.channel = ESPNOW_CHANNEL;
    peerInfo.encrypt = false;
    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
      Serial.println(F("[UYARI] Robot peer eklenemedi!"));
    }
    Serial.print(F("[INIT] Eldiven MAC="));
    Serial.print(WiFi.macAddress());
    Serial.print(F(" | Kanal="));
    Serial.println(ESPNOW_CHANNEL);
  } else {
    Serial.println(F("[HATA] esp_now_init() basarisiz!"));
  }
#endif

  printHelp();
}

void loop() {
  static uint32_t last_imu_ms   = 0U;
  static uint32_t last_tx_ms    = 0U;
  static uint32_t last_log_ms   = 0U;
  static uint32_t last_retry_ms = 0U;
  static char     ser_buf[64];
  static size_t   ser_idx = 0U;

  // 1) Seri monitor satir okuyucu (non-blocking)
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (ser_idx > 0U) {
        ser_buf[ser_idx] = '\0';
        processSerialLine(ser_buf);
        ser_idx = 0U;
      }
    } else if (ser_idx < sizeof(ser_buf) - 1U) {
      ser_buf[ser_idx++] = c;
    }
  }

  const uint32_t now_ms = millis();
  bool did_work = false;

  // 2) 50 Hz (20 ms) IMU & BME WP5 Hareket Siniflandirma
  if ((now_ms - last_imu_ms) >= IMU_PERIOD_MS) {
    last_imu_ms = now_ms;
    did_work = true;

#if ENABLE_CALIB_BTN
    const bool calib_state = (digitalRead(PIN_CALIB_BTN) == HIGH);
    if (!calib_state && g_lastCalibBtn) {
      g_lastCalibBtn = false;
      if (g_imuOk) {
        startCalibration();
      }
    } else {
      g_lastCalibBtn = calib_state;
    }
    const bool calib_btn_low = !calib_state;
#else
    const bool calib_btn_low = false;
#endif

    if (!g_imuOk) {
      g_stableCmd    = CMD_DUR;
      g_candidateCmd = CMD_DUR;
      g_candCount    = 0;
      g_armed        = false;
      g_calibrating  = false;
      if ((now_ms - last_retry_ms) >= 500UL) {
        last_retry_ms = now_ms;
        if (mpu6050Init()) {
          g_imuOk = true;
          Serial.println(F("[IMU] MPU6050 baglandi."));
          startCalibration();
        }
      }
    } else {
      float ax = 0.0f, ay = 0.0f, az = 0.0f;
      if (!mpu6050ReadAccel(&ax, &ay, &az)) {
        g_imuOk        = false;
        g_stableCmd    = CMD_DUR;
        g_candidateCmd = CMD_DUR;
        g_candCount    = 0;
        g_armed        = false;
        g_calibrating  = false;
        Serial.println(F("[UYARI] MPU6050 okuma hatasi -> CMD_DUR."));
      } else {
        float raw_pitch = 0.0f, raw_roll = 0.0f;
        computeAccelAngles(ax, ay, az, &raw_pitch, &raw_roll);

        if (g_calibrating) {
          g_calSumPitch   += raw_pitch;
          g_calSumRollSin += sinf(raw_roll * kDegToRad);
          g_calSumRollCos += cosf(raw_roll * kDegToRad);
          g_calValid      += 1U;
          g_calSteps      += 1U;
          g_stableCmd      = CMD_DUR;
          g_armed          = false;

          if (g_calSteps >= CALIB_TOTAL_STEPS) {
            g_calibrating = false;
            if (g_calValid >= CALIB_MIN_VALID) {
              g_pitchOff   = g_calSumPitch / static_cast<float>(g_calValid);
              g_rollOff    = atan2f(g_calSumRollSin, g_calSumRollCos) * kRadToDeg;
              g_pitchF     = 0.0f;
              g_rollF      = 0.0f;
              g_calibrated = true;
              Serial.println(F("[WP5] Kalibrasyon tamamlandi (yeni referans: 0, 0)."));
            } else {
              g_calibrated = false;
              Serial.println(F("[HATA] Kalibrasyon basarisiz!"));
            }
          }
        } else {
          const float p = wrapDeg180(raw_pitch - g_pitchOff) * PITCH_SIGN;
          const float r = wrapDeg180(raw_roll  - g_rollOff)  * ROLL_SIGN;

          g_pitchF = 0.8f * g_pitchF + 0.2f * p;
          g_rollF  = 0.8f * g_rollF  + 0.2f * r;

          if (!g_calibrated || calib_btn_low) {
            g_stableCmd    = CMD_DUR;
            g_candidateCmd = CMD_DUR;
            g_candCount    = 0;
            g_armed        = false;
          } else {
            if (!g_armed &&
                fabsf(g_pitchF) < EXIT_DEG &&
                fabsf(g_rollF)  < EXIT_DEG &&
                fabsf(p)        < EXIT_DEG &&
                fabsf(r)        < EXIT_DEG) {
              g_armed = true;
              Serial.println(F("[WP5] Notr konum onaylandi -> hareket izni AKTIF."));
            }
            if (g_armed) {
              const uint8_t c = classifyGesture(g_pitchF, g_rollF, g_stableCmd);
              if (c == g_candidateCmd) {
                if (g_candCount < DEBOUNCE_N) {
                  g_candCount++;
                }
              } else {
                g_candidateCmd = c;
                g_candCount    = 1;
              }
              if (g_candCount >= DEBOUNCE_N) {
                g_stableCmd = g_candidateCmd;
              }
            }
          }
        }
      }
    }
  }

  // 3) 20 Hz (50 ms) ESP-NOW Gonderim & ACK Takibi
  if ((now_ms - last_tx_ms) >= TX_PERIOD_MS) {
    last_tx_ms = now_ms;
    did_work = true;

    if (g_autoImuMode) {
      g_activeCmd = (g_imuOk && g_calibrated && !g_calibrating && g_armed) ? g_stableCmd : CMD_DUR;
    } else {
      g_activeCmd = g_manualCmd;
    }

    uint16_t glove_mv  = 0U;
    uint8_t  glove_pct = 0U;
    bool     low_bat   = false;
    readGloveBattery(&glove_mv, &glove_pct, &low_bat);

    EldivenPaket pkt = {};
    pkt.cmd       = g_activeCmd;
    pkt.seq       = ++g_seq;
    pkt.glove_mv  = glove_mv;
    pkt.glove_pct = glove_pct;
    pkt.flags     = 0U;
    if (low_bat)       pkt.flags |= GLOVE_FLAG_LOW_BAT;
    if (g_autoImuMode) pkt.flags |= GLOVE_FLAG_AUTO_IMU;
    proto_finalize_glove(pkt);

    trackerRecordTx(pkt.seq, now_ms);

#if !WOKWI_SIM
    const esp_err_t rc = esp_now_send(kRobotMac, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
    if (rc != ESP_OK) {
      portENTER_CRITICAL(&g_gloveMux);
      g_txSendFail += 1U;
      portEXIT_CRITICAL(&g_gloveMux);
    }
#endif

    if (g_hexDumpOn) {
      Serial.print(F("HEX:"));
      printHexBytes(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
      Serial.println();
    }

    bool alert_now = false;
    uint8_t alert_flags = 0U;
    uint8_t alert_mode  = MODE_BALANCE;
    portENTER_CRITICAL(&g_gloveMux);
    if (g_ackAlertPending) {
      g_ackAlertPending = false;
      alert_now   = true;
      alert_flags = g_lastAckFlags;
      alert_mode  = g_lastAckMode;
    }
    portEXIT_CRITICAL(&g_gloveMux);

    if (alert_now) {
      Serial.print(F("[ROBOT ACK UYARI] Mod="));
      Serial.print(proto_mode_name(alert_mode));
      Serial.print(F(" Flags=0x"));
      Serial.println(alert_flags, HEX);
    }

    if ((now_ms - last_log_ms) >= 1000UL) {
      last_log_ms = now_ms;
      uint32_t ack_rx_snap = 0U;
      uint32_t rtt_last_snap = 0U;
      portENTER_CRITICAL(&g_gloveMux);
      ack_rx_snap   = g_ackRxCount;
      rtt_last_snap = g_rttLastMs;
      portEXIT_CRITICAL(&g_gloveMux);

      Serial.print(F("[20Hz] seq="));
      Serial.print(pkt.seq);
      Serial.print(F(" cmd="));
      Serial.print(proto_cmd_name(pkt.cmd));
      Serial.print(F(" imu="));
      Serial.print(g_imuOk ? 1 : 0);
      Serial.print(F(" cal="));
      Serial.print(g_calibrated ? 1 : 0);
      Serial.print(F(" izin="));
      Serial.print(g_armed ? F("AKTIF") : F("PASIF"));
      Serial.print(F(" pitch="));
      Serial.print(g_pitchF, 1);
      Serial.print(F(" roll="));
      Serial.print(g_rollF, 1);
      Serial.print(F(" pil="));
      Serial.print(glove_mv);
      Serial.print(F("mV("));
      Serial.print(glove_pct);
      Serial.print(F("%) ack="));
      Serial.print(ack_rx_snap);
      Serial.print(F(" rtt="));
      Serial.print(rtt_last_snap);
      Serial.println(F("ms"));
    }

#if ENABLE_STATUS_LED
    digitalWrite(PIN_STATUS_LED, ((now_ms / (low_bat ? 120UL : 400UL)) % 2UL) == 0UL ? HIGH : LOW);
#endif
  }

  if (!did_work) {
    delay(1);
  }
}
