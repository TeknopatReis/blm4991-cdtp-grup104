// ============================================================================
// BLM4991 (CDTP) — Grup 104 — Birlesik Donanim Test & Kalibrasyon Kodu
// Test B (MPU6050) + Test C (4x Enkoder) + Test D (Motor Yon) + Test E (Olu Bolge)
//
// OZELLIKLER:
//   - Ek kutuphane GEREKTIRMEZ (sadece Wire.h / dahili ESP32 cekirdegi).
//   - robot_esp32/config.h pin haritasi ile %100 birebir uyumludur.
//   - Acilista motorlar ZORLA KAPALI (g_armed = false, GPIO4 = LOW, PWM = 0).
//   - Arduino ESP32 Core 3.x (3.3.12) ve Core 2.x uyumludur.
//   - Seri Monitor: 115200 baud, satir sonu: "New Line" (Yeni Satir).
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ============================================================================
// Kesin Robot ESP32-WROOM-32D Pin Haritasi (robot_esp32/config.h ile birebir)
// ============================================================================
#define PIN_I2C_SDA         21
#define PIN_I2C_SCL         22

#define PIN_MOTOR_L_RPWM    27
#define PIN_MOTOR_L_LPWM    14
#define PIN_MOTOR_R_RPWM    16
#define PIN_MOTOR_R_LPWM    17
#define PIN_MOTOR_ENABLE    4   // 2x BTS7960B ortak (R_EN + L_EN); 10k pull-down GND

#define PIN_ENC_L_A         32
#define PIN_ENC_L_B         33
#define PIN_ENC_R_A         25
#define PIN_ENC_R_B         26

#define MOTOR_PWM_FREQ_HZ   20000UL
#define MOTOR_PWM_RES_BITS  8

#define PWM_MIN_SAFE        30
#define PWM_MAX_SAFE        180
#define PWM_DEFAULT_TEST    85
#define PULSE_DURATION_MS   1500UL
#define TELEM_PERIOD_MS     300UL
#define IMU_LOOP_US         5000UL   // 200 Hz
#define IMU_RETRY_MS        2000UL
#define GYRO_CAL_MS         2000UL
#define MPU_ADDR            0x68
#define RAD_TO_DEG_F        57.2957795f

// Core 2.x LEDC kanallari
#define CH_L_RPWM           0
#define CH_L_LPWM           1
#define CH_R_RPWM           2
#define CH_R_LPWM           3

// Compile-time donanim guvenlik kontrolu
#if (PIN_I2C_SDA == 8) || (PIN_I2C_SDA == 9) || (PIN_I2C_SCL == 8) || (PIN_I2C_SCL == 9)
#error "GPIO8/GPIO9 klasik ESP32'de dahili SPI Flash pinidir! I2C icin GPIO21/22 kullanin."
#endif

// ============================================================================
// Global Durum
// ============================================================================
// 4x Gray-code quadrature gecis tablosu (DRAM'de tutulur -> IRAM ISR guvenli)
static const DRAM_ATTR int8_t kQuadLut[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

static portMUX_TYPE      g_encMux = portMUX_INITIALIZER_UNLOCKED;
static volatile int32_t  g_encL   = 0;
static volatile int32_t  g_encR   = 0;
static volatile uint8_t  g_prevL  = 0;
static volatile uint8_t  g_prevR  = 0;

// IMU durumu
static bool     g_imuOk          = false;
static uint32_t g_lastImuRetryMs = 0U;
static uint32_t g_lastImuUs      = 0U;
static float    g_gxBiasDps      = 0.0f;
static float    g_gyBiasDps      = 0.0f;
static float    g_axPitchDeg     = 0.0f;
static float    g_ayPitchDeg     = 0.0f;
static float    g_gyroXDps       = 0.0f;
static float    g_gyroYDps       = 0.0f;
static float    g_pitchDeg       = 0.0f;

// Motor guvenlik & pulse durumu
static bool     g_armed          = false;
static int      g_testPwm        = PWM_DEFAULT_TEST;
static bool     g_pulseActive    = false;
static uint32_t g_pulseStartMs   = 0U;
static int32_t  g_pulseStartL    = 0;
static int32_t  g_pulseStartR    = 0;
static char     g_pulseLabel[16] = "";

// Seri telemetri ve satir okuyucu
static bool     g_logEnabled     = true;
static uint32_t g_lastTelemMs    = 0U;
static char     g_cmdBuf[48];
static size_t   g_cmdIdx         = 0U;

// ============================================================================
// 4x Quadrature Enkoder ISR ve Atomik Okuma
// ============================================================================
static void IRAM_ATTR isrEncLeft() {
  const uint8_t a   = static_cast<uint8_t>(digitalRead(PIN_ENC_L_A));
  const uint8_t b   = static_cast<uint8_t>(digitalRead(PIN_ENC_L_B));
  const uint8_t cur = static_cast<uint8_t>((a << 1U) | b);
  portENTER_CRITICAL_ISR(&g_encMux);
  const uint8_t idx = static_cast<uint8_t>((g_prevL << 2U) | cur);
  g_encL += kQuadLut[idx];
  g_prevL = cur;
  portEXIT_CRITICAL_ISR(&g_encMux);
}

static void IRAM_ATTR isrEncRight() {
  const uint8_t a   = static_cast<uint8_t>(digitalRead(PIN_ENC_R_A));
  const uint8_t b   = static_cast<uint8_t>(digitalRead(PIN_ENC_R_B));
  const uint8_t cur = static_cast<uint8_t>((a << 1U) | b);
  portENTER_CRITICAL_ISR(&g_encMux);
  const uint8_t idx = static_cast<uint8_t>((g_prevR << 2U) | cur);
  g_encR += kQuadLut[idx];
  g_prevR = cur;
  portEXIT_CRITICAL_ISR(&g_encMux);
}

static int32_t encReadL() {
  portENTER_CRITICAL(&g_encMux);
  const int32_t v = g_encL;
  portEXIT_CRITICAL(&g_encMux);
  return v;
}

static int32_t encReadR() {
  portENTER_CRITICAL(&g_encMux);
  const int32_t v = g_encR;
  portEXIT_CRITICAL(&g_encMux);
  return v;
}

static void encResetAll() {
  portENTER_CRITICAL(&g_encMux);
  g_encL = 0;
  g_encR = 0;
  portEXIT_CRITICAL(&g_encMux);
}

static void initEncoders() {
  pinMode(PIN_ENC_L_A, INPUT_PULLUP);
  pinMode(PIN_ENC_L_B, INPUT_PULLUP);
  pinMode(PIN_ENC_R_A, INPUT_PULLUP);
  pinMode(PIN_ENC_R_B, INPUT_PULLUP);

  const uint8_t la = static_cast<uint8_t>(digitalRead(PIN_ENC_L_A));
  const uint8_t lb = static_cast<uint8_t>(digitalRead(PIN_ENC_L_B));
  const uint8_t ra = static_cast<uint8_t>(digitalRead(PIN_ENC_R_A));
  const uint8_t rb = static_cast<uint8_t>(digitalRead(PIN_ENC_R_B));
  portENTER_CRITICAL(&g_encMux);
  g_prevL = static_cast<uint8_t>((la << 1U) | lb);
  g_prevR = static_cast<uint8_t>((ra << 1U) | rb);
  g_encL  = 0;
  g_encR  = 0;
  portEXIT_CRITICAL(&g_encMux);

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrEncLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrEncLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrEncRight, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrEncRight, CHANGE);
}

// ============================================================================
// LEDC 20 kHz Motor Surucu Yardimcilari (Core 3.x + Core 2.x uyumlu)
// ============================================================================
static void initMotorPwm() {
  pinMode(PIN_MOTOR_ENABLE, OUTPUT);
  digitalWrite(PIN_MOTOR_ENABLE, LOW);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(PIN_MOTOR_L_RPWM, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
  ledcAttach(PIN_MOTOR_L_LPWM, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
  ledcAttach(PIN_MOTOR_R_RPWM, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
  ledcAttach(PIN_MOTOR_R_LPWM, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
#else
  ledcSetup(CH_L_RPWM, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
  ledcSetup(CH_L_LPWM, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
  ledcSetup(CH_R_RPWM, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
  ledcSetup(CH_R_LPWM, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
  ledcAttachPin(PIN_MOTOR_L_RPWM, CH_L_RPWM);
  ledcAttachPin(PIN_MOTOR_L_LPWM, CH_L_LPWM);
  ledcAttachPin(PIN_MOTOR_R_RPWM, CH_R_RPWM);
  ledcAttachPin(PIN_MOTOR_R_LPWM, CH_R_LPWM);
#endif
}

static void pwmWritePair(int rpin, int lpin, int rch, int lch, int signedDuty) {
  const int duty = constrain(signedDuty, -255, 255);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)rch;
  (void)lch;
  if (duty > 0) {
    ledcWrite(rpin, static_cast<uint32_t>(duty));
    ledcWrite(lpin, 0U);
  } else if (duty < 0) {
    ledcWrite(rpin, 0U);
    ledcWrite(lpin, static_cast<uint32_t>(-duty));
  } else {
    ledcWrite(rpin, 0U);
    ledcWrite(lpin, 0U);
  }
#else
  (void)rpin;
  (void)lpin;
  if (duty > 0) {
    ledcWrite(rch, static_cast<uint32_t>(duty));
    ledcWrite(lch, 0U);
  } else if (duty < 0) {
    ledcWrite(rch, 0U);
    ledcWrite(lch, static_cast<uint32_t>(-duty));
  } else {
    ledcWrite(rch, 0U);
    ledcWrite(lch, 0U);
  }
#endif
}

static void motorStopAll() {
  pwmWritePair(PIN_MOTOR_L_RPWM, PIN_MOTOR_L_LPWM, CH_L_RPWM, CH_L_LPWM, 0);
  pwmWritePair(PIN_MOTOR_R_RPWM, PIN_MOTOR_R_LPWM, CH_R_RPWM, CH_R_LPWM, 0);
  digitalWrite(PIN_MOTOR_ENABLE, LOW);
  g_pulseActive = false;
}

static void motorDriveRaw(int leftSigned, int rightSigned) {
  pwmWritePair(PIN_MOTOR_L_RPWM, PIN_MOTOR_L_LPWM, CH_L_RPWM, CH_L_LPWM, leftSigned);
  pwmWritePair(PIN_MOTOR_R_RPWM, PIN_MOTOR_R_LPWM, CH_R_RPWM, CH_R_LPWM, rightSigned);
  if (leftSigned != 0 || rightSigned != 0) {
    digitalWrite(PIN_MOTOR_ENABLE, HIGH);
  } else {
    digitalWrite(PIN_MOTOR_ENABLE, LOW);
  }
}

// ============================================================================
// Saf Wire.h MPU6050 Okuma ve 2 s Gyro Bias Kalibrasyonu
// ============================================================================
static bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

static bool mpuInit() {
  if (!mpuWriteReg(0x6B, 0x00)) {  // Uyku modundan cikar
    return false;
  }
  mpuWriteReg(0x1A, 0x03);  // DLPF ~44 Hz
  mpuWriteReg(0x1B, 0x00);  // Gyro +-250 deg/s (131 LSB/(deg/s))
  mpuWriteReg(0x1C, 0x00);  // Accel +-2 g
  delay(30);
  return true;
}

static bool mpuReadRaw(int16_t* ax, int16_t* ay, int16_t* az, int16_t* gx, int16_t* gy) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  const uint8_t got = Wire.requestFrom(static_cast<uint8_t>(MPU_ADDR), static_cast<uint8_t>(14), static_cast<uint8_t>(true));
  if (got != 14U) {
    return false;
  }
  *ax = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  *ay = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  *az = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  (void)Wire.read(); (void)Wire.read();  // sicaklik atla
  *gx = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  *gy = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  (void)Wire.read(); (void)Wire.read();  // gz atla
  return true;
}

static void calibrateGyro() {
  if (!g_imuOk) {
    Serial.println(F("[IMU] Sensor YOK — kalibrasyon atlandi (SDA=21, SCL=22, VCC=3V3)."));
    return;
  }
  Serial.println(F("[IMU] Gyro kalibrasyonu (2 sn) — robota DOKUNMA..."));
  double sumGx = 0.0;
  double sumGy = 0.0;
  uint32_t n   = 0U;
  const uint32_t startMs = millis();

  while ((millis() - startMs) < GYRO_CAL_MS) {
    int16_t ax, ay, az, gx, gy;
    if (mpuReadRaw(&ax, &ay, &az, &gx, &gy)) {
      sumGx += static_cast<double>(gx) / 131.0;
      sumGy += static_cast<double>(gy) / 131.0;
      n += 1U;
    }
    delay(4);
  }

  if (n > 0U) {
    g_gxBiasDps = static_cast<float>(sumGx / static_cast<double>(n));
    g_gyBiasDps = static_cast<float>(sumGy / static_cast<double>(n));
    int16_t ax, ay, az, gx, gy;
    if (mpuReadRaw(&ax, &ay, &az, &gx, &gy)) {
      g_axPitchDeg = atan2f(-static_cast<float>(ax), static_cast<float>(az)) * RAD_TO_DEG_F;
      g_ayPitchDeg = atan2f(-static_cast<float>(ay), static_cast<float>(az)) * RAD_TO_DEG_F;
      g_pitchDeg   = g_axPitchDeg;
    }
    Serial.printf("[IMU] Kalibrasyon TAMAM (n=%lu) | gxBias=%.2f gyBias=%.2f dps\n",
                  static_cast<unsigned long>(n), g_gxBiasDps, g_gyBiasDps);
  } else {
    g_imuOk = false;
    Serial.println(F("[IMU] Kalibrasyon BASARISIZ (gecerli ornek yok)!"));
  }
  g_lastImuUs = micros();
}

static void updateImu200Hz() {
  const uint32_t nowMs = millis();
  if (!g_imuOk) {
    if ((nowMs - g_lastImuRetryMs) >= IMU_RETRY_MS) {
      g_lastImuRetryMs = nowMs;
      if (mpuInit()) {
        g_imuOk = true;
        Serial.println(F("[IMU] MPU6050 bulundu! Kalibre ediliyor..."));
        calibrateGyro();
      }
    }
    return;
  }

  const uint32_t nowUs = micros();
  if ((nowUs - g_lastImuUs) < IMU_LOOP_US) {
    return;
  }
  float dt = static_cast<float>(nowUs - g_lastImuUs) * 1e-6f;
  g_lastImuUs = nowUs;
  if (dt <= 0.0f || dt > 0.1f) {
    dt = 0.005f;
  }

  int16_t ax, ay, az, gx, gy;
  if (!mpuReadRaw(&ax, &ay, &az, &gx, &gy)) {
    g_imuOk = false;
    g_lastImuRetryMs = nowMs;
    Serial.println(F("[IMU] Okuma kesildi! Yeniden deneniyor..."));
    return;
  }

  g_axPitchDeg = atan2f(-static_cast<float>(ax), static_cast<float>(az)) * RAD_TO_DEG_F;
  g_ayPitchDeg = atan2f(-static_cast<float>(ay), static_cast<float>(az)) * RAD_TO_DEG_F;
  g_gyroXDps   = (static_cast<float>(gx) / 131.0f) - g_gxBiasDps;
  g_gyroYDps   = (static_cast<float>(gy) / 131.0f) - g_gyBiasDps;
  g_pitchDeg   = 0.98f * (g_pitchDeg + g_gyroYDps * dt) + 0.02f * g_axPitchDeg;
}

// ============================================================================
// Seri Menu, Telemetri ve Motor Pulse / Deadzone Islemleri
// ============================================================================
static void printHelp() {
  Serial.println(F("============================================================"));
  Serial.println(F("BLM4991 DONANIM TEST KOMUTLARI (115200 baud, New Line):"));
  Serial.println(F("  [USB GUvenli] R=Enkoder sifirla | C=IMU kalibre | PINS=Pin oku"));
  Serial.println(F("  [USB GUvenli] LOG=Canli akis ac/kapa | H=Bu menu"));
  Serial.println(F("  [12V MOTOR]   ARM=Motor testini ac (TEKERLER HAVADA OLSUN!)"));
  Serial.println(F("  [12V MOTOR]   DISARM veya X veya DUR = ACIL DURDUR"));
  Serial.println(F("  [12V MOTOR]   PWM <30..180> = Test PWM ayarla (varsayilan 85)"));
  Serial.println(F("  [12V MOTOR]   L+ / L- / R+ / R- / B+ / B- = 1.5 sn pulse"));
  Serial.println(F("  [12V MOTOR]   DEADZONE = Sol ve sag ayri olu bolge taramasi"));
  Serial.println(F("  NOT: Pulse/Deadzone sirasinda herhangi bir tus ANINDA durdurur."));
  Serial.println(F("============================================================"));
}

static void printPins() {
  Serial.printf("[PINS] ENC_L(32/33)=%d/%d | ENC_R(25/26)=%d/%d | GPIO4_EN=%d | ARM=%d | PWM=%d\n",
                digitalRead(PIN_ENC_L_A), digitalRead(PIN_ENC_L_B),
                digitalRead(PIN_ENC_R_A), digitalRead(PIN_ENC_R_B),
                digitalRead(PIN_MOTOR_ENABLE), g_armed ? 1 : 0, g_testPwm);
}

static void drainSerial() {
  delay(20);
  while (Serial.available() > 0) {
    (void)Serial.read();
  }
  g_cmdIdx = 0U;
}

static bool waitInterruptibleMs(uint32_t durationMs) {
  const uint32_t startMs = millis();
  while ((millis() - startMs) < durationMs) {
    if (Serial.available() > 0) {
      return false;
    }
    updateImu200Hz();
    delay(5);
  }
  return true;
}

static void startPulse(const char* label, int leftSigned, int rightSigned) {
  if (!g_armed) {
    Serial.println(F("[ENGEL] Once TEKERLER HAVADA iken 'ARM' yaz!"));
    return;
  }
  g_pulseStartL = encReadL();
  g_pulseStartR = encReadR();
  g_pulseStartMs = millis();
  strncpy(g_pulseLabel, label, sizeof(g_pulseLabel) - 1U);
  g_pulseLabel[sizeof(g_pulseLabel) - 1U] = '\0';
  g_pulseActive = true;
  Serial.printf("[PULSE] %s basladi (PWM=%d, 1.5 sn)... Herhangi bir tus DURDURUR.\n",
                g_pulseLabel, g_testPwm);
  motorDriveRaw(leftSigned, rightSigned);
}

static int sweepSingleMotorDeadzone(const char* name, bool isLeft, bool* aborted) {
  *aborted = false;
  int found = -1;
  Serial.printf("[DEADZONE] %s motor taramasi basliyor (PWM 15->120, adim 5)...\n", name);

  for (int pwm = 15; pwm <= 120; pwm += 5) {
    const int32_t startCnt = isLeft ? encReadL() : encReadR();
    if (isLeft) {
      motorDriveRaw(pwm, 0);
    } else {
      motorDriveRaw(0, pwm);
    }

    const bool okPulse = waitInterruptibleMs(300UL);
    motorStopAll();
    const int32_t delta = (isLeft ? encReadL() : encReadR()) - startCnt;
    Serial.printf("  %s PWM=%3d -> delta=%ld\n", name, pwm, static_cast<long>(delta));

    if (!okPulse) {
      *aborted = true;
      return found;
    }
    if (found < 0 && labs(static_cast<long>(delta)) >= 15L) {
      found = pwm;
      Serial.printf("  >> %s OLU BOLGE TESPIT: %d (yon=%s)\n",
                    name, found, (delta > 0) ? "+" : "-");
      break;
    }
    if (!waitInterruptibleMs(200UL)) {
      *aborted = true;
      return found;
    }
  }
  return found;
}

static void runDeadzoneTest() {
  if (!g_armed) {
    Serial.println(F("[ENGEL] Once TEKERLER HAVADA iken 'ARM' yaz!"));
    return;
  }
  Serial.println(F("[DEADZONE] TEKERLER HAVADA OLSUN! Iptal icin herhangi bir tus."));
  if (!waitInterruptibleMs(1000UL)) {
    motorStopAll();
    g_armed = false;
    drainSerial();
    Serial.println(F("[DURDURULDU] Kullanici iptal etti (DISARM)."));
    return;
  }

  bool aborted = false;
  const int dzL = sweepSingleMotorDeadzone("SOL", true, &aborted);
  motorStopAll();
  if (aborted) {
    g_armed = false;
    drainSerial();
    Serial.println(F("[DURDURULDU] Sol tarama iptal edildi (DISARM)."));
    return;
  }

  if (!waitInterruptibleMs(600UL)) {
    motorStopAll();
    g_armed = false;
    drainSerial();
    Serial.println(F("[DURDURULDU] Sag tarama oncesi iptal edildi (DISARM)."));
    return;
  }

  const int dzR = sweepSingleMotorDeadzone("SAG", false, &aborted);
  motorStopAll();
  if (aborted) {
    g_armed = false;
    drainSerial();
    Serial.println(F("[DURDURULDU] Sag tarama iptal edildi (DISARM)."));
    return;
  }

  Serial.println(F("--- DEADZONE OZET ---"));
  Serial.printf("SOL olu bolge: %d%s\n", dzL, (dzL < 0) ? " (HAREKET YOK / BAGLANTI KONTROL)" : "");
  Serial.printf("SAG olu bolge: %d%s\n", dzR, (dzR < 0) ? " (HAREKET YOK / BAGLANTI KONTROL)" : "");
  Serial.println(F("---------------------"));
}

static void processCommand(char* line) {
  // Bastaki bosluklari atla
  while (*line == ' ' || *line == '\t') {
    ++line;
  }
  size_t len = strlen(line);
  while (len > 0U && (line[len - 1U] == ' ' || line[len - 1U] == '\t')) {
    line[--len] = '\0';
  }
  if (len == 0U) {
    return;
  }

  if (strcasecmp(line, "X") == 0 || strcasecmp(line, "DUR") == 0 || strcasecmp(line, "DISARM") == 0) {
    motorStopAll();
    g_armed = false;
    Serial.println(F("[STOP] Motorlar durduruldu, GPIO4=LOW, DISARM."));
  } else if (strcasecmp(line, "ARM") == 0) {
    motorStopAll();
    g_armed = true;
    Serial.println(F("[ARM] UYARI: TEKERLER HAVADA OLSUN! 12V motor komutlari acildi (GPIO4 su an LOW)."));
  } else if (strcasecmp(line, "R") == 0) {
    encResetAll();
    Serial.println(F("[ENC] Sol ve sag sayaclar sifirlandi (0 / 0)."));
  } else if (strcasecmp(line, "C") == 0) {
    motorStopAll();
    calibrateGyro();
  } else if (strcasecmp(line, "PINS") == 0) {
    printPins();
  } else if (strcasecmp(line, "LOG") == 0) {
    g_logEnabled = !g_logEnabled;
    Serial.printf("[LOG] Canli telemetri %s.\n", g_logEnabled ? "ACIK" : "KAPALI");
  } else if (strcasecmp(line, "H") == 0 || strcmp(line, "?") == 0) {
    printHelp();
  } else if (strncasecmp(line, "PWM ", 4) == 0 || strncasecmp(line, "PWM:", 4) == 0) {
    const int val = atoi(line + 4);
    g_testPwm = constrain(val, PWM_MIN_SAFE, PWM_MAX_SAFE);
    Serial.printf("[PWM] Test PWM ayarlandi: %d (guvenli sinir %d..%d)\n",
                  g_testPwm, PWM_MIN_SAFE, PWM_MAX_SAFE);
  } else if (strcasecmp(line, "L+") == 0) {
    startPulse("SOL_ILERI", g_testPwm, 0);
  } else if (strcasecmp(line, "L-") == 0) {
    startPulse("SOL_GERI", -g_testPwm, 0);
  } else if (strcasecmp(line, "R+") == 0) {
    startPulse("SAG_ILERI", 0, g_testPwm);
  } else if (strcasecmp(line, "R-") == 0) {
    startPulse("SAG_GERI", 0, -g_testPwm);
  } else if (strcasecmp(line, "B+") == 0) {
    startPulse("IKISI_ILERI", g_testPwm, g_testPwm);
  } else if (strcasecmp(line, "B-") == 0) {
    startPulse("IKISI_GERI", -g_testPwm, -g_testPwm);
  } else if (strcasecmp(line, "DEADZONE") == 0) {
    runDeadzoneTest();
  } else {
    Serial.print(F("[?] Bilinmeyen komut: "));
    Serial.print(line);
    Serial.println(F(" (H yazarak menuyu gor)."));
  }
}

static void printTelemetry() {
  const int32_t eL = encReadL();
  const int32_t eR = encReadR();
  const int enPin  = digitalRead(PIN_MOTOR_ENABLE);
  if (g_imuOk) {
    Serial.printf("IMU=OK pitch=%6.1f axP=%6.1f ayP=%6.1f gy=%6.1f gx=%6.1f | ENC_L=%6ld ENC_R=%6ld | %s G4=%d PWM=%d\n",
                  g_pitchDeg, g_axPitchDeg, g_ayPitchDeg, g_gyroYDps, g_gyroXDps,
                  static_cast<long>(eL), static_cast<long>(eR),
                  g_armed ? "ARM" : "DISARM", enPin, g_testPwm);
  } else {
    Serial.printf("IMU=YOK | ENC_L=%6ld ENC_R=%6ld | %s G4=%d PWM=%d\n",
                  static_cast<long>(eL), static_cast<long>(eR),
                  g_armed ? "ARM" : "DISARM", enPin, g_testPwm);
  }
}

// ============================================================================
// Setup ve Ana Dongu
// ============================================================================
void setup() {
  // Ilk is olarak motor enable zorla LOW
  pinMode(PIN_MOTOR_ENABLE, OUTPUT);
  digitalWrite(PIN_MOTOR_ENABLE, LOW);

  Serial.begin(115200);
  delay(400);
  Serial.println();
  Serial.println(F("=== BLM4991 DONANIM TEST (config.h pinleri, guvenli baslangic) ==="));

  initMotorPwm();
  motorStopAll();
  initEncoders();

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000UL);
  Wire.setTimeOut(5);

  g_imuOk = mpuInit();
  if (g_imuOk) {
    calibrateGyro();
  } else {
    Serial.println(F("[IMU] MPU6050 bulunamadi! Enkoder/motor testi devam eder, 2 sn'de bir tekrar denenecek."));
  }

  g_lastImuRetryMs = millis();
  g_lastImuUs      = micros();
  g_lastTelemMs    = millis();
  printHelp();
}

void loop() {
  updateImu200Hz();

  // Aktif pulse varsa herhangi bir seri byte geldiyse ANINDA kes
  if (g_pulseActive) {
    if (Serial.available() > 0) {
      const int32_t dL = encReadL() - g_pulseStartL;
      const int32_t dR = encReadR() - g_pulseStartR;
      motorStopAll();
      drainSerial();
      Serial.printf("[ABORT] %s kullanici tarafindan kesildi | dENC_L=%ld dENC_R=%ld\n",
                    g_pulseLabel, static_cast<long>(dL), static_cast<long>(dR));
      return;
    }
    if ((millis() - g_pulseStartMs) >= PULSE_DURATION_MS) {
      const int32_t dL = encReadL() - g_pulseStartL;
      const int32_t dR = encReadR() - g_pulseStartR;
      motorStopAll();
      Serial.printf("[BITTI] %s | dENC_L=%ld dENC_R=%ld | GPIO4=LOW\n",
                    g_pulseLabel, static_cast<long>(dL), static_cast<long>(dR));
    }
    return;
  }

  // Normal non-blocking seri komut okuyucu
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (g_cmdIdx > 0U) {
        g_cmdBuf[g_cmdIdx] = '\0';
        processCommand(g_cmdBuf);
        g_cmdIdx = 0U;
      }
    } else if (g_cmdIdx < (sizeof(g_cmdBuf) - 1U)) {
      g_cmdBuf[g_cmdIdx++] = c;
    }
  }

  // Canli telemetri (300 ms aralik)
  const uint32_t nowMs = millis();
  if (g_logEnabled && (nowMs - g_lastTelemMs) >= TELEM_PERIOD_MS) {
    g_lastTelemMs = nowMs;
    printTelemetry();
  }
}
