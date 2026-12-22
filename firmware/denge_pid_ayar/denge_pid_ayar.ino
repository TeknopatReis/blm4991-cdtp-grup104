// ============================================================================
// BLM4991 (CDTP) — Grup 104 — 200 Hz Denge PID Ayar & Test Kodu
// Tum donanim sabitleri 19.12.2026 gercek olcumlerinden yuklenmistir!
//
// OZELLIKLER:
//   - Ek kutuphane GEREKTIRMEZ (sadece dahili ESP32 Wire/WiFi/WebServer).
//   - Wi-Fi AP Web Paneli (Core 0): SSID="CDTP-PID" Sifre="12345678" -> http://192.168.4.1
//   - ADC1 okuma (Core 0): GPIO35 (Batarya 100k/27k) & GPIO34 (Sarj girisi mV).
//   - robot_esp32/config.h pin haritasi + GPIO4 donanim enable ile %100 uyumlu.
//   - Acilista motorlar ZORLA KAPALI (motorIzni = false, GPIO4 = LOW, PWM = 0).
//   - Arduino ESP32 Core 3.x (3.3.12) ve Core 2.x uyumludur.
//   - Seri Monitor: 115200 baud, satir sonu: "New Line" (Yeni Satir).
//
// HIZLI KOMUTLAR:
//   a        -> Motor izni AC / KAPAT (ilk denemede TEKERLER HAVADA / ELDE!)
//   dur / q  -> ACIL DURDUR (motorIzni=false, GPIO4=LOW)
//   o        -> Su anki aciyi denge acisi (hedefAci) yap
//   p <v>    -> Kp ayarla      | i <v> -> Ki ayarla (integrali sifirlar)
//   d <v>    -> Kd ayarla      | t <v> -> hedefAci elle ayarla
//   v <v>    -> Kv (dis hiz)   | x <v> -> Kx (dis konum; bos 'x' gosterir)
//   z <v>    -> Olu bolge (0..60) | m <v> -> maxPwm (50..255)
//   f <deg>  -> Surus egim ofseti (-5..+5 deg) | w <pwm> -> Donus farki (-45..+45)
//   g        -> Canli Seri Cizici (Serial Plotter) verisi ac/kapa
//   r        -> Enkoder konumunu sifirla | c -> Gyro yeniden kalibre et
//   s        -> Tum ayarlari ve canli aci/enkoder degerini yazdir
//   h / ?    -> Kisa yardim menusu
// ============================================================================

#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include <Wire.h>
#include <ctype.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ============================================================================
// 1) Kesin Robot ESP32-WROOM-32D Pin Haritasi (robot_esp32/config.h ile birebir)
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

#define PIN_ADC_BAT         35  // ADC1_CH7: 3S pil -> 100k / 27k bolucu + 100 nF
#define PIN_ADC_CHG         34  // ADC1_CH6: Sarj girisi -> bolucu + 100 nF

#define BAT_DIV_RATIO       4.55f // 21.12.2026 multimetre kalibrasyonu: 11.47V / 2.521V
#define BAT_EMPTY_MV        9000U
#define BAT_FULL_MV         12600U
#define ADC_AVG_SAMPLES     8

static constexpr const char* WIFI_AP_SSID = "CDTP-PID";
static constexpr const char* WIFI_AP_PASS = "12345678";

#define MOTOR_PWM_FREQ_HZ   20000UL
#define MOTOR_PWM_RES_BITS  8

// Core 2.x LEDC kanallari
#define CH_L_RPWM           0
#define CH_L_LPWM           1
#define CH_R_RPWM           2
#define CH_R_LPWM           3

#if (PIN_I2C_SDA == 8) || (PIN_I2C_SDA == 9) || (PIN_I2C_SCL == 8) || (PIN_I2C_SCL == 9)
#error "GPIO8/GPIO9 klasik ESP32'de dahili SPI Flash pinidir! I2C icin GPIO21/22 kullanin."
#endif

// ============================================================================
// 2) 19.12.2026 Gercek Donanim Olcumleriyle Kilitlenen Kalibrasyon Sabitleri
// ============================================================================
static constexpr int   IMU_YAN          = 0;       // X ekseni on-arka
static constexpr float ACI_ISARET       = -1.0f;   // One yatinca pitch pozitif (+)
static constexpr float GYRO_ISARET      = -1.0f;   // One yatinca gyroHiz pozitif (+)
static constexpr int   SOL_ENC_ISARET   = 1;       // One donuste +1216 sayim/tur
static constexpr int   SAG_ENC_ISARET   = -1;      // One donuste +1298 sayim/tur
static constexpr float TUR_BASINA_SAYIM = 1320.0f; // 1:30 reduktor x 4x quadrature
static constexpr int   SOL_MOTOR_YON    = -1;      // + komut sol tekeri ONE dondurur
static constexpr int   SAG_MOTOR_YON    = 1;       // + komut sag tekeri ONE dondurur
static constexpr float TEKER_CAPI_CM    = 6.5f;
static constexpr float TEKER_ARASI_CM   = 19.5f;   // 22 cm dis genislik / 2.7 cm lastik -> merkezler arasi

// ============================================================================
// 3) Baslangic PID & Guvenlik Parametreleri (Seri Monitorden canli degisir)
// ============================================================================
static float g_kp             = 38.0f;
static float g_ki             = 30.0f;
static float g_kd             = 1.2f;
static float g_kv             = 0.14f;
static float g_kx             = 0.02f;
static float g_hedefAci       = -4.30f;
static float g_oluBolge       = 30.0f;  // 22.12.2026 kablosuz 44 sn + itme toparlanma seti
static float g_maxPwm         = 255.0f; // Tam toparlama gucu
static float g_driveOffsetDeg = 0.0f;   // -5..+5 deg (f komutu)
static float g_turnPwm        = 0.0f;   // -45..+45 PWM (w komutu)
static float g_kyaw           = 1.5f;   // Yon kilidi / donus P kazanci (y komutu)
static float g_cruiseCms      = 18.0f;  // Ileri/geri hedef hiz siniri cm/s (u komutu)

static constexpr float    K_YAW_D          = 0.06f;  // Yon sonumleme kazanci
static constexpr float    TURN_RATE_DPS    = 55.0f;  // +-90 deg yumusak donus hizi
static constexpr float    MAX_ACCEL_CMS2   = 25.0f;  // Yuklu suruste yumusak ivme (salinimi azaltir)
static constexpr float    MAX_TURN_PWM     = 45.0f;  // Dengeye oncelik icin donus PWM siniri
static constexpr float    MAX_POS_LAG_CM   = 25.0f;  // Hedef konum anti-windup siniri
static constexpr float    MAX_YAW_LAG_DEG  = 30.0f;  // Hedef yon anti-windup siniri
static constexpr uint32_t RC_TIMEOUT_MS    = 350UL;  // Kumanda birakma / baglanti kesme guvenligi
static constexpr uint32_t BRAKE_SETTLE_MS  = 150UL;  // Durma sonrasi konum kilidine gecis gecikmesi

static constexpr float    DUSME_ACISI      = 40.0f;  // Sartname / config.h ile uyumlu
static constexpr float    BASLAMA_PAYI     = 4.0f;
static constexpr uint32_t BASLAMA_BEKLE_MS = 500UL;
static constexpr float    ALFA             = 0.98f;  // Tamamlayici filtre
static constexpr float    DIS_SINIR_DEG    = 4.5f;   // Yuklu suruste asiri yatmayi ve kacmayı onler
static constexpr float    INTEGRAL_SINIR   = 35.0f;
static constexpr uint32_t DONGU_US         = 5000UL; // 200 Hz
static constexpr uint32_t GYRO_CAL_MS      = 2000UL;
static constexpr uint32_t IMU_RETRY_MS     = 2000UL;
static constexpr uint8_t  MPU_ADDR         = 0x68;
static constexpr float    RAD_TO_DEG_F     = 57.2957795f;
static constexpr float    PI_F             = 3.14159265f;

// ============================================================================
// 4) Global Durum Nesneleri
// ============================================================================
// 4x Gray-code quadrature gecis tablosu (DRAM'de tutulur -> IRAM ISR guvenli)
static const DRAM_ATTR int8_t kQuadLut[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

static portMUX_TYPE     g_encMux = portMUX_INITIALIZER_UNLOCKED;
static volatile int32_t g_encL   = 0;
static volatile int32_t g_encR   = 0;
static volatile uint8_t g_prevL  = 0;
static volatile uint8_t g_prevR  = 0;

static bool     g_imuOk          = false;
static uint32_t g_lastImuRetryMs = 0U;
static uint32_t g_sonDonguUs     = 0U;
static uint32_t g_sonYazmaMs     = 0U;

static float    g_aci            = 0.0f;
static float    g_gyroHiz        = 0.0f;
static float    g_gyroOfset      = 0.0f;
static float    g_integral       = 0.0f;
static float    g_cikis          = 0.0f;

static float    g_konumCm        = 0.0f;
static float    g_sonKonumCm     = 0.0f;
static float    g_hizCm          = 0.0f;
static float    g_sonHizCm       = 0.0f;
static float    g_ivmeCms2       = 0.0f;
static float    g_hedefKonumCm   = 0.0f;
static float    g_goalKonumCm    = 0.0f;
static float    g_hedefHizCm     = 0.0f;
static float    g_yawDeg         = 0.0f;
static float    g_sonYawDeg      = 0.0f;
static float    g_yawHizDps      = 0.0f;
static float    g_hedefYawDeg    = 0.0f;
static float    g_goalYawDeg     = 0.0f;
static float    g_yawOut         = 0.0f;
static float    g_disHedef       = 0.0f;
static uint8_t  g_disSayac       = 0U;

static int8_t   g_rcLin          = 0;
static int8_t   g_rcTurn         = 0;
static uint32_t g_rcLastMs       = 0U;
static bool     g_rcMode         = false;
static bool     g_rcBraking      = false;
static uint32_t g_brakeCalmMs    = 0U;

static bool     g_motorIzni      = false;
static bool     g_aktif          = false;
static uint32_t g_dikBaslamaMs   = 0U;
static bool     g_canliVeri      = false;

static char     g_cmdBuf[48];
static size_t   g_cmdIdx         = 0U;

// ============================================================================
// 4b) Core 0 <-> Core 1 Guvenli Koprusu (Wi-Fi Web Paneli + ADC1 Okuma)
// ============================================================================
struct TelemSnap {
  float    aci;
  float    hedefToplam;
  float    cikis;
  float    konumCm;
  float    hizCm;
  float    ivmeCms2;
  float    kp;
  float    ki;
  float    kd;
  float    kv;
  float    kx;
  float    hedefAci;
  float    oluBolge;
  float    maxPwm;
  float    driveOfs;
  float    turnPwm;
  float    yawDeg;
  float    kyaw;
  float    cruiseCms;
  bool     imuOk;
  bool     motorIzni;
  bool     aktif;
  int      gpio4;
};

static portMUX_TYPE   g_webMux         = portMUX_INITIALIZER_UNLOCKED;
static TelemSnap      g_snap           = {};
static uint32_t       g_batMv          = 0U;
static uint32_t       g_batPinMv       = 0U;
static uint8_t        g_batPct         = 0U;
static uint32_t       g_chgPinMv       = 0U;
static uint32_t       g_lastSnapMs     = 0U;

static constexpr size_t WEB_CMD_Q_LEN  = 6U;
static char           g_webCmdQ[WEB_CMD_Q_LEN][48];
static size_t         g_webCmdHead     = 0U;
static size_t         g_webCmdTail     = 0U;
static volatile bool  g_webEstop       = false;

static void webEnqueueCmd(const char* raw) {
  if (raw == nullptr) {
    return;
  }
  while (*raw == ' ' || *raw == '\t') {
    ++raw;
  }
  char tmp[48];
  size_t len = strlen(raw);
  while (len > 0U && (raw[len - 1U] == ' ' || raw[len - 1U] == '\t' || raw[len - 1U] == '\r' || raw[len - 1U] == '\n')) {
    --len;
  }
  if (len == 0U) {
    return;
  }
  if (len >= sizeof(tmp)) {
    len = sizeof(tmp) - 1U;
  }
  memcpy(tmp, raw, len);
  tmp[len] = '\0';

  if (strcasecmp(tmp, "dur") == 0 || strcasecmp(tmp, "q") == 0) {
    g_webEstop = true;
  }

  portENTER_CRITICAL(&g_webMux);
  const size_t next = (g_webCmdHead + 1U) % WEB_CMD_Q_LEN;
  if (next != g_webCmdTail) {
    memcpy(g_webCmdQ[g_webCmdHead], tmp, len + 1U);
    g_webCmdHead = next;
  }
  portEXIT_CRITICAL(&g_webMux);
}

static bool webPopCmd(char* out, size_t outSize) {
  bool has = false;
  portENTER_CRITICAL(&g_webMux);
  if (g_webCmdTail != g_webCmdHead) {
    strncpy(out, g_webCmdQ[g_webCmdTail], outSize - 1U);
    out[outSize - 1U] = '\0';
    g_webCmdTail = (g_webCmdTail + 1U) % WEB_CMD_Q_LEN;
    has = true;
  }
  portEXIT_CRITICAL(&g_webMux);
  return has;
}

static void webPublishSnap() {
  TelemSnap s;
  s.aci         = g_aci;
  s.hedefToplam = g_hedefAci + g_disHedef + g_driveOffsetDeg;
  s.cikis       = g_cikis;
  s.konumCm     = g_konumCm;
  s.hizCm       = g_hizCm;
  s.ivmeCms2    = g_ivmeCms2;
  s.kp          = g_kp;
  s.ki          = g_ki;
  s.kd          = g_kd;
  s.kv          = g_kv;
  s.kx          = g_kx;
  s.hedefAci    = g_hedefAci;
  s.oluBolge    = g_oluBolge;
  s.maxPwm      = g_maxPwm;
  s.driveOfs    = g_driveOffsetDeg;
  s.turnPwm     = g_turnPwm;
  s.yawDeg      = g_yawDeg;
  s.kyaw        = g_kyaw;
  s.cruiseCms   = g_cruiseCms;
  s.imuOk       = g_imuOk;
  s.motorIzni   = g_motorIzni;
  s.aktif       = g_aktif;
  s.gpio4       = digitalRead(PIN_MOTOR_ENABLE);

  portENTER_CRITICAL(&g_webMux);
  g_snap = s;
  portEXIT_CRITICAL(&g_webMux);
}

static uint32_t readAdcAvgMv(int pin) {
  uint32_t sum = 0U;
  for (uint8_t i = 0U; i < ADC_AVG_SAMPLES; ++i) {
    sum += static_cast<uint32_t>(analogReadMilliVolts(pin));
  }
  return sum / ADC_AVG_SAMPLES;
}

static uint8_t batMvToPct(uint32_t mv) {
  if (mv <= BAT_EMPTY_MV) {
    return 0U;
  }
  if (mv >= BAT_FULL_MV) {
    return 100U;
  }
  return static_cast<uint8_t>(((mv - BAT_EMPTY_MV) * 100U) / (BAT_FULL_MV - BAT_EMPTY_MV));
}

static const char kWebHtml[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="tr">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>CDTP Kumanda &amp; PID</title>
<style>
*{box-sizing:border-box}
body{margin:0;padding:10px;font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#e2e8f0}
h1{margin:0 0 8px;font-size:17px;display:flex;justify-content:space-between;align-items:center}
.badge{font-size:12px;padding:3px 8px;border-radius:999px;background:#334155}
.ok{background:#15803d;color:#fff}.warn{background:#b45309;color:#fff}.err{background:#b91c1c;color:#fff}
.stop{width:100%;padding:14px;margin-bottom:8px;border:0;border-radius:12px;background:#dc2626;color:#fff;font-size:18px;font-weight:700;cursor:pointer}
.stop:active{background:#991b1b}
.row{display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-bottom:8px}
.row4{display:grid;grid-template-columns:repeat(6,1fr);gap:4px;margin-bottom:8px}
.btn{padding:10px 6px;border:0;border-radius:10px;background:#1e293b;color:#f8fafc;font-size:13px;font-weight:600;border:1px solid #334155;cursor:pointer;touch-action:manipulation}
.btn:active{background:#334155}
.btn.on{background:#0284c7;border-color:#38bdf8}
.btn.sm{padding:8px 2px;font-size:12px;background:#1e293b;border-color:#475569}
.dpad{display:grid;grid-template-columns:1fr 1fr 1fr;gap:7px;margin-bottom:8px;max-width:420px;margin-left:auto;margin-right:auto}
.rc{padding:18px 6px;border-radius:12px;border:1px solid #38bdf8;background:#1e3a5f;color:#fff;font-size:15px;font-weight:700;touch-action:none;user-select:none;-webkit-user-select:none;cursor:pointer}
.rc.active,.rc:active{background:#0284c7;transform:scale(0.98)}
.rc.hold{background:#7c2d12;border-color:#fb923c}
.rc.hold:active{background:#9a3412}
.blank{visibility:hidden}
.gbox{background:#1e293b;border:1px solid #334155;border-radius:10px;padding:8px;margin-bottom:8px}
.ghead{display:flex;justify-content:space-between;align-items:center;gap:6px;font-size:12px;margin-bottom:4px;flex-wrap:wrap}
.leg span{margin-right:8px;font-weight:600}
canvas{width:100%;height:120px;display:block;background:#0b1120;border-radius:6px}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-bottom:8px}
.card{background:#1e293b;border:1px solid #334155;border-radius:10px;padding:7px}
.lbl{font-size:11px;color:#94a3b8}
.val{font-size:15px;font-weight:700;margin-top:1px;font-variant-numeric:tabular-nums}
.params{display:grid;gap:6px}
.p{background:#1e293b;border:1px solid #334155;border-radius:10px;padding:7px;display:grid;grid-template-columns:78px 36px 1fr 36px 56px;gap:5px;align-items:center}
.p label{font-size:12px;font-weight:600}
.p button{padding:7px 0;border:0;border-radius:8px;background:#334155;color:#fff;font-size:15px;font-weight:700;cursor:pointer}
.p button.set{background:#0f766e;font-size:12px}
.p input{width:100%;padding:6px;border-radius:8px;border:1px solid #475569;background:#0f172a;color:#fff;text-align:center;font-size:13px}
.foot{margin-top:8px;font-size:11px;color:#64748b;text-align:center}
</style>
</head>
<body>
<h1>CDTP Kumanda &amp; PID <span id="st" class="badge">Bağlanıyor</span></h1>
<button class="stop" onclick="eStop()">ACİL DURDUR (Space)</button>
<div class="row">
  <button id="bArm" class="btn" onclick="sendCmd('a')">Motor İzni AÇ / KAPAT (a)</button>
  <button class="btn" onclick="sendCmd('o')">Denge Açısı Al (o)</button>
  <button class="btn" onclick="sendCmd('r')">Konum Sıfırla (r)</button>
  <button class="btn" onclick="sendCmd('c')">Gyro Kalibre (c)</button>
</div>
<div class="dpad">
  <div class="blank"></div>
  <button id="rc_f" class="rc" data-lin="1" data-turn="0">▲ İLERİ (W)</button>
  <div class="blank"></div>
  <button id="rc_l" class="rc" data-lin="0" data-turn="-1">↺ SOL (A)</button>
  <button class="rc hold" onclick="holdNow()">■ DUR</button>
  <button id="rc_r" class="rc" data-lin="0" data-turn="1">↻ SAĞ (D)</button>
  <div class="blank"></div>
  <button id="rc_b" class="rc" data-lin="-1" data-turn="0">▼ GERİ (S)</button>
  <div class="blank"></div>
</div>
<div class="row4">
  <button class="btn sm" onclick="sendCmd('go 50')">+50cm</button>
  <button class="btn sm" onclick="sendCmd('go 100')">+1m</button>
  <button class="btn sm" onclick="sendCmd('tr -90')">↺90°</button>
  <button class="btn sm" onclick="sendCmd('tr 90')">↻90°</button>
  <button class="btn sm" onclick="sendCmd('go -50')">-50cm</button>
  <button class="btn sm" onclick="sendCmd('go -100')">-1m</button>
</div>
<div class="gbox">
  <div class="ghead">
    <div class="leg"><span style="color:#38bdf8">● Açı (°)</span><span style="color:#fbbf24">● Hedef (°)</span><span style="color:#c084fc">● Çıkış/10</span></div>
    <div><button id="bPause" class="btn sm" onclick="togglePause()">Duraklat</button> <button class="btn sm" onclick="clearHist()">Temizle</button></div>
  </div>
  <canvas id="cvAci" width="480" height="140"></canvas>
</div>
<div class="gbox">
  <div class="ghead">
    <div class="leg"><span style="color:#4ade80">● Hız (cm/s)</span><span style="color:#fb923c">● İvme/3 (cm/s²)</span></div>
    <span style="color:#94a3b8">Son 12 sn · 10 Hz</span>
  </div>
  <canvas id="cvVel" width="480" height="140"></canvas>
</div>
<div class="grid">
  <div class="card"><div class="lbl">Açı (°)</div><div id="vAci" class="val">-</div></div>
  <div class="card"><div class="lbl">Hedef (°)</div><div id="vHed" class="val">-</div></div>
  <div class="card"><div class="lbl">Çıkış</div><div id="vCik" class="val">-</div></div>
  <div class="card"><div class="lbl">Konum (cm)</div><div id="vKon" class="val">-</div></div>
  <div class="card"><div class="lbl">Hız (cm/s)</div><div id="vHiz" class="val">-</div></div>
  <div class="card"><div class="lbl">İvme (cm/s²)</div><div id="vIvm" class="val">-</div></div>
  <div class="card"><div class="lbl">Yön (Yaw °)</div><div id="vYaw" class="val">-</div></div>
  <div class="card"><div class="lbl">Batarya (G35)</div><div id="vBat" class="val">-</div></div>
  <div class="card"><div class="lbl">G4 / IMU / G34</div><div id="vHw" class="val">-</div></div>
</div>
<div id="params" class="params"></div>
<div class="foot">AP: CDTP-PID · http://192.168.4.1 · Klavye: WASD / Ok · Space: ACİL DURDUR</div>
<script>
const P=[
  ['p','Kp',1,2,'kp'],
  ['d','Kd',0.1,3,'kd'],
  ['i','Ki',0.1,2,'ki'],
  ['v','Kv',0.01,3,'kv'],
  ['x','Kx',0.005,3,'kx'],
  ['t','hedefAci',0.1,2,'t'],
  ['z','oluBolge',1,1,'z'],
  ['m','maxPwm',10,0,'m'],
  ['f','surus (°)',0.2,2,'f'],
  ['w','donus',5,1,'w'],
  ['y','Kyaw',0.2,2,'ky'],
  ['u','Hız cm/s',2,0,'u']
];
const box=document.getElementById('params');
P.forEach(([cmd,lbl,step,dec])=>{
  const d=document.createElement('div');
  d.className='p';
  d.innerHTML=`<label>${lbl}</label>`+
    `<button onclick="nudge('${cmd}',-${step},${dec})">-</button>`+
    `<input id="in_${cmd}" type="number" step="${step}">`+
    `<button onclick="nudge('${cmd}',${step},${dec})">+</button>`+
    `<button class="set" onclick="apply('${cmd}')">Uygula</button>`;
  box.appendChild(d);
});
function sendCmd(c){
  fetch('/api/cmd?c='+encodeURIComponent(c),{cache:'no-store'}).catch(()=>{});
}
function apply(cmd){
  const el=document.getElementById('in_'+cmd);
  if(el.value==='')return;
  sendCmd(cmd+' '+el.value);
}
function nudge(cmd,delta,dec){
  const el=document.getElementById('in_'+cmd);
  const v=(parseFloat(el.value)||0)+delta;
  el.value=v.toFixed(dec);
  sendCmd(cmd+' '+el.value);
}
let rcTimer=null,rcLin=0,rcTurn=0,rcActiveEl=null;
function rcStart(lin,turn,el){
  if(rcLin===lin&&rcTurn===turn&&rcTimer)return;
  rcStop(false);
  rcLin=lin;rcTurn=turn;rcActiveEl=el||null;
  if(rcActiveEl)rcActiveEl.classList.add('active');
  sendCmd(`rc ${lin} ${turn}`);
  rcTimer=setInterval(()=>sendCmd(`rc ${rcLin} ${rcTurn}`),140);
}
function rcStop(sendZero=true){
  if(rcTimer){clearInterval(rcTimer);rcTimer=null;}
  if(rcActiveEl){rcActiveEl.classList.remove('active');rcActiveEl=null;}
  const wasOn=(rcLin!==0||rcTurn!==0);
  rcLin=0;rcTurn=0;
  if(sendZero&&wasOn)sendCmd('rc 0 0');
}
function holdNow(){rcStop(false);sendCmd('hold');}
function eStop(){rcStop(false);sendCmd('dur');}
document.querySelectorAll('.rc[data-lin]').forEach(btn=>{
  const lin=parseInt(btn.dataset.lin,10),turn=parseInt(btn.dataset.turn,10);
  btn.addEventListener('pointerdown',e=>{e.preventDefault();try{btn.setPointerCapture(e.pointerId);}catch(_){}rcStart(lin,turn,btn);});
  btn.addEventListener('pointerup',()=>rcStop(true));
  btn.addEventListener('pointercancel',()=>rcStop(true));
  btn.addEventListener('pointerleave',()=>{if(rcActiveEl===btn)rcStop(true);});
  btn.addEventListener('contextmenu',e=>e.preventDefault());
});
window.addEventListener('blur',()=>rcStop(true));
const keyMap={w:[1,0,'rc_f'],arrowup:[1,0,'rc_f'],s:[-1,0,'rc_b'],arrowdown:[-1,0,'rc_b'],a:[0,-1,'rc_l'],arrowleft:[0,-1,'rc_l'],d:[0,1,'rc_r'],arrowright:[0,1,'rc_r']};
document.addEventListener('keydown',e=>{
  if(document.activeElement&&document.activeElement.tagName==='INPUT')return;
  if(e.code==='Space'){e.preventDefault();eStop();return;}
  if(e.repeat)return;
  const m=keyMap[e.key.toLowerCase()];
  if(m){e.preventDefault();rcStart(m[0],m[1],document.getElementById(m[2]));}
});
document.addEventListener('keyup',e=>{
  if(keyMap[e.key.toLowerCase()])rcStop(true);
});
const N=120;
let paused=false,hist={aci:[],hed:[],cik:[],hiz:[],ivm:[]};
function togglePause(){paused=!paused;document.getElementById('bPause').textContent=paused?'Devam':'Duraklat';}
function clearHist(){Object.keys(hist).forEach(k=>hist[k]=[]);drawAll();}
function drawChart(id,series,maxAbs){
  const c=document.getElementById(id),ctx=c.getContext('2d'),w=c.width,h=c.height;
  ctx.clearRect(0,0,w,h);
  ctx.strokeStyle='#1e293b';ctx.lineWidth=1;
  ctx.fillStyle='#64748b';ctx.font='11px monospace';
  [-maxAbs,-maxAbs/2,0,maxAbs/2,maxAbs].forEach(v=>{
    const y=h/2-(v/maxAbs)*(h*0.44);
    ctx.strokeStyle=(v===0)?'#334155':'#1e293b';
    ctx.beginPath();ctx.moveTo(28,y);ctx.lineTo(w-4,y);ctx.stroke();
    ctx.fillText(Math.round(v),2,y+4);
  });
  const plotW=w-34;
  series.forEach(([arr,col,scale])=>{
    if(arr.length<2)return;
    ctx.strokeStyle=col;ctx.lineWidth=2;ctx.beginPath();
    arr.forEach((val,i)=>{
      const x=28+(i/(N-1))*plotW;
      const y=h/2-Math.max(-maxAbs,Math.min(maxAbs,val*scale))/maxAbs*(h*0.44);
      if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);
    });
    ctx.stroke();
  });
}
function drawAll(){
  drawChart('cvAci',[[hist.hed,'#fbbf24',1],[hist.cik,'#c084fc',0.1],[hist.aci,'#38bdf8',1]],25);
  drawChart('cvVel',[[hist.ivm,'#fb923c',0.333],[hist.hiz,'#4ade80',1]],40);
}
let polling=false;
async function poll(){
  if(polling)return;
  polling=true;
  try{
    const r=await fetch('/api/state',{cache:'no-store'});
    const s=await r.json();
    const st=document.getElementById('st');
    if(!s.imu){st.textContent='IMU YOK';st.className='badge err';}
    else if(s.akt){st.textContent='DENGE AKTİF';st.className='badge ok';}
    else if(s.arm){st.textContent='İZİN AÇIK';st.className='badge warn';}
    else{st.textContent='KAPALI';st.className='badge';}
    const bArm=document.getElementById('bArm');
    bArm.className=s.arm?'btn on':'btn';
    bArm.textContent=s.arm?'Motor İzni KAPAT (a)':'Motor İzni AÇ (a)';
    document.getElementById('vAci').textContent=s.aci.toFixed(2);
    document.getElementById('vHed').textContent=s.hed.toFixed(2);
    document.getElementById('vCik').textContent=s.cik.toFixed(1);
    document.getElementById('vKon').textContent=s.kon.toFixed(1);
    document.getElementById('vHiz').textContent=s.hiz.toFixed(1);
    document.getElementById('vIvm').textContent=s.ivm.toFixed(1);
    document.getElementById('vYaw').textContent=s.yaw.toFixed(1);
    document.getElementById('vBat').textContent=`${(s.bat_mv/1000).toFixed(2)}V %${s.bat_pct}`;
    document.getElementById('vHw').textContent=`G4=${s.g4} ${s.imu?'OK':'YOK'} ${s.chg_pmv}mV`;
    P.forEach(([cmd,,,dec,key])=>{
      const el=document.getElementById('in_'+cmd);
      if(document.activeElement!==el){el.value=Number(s[key]).toFixed(dec);}
    });
    if(!paused){
      hist.aci.push(s.aci);hist.hed.push(s.hed);hist.cik.push(s.cik);hist.hiz.push(s.hiz);hist.ivm.push(s.ivm);
      if(hist.aci.length>N){Object.keys(hist).forEach(k=>hist[k].shift());}
      drawAll();
    }
  }catch(e){
    const st=document.getElementById('st');
    st.textContent='Bağlantı Yok';
    st.className='badge err';
  }finally{polling=false;}
}
poll();
setInterval(poll,100);
</script>
</body>
</html>)rawliteral";

static void taskCore0Web(void* pvParameters) {
  (void)pvParameters;

  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
  Serial.printf("[WIFI] AP hazir: SSID=%s | Sifre=%s | URL=http://%s\n",
                WIFI_AP_SSID, WIFI_AP_PASS, WiFi.softAPIP().toString().c_str());

  WebServer server(80);
  server.on("/", HTTP_GET, [&server]() {
    server.send_P(200, "text/html; charset=utf-8", kWebHtml);
  });
  server.on("/api/state", HTTP_GET, [&server]() {
    TelemSnap s;
    uint32_t batMv, batPinMv, chgPinMv;
    uint8_t batPct;
    portENTER_CRITICAL(&g_webMux);
    s        = g_snap;
    batMv    = g_batMv;
    batPinMv = g_batPinMv;
    batPct   = g_batPct;
    chgPinMv = g_chgPinMv;
    portEXIT_CRITICAL(&g_webMux);

    char json[512];
    snprintf(json, sizeof(json),
             "{\"aci\":%.2f,\"hed\":%.2f,\"cik\":%.1f,\"kon\":%.1f,\"hiz\":%.1f,\"ivm\":%.1f,"
             "\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.3f,\"kv\":%.3f,\"kx\":%.3f,"
             "\"t\":%.2f,\"z\":%.1f,\"m\":%.0f,\"f\":%.2f,\"w\":%.1f,"
             "\"yaw\":%.1f,\"ky\":%.2f,\"u\":%.0f,"
             "\"imu\":%d,\"arm\":%d,\"akt\":%d,\"g4\":%d,"
             "\"bat_mv\":%lu,\"bat_pmv\":%lu,\"bat_pct\":%u,\"chg_pmv\":%lu}",
             s.aci, s.hedefToplam, s.cikis, s.konumCm, s.hizCm, s.ivmeCms2,
             s.kp, s.ki, s.kd, s.kv, s.kx,
             s.hedefAci, s.oluBolge, s.maxPwm, s.driveOfs, s.turnPwm,
             s.yawDeg, s.kyaw, s.cruiseCms,
             s.imuOk ? 1 : 0, s.motorIzni ? 1 : 0, s.aktif ? 1 : 0, s.gpio4,
             static_cast<unsigned long>(batMv),
             static_cast<unsigned long>(batPinMv),
             static_cast<unsigned int>(batPct),
             static_cast<unsigned long>(chgPinMv));
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", json);
  });
  server.on("/api/cmd", HTTP_GET, [&server]() {
    if (server.hasArg("c")) {
      webEnqueueCmd(server.arg("c").c_str());
    }
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "text/plain", "OK");
  });
  server.begin();

  uint32_t lastAdcMs = 0U;
  for (;;) {
    server.handleClient();
    const uint32_t nowMs = millis();
    if ((nowMs - lastAdcMs) >= 250UL) {
      lastAdcMs = nowMs;
      const uint32_t batPinMv = readAdcAvgMv(PIN_ADC_BAT);
      const uint32_t chgPinMv = readAdcAvgMv(PIN_ADC_CHG);
      const uint32_t batMv    = static_cast<uint32_t>(lroundf(static_cast<float>(batPinMv) * BAT_DIV_RATIO));
      const uint8_t  batPct   = batMvToPct(batMv);
      portENTER_CRITICAL(&g_webMux);
      g_batPinMv = batPinMv;
      g_batMv    = batMv;
      g_batPct   = batPct;
      g_chgPinMv = chgPinMv;
      portEXIT_CRITICAL(&g_webMux);
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ============================================================================
// 5) 4x Quadrature Enkoder ISR ve Atomik Okuma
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

static void konumSifirla() {
  portENTER_CRITICAL(&g_encMux);
  g_encL = 0;
  g_encR = 0;
  portEXIT_CRITICAL(&g_encMux);
  g_konumCm      = 0.0f;
  g_sonKonumCm   = 0.0f;
  g_hizCm        = 0.0f;
  g_sonHizCm     = 0.0f;
  g_ivmeCms2     = 0.0f;
  g_hedefKonumCm = 0.0f;
  g_goalKonumCm  = 0.0f;
  g_hedefHizCm   = 0.0f;
  g_yawDeg       = 0.0f;
  g_sonYawDeg    = 0.0f;
  g_yawHizDps    = 0.0f;
  g_hedefYawDeg  = 0.0f;
  g_goalYawDeg   = 0.0f;
  g_yawOut       = 0.0f;
  g_disHedef     = 0.0f;
  g_disSayac     = 0U;
  g_rcLin        = 0;
  g_rcTurn       = 0;
  g_rcMode       = false;
  g_rcBraking    = false;
  g_brakeCalmMs  = 0U;
}

static void hareketDurdur() {
  g_goalKonumCm    = g_konumCm;
  g_hedefKonumCm   = g_konumCm;
  g_hedefHizCm     = 0.0f;
  g_goalYawDeg     = g_yawDeg;
  g_hedefYawDeg    = g_yawDeg;
  g_driveOffsetDeg = 0.0f;
  g_turnPwm        = 0.0f;
  g_rcLin          = 0;
  g_rcTurn         = 0;
  g_rcMode         = false;
  g_rcBraking      = false;
  g_brakeCalmMs    = 0U;
}

static void okuTekerCm(float* solCm, float* sagCm) {
  const float scale = (PI_F * TEKER_CAPI_CM) / TUR_BASINA_SAYIM;
  *solCm = static_cast<float>(SOL_ENC_ISARET * encReadL()) * scale;
  *sagCm = static_cast<float>(SAG_ENC_ISARET * encReadR()) * scale;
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
// 6) Motor PWM (20 kHz LEDC — Core 3.x + Core 2.x uyumlu) & Yumusak Olu Bolge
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
}

// Surekli (C0) yumusak olu bolge rampasi — sifir gecisinde titremeyi onler
static int pwmYap(float u) {
  const float au = fabsf(u);
  if (au < 0.3f) {
    return 0;
  }
  float m = 0.0f;
  if (au < 3.0f) {
    m = au * (g_oluBolge / 3.0f + 1.0f);
  } else {
    m = g_oluBolge + au;
  }
  if (m > g_maxPwm) {
    m = g_maxPwm;
  }
  return (u > 0.0f) ? static_cast<int>(lroundf(m)) : -static_cast<int>(lroundf(m));
}

static void motorSur(float solU, float sagU) {
  const int solCmd = SOL_MOTOR_YON * pwmYap(solU);
  const int sagCmd = SAG_MOTOR_YON * pwmYap(sagU);
  pwmWritePair(PIN_MOTOR_L_RPWM, PIN_MOTOR_L_LPWM, CH_L_RPWM, CH_L_LPWM, solCmd);
  pwmWritePair(PIN_MOTOR_R_RPWM, PIN_MOTOR_R_LPWM, CH_R_RPWM, CH_R_LPWM, sagCmd);
  digitalWrite(PIN_MOTOR_ENABLE, (solCmd != 0 || sagCmd != 0) ? HIGH : LOW);
}

// ============================================================================
// 7) Saf Wire.h MPU6050 Okuma ve Gyro Bias Kalibrasyonu
// ============================================================================
static bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

static bool mpuInit() {
  if (!mpuWriteReg(0x6B, 0x00)) {
    return false;
  }
  mpuWriteReg(0x1A, 0x03); // DLPF ~44 Hz
  mpuWriteReg(0x1B, 0x00); // Gyro +-250 deg/s
  mpuWriteReg(0x1C, 0x00); // Accel +-2 g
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
  (void)Wire.read(); (void)Wire.read(); // sicaklik atla
  *gx = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  *gy = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  (void)Wire.read(); (void)Wire.read(); // gz atla
  return true;
}

static float ivmeAcisi(int16_t ax, int16_t ay, int16_t az) {
  const float ileri = (IMU_YAN == 0) ? static_cast<float>(ax) : static_cast<float>(ay);
  return ACI_ISARET * atan2f(-ileri, static_cast<float>(az)) * RAD_TO_DEG_F;
}

static float hamGyroHizi(int16_t gx, int16_t gy) {
  const float g = (IMU_YAN == 0) ? static_cast<float>(gy) : -static_cast<float>(gx);
  return GYRO_ISARET * g / 131.0f;
}

static void calibrateGyro() {
  if (!g_imuOk) {
    Serial.println(F("[IMU] Sensor YOK — kalibrasyon atlandi."));
    return;
  }
  Serial.println(F("[IMU] Gyro kalibrasyonu (2 sn) — robota DOKUNMA..."));
  double   toplam  = 0.0;
  uint32_t n       = 0U;
  const uint32_t basMs = millis();

  while ((millis() - basMs) < GYRO_CAL_MS) {
    int16_t ax, ay, az, gx, gy;
    if (mpuReadRaw(&ax, &ay, &az, &gx, &gy)) {
      toplam += static_cast<double>(hamGyroHizi(gx, gy));
      n += 1U;
    }
    delay(4);
  }

  if (n > 0U) {
    g_gyroOfset = static_cast<float>(toplam / static_cast<double>(n));
    int16_t ax, ay, az, gx, gy;
    if (mpuReadRaw(&ax, &ay, &az, &gx, &gy)) {
      g_aci = ivmeAcisi(ax, ay, az);
    }
    Serial.printf("[IMU] Kalibrasyon TAMAM (n=%lu) | gyroOfset=%.2f dps | aci=%.2f deg\n",
                  static_cast<unsigned long>(n), g_gyroOfset, g_aci);
  } else {
    g_imuOk = false;
    Serial.println(F("[IMU] Kalibrasyon BASARISIZ (gecerli ornek yok)!"));
  }
  g_sonDonguUs = micros();
}

// ============================================================================
// 8) Seri Monitor Ayar ve Yardim Komutlari
// ============================================================================
static void printHelp() {
  Serial.println(F("============================================================"));
  Serial.println(F("BLM4991 200 Hz DENGE PID KOMUTLARI (115200, New Line):"));
  Serial.println(F("  a       : Motor izni AC/KAPAT | dur / q : ACIL DURDUR"));
  Serial.println(F("  o       : Su anki aciyi hedefAci (denge noktasi) yap"));
  Serial.println(F("  p <val> : Kp | i <val> : Ki | d <val> : Kd | t <deg> : hedefAci"));
  Serial.println(F("  v <val> : Kv (hiz) | x <val> : Kx (konum, bos 'x' gosterir)"));
  Serial.println(F("  z <val> : oluBolge (0..60) | m <val> : maxPwm (50..255)"));
  Serial.println(F("  f <deg> : surus ofset (-5..5) | w <pwm> : donus fark (-45..45)"));
  Serial.println(F("  go <cm> : ileri/geri mesafe | tr <deg> : saga(+)/sola(-) don | hold : dur"));
  Serial.println(F("  y <val> : Kyaw (yon kilidi 0..6) | u <cm/s> : hiz siniri (8..45)"));
  Serial.println(F("  g       : Seri Cizici ac/kapa | r : konum sifirla"));
  Serial.println(F("  c       : Gyro kalibre (motor kapatir) | s : ayar ozeti"));
  Serial.println(F("============================================================"));
}

static void ayarlariGoster() {
  Serial.println(F("------ DENGE PID AYARLARI ------"));
  Serial.printf("Kp=%.2f | Ki=%.2f | Kd=%.3f | Kv=%.3f | Kx=%.3f\n",
                g_kp, g_ki, g_kd, g_kv, g_kx);
  Serial.printf("hedefAci=%.2f deg | driveOfs=%.2f | turnPwm=%.1f | oluBolge=%.1f | maxPwm=%.0f\n",
                g_hedefAci, g_driveOffsetDeg, g_turnPwm, g_oluBolge, g_maxPwm);
  Serial.printf("IMU=%s | aci=%.2f deg | gyro=%.1f dps | konum=%.1f cm | hiz=%.1f cm/s\n",
                g_imuOk ? "OK" : "YOK", g_aci, g_gyroHiz, g_konumCm, g_hizCm);
  Serial.printf("yaw=%.1f deg | hedefYaw=%.1f | Kyaw=%.2f | hizLim=%.0f cm/s | hedefKon=%.1f cm\n",
                g_yawDeg, g_goalYawDeg, g_kyaw, g_cruiseCms, g_goalKonumCm);
  Serial.printf("motorIzni=%s | aktif=%s | GPIO4=%d | cikis=%.1f\n",
                g_motorIzni ? "ACIK" : "KAPALI", g_aktif ? "EVET" : "HAYIR",
                digitalRead(PIN_MOTOR_ENABLE), g_cikis);
  uint32_t batMv, batPinMv, chgPinMv;
  uint8_t batPct;
  portENTER_CRITICAL(&g_webMux);
  batMv    = g_batMv;
  batPinMv = g_batPinMv;
  batPct   = g_batPct;
  chgPinMv = g_chgPinMv;
  portEXIT_CRITICAL(&g_webMux);
  Serial.printf("Batarya=%lu mV (%u%%, GPIO35=%lu mV) | Sarj GPIO34=%lu mV | WiFi AP=%s (192.168.4.1)\n",
                static_cast<unsigned long>(batMv), static_cast<unsigned int>(batPct),
                static_cast<unsigned long>(batPinMv), static_cast<unsigned long>(chgPinMv),
                WIFI_AP_SSID);
  Serial.println(F("--------------------------------"));
}

static void komutIsle(char* line) {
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

  if (strcasecmp(line, "dur") == 0 || strcasecmp(line, "q") == 0) {
    g_motorIzni    = false;
    g_aktif        = false;
    g_dikBaslamaMs = 0U;
    g_integral     = 0.0f;
    motorStopAll();
    Serial.println(F(">> ACIL DURDUR: Motorlar KAPALI, GPIO4=LOW."));
    return;
  }
  if (strcasecmp(line, "hold") == 0) {
    hareketDurdur();
    Serial.printf(">> HAREKET DURDU (konum=%.1f cm, yaw=%.1f deg kilitlendi)\n", g_konumCm, g_yawDeg);
    return;
  }
  if (strncasecmp(line, "rc ", 3) == 0 || strncasecmp(line, "rc:", 3) == 0) {
    char* endPtr = nullptr;
    const int8_t lin  = static_cast<int8_t>(constrain(static_cast<int>(strtol(line + 3, &endPtr, 10)), -1, 1));
    const int8_t turn = (endPtr != nullptr)
                            ? static_cast<int8_t>(constrain(static_cast<int>(strtol(endPtr, nullptr, 10)), -1, 1))
                            : 0;
    g_rcLastMs = millis();
    if (lin != 0 || turn != 0) {
      g_rcMode      = true;
      g_rcBraking   = false;
      g_brakeCalmMs = 0U;
      g_rcLin       = lin;
      g_rcTurn      = turn;
    } else {
      g_rcLin  = 0;
      g_rcTurn = 0;
      if (g_rcMode) {
        g_rcBraking   = true;
        g_brakeCalmMs = 0U;
      }
    }
    return;
  }
  if (strncasecmp(line, "go ", 3) == 0 || strncasecmp(line, "go:", 3) == 0) {
    const float dist = constrain(strtof(line + 3, nullptr), -300.0f, 300.0f);
    g_rcMode       = false;
    g_rcBraking    = false;
    g_rcLin        = 0;
    g_rcTurn       = 0;
    g_hedefKonumCm = g_konumCm;
    g_goalKonumCm  = g_konumCm + dist;
    g_hedefYawDeg  = g_yawDeg;
    g_goalYawDeg   = g_yawDeg;
    Serial.printf(">> HAREKET: %.0f cm -> hedef=%.1f cm (yon kilit=%.1f deg)\n",
                  dist, g_goalKonumCm, g_goalYawDeg);
    return;
  }
  if (strncasecmp(line, "tr ", 3) == 0 || strncasecmp(line, "tr:", 3) == 0) {
    const float deg = constrain(strtof(line + 3, nullptr), -360.0f, 360.0f);
    g_rcMode       = false;
    g_rcBraking    = false;
    g_rcLin        = 0;
    g_rcTurn       = 0;
    g_hedefYawDeg  = g_yawDeg;
    g_goalYawDeg   = g_yawDeg + deg;
    g_hedefKonumCm = g_konumCm;
    g_goalKonumCm  = g_konumCm;
    g_hedefHizCm   = 0.0f;
    Serial.printf(">> DONUS: %.0f deg -> hedefYaw=%.1f deg\n", deg, g_goalYawDeg);
    return;
  }

  const char cmd = static_cast<char>(tolower(static_cast<unsigned char>(line[0])));
  const char* arg = line + 1;
  while (*arg == ' ' || *arg == '\t' || *arg == ':') {
    ++arg;
  }
  const bool hasArg = (*arg != '\0');
  const float val   = hasArg ? strtof(arg, nullptr) : 0.0f;

  switch (cmd) {
    case 'a':
      g_motorIzni    = !g_motorIzni;
      g_aktif        = false;
      g_dikBaslamaMs = 0U;
      g_integral     = 0.0f;
      motorStopAll();
      Serial.println(g_motorIzni
          ? F(">> Motor izni ACIK. Robotu hedefAci +-4 deg icinde 0.5 sn dik tut.")
          : F(">> Motor izni KAPALI (GPIO4=LOW)."));
      break;
    case 'o':
      g_hedefAci = g_aci;
      g_integral = 0.0f;
      konumSifirla();
      Serial.printf(">> hedefAci = %.2f deg (integral ve konum sifirlandi)\n", g_hedefAci);
      break;
    case 'p':
      if (hasArg) {
        g_kp = val;
      }
      Serial.printf(">> Kp = %.2f\n", g_kp);
      break;
    case 'i':
      if (hasArg) {
        g_ki = val;
        g_integral = 0.0f;
      }
      Serial.printf(">> Ki = %.2f (integral sifirlandi)\n", g_ki);
      break;
    case 'd':
      if (hasArg) {
        g_kd = val;
      }
      Serial.printf(">> Kd = %.3f\n", g_kd);
      break;
    case 'v':
      if (hasArg) {
        g_kv = val;
      }
      Serial.printf(">> Kv = %.3f\n", g_kv);
      break;
    case 'x':
      if (hasArg) {
        g_kx = val;
      }
      Serial.printf(">> Kx = %.3f\n", g_kx);
      break;
    case 't':
      if (hasArg) {
        g_hedefAci = val;
      }
      Serial.printf(">> hedefAci = %.2f deg\n", g_hedefAci);
      break;
    case 'z':
      if (hasArg) {
        g_oluBolge = constrain(val, 0.0f, 60.0f);
      }
      Serial.printf(">> oluBolge = %.1f\n", g_oluBolge);
      break;
    case 'm':
      if (hasArg) {
        g_maxPwm = constrain(val, 50.0f, 255.0f);
      }
      Serial.printf(">> maxPwm = %.0f\n", g_maxPwm);
      break;
    case 'f':
      if (hasArg) {
        g_driveOffsetDeg = constrain(val, -5.0f, 5.0f);
      }
      Serial.printf(">> driveOfs = %.2f deg\n", g_driveOffsetDeg);
      break;
    case 'w':
      if (hasArg) {
        g_turnPwm = constrain(val, -45.0f, 45.0f);
      }
      Serial.printf(">> turnPwm = %.1f\n", g_turnPwm);
      break;
    case 'y':
      if (hasArg) {
        g_kyaw = constrain(val, 0.0f, 6.0f);
      }
      Serial.printf(">> Kyaw = %.2f\n", g_kyaw);
      break;
    case 'u':
      if (hasArg) {
        g_cruiseCms = constrain(val, 8.0f, 45.0f);
      }
      Serial.printf(">> hizLim = %.0f cm/s\n", g_cruiseCms);
      break;
    case 'g':
      g_canliVeri = !g_canliVeri;
      Serial.printf(">> Canli cizici %s\n", g_canliVeri ? "ACIK" : "KAPALI");
      break;
    case 'r':
      konumSifirla();
      Serial.println(F(">> Konum ve enkoder sayaclari sifirlandi."));
      break;
    case 'c':
      g_motorIzni    = false;
      g_aktif        = false;
      g_dikBaslamaMs = 0U;
      motorStopAll();
      calibrateGyro();
      break;
    case 's':
      ayarlariGoster();
      break;
    case 'h':
    case '?':
      printHelp();
      break;
    default:
      Serial.println(F("[?] Bilinmeyen komut. 'h' yazarak menuyu gor."));
      break;
  }
}

static void seriOku() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (g_cmdIdx > 0U) {
        g_cmdBuf[g_cmdIdx] = '\0';
        komutIsle(g_cmdBuf);
        g_cmdIdx = 0U;
      }
    } else if (g_cmdIdx < (sizeof(g_cmdBuf) - 1U)) {
      g_cmdBuf[g_cmdIdx++] = c;
    }
  }
}

// ============================================================================
// 9) Setup ve 200 Hz Ana Kontrol Dongusu
// ============================================================================
void setup() {
  // Ilk is olarak motor enable zorla LOW
  pinMode(PIN_MOTOR_ENABLE, OUTPUT);
  digitalWrite(PIN_MOTOR_ENABLE, LOW);

  Serial.begin(115200);
  delay(400);
  Serial.println();
  Serial.println(F("=== BLM4991 200 Hz DENGE PID (Gercek Kalibrasyonlu) ==="));

  initMotorPwm();
  motorStopAll();
  initEncoders();

  pinMode(PIN_ADC_BAT, INPUT);
  pinMode(PIN_ADC_CHG, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_ADC_BAT, ADC_11db);
  analogSetPinAttenuation(PIN_ADC_CHG, ADC_11db);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000UL);
  Wire.setTimeOut(5);

  g_imuOk = mpuInit();
  if (g_imuOk) {
    calibrateGyro();
  } else {
    Serial.println(F("[IMU] MPU6050 bulunamadi! Motorlar guvenlik icin kilitli kalir."));
  }

  konumSifirla();
  g_lastImuRetryMs = millis();
  g_sonDonguUs     = micros();
  g_sonYazmaMs     = millis();
  g_lastSnapMs     = millis();

  webPublishSnap();
  xTaskCreatePinnedToCore(taskCore0Web, "C0_Web", 6144, nullptr, 1, nullptr, 0);

  printHelp();
  ayarlariGoster();
}

void loop() {
  if (g_webEstop) {
    g_webEstop     = false;
    g_motorIzni    = false;
    g_aktif        = false;
    g_dikBaslamaMs = 0U;
    g_integral     = 0.0f;
    g_cikis        = 0.0f;
    motorStopAll();
    webPublishSnap();
  }

  seriOku();

  char webCmd[48];
  while (webPopCmd(webCmd, sizeof(webCmd))) {
    komutIsle(webCmd);
    webPublishSnap();
  }

  const uint32_t nowMs = millis();
  if ((nowMs - g_lastSnapMs) >= 50UL) {
    g_lastSnapMs = nowMs;
    webPublishSnap();
  }
  if (!g_imuOk) {
    motorStopAll();
    g_aktif        = false;
    g_dikBaslamaMs = 0U;
    if ((nowMs - g_lastImuRetryMs) >= IMU_RETRY_MS) {
      g_lastImuRetryMs = nowMs;
      if (mpuInit()) {
        g_imuOk = true;
        Serial.println(F("[IMU] MPU6050 yeniden bulundu! Kalibre ediliyor..."));
        calibrateGyro();
      }
    }
    return;
  }

  const uint32_t simdiUs = micros();
  if ((simdiUs - g_sonDonguUs) < DONGU_US) {
    return;
  }
  float dt = static_cast<float>(simdiUs - g_sonDonguUs) * 1e-6f;
  g_sonDonguUs = simdiUs;
  if (dt <= 0.0f || dt > 0.05f) {
    dt = 0.005f;
  }

  // 1) MPU6050 okuma ve tamamlayici filtre
  int16_t ax, ay, az, gx, gy;
  if (!mpuReadRaw(&ax, &ay, &az, &gx, &gy)) {
    g_imuOk        = false;
    g_aktif        = false;
    g_dikBaslamaMs = 0U;
    g_lastImuRetryMs = nowMs;
    motorStopAll();
    Serial.println(F("[IMU] Okuma kesildi -> Motorlar KAPATILDI (GPIO4=LOW)!"));
    return;
  }
  g_gyroHiz = hamGyroHizi(gx, gy) - g_gyroOfset;
  g_aci     = ALFA * (g_aci + g_gyroHiz * dt) + (1.0f - ALFA) * ivmeAcisi(ax, ay, az);

  // 2) Dis dongu (50 Hz): konum/hiz rampasi + RC 2-asamali fren + yaw yon kilidi
  if (++g_disSayac >= 4U) {
    g_disSayac = 0U;
    const float dtO = dt * 4.0f;
    float solCm = 0.0f, sagCm = 0.0f;
    okuTekerCm(&solCm, &sagCm);
    g_konumCm = 0.5f * (solCm + sagCm);
    const float yeniHiz = (g_konumCm - g_sonKonumCm) / dtO;
    g_sonKonumCm = g_konumCm;
    g_hizCm      = 0.7f * g_hizCm + 0.3f * yeniHiz;
    g_ivmeCms2   = 0.75f * g_ivmeCms2 + 0.25f * ((g_hizCm - g_sonHizCm) / dtO);
    g_sonHizCm   = g_hizCm;

    g_yawDeg = ((solCm - sagCm) / TEKER_ARASI_CM) * RAD_TO_DEG_F; // + = saga (saat yonu)
    const float yeniYawHiz = (g_yawDeg - g_sonYawDeg) / dtO;
    g_sonYawDeg = g_yawDeg;
    g_yawHizDps = 0.7f * g_yawHizDps + 0.3f * yeniYawHiz;

    // RC baglanti koparsa 350 ms sonra yumusak frenle dur
    if (g_rcMode && (g_rcLin != 0 || g_rcTurn != 0) && (nowMs - g_rcLastMs) > RC_TIMEOUT_MS) {
      g_rcLin       = 0;
      g_rcTurn      = 0;
      g_rcBraking   = true;
      g_brakeCalmMs = 0U;
    }

    if (g_aktif) {
      if (g_rcMode) {
        if (g_rcLin != 0) {
          // Aktif kumanda surusu: saf hiz rampasi, konum geri-cekme salinimi yok
          const float desVel = static_cast<float>(g_rcLin) * g_cruiseCms;
          const float dv = constrain(desVel - g_hedefHizCm, -MAX_ACCEL_CMS2 * dtO, MAX_ACCEL_CMS2 * dtO);
          g_hedefHizCm  += dv;
          g_hedefKonumCm = g_konumCm;
          g_goalKonumCm  = g_konumCm;
        } else {
          const float dv = constrain(0.0f - g_hedefHizCm, -MAX_ACCEL_CMS2 * dtO, MAX_ACCEL_CMS2 * dtO);
          g_hedefHizCm += dv;
          if (g_rcBraking) {
            // Asama 1: Kv ile saf hiz freni (lastik gibi geri ziplama yok)
            g_hedefKonumCm = g_konumCm;
            g_goalKonumCm  = g_konumCm;
            if (fabsf(g_hizCm) <= 4.0f && fabsf(g_hedefHizCm) <= 1.0f) {
              if (g_brakeCalmMs == 0U) {
                g_brakeCalmMs = nowMs;
              } else if ((nowMs - g_brakeCalmMs) >= BRAKE_SETTLE_MS) {
                // Asama 2: Yavasladi -> oldugu yere kilitle
                g_rcBraking    = false;
                g_hedefKonumCm = g_konumCm;
                g_goalKonumCm  = g_konumCm;
              }
            } else {
              g_brakeCalmMs = 0U;
            }
          }
        }

        if (g_rcTurn != 0) {
          g_hedefYawDeg += static_cast<float>(g_rcTurn) * TURN_RATE_DPS * dtO;
          g_hedefYawDeg  = constrain(g_hedefYawDeg, g_yawDeg - MAX_YAW_LAG_DEG, g_yawDeg + MAX_YAW_LAG_DEG);
          g_goalYawDeg   = g_hedefYawDeg;
        } else {
          g_hedefYawDeg = g_goalYawDeg;
        }
      } else {
        // Hazir mesafe/donus komutu (go / tr)
        const float remPos = g_goalKonumCm - g_hedefKonumCm;
        float desVel = 0.0f;
        if (fabsf(remPos) > 0.5f) {
          desVel = constrain(remPos * 2.0f, -g_cruiseCms, g_cruiseCms);
        } else {
          g_hedefKonumCm = g_goalKonumCm;
        }
        const float dv = constrain(desVel - g_hedefHizCm, -MAX_ACCEL_CMS2 * dtO, MAX_ACCEL_CMS2 * dtO);
        g_hedefHizCm   += dv;
        g_hedefKonumCm += g_hedefHizCm * dtO;
        g_hedefKonumCm  = constrain(g_hedefKonumCm, g_konumCm - MAX_POS_LAG_CM, g_konumCm + MAX_POS_LAG_CM);

        const float remYaw = g_goalYawDeg - g_hedefYawDeg;
        const float maxStepYaw = TURN_RATE_DPS * dtO;
        if (fabsf(remYaw) <= maxStepYaw) {
          g_hedefYawDeg = g_goalYawDeg;
        } else {
          g_hedefYawDeg += (remYaw > 0.0f ? maxStepYaw : -maxStepYaw);
        }
        g_hedefYawDeg = constrain(g_hedefYawDeg, g_yawDeg - MAX_YAW_LAG_DEG, g_yawDeg + MAX_YAW_LAG_DEG);
      }

      const float konumHata = g_konumCm - g_hedefKonumCm;
      const float hizHata   = g_hizCm   - g_hedefHizCm;
      g_disHedef = constrain(-(g_kv * hizHata + g_kx * konumHata), -DIS_SINIR_DEG, DIS_SINIR_DEG);

      const float yawHata = g_yawDeg - g_hedefYawDeg;
      g_yawOut = constrain(-(g_kyaw * yawHata + K_YAW_D * g_yawHizDps), -MAX_TURN_PWM, MAX_TURN_PWM);
    } else {
      g_hedefKonumCm = g_konumCm;
      g_goalKonumCm  = g_konumCm;
      g_hedefHizCm   = 0.0f;
      g_hedefYawDeg  = g_yawDeg;
      g_goalYawDeg   = g_yawDeg;
      g_disHedef     = 0.0f;
      g_yawOut       = 0.0f;
      g_rcLin        = 0;
      g_rcTurn       = 0;
      g_rcMode       = false;
      g_rcBraking    = false;
      g_brakeCalmMs  = 0U;
    }
  }

  // 3) Guvenlik ve yumusak devreye giris (0.5 sn dik tutma)
  if (!g_motorIzni) {
    motorStopAll();
    g_aktif        = false;
    g_dikBaslamaMs = 0U;
    g_cikis        = 0.0f;
  } else if (!g_aktif) {
    motorStopAll();
    g_cikis = 0.0f;
    if (fabsf(g_aci - g_hedefAci) <= BASLAMA_PAYI) {
      if (g_dikBaslamaMs == 0U) {
        g_dikBaslamaMs = nowMs;
      } else if ((nowMs - g_dikBaslamaMs) >= BASLAMA_BEKLE_MS) {
        g_aktif    = true;
        g_integral = 0.0f;
        konumSifirla();
        Serial.println(F(">> DENGE BASLADI (GPIO4 AKTIF)"));
      }
    } else {
      g_dikBaslamaMs = 0U;
    }
  } else if (fabsf(g_aci - g_hedefAci) > DUSME_ACISI) {
    g_aktif        = false;
    g_dikBaslamaMs = 0U;
    g_integral     = 0.0f;
    g_cikis        = 0.0f;
    motorStopAll();
    Serial.println(F(">> DUSTU (>40 deg) -> GPIO4=LOW! Tekrar dik tut."));
  }

  // 4) Ic dongu 200 Hz PID
  if (g_aktif) {
    const float hedefToplam = g_hedefAci + g_disHedef + g_driveOffsetDeg;
    const float hata        = g_aci - hedefToplam;
    g_integral = constrain(g_integral + hata * dt, -INTEGRAL_SINIR, INTEGRAL_SINIR);
    g_cikis    = g_kp * hata + g_ki * g_integral + g_kd * g_gyroHiz;
    const float totalTurn = constrain(g_yawOut + g_turnPwm, -MAX_TURN_PWM, MAX_TURN_PWM);
    motorSur(g_cikis + totalTurn, g_cikis - totalTurn);
  }

  // 5) Canli Seri Cizici cikisi (50 ms = 20 Hz)
  if (g_canliVeri && (nowMs - g_sonYazmaMs) >= 50UL) {
    g_sonYazmaMs = nowMs;
    Serial.print(F("aci:"));    Serial.print(g_aci, 2);
    Serial.print(F(" hedef:")); Serial.print(g_hedefAci + g_disHedef + g_driveOffsetDeg, 2);
    Serial.print(F(" cikis:")); Serial.print(g_cikis, 1);
    Serial.print(F(" konum:")); Serial.print(g_konumCm, 1);
    Serial.print(F(" hiz:"));   Serial.println(g_hizCm, 1);
  }
}
