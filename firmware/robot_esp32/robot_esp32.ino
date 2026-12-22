// ============================================================================
// BLM4991 (CDTP) — Grup 104 — Robot ESP32-WROOM-32D Firmware (WP4)
// Core 0: ESP-NOW + 1 Hz BLE + ADC Batarya/Sarj + DC171 Switch + Failsafe
// Core 1: MPU6050 Okuma + >40 deg Fallen Latch + GPIO4 Enable + 200 Hz PID Kancasi
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "protokol.h"
#include "shared_state.h"

#if !WOKWI_SIM
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#if __has_include(<esp_idf_version.h>)
#include <esp_idf_version.h>
#endif
#include <esp_now.h>
#include <esp_wifi.h>
#if USE_NIMBLE
#if NIMBLE_LIB_MAJOR < 2
#include <string>
#endif
#include <NimBLEDevice.h>
#else
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#endif
#endif

struct RuntimePidCfg {
  float kp;
  float ki;
  float kd;
  float kv;
  float kx;
  float target_deg;
  float deadzone;
  float max_pwm;
  float kyaw;
  float cruise_cms;
  bool  nvs_saved;
};

struct C1DiagSnap {
  float raw_pitch_deg;
  float konum_cm;
  float hiz_cm;
  float yaw_deg;
  float cikis;
  bool  balance_armed;
};

portMUX_TYPE            g_stateMux = portMUX_INITIALIZER_UNLOCKED;
SharedState             g_sharedState;
static RuntimePidCfg    g_rtCfg = {
  PID_KP, PID_KI, PID_KD, PID_KV, PID_KX,
  PID_TARGET_DEG, PID_DEADZONE, PID_MAX_PWM, PID_KYAW, DRIVE_CRUISE_CMS, false
};
static C1DiagSnap       g_c1Diag = {};
static volatile bool    g_captureTargetReq = false;
static volatile bool    g_resetMotionReq   = false;

static RuntimePidCfg rtCfgSnapshot() {
  portENTER_CRITICAL(&g_stateMux);
  const RuntimePidCfg c = g_rtCfg;
  portEXIT_CRITICAL(&g_stateMux);
  return c;
}

static void rtCfgResetDefaults() {
  portENTER_CRITICAL(&g_stateMux);
  g_rtCfg.kp         = PID_KP;
  g_rtCfg.ki         = PID_KI;
  g_rtCfg.kd         = PID_KD;
  g_rtCfg.kv         = PID_KV;
  g_rtCfg.kx         = PID_KX;
  g_rtCfg.target_deg = PID_TARGET_DEG;
  g_rtCfg.deadzone   = PID_DEADZONE;
  g_rtCfg.max_pwm    = PID_MAX_PWM;
  g_rtCfg.kyaw       = PID_KYAW;
  g_rtCfg.cruise_cms = DRIVE_CRUISE_CMS;
  g_rtCfg.nvs_saved  = false;
  portEXIT_CRITICAL(&g_stateMux);
}

#if !WOKWI_SIM
static const uint8_t kConfiguredGloveMac[6] = GLOVE_MAC_BYTES;
#endif

// Ileri bildirimler
static void handleIncomingGloveBytes(const uint8_t* mac, const uint8_t* data, int len);
static void handleBleCommandBytes(const uint8_t* data, size_t len);
static void handleBleCommandText(const char* raw_cmd, size_t len);
static void sendTelemetryNow(uint16_t& telem_seq, bool log_hex);

// ============================================================================
// BLE Nesneleri (yalnizca WOKWI_SIM == 0)
// ============================================================================
#if !WOKWI_SIM
static uint8_t g_registeredPeerMac[6] = {0};
static bool    g_peerRegistered       = false;

#if USE_NIMBLE
static NimBLEServer*         g_bleServer    = nullptr;
static NimBLECharacteristic* g_telemChar    = nullptr;

class RobotServerCallbacks : public NimBLEServerCallbacks {
#if NIMBLE_LIB_MAJOR >= 2
  void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override {
    (void)pServer;
    (void)connInfo;
    shared_set_ble_conn(true, millis());
  }
  void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override {
    (void)pServer;
    (void)connInfo;
    (void)reason;
    shared_set_ble_conn(false, millis());
    // NimBLE 2.x advertiseOnDisconnect(true) ile reklami otomatik yeniden baslatir.
  }
#else
  void onConnect(NimBLEServer* pServer) override {
    (void)pServer;
    shared_set_ble_conn(true, millis());
  }
  void onDisconnect(NimBLEServer* pServer) override {
    shared_set_ble_conn(false, millis());
    if (pServer != nullptr) {
      pServer->startAdvertising();
    }
  }
#endif
};

class RobotCmdCallbacks : public NimBLECharacteristicCallbacks {
#if NIMBLE_LIB_MAJOR >= 2
  void onWrite(NimBLECharacteristic* pCharacteristic, NimBLEConnInfo& connInfo) override {
    (void)connInfo;
    NimBLEAttValue val = pCharacteristic->getValue();
    handleBleCommandBytes(reinterpret_cast<const uint8_t*>(val.data()), val.size());
  }
#else
  void onWrite(NimBLECharacteristic* pCharacteristic) override {
    std::string val = pCharacteristic->getValue();
    handleBleCommandBytes(reinterpret_cast<const uint8_t*>(val.data()), val.size());
  }
#endif
};
#else
static BLEServer*         g_bleServer = nullptr;
static BLECharacteristic* g_telemChar = nullptr;

class RobotServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override {
    (void)pServer;
    shared_set_ble_conn(true, millis());
  }
  void onDisconnect(BLEServer* pServer) override {
    (void)pServer;
    shared_set_ble_conn(false, millis());
    BLEDevice::startAdvertising();
  }
};

class RobotCmdCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pCharacteristic) override {
    const uint8_t* raw = pCharacteristic->getData();
    const size_t   len = pCharacteristic->getLength();
    if (raw != nullptr && len > 0U) {
      handleBleCommandBytes(raw, len);
    }
  }
};
#endif

// ESP-NOW Callback'leri (Arduino ESP32 Core 2.x / 3.x / IDF 5.5+ uyumlu)
#if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
static void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  const uint8_t* mac = (info != nullptr) ? info->src_addr : nullptr;
  handleIncomingGloveBytes(mac, data, len);
}
#else
static void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
  handleIncomingGloveBytes(mac, data, len);
}
#endif

#if defined(ESP_IDF_VERSION_MAJOR) && \
    ((ESP_IDF_VERSION_MAJOR > 5) || (ESP_IDF_VERSION_MAJOR == 5 && ESP_IDF_VERSION_MINOR >= 5))
static void onEspNowSend(const wifi_tx_info_t* tx_info, esp_now_send_status_t status) {
  (void)tx_info;
  shared_record_ack_tx_result(status == ESP_NOW_SEND_SUCCESS);
}
#else
static void onEspNowSend(const uint8_t* mac_addr, esp_now_send_status_t status) {
  (void)mac_addr;
  shared_record_ack_tx_result(status == ESP_NOW_SEND_SUCCESS);
}
#endif

static bool isNonZeroMac(const uint8_t mac[6]) {
  for (uint8_t i = 0; i < 6; ++i) {
    if (mac[i] != 0U) {
      return true;
    }
  }
  return false;
}

static bool ensureEspNowPeer(const uint8_t mac[6]) {
  if (!isNonZeroMac(mac)) {
    return false;
  }
  if (g_peerRegistered && memcmp(mac, g_registeredPeerMac, 6) == 0) {
    return true;
  }
  if (!esp_now_is_peer_exist(mac)) {
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, mac, 6);
    peerInfo.channel = ESPNOW_CHANNEL;
    peerInfo.encrypt = false;
    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
      return false;
    }
  }
  memcpy(g_registeredPeerMac, mac, 6);
  g_peerRegistered = true;
  return true;
}

static void initEspNowAndBle() {
  // Wi-Fi AP+STA ayni Kanal 1 uzerinde: AP = Web Paneli (192.168.4.1), STA = ESP-NOW + BLE
  WiFi.mode(WIFI_AP_STA);
  WiFi.disconnect();
  WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS, ESPNOW_CHANNEL);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
  Serial.print(F("[WIFI] AP hazir: SSID="));
  Serial.print(WIFI_AP_SSID);
  Serial.print(F(" | URL=http://"));
  Serial.println(WiFi.softAPIP());

  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onEspNowRecv);
    esp_now_register_send_cb(onEspNowSend);
    bool configured_is_broadcast = true;
    for (uint8_t i = 0; i < 6; ++i) {
      if (kConfiguredGloveMac[i] != 0xFFU) {
        configured_is_broadcast = false;
        break;
      }
    }
    if (!configured_is_broadcast) {
      ensureEspNowPeer(kConfiguredGloveMac);
    }
    Serial.print(F("[INIT] ESP-NOW hazir | Kanal="));
    Serial.print(ESPNOW_CHANNEL);
    Serial.print(F(" | Robot MAC="));
    Serial.println(WiFi.macAddress());
  } else {
    Serial.println(F("[HATA] esp_now_init() basarisiz!"));
  }

#if USE_NIMBLE
  NimBLEDevice::init(BLE_DEVICE_NAME);
  g_bleServer = NimBLEDevice::createServer();
  g_bleServer->setCallbacks(new RobotServerCallbacks());
#if NIMBLE_LIB_MAJOR >= 2
  g_bleServer->advertiseOnDisconnect(true);
#endif
  NimBLEService* pService = g_bleServer->createService(BLE_SERVICE_UUID);
  g_telemChar = pService->createCharacteristic(
      BLE_CHAR_TELEM_UUID,
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic* pCmdChar = pService->createCharacteristic(
      BLE_CHAR_CMD_UUID,
      NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  pCmdChar->setCallbacks(new RobotCmdCallbacks());
  pService->start();

  NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
#if NIMBLE_LIB_MAJOR >= 2
  NimBLEAdvertisementData advData;
  advData.setFlags(0x06);  // General Discoverable + BR/EDR Not Supported (3 B)
  advData.addServiceUUID(BLE_SERVICE_UUID);  // Android ScanFilter 128-bit UUID (18 B) -> toplam 21 B <= 31 B
  NimBLEAdvertisementData scanData;
  scanData.setName(BLE_DEVICE_NAME);  // "CDTP-ROBOT" (12 B <= 31 B) -> scan response
  pAdv->setAdvertisementData(advData);
  pAdv->setScanResponseData(scanData);
  pAdv->enableScanResponse(true);
  const bool adv_ok = pAdv->start();
  Serial.print(F("[INIT] NimBLE GATT hazir (BLM BLE v1: CDTP-ROBOT) | adv_start="));
  Serial.println(adv_ok ? F("OK") : F("FAIL"));
#else
  pAdv->addServiceUUID(BLE_SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->start();
  Serial.println(F("[INIT] NimBLE GATT hazir (BLM BLE v1: CDTP-ROBOT)"));
#endif
#else
  BLEDevice::init(BLE_DEVICE_NAME);
  g_bleServer = BLEDevice::createServer();
  g_bleServer->setCallbacks(new RobotServerCallbacks());
  BLEService* pService = g_bleServer->createService(BLE_SERVICE_UUID);
  g_telemChar = pService->createCharacteristic(
      BLE_CHAR_TELEM_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  g_telemChar->addDescriptor(new BLE2902());
  BLECharacteristic* pCmdChar = pService->createCharacteristic(
      BLE_CHAR_CMD_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pCmdChar->setCallbacks(new RobotCmdCallbacks());
  pService->start();

  BLEAdvertising* pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(BLE_SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->start();
  Serial.println(F("[INIT] Yerlesik BLE GATT hazir (BLM BLE v1: CDTP-ROBOT)"));
#endif
}
#endif  // !WOKWI_SIM

// ============================================================================
// Paket & Komut Isleyiciler (Callback veya Serial Testten Beslenir)
// ============================================================================
static void handleIncomingGloveBytes(const uint8_t* mac, const uint8_t* data, int len) {
  if (data == nullptr || len != static_cast<int>(sizeof(EldivenPaket))) {
    shared_on_crc_error();
    return;
  }

#if STRICT_GLOVE_MAC && !WOKWI_SIM
  if (mac == nullptr || memcmp(mac, kConfiguredGloveMac, 6) != 0) {
    return;
  }
#endif

  EldivenPaket pkt;
  memcpy(&pkt, data, sizeof(EldivenPaket));
  if (!proto_validate_glove(pkt)) {
    shared_on_crc_error();
    return;
  }

  uint8_t mac_buf[6] = {0};
  if (mac != nullptr) {
    memcpy(mac_buf, mac, 6);
  }
  shared_on_valid_glove_packet(pkt, mac_buf, millis());
}

static void handleBleCommandBytes(const uint8_t* data, size_t len) {
  if (data == nullptr || len == 0U) {
    return;
  }

  // BLM BLE Protokolu v1 ikili komutlar (TelemetryCodec.kt & docs/ble-protokol.md)
  if (data[0] == BLE_CMD_SELECT_TASK && len >= 2U) {
    char t = static_cast<char>(data[1]);
    if (t >= 'a' && t <= 'z') {
      t = static_cast<char>(t - 'a' + 'A');
    }
    if (t == 'A' || t == 'B' || t == 'C' || t == 'E' || t == '-') {
      shared_set_ble_task(t);
    }
    return;
  }
  if (len == 1U) {
    if (data[0] == BLE_CMD_TEST_START) {
      shared_set_ble_test_run(true);
      return;
    }
    if (data[0] == BLE_CMD_TEST_STOP) {
      shared_set_ble_test_run(false);
      return;
    }
    if (data[0] == BLE_CMD_PING) {
      shared_request_ble_ping();
      return;
    }
  }

  // Geriye donuk uyumluluk: Seri Monitor BLE:... ve nRF Connect ASCII test komutlari
  handleBleCommandText(reinterpret_cast<const char*>(data), len);
}

static void handleBleCommandText(const char* raw_cmd, size_t len) {
  if (raw_cmd == nullptr || len == 0U) {
    return;
  }
  char buf[40];
  size_t n = (len < sizeof(buf) - 1U) ? len : (sizeof(buf) - 1U);
  memcpy(buf, raw_cmd, n);
  buf[n] = '\0';

  // Trim & buyuk harfe cevir
  for (size_t i = 0; i < n; ++i) {
    if (buf[i] >= 'a' && buf[i] <= 'z') {
      buf[i] = static_cast<char>(buf[i] - 'a' + 'A');
    }
  }
  while (n > 0U && (buf[n - 1U] == '\r' || buf[n - 1U] == '\n' || buf[n - 1U] == ' ')) {
    buf[--n] = '\0';
  }
  char* cmd = buf;
  while (*cmd == ' ') {
    ++cmd;
  }

  if (strncmp(cmd, "TASK:", 5) == 0 && cmd[5] != '\0') {
    const char t = cmd[5];
    if (t == 'A' || t == 'B' || t == 'C' || t == 'E' || t == '-') {
      shared_set_ble_task(t);
    }
  } else if (strcmp(cmd, "START") == 0 || strcmp(cmd, "START_TEST") == 0) {
    shared_set_ble_test_run(true);
  } else if (strcmp(cmd, "END") == 0 || strcmp(cmd, "END_TEST") == 0) {
    shared_set_ble_test_run(false);
  } else if (strcmp(cmd, "STOP") == 0 || strcmp(cmd, "ESTOP") == 0) {
    shared_set_estop_soft(true);
  } else if (strcmp(cmd, "RESUME") == 0) {
    shared_set_estop_soft(false);
  } else if (strcmp(cmd, "PING") == 0) {
    shared_request_ble_ping();
  } else if (strcmp(cmd, "RESET_FALLEN") == 0) {
    shared_request_fallen_reset();
  }
}

// ============================================================================
// Core 0 Yardimcilari: ADC, Switch, Telemetri ve Seri Monitor CLI
// ============================================================================
static uint16_t readAdcPinMilliVolts(uint8_t pin) {
  uint32_t acc = 0;
  for (uint8_t i = 0; i < ADC_AVG_SAMPLES; ++i) {
#if WOKWI_SIM
    acc += static_cast<uint32_t>(analogRead(pin)) * 3300UL / 4095UL;
#else
    acc += analogReadMilliVolts(pin);
#endif
  }
  return static_cast<uint16_t>(acc / ADC_AVG_SAMPLES);
}

static uint8_t batMvToPct(uint16_t mv) {
  if (mv <= BAT_EMPTY_MV) return 0U;
  if (mv >= BAT_FULL_MV)  return 100U;
  return static_cast<uint8_t>((static_cast<uint32_t>(mv - BAT_EMPTY_MV) * 100UL) /
                              (BAT_FULL_MV - BAT_EMPTY_MV));
}

static void printHexBytes(const uint8_t* buf, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    if (buf[i] < 0x10U) Serial.print('0');
    Serial.print(buf[i], HEX);
    if (i + 1U < len) Serial.print(' ');
  }
}

static void sendTelemetryNow(uint16_t& telem_seq, bool log_hex) {
  SharedState st;
  shared_snapshot(&st);

  TelemetriPaket t = {};
  uint8_t fl = 0U;
  if (st.charging_flag) {
    fl |= TELEM_FLAG_CHARGING;
  }
#if BOX_SENSOR_PRESENT
  fl |= TELEM_FLAG_PAYLOAD_PRESENT;
  if (st.box_flag) {
    fl |= TELEM_FLAG_PAYLOAD_OK;
  }
#endif
  t.flags = fl;
  t.seq   = ++telem_seq;
  t.t_ms  = millis();

  float clamped_pitch = st.pitch_deg;
  if (clamped_pitch > 300.0f)  clamped_pitch = 300.0f;
  if (clamped_pitch < -300.0f) clamped_pitch = -300.0f;
  t.tilt_cdeg   = static_cast<int16_t>(lroundf(clamped_pitch * 100.0f));
  t.battery_mv  = st.battery_mv;
  t.battery_pct = st.battery_pct;
  t.mode        = st.mode;
  t.last_cmd    = st.last_ble_cmd;
  proto_finalize_telem(t);

#if !WOKWI_SIM
  if (g_telemChar != nullptr && st.ble_connected) {
    g_telemChar->setValue(reinterpret_cast<uint8_t*>(&t), sizeof(TelemetriPaket));
    g_telemChar->notify();
  }
#endif

  if (log_hex) {
    Serial.print(F("[1Hz] seq="));
    Serial.print(t.seq);
    Serial.print(F(" mode="));
    Serial.print(proto_mode_name(t.mode));
    Serial.print(F(" cmd="));
    Serial.print(proto_cmd_name(st.target_cmd));
    Serial.print(F(" pitch="));
    Serial.print(st.pitch_deg, 2);
    Serial.print(F("deg bat="));
    Serial.print(t.battery_mv);
    Serial.print(F("mV("));
    Serial.print(t.battery_pct);
    Serial.print(F("%) chg="));
    Serial.print(st.charging_flag ? 1 : 0);
    Serial.print(F(" box="));
#if BOX_SENSOR_PRESENT
    Serial.print(st.box_flag ? 1 : 0);
#else
    Serial.print('-');
#endif
    Serial.print(F(" dock="));
    Serial.print(st.dock_switch ? 1 : 0);
    Serial.print(F(" fs="));
    Serial.print(st.failsafe_active ? 1 : 0);
    Serial.print(F(" task="));
    Serial.print(st.active_task);
    Serial.print(F(" last_cmd=0x"));
    if (t.last_cmd < 0x10U) Serial.print('0');
    Serial.print(t.last_cmd, HEX);
    Serial.print(F(" | BLE_TX[16B]: "));
    printHexBytes(reinterpret_cast<const uint8_t*>(&t), sizeof(TelemetriPaket));
    Serial.println();
  }
}

static bool parseHexString(const char* s, uint8_t* out, size_t max_len, size_t* out_len) {
  size_t count = 0U;
  uint8_t high_nibble = 0U;
  bool have_high = false;

  for (size_t i = 0; s[i] != '\0'; ++i) {
    const char c = s[i];
    if (c == ' ' || c == '\t' || c == ':' || c == '-') {
      continue;
    }
    uint8_t nib = 0U;
    if (c >= '0' && c <= '9')      nib = static_cast<uint8_t>(c - '0');
    else if (c >= 'a' && c <= 'f') nib = static_cast<uint8_t>(c - 'a' + 10);
    else if (c >= 'A' && c <= 'F') nib = static_cast<uint8_t>(c - 'A' + 10);
    else return false;

    if (!have_high) {
      high_nibble = nib;
      have_high   = true;
    } else {
      if (count >= max_len) return false;
      out[count++] = static_cast<uint8_t>((high_nibble << 4U) | nib);
      have_high = false;
    }
  }
  if (have_high) return false;
  *out_len = count;
  return count > 0U;
}

static void injectSerialGloveCmd(uint8_t cmd, uint16_t& sim_seq) {
  EldivenPaket pkt = {};
  pkt.cmd       = cmd;
  pkt.seq       = ++sim_seq;
  pkt.glove_mv  = 8750U;
  pkt.glove_pct = 90U;
  pkt.flags     = 0U;
  proto_finalize_glove(pkt);
  handleIncomingGloveBytes(nullptr, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
}

static void printStats() {
  SharedState st;
  shared_snapshot(&st);
  const RuntimePidCfg cfg = rtCfgSnapshot();
  const uint32_t total = st.packets_rx + st.packets_dropped;
  const float loss_pct = (total > 0U) ? (100.0f * static_cast<float>(st.packets_dropped) / static_cast<float>(total)) : 0.0f;

  Serial.println(F("=== WP4 ROBOT STATS ==="));
  Serial.print(F("Mod: ")); Serial.print(proto_mode_name(st.mode));
  Serial.print(F(" | Hedef Komut: ")); Serial.print(proto_cmd_name(st.target_cmd));
  Serial.print(F(" | Failsafe: ")); Serial.println(st.failsafe_active ? F("AKTIF") : F("yok"));
  Serial.print(F("Pitch(rel): ")); Serial.print(st.pitch_deg, 2);
  Serial.print(F(" deg | hedefAci: ")); Serial.print(cfg.target_deg, 2);
  Serial.print(F(" | hizLim: ")); Serial.print(cfg.cruise_cms, 0);
  Serial.print(F(" cm/s | IMU: ")); Serial.print(st.imu_ok ? F("OK") : F("YOK"));
  Serial.print(F(" | Fallen: ")); Serial.print(st.fallen_latched ? F("EVET") : F("hayir"));
  Serial.print(F(" | Core1 loop: ")); Serial.print(st.core1_loop_us); Serial.println(F(" us"));
  Serial.print(F("Teker RPM L/R: ")); Serial.print(st.left_speed_rpm);
  Serial.print(F(" / ")); Serial.println(st.right_speed_rpm);
  Serial.print(F("Batarya: ")); Serial.print(st.battery_mv); Serial.print(F(" mV ("));
  Serial.print(st.battery_pct); Serial.print(F("%) low=")); Serial.print(st.low_battery ? 1 : 0);
  Serial.print(F(" | Sarj: ")); Serial.print(st.chg_mv); Serial.print(F(" mV chg="));
  Serial.println(st.charging_flag ? 1 : 0);
  Serial.print(F("Paket RX: ")); Serial.print(st.packets_rx);
  Serial.print(F(" | Drop: ")); Serial.print(st.packets_dropped);
  Serial.print(F(" (")); Serial.print(loss_pct, 2); Serial.print(F("%)"));
  Serial.print(F(" | CRC err: ")); Serial.println(st.packets_crc_err);
  Serial.print(F("ACK TX ok=")); Serial.print(st.ack_sent);
  Serial.print(F(" fail=")); Serial.println(st.ack_fail);
  Serial.print(F("BLE bagli=")); Serial.print(st.ble_connected ? 1 : 0);
  Serial.print(F(" | Kopma=")); Serial.print(st.ble_disconnect_count);
  Serial.print(F(" | Max kopma suresi=")); Serial.print(st.ble_max_gap_ms); Serial.println(F(" ms"));
#if !WOKWI_SIM
  Serial.print(F("Robot WiFi MAC: ")); Serial.println(WiFi.macAddress());
#else
  Serial.println(F("Ortam: WOKWI_SIM = 1 (sanal simulasyon)"));
#endif
  Serial.println(F("======================="));
}

static void printHelp() {
  Serial.println(F("Komutlar: w(ILERI) s(GERI) a(SOLA) d(SAGA) x(DUR) | HOLD:w|off"));
  Serial.println(F("  o(su anki aciyi hedefAci yap) | t <deg> | p/i/d/v/x/z/m/y/u <val> | save | resetcfg"));
  Serial.println(F("  HEX:<9 byte hex> | PITCH:<deg>|auto | BLE:TASK:A|START|END|PING|STOP|RESET_FALLEN | STATS"));
}

#if !WOKWI_SIM
static void loadPidCfgFromNvs() {
  Preferences prefs;
  if (!prefs.begin("cdtp_pid", true)) {
    return;
  }
  const uint32_t ver = prefs.getUInt("ver", 0U);
  const bool saved   = prefs.getBool("saved", false);
  if (ver == 2U && saved) {
    portENTER_CRITICAL(&g_stateMux);
    g_rtCfg.target_deg = prefs.getFloat("tgt", PID_TARGET_DEG);
    g_rtCfg.kp         = prefs.getFloat("kp", PID_KP);
    g_rtCfg.ki         = prefs.getFloat("ki", PID_KI);
    g_rtCfg.kd         = prefs.getFloat("kd", PID_KD);
    g_rtCfg.kv         = prefs.getFloat("kv", PID_KV);
    g_rtCfg.kx         = prefs.getFloat("kx", PID_KX);
    g_rtCfg.deadzone   = prefs.getFloat("dz", PID_DEADZONE);
    g_rtCfg.max_pwm    = prefs.getFloat("mp", PID_MAX_PWM);
    g_rtCfg.kyaw       = prefs.getFloat("ky", PID_KYAW);
    g_rtCfg.cruise_cms = prefs.getFloat("cr", DRIVE_CRUISE_CMS);
    g_rtCfg.nvs_saved  = true;
    portEXIT_CRITICAL(&g_stateMux);
    Serial.printf("[NVS] Kayitli PID yuklendi: hedefAci=%.2f deg\n", g_rtCfg.target_deg);
  }
  prefs.end();
}

static void savePidCfgToNvs() {
  const RuntimePidCfg c = rtCfgSnapshot();
  Preferences prefs;
  if (!prefs.begin("cdtp_pid", false)) {
    return;
  }
  prefs.putUInt("ver", 2U);
  prefs.putBool("saved", true);
  prefs.putFloat("tgt", c.target_deg);
  prefs.putFloat("kp", c.kp);
  prefs.putFloat("ki", c.ki);
  prefs.putFloat("kd", c.kd);
  prefs.putFloat("kv", c.kv);
  prefs.putFloat("kx", c.kx);
  prefs.putFloat("dz", c.deadzone);
  prefs.putFloat("mp", c.max_pwm);
  prefs.putFloat("ky", c.kyaw);
  prefs.putFloat("cr", c.cruise_cms);
  prefs.end();
  portENTER_CRITICAL(&g_stateMux);
  g_rtCfg.nvs_saved = true;
  portEXIT_CRITICAL(&g_stateMux);
  Serial.printf("[NVS] PID kalici kaydedildi (hedefAci=%.2f deg)\n", c.target_deg);
}

static void clearPidCfgNvs() {
  Preferences prefs;
  if (prefs.begin("cdtp_pid", false)) {
    prefs.clear();
    prefs.end();
  }
  rtCfgResetDefaults();
  Serial.printf("[NVS] Kod varsayilanina donuldu (hedefAci=%.2f deg)\n", PID_TARGET_DEG);
}
#endif

static bool handlePidParamCmd(const char* raw) {
  if (raw == nullptr) return false;
  while (*raw == ' ' || *raw == '\t') ++raw;
  char buf[48];
  size_t len = strlen(raw);
  while (len > 0U && (raw[len - 1U] == ' ' || raw[len - 1U] == '\t' || raw[len - 1U] == '\r' || raw[len - 1U] == '\n')) {
    --len;
  }
  if (len == 0U) return false;
  if (len >= sizeof(buf)) len = sizeof(buf) - 1U;
  memcpy(buf, raw, len);
  buf[len] = '\0';

  if (strcasecmp(buf, "o") == 0) {
    g_captureTargetReq = true;
    Serial.println(F("[PID] Mevcut aci hedefAci olarak kilitleniyor..."));
    return true;
  }
  if (strcasecmp(buf, "rst") == 0) {
    g_resetMotionReq = true;
    return true;
  }
  if (strcasecmp(buf, "stop") == 0 || strcasecmp(buf, "dur") == 0) {
    shared_set_estop_soft(true);
    Serial.println(F("[GUvenlik] Web/CLI ACIL DURDUR aktif!"));
    return true;
  }
  if (strcasecmp(buf, "resume") == 0) {
    shared_set_estop_soft(false);
    Serial.println(F("[GUvenlik] ACIL DURDUR kaldirildi."));
    return true;
  }
#if !WOKWI_SIM
  if (strcasecmp(buf, "save") == 0) {
    savePidCfgToNvs();
    return true;
  }
  if (strcasecmp(buf, "resetcfg") == 0) {
    clearPidCfgNvs();
    return true;
  }
#endif

  const char c = (buf[0] >= 'A' && buf[0] <= 'Z') ? static_cast<char>(buf[0] - 'A' + 'a') : buf[0];
  const char* arg = buf + 1;
  while (*arg == ' ' || *arg == '\t' || *arg == ':') ++arg;
  if (*arg == '\0') return false;
  const float val = strtof(arg, nullptr);

  bool ok = true;
  portENTER_CRITICAL(&g_stateMux);
  switch (c) {
    case 't': g_rtCfg.target_deg = constrain(val, -20.0f, 20.0f); break;
    case 'p': g_rtCfg.kp         = constrain(val, 0.0f, 120.0f); break;
    case 'i': g_rtCfg.ki         = constrain(val, 0.0f, 120.0f); break;
    case 'd': g_rtCfg.kd         = constrain(val, 0.0f, 10.0f); break;
    case 'v': g_rtCfg.kv         = constrain(val, 0.0f, 2.0f); break;
    case 'x': g_rtCfg.kx         = constrain(val, 0.0f, 1.0f); break;
    case 'z': g_rtCfg.deadzone   = constrain(val, 0.0f, 60.0f); break;
    case 'm': g_rtCfg.max_pwm    = constrain(val, 50.0f, 255.0f); break;
    case 'y': g_rtCfg.kyaw       = constrain(val, 0.0f, 6.0f); break;
    case 'u': g_rtCfg.cruise_cms = constrain(val, 8.0f, 45.0f); break;
    default:  ok = false; break;
  }
  portEXIT_CRITICAL(&g_stateMux);
  if (ok) {
    Serial.printf("[PID] %c = %.3f\n", c, val);
  }
  return ok;
}

#if !WOKWI_SIM
static WebServer g_webServer(80);

static const char kRobotWebHtml[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="tr">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>CDTP Robot · Denge &amp; Telemetri</title>
<style>
*{box-sizing:border-box}
body{margin:0;padding:10px;font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#e2e8f0}
h1{margin:0 0 8px;font-size:17px;display:flex;justify-content:space-between;align-items:center}
.badge{font-size:12px;padding:3px 8px;border-radius:999px;background:#334155}
.ok{background:#15803d;color:#fff}.warn{background:#b45309;color:#fff}.err{background:#b91c1c;color:#fff}
.stop{width:100%;padding:14px;margin-bottom:8px;border:0;border-radius:12px;background:#dc2626;color:#fff;font-size:18px;font-weight:700;cursor:pointer}
.stop.res{background:#0284c7}
.row{display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-bottom:8px}
.btn{padding:11px 8px;border:0;border-radius:10px;background:#1e293b;color:#f8fafc;font-size:13px;font-weight:600;border:1px solid #334155;cursor:pointer}
.btn:active{background:#334155}
.btn.save{background:#0f766e;border-color:#14b8a6}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-bottom:8px}
.card{background:#1e293b;border:1px solid #334155;border-radius:10px;padding:7px}
.lbl{font-size:11px;color:#94a3b8}
.val{font-size:15px;font-weight:700;margin-top:2px;font-variant-numeric:tabular-nums}
.params{display:grid;gap:6px}
.p{background:#1e293b;border:1px solid #334155;border-radius:10px;padding:7px;display:grid;grid-template-columns:82px 36px 1fr 36px 56px;gap:5px;align-items:center}
.p label{font-size:12px;font-weight:600}
.p button{padding:7px 0;border:0;border-radius:8px;background:#334155;color:#fff;font-size:15px;font-weight:700;cursor:pointer}
.p button.set{background:#0f766e;font-size:12px}
.p input{width:100%;padding:6px;border-radius:8px;border:1px solid #475569;background:#0f172a;color:#fff;text-align:center;font-size:13px}
.foot{margin-top:8px;font-size:11px;color:#64748b;text-align:center}
</style>
</head>
<body>
<h1>CDTP Robot Paneli <span id="st" class="badge">Bağlanıyor</span></h1>
<button id="bStop" class="stop" onclick="toggleStop()">ACİL DURDUR</button>
<div class="row">
  <button class="btn" onclick="sendCmd('o')">Denge Açısı Al (o)</button>
  <button class="btn" onclick="sendCmd('rst')">Konum / Yaw Sıfırla</button>
  <button class="btn save" onclick="sendCmd('save')">Kalıcı Kaydet (Flash)</button>
  <button class="btn" onclick="sendCmd('resetcfg')">Kod Varsayılanı</button>
</div>
<div class="grid">
  <div class="card"><div class="lbl">Ham Pitch (°)</div><div id="vRaw" class="val">-</div></div>
  <div class="card"><div class="lbl">Göreli Eğim (°)</div><div id="vRel" class="val">-</div></div>
  <div class="card"><div class="lbl">hedefAci (°)</div><div id="vTgt" class="val">-</div></div>
  <div class="card"><div class="lbl">Konum (cm)</div><div id="vKon" class="val">-</div></div>
  <div class="card"><div class="lbl">Hız (cm/s)</div><div id="vHiz" class="val">-</div></div>
  <div class="card"><div class="lbl">Yön (Yaw °)</div><div id="vYaw" class="val">-</div></div>
  <div class="card"><div class="lbl">Batarya</div><div id="vBat" class="val">-</div></div>
  <div class="card"><div class="lbl">Eldiven (ESP-NOW)</div><div id="vGlv" class="val">-</div></div>
  <div class="card"><div class="lbl">BLE / NVS</div><div id="vBle" class="val">-</div></div>
</div>
<div id="params" class="params"></div>
<div class="foot">AP: CDTP-PID · http://192.168.4.1 · Eldiven &amp; BLE APK aynı anda aktif</div>
<script>
const P=[
  ['t','hedefAci (°)',0.1,2,'t'],
  ['p','Kp',1,2,'kp'],
  ['d','Kd',0.1,3,'kd'],
  ['i','Ki',0.1,2,'ki'],
  ['v','Kv',0.01,3,'kv'],
  ['x','Kx',0.005,3,'kx'],
  ['z','oluBolge',1,1,'z'],
  ['m','maxPwm',10,0,'m'],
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
let isStopped=false;
function sendCmd(c){fetch('/api/cmd?c='+encodeURIComponent(c),{cache:'no-store'}).catch(()=>{});}
function toggleStop(){sendCmd(isStopped?'resume':'stop');}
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
async function poll(){
  try{
    const r=await fetch('/api/state',{cache:'no-store'});
    const s=await r.json();
    isStopped=(s.estop===1);
    const bStop=document.getElementById('bStop');
    bStop.className=isStopped?'stop res':'stop';
    bStop.textContent=isStopped?'DURDURULDU — DEVAM ET':'ACİL DURDUR';
    const st=document.getElementById('st');
    st.textContent=s.mod_s;
    st.className='badge '+(s.mod===5||!s.imu?'err':(s.mod===1||s.mod===2?'ok':'warn'));
    document.getElementById('vRaw').textContent=s.raw.toFixed(2);
    document.getElementById('vRel').textContent=s.rel.toFixed(2);
    document.getElementById('vTgt').textContent=s.t.toFixed(2);
    document.getElementById('vKon').textContent=s.kon.toFixed(1);
    document.getElementById('vHiz').textContent=s.hiz.toFixed(1);
    document.getElementById('vYaw').textContent=s.yaw.toFixed(1);
    document.getElementById('vBat').textContent=`${(s.bat_mv/1000).toFixed(2)}V %${s.bat_pct}`;
    document.getElementById('vGlv').textContent=`${s.cmd_s} (${s.rx})`;
    document.getElementById('vBle').textContent=`${s.ble?'BAĞLI':'YOK'} · ${s.nvs?'NVS':'KOD'}`;
    P.forEach(([cmd,,,dec,key])=>{
      const el=document.getElementById('in_'+cmd);
      if(document.activeElement!==el){el.value=Number(s[key]).toFixed(dec);}
    });
  }catch(e){
    const st=document.getElementById('st');
    st.textContent='Bağlantı Yok';
    st.className='badge err';
  }
}
poll();
setInterval(poll,250);
</script>
</body>
</html>)rawliteral";

static void initWebPanel() {
  g_webServer.on("/", HTTP_GET, []() {
    g_webServer.send_P(200, "text/html; charset=utf-8", kRobotWebHtml);
  });
  g_webServer.on("/api/state", HTTP_GET, []() {
    SharedState st;
    shared_snapshot(&st);
    const RuntimePidCfg cfg = rtCfgSnapshot();
    portENTER_CRITICAL(&g_stateMux);
    const C1DiagSnap diag = g_c1Diag;
    portEXIT_CRITICAL(&g_stateMux);

    char json[512];
    snprintf(json, sizeof(json),
             "{\"raw\":%.2f,\"rel\":%.2f,\"t\":%.2f,\"kon\":%.1f,\"hiz\":%.1f,\"yaw\":%.1f,"
             "\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.3f,\"kv\":%.3f,\"kx\":%.3f,"
             "\"z\":%.1f,\"m\":%.0f,\"ky\":%.2f,\"u\":%.0f,"
             "\"imu\":%d,\"arm\":%d,\"estop\":%d,\"mod\":%u,\"mod_s\":\"%s\","
             "\"cmd_s\":\"%s\",\"rx\":%lu,\"ble\":%d,\"nvs\":%d,"
             "\"bat_mv\":%u,\"bat_pct\":%u}",
             diag.raw_pitch_deg, st.pitch_deg, cfg.target_deg, diag.konum_cm, diag.hiz_cm, diag.yaw_deg,
             cfg.kp, cfg.ki, cfg.kd, cfg.kv, cfg.kx,
             cfg.deadzone, cfg.max_pwm, cfg.kyaw, cfg.cruise_cms,
             st.imu_ok ? 1 : 0, diag.balance_armed ? 1 : 0, st.estop_soft ? 1 : 0,
             static_cast<unsigned int>(st.mode), proto_mode_name(st.mode),
             proto_cmd_name(st.target_cmd), static_cast<unsigned long>(st.packets_rx),
             st.ble_connected ? 1 : 0, cfg.nvs_saved ? 1 : 0,
             static_cast<unsigned int>(st.battery_mv), static_cast<unsigned int>(st.battery_pct));
    g_webServer.sendHeader("Cache-Control", "no-store");
    g_webServer.send(200, "application/json", json);
  });
  g_webServer.on("/api/cmd", HTTP_GET, []() {
    if (g_webServer.hasArg("c")) {
      handlePidParamCmd(g_webServer.arg("c").c_str());
    }
    g_webServer.sendHeader("Cache-Control", "no-store");
    g_webServer.send(200, "text/plain", "OK");
  });
  g_webServer.begin();
}
#endif

static void processSerialCommand(
    const char* line,
    uint16_t&   sim_seq,
    bool&       hold_active,
    uint8_t&    hold_cmd) {
  if (line[0] == '\0') return;

  if (strcmp(line, "w") == 0 || strcmp(line, "W") == 0) {
    injectSerialGloveCmd(CMD_ILERI, sim_seq);
  } else if (strcmp(line, "s") == 0 || strcmp(line, "S") == 0) {
    injectSerialGloveCmd(CMD_GERI, sim_seq);
  } else if (strcmp(line, "a") == 0 || strcmp(line, "A") == 0) {
    injectSerialGloveCmd(CMD_SOLA, sim_seq);
  } else if (strcmp(line, "d") == 0 || strcmp(line, "D") == 0) {
    injectSerialGloveCmd(CMD_SAGA, sim_seq);
  } else if (strcmp(line, "x") == 0 || strcmp(line, "X") == 0) {
    injectSerialGloveCmd(CMD_DUR, sim_seq);
  } else if (strncasecmp(line, "HOLD:", 5) == 0) {
    const char* arg = line + 5;
    if (strcasecmp(arg, "off") == 0) {
      hold_active = false;
      Serial.println(F("[SIM] 20 Hz HOLD durduruldu (500 ms sonra failsafe beklenir)."));
    } else if (arg[0] == 'w' || arg[0] == 'W') {
      hold_cmd = CMD_ILERI; hold_active = true;
    } else if (arg[0] == 's' || arg[0] == 'S') {
      hold_cmd = CMD_GERI; hold_active = true;
    } else if (arg[0] == 'a' || arg[0] == 'A') {
      hold_cmd = CMD_SOLA; hold_active = true;
    } else if (arg[0] == 'd' || arg[0] == 'D') {
      hold_cmd = CMD_SAGA; hold_active = true;
    } else if (arg[0] == 'x' || arg[0] == 'X') {
      hold_cmd = CMD_DUR; hold_active = true;
    }
  } else if (strncasecmp(line, "HEX:", 4) == 0) {
    uint8_t raw[16];
    size_t  raw_len = 0U;
    if (parseHexString(line + 4, raw, sizeof(raw), &raw_len)) {
      SharedState before_st;
      shared_snapshot(&before_st);
      handleIncomingGloveBytes(nullptr, raw, static_cast<int>(raw_len));
      SharedState after_st;
      shared_snapshot(&after_st);
      Serial.print(F("[SIM] HEX "));
      Serial.print(raw_len);
      Serial.print(F("B enjekte edildi -> "));
      Serial.println((after_st.packets_crc_err > before_st.packets_crc_err) ? F("REDDEDILDI (CRC/boyut)") : F("KABUL"));
    } else {
      Serial.println(F("[HATA] Gecersiz HEX formati!"));
    }
  } else if (strncasecmp(line, "PITCH:", 6) == 0) {
    const char* arg = line + 6;
    if (strcasecmp(arg, "auto") == 0) {
      shared_set_sim_pitch(false, 0.0f);
      Serial.println(F("[SIM] Pitch override kapatildi (gercek/MPU6050 okunur)."));
    } else {
      const float deg = strtof(arg, nullptr);
      shared_set_sim_pitch(true, deg);
      Serial.print(F("[SIM] Pitch override = ")); Serial.print(deg, 1); Serial.println(F(" deg"));
    }
  } else if (strncasecmp(line, "BLE:", 4) == 0) {
    handleBleCommandText(line + 4, strlen(line + 4));
    Serial.print(F("[SIM] BLE komutu islendi: ")); Serial.println(line + 4);
  } else if (strcasecmp(line, "STATS") == 0) {
    printStats();
  } else if (strcasecmp(line, "HELP") == 0 || strcmp(line, "?") == 0) {
    printHelp();
  } else if (!handlePidParamCmd(line)) {
    Serial.println(F("[?] Bilinmeyen komut. HELP yazin."));
  }
}

// ============================================================================
// Core 0 Gorevi: ESP-NOW ACK + BLE 1 Hz + ADC + Switch + Failsafe + CLI
// ============================================================================
static void taskCore0Comms(void* pvParameters) {
  (void)pvParameters;

  uint16_t telem_seq        = 0U;
  uint16_t sim_seq          = 0U;
  bool     hold_active      = false;
  uint8_t  hold_cmd         = CMD_DUR;
  uint32_t last_hold_ms     = 0U;
  uint32_t last_telem_ms    = 0U;

  // Sensor filtre & debounce durumlari
  bool     low_bat_latched  = false;
  uint32_t low_bat_since_ms = 0U;
  bool     charging_latched = false;

  bool     box_raw_prev     = false;
  bool     box_stable       = false;
  uint32_t box_change_ms    = 0U;

  bool     dock_raw_prev    = false;
  bool     dock_stable      = false;
  uint32_t dock_change_ms   = 0U;

  // Olay loglama icin onceki durumlar
  bool     prev_failsafe    = true;
  bool     prev_low_bat     = false;
  bool     prev_charging    = false;
  bool     prev_fallen      = false;

  char     ser_buf[96];
  size_t   ser_idx = 0U;

  for (;;) {
#if !WOKWI_SIM
    g_webServer.handleClient();
#endif
    const uint32_t now_ms = millis();

    // 1) Seri monitor satir okuyucu (non-blocking)
    while (Serial.available() > 0) {
      const char c = static_cast<char>(Serial.read());
      if (c == '\r' || c == '\n') {
        if (ser_idx > 0U) {
          ser_buf[ser_idx] = '\0';
          processSerialCommand(ser_buf, sim_seq, hold_active, hold_cmd);
          ser_idx = 0U;
        }
      } else if (ser_idx < sizeof(ser_buf) - 1U) {
        ser_buf[ser_idx++] = c;
      }
    }

    // 2) Wokwi 20 Hz HOLD simulasyonu (durunca 500 ms failsafe testine imkan verir)
    if (hold_active && (now_ms - last_hold_ms >= 50UL)) {
      last_hold_ms = now_ms;
      injectSerialGloveCmd(hold_cmd, sim_seq);
    }

    // 3) ADC Batarya (< 9.6 V debounce) & Sarj Plakasi (histerezis)
    const uint16_t bat_adc_mv = readAdcPinMilliVolts(PIN_ADC_BAT);
    const uint16_t bat_mv     = static_cast<uint16_t>(lroundf(static_cast<float>(bat_adc_mv) * BAT_DIV_RATIO));
    const uint8_t  bat_pct    = batMvToPct(bat_mv);

#if BAT_DIVIDER_CONNECTED || WOKWI_SIM
    if (bat_mv < BAT_MIN_MV) {
      if (low_bat_since_ms == 0U) {
        low_bat_since_ms = now_ms;
      } else if ((now_ms - low_bat_since_ms) >= BAT_LOW_DEBOUNCE_MS) {
        low_bat_latched = true;
      }
    } else {
      low_bat_since_ms = 0U;
      if (low_bat_latched && bat_mv >= BAT_RECOVER_MV) {
        low_bat_latched = false;
      }
    }
#else
    low_bat_since_ms = 0U;
    low_bat_latched  = false;
#endif

    const uint16_t chg_adc_mv = readAdcPinMilliVolts(PIN_ADC_CHG);
    const uint16_t chg_mv     = static_cast<uint16_t>(lroundf(static_cast<float>(chg_adc_mv) * CHG_DIV_RATIO));
    if (!charging_latched && chg_mv >= CHG_ON_MV) {
      charging_latched = true;
    } else if (charging_latched && chg_mv < CHG_OFF_MV) {
      charging_latched = false;
    }

    // 4) DC171 Micro Switchler (INPUT_PULLUP -> LOW = aktif)
    const bool box_raw = (digitalRead(PIN_SW_BOX) == LOW);
    if (box_raw != box_raw_prev) {
      box_raw_prev  = box_raw;
      box_change_ms = now_ms;
    } else if ((now_ms - box_change_ms) >= SWITCH_DEBOUNCE_MS) {
      box_stable = box_raw;
    }

    const bool dock_raw = (digitalRead(PIN_SW_DOCK) == LOW);
    if (dock_raw != dock_raw_prev) {
      dock_raw_prev  = dock_raw;
      dock_change_ms = now_ms;
    } else if ((now_ms - dock_change_ms) >= SWITCH_DEBOUNCE_MS) {
      dock_stable = dock_raw;
    }

    // 5) Atomik 0.5 s Failsafe & sensor guncellemesi (underflow / TOCTOU korumali)
    SharedState snap;
    shared_snapshot(&snap);
    const bool motor_ok_c0  = !charging_latched && !snap.estop_soft;
    const bool failsafe_now = shared_set_sensors_c0(
        bat_mv,
        bat_pct,
        chg_mv,
        low_bat_latched,
        charging_latched,
        box_stable,
        dock_stable,
        FAILSAFE_TIMEOUT_MS,
        motor_ok_c0);
    shared_snapshot(&snap);

    // 6) Bekleyen ESP-NOW ACK gonderimi (<= 200 ms hedefinin cok altinda, < 25 ms)
    uint16_t ack_seq = 0U;
    uint8_t  ack_mac[6] = {0};
    bool     ack_mac_valid = false;
    uint8_t  ack_mode = MODE_BALANCE;
    uint8_t  ack_flags = 0U;
    if (shared_consume_pending_ack(&ack_seq, ack_mac, &ack_mac_valid, &ack_mode, &ack_flags)) {
      RobotAckPaket ack = {};
      ack.ack_seq      = ack_seq;
      ack.robot_mode   = ack_mode;
      ack.status_flags = ack_flags;
      proto_finalize_ack(ack);

#if !WOKWI_SIM
      if (ack_mac_valid && ensureEspNowPeer(ack_mac)) {
        const esp_err_t rc = esp_now_send(ack_mac, reinterpret_cast<const uint8_t*>(&ack), sizeof(ack));
        if (rc != ESP_OK) {
          shared_record_ack_tx_result(false);
        }
      }
#else
      shared_record_ack_tx_result(true);
      if ((ack_flags & ACK_FLAG_CMD_REJECTED) != 0U) {
        Serial.print(F("[ACK] seq="));
        Serial.print(ack_seq);
        Serial.println(F(" -> KOMUT REDDEDILDI (dusuk pil / engel)!"));
      }
#endif
    }

    // 7) Kritik olay loglari (sadece degisim aninda yazdirir)
    if (failsafe_now != prev_failsafe) {
      prev_failsafe = failsafe_now;
      if (snap.packets_rx > 0U) {
        Serial.println(failsafe_now ? F("[GUvenlik] 0.5 s FAILSAFE -> CMD_DUR!")
                                    : F("[LINK] Eldiven akisi geri geldi."));
      }
    }
    if (low_bat_latched != prev_low_bat) {
      prev_low_bat = low_bat_latched;
      Serial.println(low_bat_latched ? F("[GUvenlik] BATARYA < 9.6V -> Hareket reddediliyor!")
                                     : F("[GUvenlik] Batarya normal seviyeye dondu."));
    }
    if (charging_latched != prev_charging) {
      prev_charging = charging_latched;
      Serial.println(charging_latched ? F("[SARJ] Sarj basladi -> Motor enable kesildi.")
                                      : F("[SARJ] Sarjdan ayrildi."));
    }
    if (snap.fallen_latched != prev_fallen) {
      prev_fallen = snap.fallen_latched;
      Serial.println(snap.fallen_latched ? F("[GUvenlik] EGIM > 40 deg -> FALLEN LATCH + GPIO4 LOW!")
                                         : F("[GUvenlik] FALLEN kilidi kalkti."));
    }

    // 8) 1 Hz BLE Telemetri Notify (veya PING talebi)
    const bool ping_now = shared_consume_ble_ping_req();
    if (ping_now || (now_ms - last_telem_ms >= TELEMETRY_PERIOD_MS)) {
      last_telem_ms = now_ms;
      sendTelemetryNow(telem_seq, true);
    }

    // 9) Durum LED'i (GPIO23):
    //   Fallen = surekli yanik | Charging = cift blink | Failsafe = hizli | Normal = yavas
    bool led_on = false;
    if (snap.fallen_latched) {
      led_on = true;
    } else if (charging_latched) {
      const uint32_t phase = now_ms % 1000UL;
      led_on = (phase < 120UL) || (phase >= 240UL && phase < 360UL);
    } else if (failsafe_now) {
      led_on = ((now_ms / 120UL) % 2UL) == 0UL;
    } else {
      led_on = ((now_ms / 500UL) % 2UL) == 0UL;
    }
    digitalWrite(PIN_STATUS_LED, led_on ? HIGH : LOW);

    vTaskDelay(pdMS_TO_TICKS(CORE0_LOOP_MS));
  }
}

// ============================================================================
// Core 1 Yardimcilari: Saf Wire.h MPU6050 Okuma + 200 Hz PID Entegrasyon Kancasi
// ============================================================================
// ============================================================================
// Core 1 Yardimcilari: 4x Enkoder, 20 kHz LEDC Motor, MPU6050 & 200 Hz PID
// ============================================================================
#define CH_L_RPWM  0
#define CH_L_LPWM  1
#define CH_R_RPWM  2
#define CH_R_LPWM  3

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

static void encResetCounters() {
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

static int pwmYap(float u, float deadzone, float max_pwm) {
  const float au = fabsf(u);
  if (au < 0.3f) {
    return 0;
  }
  float m = (au < 3.0f) ? (au * (deadzone / 3.0f + 1.0f)) : (deadzone + au);
  if (m > max_pwm) {
    m = max_pwm;
  }
  return (u > 0.0f) ? static_cast<int>(lroundf(m)) : -static_cast<int>(lroundf(m));
}

static void motorSur(float solU, float sagU, float deadzone, float max_pwm) {
  const int solCmd = SOL_MOTOR_YON * pwmYap(solU, deadzone, max_pwm);
  const int sagCmd = SAG_MOTOR_YON * pwmYap(sagU, deadzone, max_pwm);
  pwmWritePair(PIN_MOTOR_L_RPWM, PIN_MOTOR_L_LPWM, CH_L_RPWM, CH_L_LPWM, solCmd);
  pwmWritePair(PIN_MOTOR_R_RPWM, PIN_MOTOR_R_LPWM, CH_R_RPWM, CH_R_LPWM, sagCmd);
  digitalWrite(PIN_MOTOR_ENABLE, (solCmd != 0 || sagCmd != 0) ? HIGH : LOW);
}

static bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

static bool mpu6050Init() {
  if (!mpuWriteReg(0x6B, 0x00)) {  // PWR_MGMT_1: uyandir
    return false;
  }
  mpuWriteReg(0x1A, 0x03);  // DLPF ~44 Hz
  mpuWriteReg(0x1B, 0x00);  // Gyro +-250 deg/s (131 LSB/dps)
  mpuWriteReg(0x1C, 0x00);  // Accel +-2 g
  delay(30);
  return true;
}

static bool mpu6050ReadRaw(int16_t* ax, int16_t* ay, int16_t* az, int16_t* gx, int16_t* gy) {
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  const uint8_t got = Wire.requestFrom(static_cast<uint8_t>(0x68), static_cast<uint8_t>(14), static_cast<uint8_t>(true));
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

static float imuAccelPitchDeg(int16_t ax, int16_t ay, int16_t az) {
  const float ileri = (IMU_YAN == 0) ? static_cast<float>(ax) : static_cast<float>(ay);
  return ACI_ISARET * atan2f(-ileri, static_cast<float>(az)) * 57.2957795f;
}

static float imuGyroRateDps(int16_t gx, int16_t gy) {
  const float g = (IMU_YAN == 0) ? static_cast<float>(gy) : -static_cast<float>(gx);
  return GYRO_ISARET * g / 131.0f;
}

static float calibrateGyroBias(float* init_pitch_deg) {
#if WOKWI_SIM
  (void)init_pitch_deg;
  return 0.0f;
#else
  Serial.println(F("[IMU] Core 1 gyro kalibrasyonu (2 sn) — robota DOKUNMA..."));
  double sum = 0.0;
  uint32_t n = 0U;
  const uint32_t start_ms = millis();
  while ((millis() - start_ms) < GYRO_CAL_MS) {
    int16_t ax, ay, az, gx, gy;
    if (mpu6050ReadRaw(&ax, &ay, &az, &gx, &gy)) {
      sum += static_cast<double>(imuGyroRateDps(gx, gy));
      n += 1U;
    }
    delay(4);
  }
  float bias = 0.0f;
  if (n > 0U) {
    bias = static_cast<float>(sum / static_cast<double>(n));
    int16_t ax, ay, az, gx, gy;
    if (mpu6050ReadRaw(&ax, &ay, &az, &gx, &gy)) {
      *init_pitch_deg = imuAccelPitchDeg(ax, ay, az);
    }
    Serial.printf("[IMU] Kalibrasyon TAMAM (n=%lu) | bias=%.2f dps | pitch=%.2f deg\n",
                  static_cast<unsigned long>(n), bias, *init_pitch_deg);
  }
  return bias;
#endif
}

struct PidControllerState {
  float   konum_cm;
  float   son_konum_cm;
  float   hiz_cm;
  float   hedef_konum_cm;
  float   hedef_hiz_cm;
  float   yaw_deg;
  float   son_yaw_deg;
  float   yaw_hiz_dps;
  float   hedef_yaw_deg;
  float   goal_yaw_deg;
  float   dis_hedef_deg;
  float   yaw_out;
  float   integral;
  float   son_sol_cm;
  float   son_sag_cm;
  int16_t left_rpm;
  int16_t right_rpm;
  uint8_t outer_div;
  int8_t  prev_lin;
  bool    braking;
  uint32_t brake_calm_ms;
};

static PidControllerState g_pid = {};

static void pidResetMotionState() {
  encResetCounters();
  memset(&g_pid, 0, sizeof(g_pid));
}

// 200 Hz DENGE PID + K_YAW + ELDIVEN SURUS KONTROLU (Core 1):
static void pid_step_200hz(
    const SharedState&   st,
    const RuntimePidCfg& cfg,
    float raw_pitch_deg,
    float pitch_rate_dps,
    float dt_s,
    bool  pid_active) {
#if ENABLE_PID_STUB
  (void)st;
  (void)cfg;
  (void)raw_pitch_deg;
  (void)pitch_rate_dps;
  (void)dt_s;
  (void)pid_active;
  motorStopAll();
#else
  // 1) 50 Hz Dis Dongu: Enkoder konum/hiz + 2-asamali fren + K_yaw yon kilidi
  if (++g_pid.outer_div >= 4U) {
    g_pid.outer_div = 0U;
    const float dtO = dt_s * 4.0f;
    constexpr float kEncToCm  = (3.14159265f * TEKER_CAPI_CM) / TUR_BASINA_SAYIM;
    constexpr float kRadToDeg = 57.2957795f;

    const float sol_cm = static_cast<float>(SOL_ENC_ISARET * encReadL()) * kEncToCm;
    const float sag_cm = static_cast<float>(SAG_ENC_ISARET * encReadR()) * kEncToCm;
    g_pid.konum_cm = 0.5f * (sol_cm + sag_cm);

    const float yeni_hiz = (g_pid.konum_cm - g_pid.son_konum_cm) / dtO;
    g_pid.son_konum_cm   = g_pid.konum_cm;
    g_pid.hiz_cm         = 0.7f * g_pid.hiz_cm + 0.3f * yeni_hiz;

    const float circ_cm = 3.14159265f * TEKER_CAPI_CM;
    g_pid.left_rpm  = static_cast<int16_t>(lroundf(((sol_cm - g_pid.son_sol_cm) / dtO) / circ_cm * 60.0f));
    g_pid.right_rpm = static_cast<int16_t>(lroundf(((sag_cm - g_pid.son_sag_cm) / dtO) / circ_cm * 60.0f));
    g_pid.son_sol_cm = sol_cm;
    g_pid.son_sag_cm = sag_cm;

    g_pid.yaw_deg = ((sol_cm - sag_cm) / TEKER_ARASI_CM) * kRadToDeg;
    const float yeni_yaw_hiz = (g_pid.yaw_deg - g_pid.son_yaw_deg) / dtO;
    g_pid.son_yaw_deg = g_pid.yaw_deg;
    g_pid.yaw_hiz_dps = 0.7f * g_pid.yaw_hiz_dps + 0.3f * yeni_yaw_hiz;

    if (pid_active) {
      int8_t cur_lin  = 0;
      int8_t cur_turn = 0;
      const bool drive_allowed = !st.failsafe_active && !st.low_battery && !st.charging_flag && !st.estop_soft;
      if (drive_allowed) {
        if (st.target_cmd == CMD_ILERI)      cur_lin  = 1;
        else if (st.target_cmd == CMD_GERI)  cur_lin  = -1;
        else if (st.target_cmd == CMD_SOLA)  cur_turn = -1;
        else if (st.target_cmd == CMD_SAGA)  cur_turn = 1;
      }

      if (g_pid.prev_lin != 0 && cur_lin == 0) {
        g_pid.braking       = true;
        g_pid.brake_calm_ms = 0U;
      }
      g_pid.prev_lin = cur_lin;

      if (cur_lin != 0) {
        g_pid.braking = false;
        const float des_vel = static_cast<float>(cur_lin) * cfg.cruise_cms;
        const float dv = constrain(des_vel - g_pid.hedef_hiz_cm, -MAX_ACCEL_CMS2 * dtO, MAX_ACCEL_CMS2 * dtO);
        g_pid.hedef_hiz_cm  += dv;
        g_pid.hedef_konum_cm = g_pid.konum_cm;
      } else {
        const float dv = constrain(0.0f - g_pid.hedef_hiz_cm, -MAX_ACCEL_CMS2 * dtO, MAX_ACCEL_CMS2 * dtO);
        g_pid.hedef_hiz_cm += dv;
        if (g_pid.braking) {
          g_pid.hedef_konum_cm = g_pid.konum_cm;
          if (fabsf(g_pid.hiz_cm) <= 4.0f && fabsf(g_pid.hedef_hiz_cm) <= 1.0f) {
            const uint32_t now_ms = millis();
            if (g_pid.brake_calm_ms == 0U) {
              g_pid.brake_calm_ms = now_ms;
            } else if ((now_ms - g_pid.brake_calm_ms) >= BRAKE_SETTLE_MS) {
              g_pid.braking        = false;
              g_pid.hedef_konum_cm = g_pid.konum_cm;
            }
          } else {
            g_pid.brake_calm_ms = 0U;
          }
        }
      }

      if (cur_turn != 0) {
        g_pid.hedef_yaw_deg += static_cast<float>(cur_turn) * TURN_RATE_DPS * dtO;
        g_pid.hedef_yaw_deg  = constrain(g_pid.hedef_yaw_deg, g_pid.yaw_deg - 30.0f, g_pid.yaw_deg + 30.0f);
        g_pid.goal_yaw_deg   = g_pid.hedef_yaw_deg;
      } else {
        g_pid.hedef_yaw_deg = g_pid.goal_yaw_deg;
      }

      const float konum_hata = g_pid.konum_cm - g_pid.hedef_konum_cm;
      const float hiz_hata   = g_pid.hiz_cm   - g_pid.hedef_hiz_cm;
      g_pid.dis_hedef_deg = constrain(-(cfg.kv * hiz_hata + cfg.kx * konum_hata), -DIS_SINIR_DEG, DIS_SINIR_DEG);

      const float yaw_hata = g_pid.yaw_deg - g_pid.hedef_yaw_deg;
      g_pid.yaw_out = constrain(-(cfg.kyaw * yaw_hata + PID_KYAW_D * g_pid.yaw_hiz_dps), -MAX_TURN_PWM, MAX_TURN_PWM);
    } else {
      g_pid.hedef_konum_cm = g_pid.konum_cm;
      g_pid.hedef_hiz_cm   = 0.0f;
      g_pid.hedef_yaw_deg  = g_pid.yaw_deg;
      g_pid.goal_yaw_deg   = g_pid.yaw_deg;
      g_pid.dis_hedef_deg  = 0.0f;
      g_pid.yaw_out        = 0.0f;
      g_pid.prev_lin       = 0;
      g_pid.braking        = false;
      g_pid.brake_calm_ms  = 0U;
    }
  }

  // 2) 200 Hz Ic Dongu PID
  if (!pid_active) {
    g_pid.integral = 0.0f;
    motorStopAll();
    return;
  }

  const float hedef_toplam = cfg.target_deg + g_pid.dis_hedef_deg;
  const float hata         = raw_pitch_deg - hedef_toplam;
  g_pid.integral = constrain(g_pid.integral + hata * dt_s, -INTEGRAL_SINIR, INTEGRAL_SINIR);
  const float cikis = cfg.kp * hata + cfg.ki * g_pid.integral + cfg.kd * pitch_rate_dps;
  motorSur(cikis + g_pid.yaw_out, cikis - g_pid.yaw_out, cfg.deadzone, cfg.max_pwm);
#endif
}

static void taskCore1Control(void* pvParameters) {
  (void)pvParameters;

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000UL);
  Wire.setTimeOut(5);

  bool     imu_ok           = mpu6050Init();
  float    pitch_deg        = 0.0f;
  float    gyro_bias_dps    = 0.0f;
  float    pitch_rate_dps   = 0.0f;
  bool     fallen_latched   = false;
  bool     balance_armed    = false;
  uint32_t upright_since_ms = 0U;
  uint32_t recover_since_ms = 0U;
  uint32_t last_retry_ms    = 0U;
  uint32_t last_step_us     = micros();

  if (imu_ok) {
    gyro_bias_dps = calibrateGyroBias(&pitch_deg);
  } else {
    Serial.println(F("[IMU] MPU6050 bulunamadi! Motorlar kilitli, 500 ms'de bir deneniyor."));
  }

  TickType_t last_wake = xTaskGetTickCount();
  const TickType_t period_ticks = pdMS_TO_TICKS(CORE1_LOOP_MS);

  for (;;) {
    const uint32_t t0_us  = micros();
    const uint32_t now_ms = millis();
    float dt_s = static_cast<float>(t0_us - last_step_us) * 1e-6f;
    last_step_us = t0_us;
    if (dt_s <= 0.0f || dt_s > 0.05f) {
      dt_s = static_cast<float>(CORE1_LOOP_MS) / 1000.0f;
    }

    int16_t ax = 0, ay = 0, az = 0, gx = 0, gy = 0;
    if (imu_ok && mpu6050ReadRaw(&ax, &ay, &az, &gx, &gy)) {
      const float accel_pitch = imuAccelPitchDeg(ax, ay, az);
      pitch_rate_dps = imuGyroRateDps(gx, gy) - gyro_bias_dps;
      pitch_deg      = 0.98f * (pitch_deg + pitch_rate_dps * dt_s) + 0.02f * accel_pitch;
    } else {
      imu_ok = false;
      pitch_rate_dps = 0.0f;
      if ((now_ms - last_retry_ms) >= 500UL) {
        last_retry_ms = now_ms;
        if (mpu6050Init()) {
          imu_ok = true;
          gyro_bias_dps = calibrateGyroBias(&pitch_deg);
        }
      }
    }

    if (g_captureTargetReq && imu_ok) {
      g_captureTargetReq = false;
      portENTER_CRITICAL(&g_stateMux);
      g_rtCfg.target_deg = pitch_deg;
      portEXIT_CRITICAL(&g_stateMux);
      fallen_latched   = false;
      recover_since_ms = 0U;
      upright_since_ms = 0U;
      Serial.print(F("[PID] hedefAci yakalandi: ")); Serial.println(pitch_deg, 2);
    }
    if (g_resetMotionReq) {
      g_resetMotionReq = false;
      pidResetMotionState();
    }

    SharedState st;
    shared_snapshot(&st);
    const RuntimePidCfg cfg = rtCfgSnapshot();

    const float eff_pitch = st.sim_pitch_override ? st.sim_pitch_deg : pitch_deg;
    const float rel_pitch = eff_pitch - cfg.target_deg;  // 0.00 deg = robot tam dik

    // 1) > 40 deg Fallen Latch + Donanim GPIO4 aninda kesme
    if (fabsf(rel_pitch) > PITCH_FALLEN_DEG) {
      motorStopAll();
      fallen_latched   = true;
      balance_armed    = false;
      upright_since_ms = 0U;
      recover_since_ms = 0U;
    } else if (fallen_latched) {
      if (fabsf(rel_pitch) < PITCH_RECOVER_DEG) {
        if (recover_since_ms == 0U) {
          recover_since_ms = now_ms;
        }
        if (((now_ms - recover_since_ms) >= FALLEN_RECOVER_HOLD_MS) || st.reset_fallen_req) {
          fallen_latched   = false;
          recover_since_ms = 0U;
          upright_since_ms = 0U;
        }
      } else {
        recover_since_ms = 0U;
      }
    }

    // 2) Ortak BTS7960B Enable & Dik Tutunca Otomatik Dengeye Giris
    const bool sensor_ready = imu_ok || st.sim_pitch_override;
    const bool hw_enable    = sensor_ready && !fallen_latched && !st.charging_flag && !st.estop_soft;
    if (!hw_enable) {
      balance_armed    = false;
      upright_since_ms = 0U;
    } else if (!balance_armed) {
      if (fabsf(rel_pitch) <= BASLAMA_PAYI_DEG) {
        if (upright_since_ms == 0U) {
          upright_since_ms = now_ms;
        } else if ((now_ms - upright_since_ms) >= BASLAMA_BEKLE_MS) {
          balance_armed = true;
          pidResetMotionState();
          Serial.println(F(">> [C1] DENGE BASLADI (GPIO4 AKTIF)"));
        }
      } else {
        upright_since_ms = 0U;
      }
    }

    // 3) Robot Mod Oncelik Sirasi (BLM BLE v1: IDLE/BALANCE/DRIVE/DOCKING/CHARGING/FALLEN)
    uint8_t mode = MODE_BALANCE;
    if (fallen_latched) {
      mode = MODE_FALLEN;
    } else if (st.charging_flag) {
      mode = MODE_CHARGING;
    } else if (st.estop_soft || !balance_armed) {
      mode = MODE_IDLE;
    } else if (st.active_task == 'C' && st.test_running) {
      mode = MODE_DOCKING;
    } else if (!st.failsafe_active && !st.low_battery && st.target_cmd != CMD_DUR) {
      mode = MODE_DRIVE;
    } else {
      mode = MODE_BALANCE;
    }

    // 4) 200 Hz PID adimi
#if (!WOKWI_SIM) && ENABLE_PID_STUB
    digitalWrite(PIN_MOTOR_ENABLE, LOW);
    pid_step_200hz(st, cfg, eff_pitch, pitch_rate_dps, dt_s, false);
#else
    pid_step_200hz(st, cfg, eff_pitch, pitch_rate_dps, dt_s, balance_armed);
#endif

    if (g_pid.outer_div == 0U || !balance_armed) {
      portENTER_CRITICAL(&g_stateMux);
      g_c1Diag.raw_pitch_deg = eff_pitch;
      g_c1Diag.konum_cm      = g_pid.konum_cm;
      g_c1Diag.hiz_cm        = g_pid.hiz_cm;
      g_c1Diag.yaw_deg       = g_pid.yaw_deg;
      g_c1Diag.balance_armed = balance_armed;
      portEXIT_CRITICAL(&g_stateMux);
    }

    const uint32_t loop_us = micros() - t0_us;
    shared_write_c1_telemetry(
        rel_pitch,
        pitch_rate_dps,
        imu_ok,
        fallen_latched,
        mode,
        g_pid.left_rpm,
        g_pid.right_rpm,
        loop_us,
        st.reset_fallen_req);

    vTaskDelayUntil(&last_wake, period_ticks);
  }
}

// ============================================================================
// Setup & Loop
// ============================================================================
void setup() {
  // Ilk is: acilista motor suruculerini kesinlikle kapali tut
  initMotorPwm();
  motorStopAll();
  initEncoders();

  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW);

  pinMode(PIN_SW_BOX, INPUT_PULLUP);
  pinMode(PIN_SW_DOCK, INPUT_PULLUP);
  pinMode(PIN_ADC_BAT, INPUT);
  pinMode(PIN_ADC_CHG, INPUT);

  Serial.begin(115200);
  delay(200);

  Serial.println();
  Serial.println(F("================================================="));
  Serial.println(F(" BLM4991 (CDTP) Grup 104 — Robot ESP32 WP4 v1.0 "));
#if WOKWI_SIM
  Serial.println(F(" Mod: WOKWI_SIM = 1 (Kartsiz Simulasyon Aktif)  "));
#else
  Serial.println(F(" Mod: WOKWI_SIM = 0 (Gercek ESP-NOW + BLE Aktif)"));
#endif
  Serial.println(F("================================================="));

  shared_init();

#if !WOKWI_SIM
  loadPidCfgFromNvs();
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_ADC_BAT, ADC_11db);
  analogSetPinAttenuation(PIN_ADC_CHG, ADC_11db);
  #if !BAT_DIVIDER_CONNECTED
    Serial.println(F("[UYARI] BAT_DIVIDER_CONNECTED=0: Masa testi (dusuk pil kilidi pasif)"));
  #endif
  initEspNowAndBle();
  initWebPanel();
#endif

  printHelp();

  // Gorevleri ayri cekirdeklere sabitle: Core 0 = Iletisim/Guvenlik/Web, Core 1 = 200 Hz Kontrol
  xTaskCreatePinnedToCore(taskCore0Comms,   "C0_WP4_Comms",   8192, nullptr, 2, nullptr, 0);
  xTaskCreatePinnedToCore(taskCore1Control, "C1_Control_200", 6144, nullptr, 3, nullptr, 1);
}

void loop() {
  // Asil is taskCore0Comms ve taskCore1Control icindedir.
  vTaskDelay(pdMS_TO_TICKS(1000));
}
