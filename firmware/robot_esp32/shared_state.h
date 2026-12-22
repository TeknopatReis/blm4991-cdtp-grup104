#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <string.h>

#include "protokol.h"

// ============================================================================
// Core 0 (WP4: ESP-NOW + BLE + ADC/Guvenlik) <-> Core 1 (KOM: 200 Hz PID)
// Paylasilan Durum Sozlesmesi
// ============================================================================

struct SharedState {
  // --- Core 0 -> Core 1 (komut & guvenlik bayraklari) ---
  uint8_t  target_cmd;           // KomutTipi (0..4)
  bool     failsafe_active;      // > 0.5 s eldiven paketi gelmedi
  bool     low_battery;          // < 9.6 V (histerezis 10.0 V)
  bool     charging_flag;        // Sarj plakasinda voltaj var
  bool     box_flag;             // DC171 #1: ilac kutusu takili
  bool     dock_switch;          // DC171 #2: sarj istasyonuna temas
  bool     motor_enable_allowed; // Core 0 acisindan motor izni
  char     active_task;          // 'A', 'B', 'C', 'E' veya '-'
  bool     test_running;         // BLE Start/End Test durumu
  bool     estop_soft;           // BLE STOP / yazilimsal durdurma
  uint32_t last_glove_rx_ms;
  uint8_t  glove_pct;
  uint16_t glove_mv;
  uint16_t battery_mv;
  uint8_t  battery_pct;
  uint16_t chg_mv;

  // --- Core 1 -> Core 0 (sensor & denge durumu) ---
  float    pitch_deg;
  float    pitch_rate_dps;
  bool     imu_ok;
  bool     fallen_latched;       // |pitch| > 40 deg ile kilitlenir
  uint8_t  mode;                 // RobotMod (0..5)
  int16_t  left_speed_rpm;
  int16_t  right_speed_rpm;
  uint32_t core1_loop_us;

  // --- WP4 Haberlesme & Istatistikler ---
  bool     espnow_link_ok;
  bool     has_glove_seq;
  uint16_t last_glove_seq;
  uint32_t packets_rx;
  uint32_t packets_crc_err;
  uint32_t packets_dropped;
  uint32_t ack_sent;
  uint32_t ack_fail;
  bool     pending_ack;
  uint16_t pending_ack_seq;
  bool     last_cmd_rejected;
  uint8_t  last_sender_mac[6];
  bool     mac_valid;

  bool     ble_connected;
  uint32_t ble_disconnect_count;
  uint32_t ble_last_disconnect_ms;
  uint32_t ble_max_gap_ms;
  bool     reset_fallen_req;
  bool     ble_ping_req;
  uint8_t  last_ble_cmd;         // BLM BLE v1 op kodu (0x01 / 0x02 / 0x03 / 0x10)

  // --- WOKWI_SIM Seri Monitor Override ---
  bool     sim_pitch_override;
  float    sim_pitch_deg;
};

// Tekil ornek robot_esp32.ino icinde tanimlidir (coklu .cpp ile de uyumlu).
extern portMUX_TYPE g_stateMux;
extern SharedState g_sharedState;

inline void shared_init() {
  portENTER_CRITICAL(&g_stateMux);
  memset(&g_sharedState, 0, sizeof(g_sharedState));
  g_sharedState.target_cmd      = CMD_DUR;
  g_sharedState.failsafe_active = true;
  g_sharedState.active_task     = '-';
  g_sharedState.battery_mv      = 12000U;
  g_sharedState.battery_pct     = 83U;
  g_sharedState.mode            = MODE_BALANCE;
  portEXIT_CRITICAL(&g_stateMux);
}

inline void shared_snapshot(SharedState* out) {
  portENTER_CRITICAL(&g_stateMux);
  *out = g_sharedState;
  portEXIT_CRITICAL(&g_stateMux);
}

// ESP-NOW recv callback veya Serial test enjektorunden cagirilir (Serial.print / delay YOK!).
inline void shared_on_valid_glove_packet(const EldivenPaket& pkt, const uint8_t mac[6], uint32_t now_ms) {
  bool mac_nonzero = false;
  if (mac != nullptr) {
    for (uint8_t i = 0; i < 6; ++i) {
      if (mac[i] != 0U) {
        mac_nonzero = true;
        break;
      }
    }
  }

  portENTER_CRITICAL(&g_stateMux);
  if (!g_sharedState.has_glove_seq) {
    g_sharedState.has_glove_seq = true;
  } else {
    const uint16_t diff = static_cast<uint16_t>(pkt.seq - g_sharedState.last_glove_seq);
    if (diff > 1U && diff < 30000U) {
      g_sharedState.packets_dropped += static_cast<uint32_t>(diff - 1U);
    }
  }
  g_sharedState.last_glove_seq   = pkt.seq;
  g_sharedState.packets_rx      += 1U;
  g_sharedState.last_glove_rx_ms = now_ms;
  g_sharedState.failsafe_active  = false;
  g_sharedState.espnow_link_ok   = true;
  g_sharedState.glove_mv         = pkt.glove_mv;
  g_sharedState.glove_pct        = (pkt.glove_pct <= 100U) ? pkt.glove_pct : 100U;

  // Guvenlik: dusuk pil (< 9.6V), sarj, fallen veya acil soft-stop durumunda yeni hareket reddedilir.
  const bool motion_blocked =
      g_sharedState.low_battery || g_sharedState.charging_flag || g_sharedState.fallen_latched || g_sharedState.estop_soft;
  if (pkt.cmd != CMD_DUR && motion_blocked) {
    g_sharedState.target_cmd        = CMD_DUR;
    g_sharedState.last_cmd_rejected = true;
  } else {
    g_sharedState.target_cmd        = pkt.cmd;
    g_sharedState.last_cmd_rejected = false;
  }

  g_sharedState.pending_ack     = true;
  g_sharedState.pending_ack_seq = pkt.seq;
  if (mac_nonzero) {
    memcpy(g_sharedState.last_sender_mac, mac, 6);
    g_sharedState.mac_valid = true;
  }
  portEXIT_CRITICAL(&g_stateMux);
}

inline void shared_on_crc_error() {
  portENTER_CRITICAL(&g_stateMux);
  g_sharedState.packets_crc_err += 1U;
  portEXIT_CRITICAL(&g_stateMux);
}

inline void shared_record_ack_tx_result(bool success) {
  portENTER_CRITICAL(&g_stateMux);
  if (success) {
    g_sharedState.ack_sent += 1U;
  } else {
    g_sharedState.ack_fail += 1U;
  }
  portEXIT_CRITICAL(&g_stateMux);
}

inline bool shared_set_sensors_c0(
    uint16_t bat_mv,
    uint8_t  bat_pct,
    uint16_t chg_mv,
    bool     low_bat,
    bool     charging,
    bool     box_flag,
    bool     dock_sw,
    uint32_t failsafe_timeout_ms,
    bool     motor_allowed_c0) {
  const uint32_t now_ms = millis();
  portENTER_CRITICAL(&g_stateMux);
  bool failsafe_now = true;
  if (g_sharedState.packets_rx > 0U) {
    if (now_ms >= g_sharedState.last_glove_rx_ms) {
      failsafe_now = ((now_ms - g_sharedState.last_glove_rx_ms) > failsafe_timeout_ms);
    } else {
      // onEspNowRecv hemen az once calisip last_glove_rx_ms guncellediyse underflow onlenir
      failsafe_now = false;
    }
  }
  g_sharedState.battery_mv           = bat_mv;
  g_sharedState.battery_pct          = bat_pct;
  g_sharedState.chg_mv               = chg_mv;
  g_sharedState.low_battery          = low_bat;
  g_sharedState.charging_flag        = charging;
  g_sharedState.box_flag             = box_flag;
  g_sharedState.dock_switch          = dock_sw;
  g_sharedState.failsafe_active      = failsafe_now;
  g_sharedState.motor_enable_allowed = motor_allowed_c0;
  if (failsafe_now) {
    g_sharedState.espnow_link_ok = false;
  }
  if (failsafe_now || low_bat || charging || g_sharedState.fallen_latched || g_sharedState.estop_soft) {
    g_sharedState.target_cmd = CMD_DUR;
  }
  portEXIT_CRITICAL(&g_stateMux);
  return failsafe_now;
}

inline bool shared_consume_pending_ack(
    uint16_t* seq_out,
    uint8_t   mac_out[6],
    bool*     mac_valid_out,
    uint8_t*  mode_out,
    uint8_t*  ack_flags_out) {
  bool has_ack = false;
  portENTER_CRITICAL(&g_stateMux);
  if (g_sharedState.pending_ack) {
    has_ack = true;
    g_sharedState.pending_ack = false;
    *seq_out       = g_sharedState.pending_ack_seq;
    *mac_valid_out = g_sharedState.mac_valid;
    memcpy(mac_out, g_sharedState.last_sender_mac, 6);
    *mode_out = g_sharedState.mode;

    uint8_t fl = 0U;
    if (g_sharedState.failsafe_active)   fl |= ACK_FLAG_FAILSAFE;
    if (g_sharedState.low_battery)       fl |= ACK_FLAG_LOW_BAT;
    if (g_sharedState.charging_flag)     fl |= ACK_FLAG_CHARGING;
    if (g_sharedState.fallen_latched)    fl |= ACK_FLAG_FALLEN;
    if (g_sharedState.last_cmd_rejected) fl |= ACK_FLAG_CMD_REJECTED;
    *ack_flags_out = fl;
  }
  portEXIT_CRITICAL(&g_stateMux);
  return has_ack;
}

inline void shared_write_c1_telemetry(
    float    pitch_deg,
    float    pitch_rate_dps,
    bool     imu_ok,
    bool     fallen_latched,
    uint8_t  mode,
    int16_t  left_rpm,
    int16_t  right_rpm,
    uint32_t loop_us,
    bool     clear_fallen_reset) {
  portENTER_CRITICAL(&g_stateMux);
  g_sharedState.pitch_deg       = pitch_deg;
  g_sharedState.pitch_rate_dps  = pitch_rate_dps;
  g_sharedState.imu_ok          = imu_ok;
  g_sharedState.fallen_latched  = fallen_latched;
  g_sharedState.mode            = mode;
  g_sharedState.left_speed_rpm  = left_rpm;
  g_sharedState.right_speed_rpm = right_rpm;
  g_sharedState.core1_loop_us   = loop_us;
  if (fallen_latched) {
    g_sharedState.target_cmd = CMD_DUR;
  }
  if (clear_fallen_reset) {
    g_sharedState.reset_fallen_req = false;
  }
  portEXIT_CRITICAL(&g_stateMux);
}

inline void shared_request_ble_ping() {
  portENTER_CRITICAL(&g_stateMux);
  g_sharedState.ble_ping_req = true;
  g_sharedState.last_ble_cmd = BLE_CMD_PING;
  portEXIT_CRITICAL(&g_stateMux);
}

inline bool shared_consume_ble_ping_req() {
  portENTER_CRITICAL(&g_stateMux);
  const bool req = g_sharedState.ble_ping_req;
  g_sharedState.ble_ping_req = false;
  portEXIT_CRITICAL(&g_stateMux);
  return req;
}

inline void shared_set_ble_task(char task_char) {
  portENTER_CRITICAL(&g_stateMux);
  g_sharedState.active_task  = task_char;
  g_sharedState.last_ble_cmd = BLE_CMD_SELECT_TASK;
  portEXIT_CRITICAL(&g_stateMux);
}

inline void shared_set_ble_test_run(bool running) {
  portENTER_CRITICAL(&g_stateMux);
  g_sharedState.test_running = running;
  g_sharedState.last_ble_cmd = running ? BLE_CMD_TEST_START : BLE_CMD_TEST_STOP;
  if (!running) {
    g_sharedState.estop_soft = false;
  }
  portEXIT_CRITICAL(&g_stateMux);
}

inline void shared_set_estop_soft(bool active) {
  portENTER_CRITICAL(&g_stateMux);
  g_sharedState.estop_soft = active;
  if (active) {
    g_sharedState.target_cmd = CMD_DUR;
  }
  portEXIT_CRITICAL(&g_stateMux);
}

inline void shared_request_fallen_reset() {
  portENTER_CRITICAL(&g_stateMux);
  g_sharedState.reset_fallen_req = true;
  portEXIT_CRITICAL(&g_stateMux);
}

inline void shared_set_sim_pitch(bool enable, float deg) {
  portENTER_CRITICAL(&g_stateMux);
  g_sharedState.sim_pitch_override = enable;
  g_sharedState.sim_pitch_deg      = deg;
  portEXIT_CRITICAL(&g_stateMux);
}

inline void shared_set_ble_conn(bool connected, uint32_t now_ms) {
  portENTER_CRITICAL(&g_stateMux);
  const bool was_connected = g_sharedState.ble_connected;
  g_sharedState.ble_connected = connected;
  if (!connected && was_connected) {
    g_sharedState.ble_disconnect_count  += 1U;
    g_sharedState.ble_last_disconnect_ms = now_ms;
  } else if (connected && !was_connected && g_sharedState.ble_last_disconnect_ms > 0U) {
    const uint32_t gap = now_ms - g_sharedState.ble_last_disconnect_ms;
    if (gap > g_sharedState.ble_max_gap_ms) {
      g_sharedState.ble_max_gap_ms = gap;
    }
  }
  portEXIT_CRITICAL(&g_stateMux);
}
