#pragma once

#include <stddef.h>
#include <stdint.h>

// ============================================================================
// BLM4991 (CDTP) — Grup 104 — Ortak Haberlesme Protokolu (WP4 + BLM BLE v1)
// NOT: Bu dosya robot_esp32/protokol.h ve eldiven_esp32/protokol.h icinde
//      birebir ozdes tutulmalidir.
// ============================================================================

#define PKT_HDR_GLOVE      0xC7U
#define PKT_HDR_ACK        0xA7U
#define BLE_PROTO_VERSION  1U

enum KomutTipi : uint8_t {
  CMD_DUR   = 0,
  CMD_ILERI = 1,
  CMD_GERI  = 2,
  CMD_SOLA  = 3,
  CMD_SAGA  = 4
};

// BLM BLE Protokolu v1 (Telemetry.kt RobotMode ile birebir eslesik)
enum RobotMod : uint8_t {
  MODE_IDLE     = 0,  // Motorlar kapali
  MODE_BALANCE  = 1,  // Yerinde dengede
  MODE_DRIVE    = 2,  // Eldiven komutuyla hareket
  MODE_DOCKING  = 3,  // Istasyona otonom yanaşma
  MODE_CHARGING = 4,  // Istasyonda, sarj basladi
  MODE_FALLEN   = 5   // Dustu / denge kayboldu
};

// Telefon -> Robot BLE Write ikili komut op kodlari (BleSpec.kt & TelemetryCodec.kt)
#define BLE_CMD_NONE            0x00U
#define BLE_CMD_SELECT_TASK     0x01U  // [0x01, 'A'|'B'|'C'|'E']
#define BLE_CMD_TEST_START      0x02U  // [0x02]
#define BLE_CMD_TEST_STOP       0x03U  // [0x03]
#define BLE_CMD_PING            0x10U  // [0x10]

// Eldiven -> Robot bayraklari
#define GLOVE_FLAG_LOW_BAT      (1U << 0)
#define GLOVE_FLAG_AUTO_IMU     (1U << 1)

// Robot -> Eldiven ACK bayraklari
#define ACK_FLAG_FAILSAFE       (1U << 0)
#define ACK_FLAG_LOW_BAT        (1U << 1)
#define ACK_FLAG_CHARGING       (1U << 2)
#define ACK_FLAG_FALLEN         (1U << 3)
#define ACK_FLAG_CMD_REJECTED   (1U << 4)

// Robot -> Android BLE Telemetri bayraklari (BLM BLE v1: bit0..bit2)
#define TELEM_FLAG_CHARGING         (1U << 0)  // Sarj oluyor
#define TELEM_FLAG_PAYLOAD_PRESENT  (1U << 1)  // Kutu sensoru takili
#define TELEM_FLAG_PAYLOAD_OK       (1U << 2)  // Kutu yerinde

// ============================================================================
// 1. Eldiven -> Robot ESP-NOW Paketi (9 bayt, 20 Hz, little-endian)
// ============================================================================
struct __attribute__((packed)) EldivenPaket {
  uint8_t  header;     // 0: 0xC7
  uint8_t  cmd;        // 1: KomutTipi (0..4)
  uint16_t seq;        // 2..3: Sira numarasi
  uint16_t glove_mv;   // 4..5: Eldiven pil voltaji (mV)
  uint8_t  glove_pct;  // 6: Eldiven pil yuzdesi (0..100)
  uint8_t  flags;      // 7: GLOVE_FLAG_*
  uint8_t  crc8;       // 8: byte 0..7 uzerinden CRC-8 (poly 0x07)
};
static_assert(sizeof(EldivenPaket) == 9, "EldivenPaket 9 bayt olmalidir");

// ============================================================================
// 2. Robot -> Eldiven ESP-NOW ACK Paketi (6 bayt, little-endian)
// ============================================================================
struct __attribute__((packed)) RobotAckPaket {
  uint8_t  header;        // 0: 0xA7
  uint16_t ack_seq;       // 1..2: Onaylanan eldiven paket seq
  uint8_t  robot_mode;    // 3: RobotMod (0..5)
  uint8_t  status_flags;  // 4: ACK_FLAG_*
  uint8_t  crc8;          // 5: byte 0..4 uzerinden CRC-8 (poly 0x07)
};
static_assert(sizeof(RobotAckPaket) == 6, "RobotAckPaket 6 bayt olmalidir");

// ============================================================================
// 3. Robot -> Android BLE 1 Hz Telemetri Paketi (16 bayt, little-endian, BLM v1)
//    0:u8 version(1) | 1:u8 flags | 2..3:u16 seq | 4..7:u32 t_ms
//    8..9:i16 tilt (0.01 deg) | 10..11:u16 bat_mv | 12:u8 bat_pct
//    13:u8 mode (0..5) | 14:u8 last_cmd | 15:u8 reserved(0)
// ============================================================================
struct __attribute__((packed)) TelemetriPaket {
  uint8_t  version;      // 0: BLE_PROTO_VERSION (1)
  uint8_t  flags;        // 1: TELEM_FLAG_*
  uint16_t seq;          // 2..3: 1 Hz telemetri sira no (0..65535)
  uint32_t t_ms;         // 4..7: Robot acildigindan beri ms
  int16_t  tilt_cdeg;    // 8..9: Egim acisi * 100 (ornek: -3.25 deg = -325)
  uint16_t battery_mv;   // 10..11: Pil gerilimi (mV)
  uint8_t  battery_pct;  // 12: Pil yuzdesi (0..100)
  uint8_t  mode;         // 13: RobotMod (0..5)
  uint8_t  last_cmd;     // 14: Son alinan BLE komut op kodu
  uint8_t  reserved;     // 15: 0
};
static_assert(sizeof(TelemetriPaket) == 16, "TelemetriPaket 16 bayt olmalidir");

// Standart CRC-8/SMBUS (polinom 0x07, baslangic 0x00, yansimasiz)
inline uint8_t proto_crc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0x00U;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b) {
      if ((crc & 0x80U) != 0U) {
        crc = static_cast<uint8_t>((crc << 1U) ^ 0x07U);
      } else {
        crc = static_cast<uint8_t>(crc << 1U);
      }
    }
  }
  return crc;
}

inline void proto_finalize_glove(EldivenPaket& p) {
  p.header = PKT_HDR_GLOVE;
  p.crc8   = proto_crc8(reinterpret_cast<const uint8_t*>(&p), sizeof(EldivenPaket) - 1U);
}

inline void proto_finalize_ack(RobotAckPaket& p) {
  p.header = PKT_HDR_ACK;
  p.crc8   = proto_crc8(reinterpret_cast<const uint8_t*>(&p), sizeof(RobotAckPaket) - 1U);
}

inline void proto_finalize_telem(TelemetriPaket& p) {
  p.version  = BLE_PROTO_VERSION;
  p.reserved = 0U;
}

inline bool proto_validate_glove(const EldivenPaket& p) {
  if (p.header != PKT_HDR_GLOVE) {
    return false;
  }
  if (p.cmd > CMD_SAGA) {
    return false;
  }
  const uint8_t expected = proto_crc8(reinterpret_cast<const uint8_t*>(&p), sizeof(EldivenPaket) - 1U);
  return p.crc8 == expected;
}

inline bool proto_validate_ack(const RobotAckPaket& p) {
  if (p.header != PKT_HDR_ACK) {
    return false;
  }
  if (p.robot_mode > MODE_FALLEN) {
    return false;
  }
  const uint8_t expected = proto_crc8(reinterpret_cast<const uint8_t*>(&p), sizeof(RobotAckPaket) - 1U);
  return p.crc8 == expected;
}

inline const char* proto_cmd_name(uint8_t cmd) {
  switch (cmd) {
    case CMD_DUR:   return "DUR";
    case CMD_ILERI: return "ILERI";
    case CMD_GERI:  return "GERI";
    case CMD_SOLA:  return "SOLA";
    case CMD_SAGA:  return "SAGA";
    default:        return "?";
  }
}

inline const char* proto_mode_name(uint8_t mode) {
  switch (mode) {
    case MODE_IDLE:     return "IDLE";
    case MODE_BALANCE:  return "BALANCE";
    case MODE_DRIVE:    return "DRIVE";
    case MODE_DOCKING:  return "DOCKING";
    case MODE_CHARGING: return "CHARGING";
    case MODE_FALLEN:   return "FALLEN";
    default:            return "?";
  }
}
