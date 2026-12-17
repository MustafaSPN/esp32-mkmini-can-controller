// MK-mini (Yuhesen) CAN protokolü — Kullanım kılavuzu V3.0.0, bölüm 5.3
// 500 kbit/s, CAN 2.0B genişletilmiş çerçeve, Intel (little-endian) bit sırası.
#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>

namespace mk {

// ESP32 -> araç
constexpr uint32_t ID_CTRL_CMD = 0x18C4D2D0;  // 10 ms: vites, hız, direksiyon
constexpr uint32_t ID_IO_CMD   = 0x18C4D7D0;  // 50 ms: ışıklar

// Araç -> ESP32
constexpr uint32_t ID_CTRL_FB  = 0x18C4D2EF;  // 10 ms
constexpr uint32_t ID_LR_WHEEL = 0x18C4D7EF;  // 10 ms
constexpr uint32_t ID_RR_WHEEL = 0x18C4D8EF;  // 10 ms
constexpr uint32_t ID_IO_FB    = 0x18C4DAEF;  // 50 ms
constexpr uint32_t ID_ODO_FB   = 0x18C4DEEF;  // 10 ms
constexpr uint32_t ID_BMS      = 0x18C4E1EF;  // 100 ms
constexpr uint32_t ID_BMS_FLAG = 0x18C4E2EF;  // 100 ms
constexpr uint32_t ID_DIAG     = 0x18C4EAEF;  // 10 ms
constexpr uint32_t ID_US1      = 0x18C4E8EF;  // 100 ms, ultrasonik 1-4 (takılıysa)
constexpr uint32_t ID_US2      = 0x18C4E9EF;  // 100 ms, ultrasonik 5-8 (takılıysa)

enum Gear : uint8_t { GEAR_DISABLE = 0, GEAR_P = 1, GEAR_R = 2, GEAR_N = 3, GEAR_D = 4 };
enum Turn : uint8_t { TURN_OFF = 0, TURN_LEFT = 1, TURN_RIGHT = 2, TURN_HAZARD = 3, TURN_AUTO = 4 };
enum Mode : uint8_t { MODE_AUTO = 0, MODE_REMOTE = 1, MODE_STOP = 2, MODE_UNKNOWN = 0xFF };

constexpr float STEER_LIMIT_DEG = 27.0f;  // araç içi yazılım sınırı
constexpr float WHEEL_DIA_M = 0.320f;     // teker çapı
constexpr float PULSES_PER_REV = 4096.0f; // 1024 hat enkoder x4
constexpr float M_PER_PULSE = 3.14159265f * WHEEL_DIA_M / PULSES_PER_REV;

inline uint8_t checksum(const uint8_t* d) {
  uint8_t c = 0;
  for (int i = 0; i < 7; i++) c ^= d[i];
  return c;
}

// ctrl_cmd: vites bit 0-3, hız bit 4-19 (0.001 m/s), açı bit 20-35 (0.01°, sol +),
// sayaç bit 52-55, sağlama bayt 7.
inline void encodeCtrl(uint8_t* d, uint8_t gear, float speedMps, float steerDeg, uint8_t alive) {
  if (speedMps < 0) speedMps = 0;
  if (speedMps > 65.535f) speedMps = 65.535f;
  uint16_t v = (uint16_t)lroundf(speedMps * 1000.0f);
  uint16_t a = (uint16_t)(int16_t)lroundf(steerDeg * 100.0f);
  memset(d, 0, 8);
  d[0] = (gear & 0x0F) | ((v & 0x0F) << 4);
  d[1] = (v >> 4) & 0xFF;
  d[2] = ((v >> 12) & 0x0F) | ((a & 0x0F) << 4);
  d[3] = (a >> 4) & 0xFF;
  d[4] = (a >> 12) & 0x0F;
  d[6] = (alive & 0x0F) << 4;
  d[7] = checksum(d);
}

// io_cmd: etkin bit 0, sinyal bit 10-11 (0 kapalı, 1 sol, 2 sağ, 3 dörtlü),
// park lambası bit 13, şarjda zorla açma bit 40, sayaç bit 52-55.
inline void encodeIo(uint8_t* d, bool enable, uint8_t turn, bool clearance, uint8_t alive) {
  memset(d, 0, 8);
  d[0] = enable ? 1 : 0;
  d[1] = ((turn & 0x03) << 2) | ((clearance ? 1 : 0) << 5);
  d[6] = (alive & 0x0F) << 4;
  d[7] = checksum(d);
}

inline uint16_t u16(const uint8_t* d, int i) { return (uint16_t)d[i] | ((uint16_t)d[i + 1] << 8); }
inline int32_t i32(const uint8_t* d, int i) {
  return (int32_t)((uint32_t)d[i] | ((uint32_t)d[i + 1] << 8) | ((uint32_t)d[i + 2] << 16) |
                   ((uint32_t)d[i + 3] << 24));
}

struct Feedback {
  // ctrl_fb
  uint8_t gear = 0;
  float speed = 0;       // m/s, hep pozitif
  float steer = 0;       // derece
  uint8_t mode = 0xFF;   // 0 otomatik (CAN), 1 kumanda, 2 durdurma
  // tekerlekler
  float lrSpeed = 0, rrSpeed = 0;
  int32_t lrPulse = 0, rrPulse = 0;
  // io_fb
  bool ioEnable = false, brakeLamp = false, clearanceLamp = false;
  uint8_t turnLamp = 0;
  bool bumperFront = false, bumperRear = false;  // tampon şeridi teması
  // odometre
  float odoM = 0;
  // bms
  float battV = 0, battA = 0, battAh = 0;
  uint8_t soc = 0;
  uint16_t bmsProtect = 0;   // bms_flag bit 8-20 koruma bayrakları
  uint8_t charging = 0;      // 0 deşarj, 1 şarj, 2 ön, 3 arka şarj noktası
  bool socLow = false, capLow = false;
  float tempMax = NAN, tempMin = NAN;  // °C
  // arıza
  uint8_t faultLevel = 0;
  bool ctrlCanErr = false, ioCanErr = false, bmsCanErr = false;
  bool estop = false, rcClosed = false, rcRecvLost = false;
  uint8_t epsFaults = 0;  // bayt 1, bit 0-5
  uint8_t leftMotorFault = 0, rightMotorFault = 0;
  // ultrasonik mesafeler (mm), 0 = veri yok
  uint16_t us[8] = {0};
};

inline bool isKnownId(uint32_t id) {
  return id == ID_CTRL_FB || id == ID_LR_WHEEL || id == ID_RR_WHEEL || id == ID_IO_FB || id == ID_ODO_FB ||
         id == ID_BMS || id == ID_BMS_FLAG || id == ID_DIAG || id == ID_US1 || id == ID_US2;
}

// Bilinen bir çerçeveyi çözer. Sağlama tutmazsa false döner (odometre çerçevesinde sağlama yok).
inline bool decode(uint32_t id, const uint8_t* d, uint8_t len, Feedback& f) {
  if (len < 8) return false;
  bool hasChk = (id != ID_ODO_FB);
  if (hasChk && checksum(d) != d[7]) return false;

  switch (id) {
    case ID_CTRL_FB: {
      f.gear = d[0] & 0x0F;
      uint16_t v = (d[0] >> 4) | ((uint16_t)d[1] << 4) | ((uint16_t)(d[2] & 0x0F) << 12);
      int16_t a = (int16_t)((d[2] >> 4) | ((uint16_t)d[3] << 4) | ((uint16_t)(d[4] & 0x0F) << 12));
      f.speed = v * 0.001f;
      f.steer = a * 0.01f;
      f.mode = (d[5] >> 4) & 0x03;
      break;
    }
    case ID_LR_WHEEL:
      f.lrSpeed = (int16_t)u16(d, 0) * 0.001f;
      f.lrPulse = i32(d, 2);
      break;
    case ID_RR_WHEEL:
      f.rrSpeed = (int16_t)u16(d, 0) * 0.001f;
      f.rrPulse = i32(d, 2);
      break;
    case ID_IO_FB:
      f.ioEnable = d[0] & 0x01;
      f.turnLamp = (d[1] >> 2) & 0x03;
      f.brakeLamp = (d[1] >> 4) & 0x01;
      f.clearanceLamp = (d[1] >> 5) & 0x01;
      f.bumperFront = (d[3] >> 1) & 0x01;  // bit 25
      f.bumperRear = (d[3] >> 4) & 0x01;   // bit 28
      break;
    case ID_ODO_FB:
      f.odoM = i32(d, 0) * 0.001f;
      break;
    case ID_BMS:
      f.battV = u16(d, 0) * 0.01f;
      f.battA = (int16_t)u16(d, 2) * 0.01f;
      f.battAh = u16(d, 4) * 0.01f;
      break;
    case ID_BMS_FLAG: {
      f.soc = d[0];
      f.bmsProtect = d[1] | ((uint16_t)(d[2] & 0x1F) << 8);
      f.charging = (d[2] >> 5) & 0x03;
      f.socLow = (d[2] >> 7) & 0x01;
      f.capLow = d[3] & 0x01;
      int16_t tmax = (int16_t)(((d[3] >> 4) | ((uint16_t)d[4] << 4)) << 4) >> 4;  // 12 bit işaretli
      int16_t tmin = (int16_t)((d[5] | ((uint16_t)(d[6] & 0x0F) << 8)) << 4) >> 4;
      f.tempMax = tmax * 0.1f;
      f.tempMin = tmin * 0.1f;
      break;
    }
    case ID_DIAG:
      f.faultLevel = d[0] & 0x0F;
      f.ctrlCanErr = (d[0] >> 4) & 1;
      f.ioCanErr = (d[0] >> 5) & 1;
      f.epsFaults = d[1] & 0x3F;
      f.leftMotorFault = d[4] & 0x3F;
      f.rightMotorFault = ((d[4] >> 6) | (d[5] << 2)) & 0x3F;
      f.bmsCanErr = (d[5] >> 4) & 1;
      f.estop = (d[5] >> 5) & 1;
      f.rcClosed = (d[5] >> 6) & 1;
      f.rcRecvLost = (d[5] >> 7) & 1;
      break;
    case ID_US1:
    case ID_US2: {
      // 4 x 12 bit: bit 0, 12, 24, 36
      uint16_t* u = f.us + (id == ID_US1 ? 0 : 4);
      u[0] = d[0] | ((uint16_t)(d[1] & 0x0F) << 8);
      u[1] = (d[1] >> 4) | ((uint16_t)d[2] << 4);
      u[2] = d[3] | ((uint16_t)(d[4] & 0x0F) << 8);
      u[3] = (d[4] >> 4) | ((uint16_t)d[5] << 4);
      break;
    }
    default:
      return false;
  }
  return true;
}

// Kılavuzdaki örnek çerçevelerle kodlamayı doğrular (açılışta bir kez çalışır).
inline bool selfTest() {
  uint8_t d[8];
  const uint8_t ex1[8] = {0x84, 0x3E, 0x00, 0x00, 0x00, 0x00, 0x10, 0xAA};  // D, 1 m/s
  const uint8_t ex2[8] = {0x00, 0x00, 0xC0, 0x63, 0x0F, 0x00, 0x20, 0x8C};  // -25°
  const uint8_t ex3[8] = {0x01, 0x20, 0x00, 0x00, 0x00, 0x00, 0x10, 0x31};  // park lambası
  encodeCtrl(d, GEAR_D, 1.0f, 0, 1);
  if (memcmp(d, ex1, 8)) return false;
  encodeCtrl(d, GEAR_DISABLE, 0, -25.0f, 2);
  if (memcmp(d, ex2, 8)) return false;
  encodeIo(d, true, 0, true, 1);
  if (memcmp(d, ex3, 8)) return false;
  return true;
}

}  // namespace mk
