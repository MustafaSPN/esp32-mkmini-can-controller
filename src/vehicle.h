// Araç tarafı: CAN sürücüsü, güvenlik, vites geçişi ve odometri.
// Ayrı bir FreeRTOS görevinde 100 Hz döner; micro-ROS takılsa bile
// zaman aşımı çalışır ve araç durur.
#pragma once
#include <Arduino.h>
#include "mkmini_protocol.h"

// ROS'tan gelen istekler
struct RosCmd {
  float v = 0;              // m/s, işaretli (+ ileri, - geri)
  float steer = 0;          // derece, sol +
  uint32_t lastMs = 0;      // son cmd_vel zamanı, 0 = hiç gelmedi
  uint8_t gearReq = 0;      // 0 = otomatik, 1..4 = P/R/N/D sabit
  bool estop = false;       // yazılım acil stop (kilitli)
  bool lightsOwned = false; // ışıkları ESP mi yönetiyor (yoksa VCU)
  uint8_t turn = mk::TURN_OFF;
  bool clearance = false;
};

// CAN'e o an gönderilen
struct VehicleOut {
  uint8_t gear = mk::GEAR_P;
  float speed = 0;          // m/s, işaretsiz
  float steer = 0;          // derece
  bool ioSent = false;      // io_cmd gönderiliyor mu
  uint8_t turn = 0;
  bool clearance = false;
  bool cmdTimeout = false;  // cmd_vel kesildiği için duruldu
  bool stopReason = false;  // acil stop / tampon / ciddi arıza nedeniyle durdu
  bool driving = false;     // sıfırdan büyük hız komutu var
};

struct OdomState {
  double x = 0, y = 0, yaw = 0;
  float v = 0, wz = 0;
  bool fromPulses = false;  // darbe sayacından mı hesaplandı
};

struct CanStats {
  bool started = false;
  uint8_t state = 0;        // twai_state_t
  uint32_t tec = 0, rec = 0;
  uint32_t rx = 0, bad = 0, tx = 0, txFail = 0;
};

struct VehicleSnapshot {
  mk::Feedback fb;
  bool alive = false;       // ctrl_fb son 300 ms içinde geldi
  bool usAlive = false;     // ultrasonik çerçeveleri geliyor
  VehicleOut out;
  OdomState odom;
  CanStats can;
  RosCmd ros;
  bool agent = false;
};

namespace vehicle {
bool begin();
void setAgentConnected(bool on);
void setCmdVel(float v, float wz);
void setGearRequest(uint8_t g);
void setEstop(bool on);
void setTurn(uint8_t t);        // 255 = ışıkları VCU'ya bırak
void setClearance(bool on);
void snapshot(VehicleSnapshot& s);
// Ciddi durum: acil stop, tampon, stop modu, 2+ seviye arıza
bool isAlarm(const mk::Feedback& f, bool alive);
const char* busStateName(uint8_t st);
}  // namespace vehicle
