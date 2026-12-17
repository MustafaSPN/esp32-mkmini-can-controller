#include "vehicle.h"
#include "config.h"
#include "driver/twai.h"

namespace {

// ---- Paylaşılan durum (mux ile korunur) ----
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
RosCmd ros;               // ROS geri çağrıları yazar, CAN görevi okur
bool agent = false;
VehicleSnapshot shared;   // CAN görevi her döngüde günceller, ROS/LED okur

// ---- Yalnızca CAN görevine ait durum ----
mk::Feedback fb;
uint32_t lastCtrlFbMs = 0, lastLrMs = 0, lastRrMs = 0, lastUsMs = 0;
CanStats can;
VehicleOut out;
OdomState odom;
uint8_t curGear = mk::GEAR_P;
float curSpeed = 0, curSteer = 0;
uint32_t gearChangeMs = 0;

bool canBegin() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  g.tx_queue_len = 10;
  g.rx_queue_len = 64;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
  return twai_start() == ESP_OK;
}

void canSend(uint32_t id, const uint8_t* d) {
  twai_message_t m = {};
  m.extd = 1;
  m.identifier = id;
  m.data_length_code = 8;
  memcpy(m.data, d, 8);
  if (twai_transmit(&m, 0) == ESP_OK) can.tx++;
  else can.txFail++;
}

void handleRx(const twai_message_t& m, uint32_t now) {
  can.rx++;
  if (!m.extd || m.rtr || !mk::isKnownId(m.identifier)) return;
  if (!mk::decode(m.identifier, m.data, m.data_length_code, fb)) {
    can.bad++;
    return;
  }
  switch (m.identifier) {
    case mk::ID_CTRL_FB: lastCtrlFbMs = now; break;
    case mk::ID_LR_WHEEL: lastLrMs = now; break;
    case mk::ID_RR_WHEEL: lastRrMs = now; break;
    case mk::ID_US1:
    case mk::ID_US2: lastUsMs = now; break;
  }
}

inline bool recent(uint32_t t, uint32_t now, uint32_t ms) { return t && (now - t) < ms; }

// Hangi vites, hangi hız, hangi açı gönderilecek
void controlStep(uint32_t now, float dt, bool alive) {
  portENTER_CRITICAL(&mux);
  RosCmd r = ros;
  bool ag = agent;
  portEXIT_CRITICAL(&mux);

  bool fresh = ag && recent(r.lastMs, now, cfg::ROS_CMD_TIMEOUT_MS);
  uint8_t wantGear = curGear;
  float want = 0;

  if (!ag) {
    wantGear = mk::GEAR_P;  // agent yok: dur ve park et
  } else {
    float v = fresh ? r.v : 0;
    if (fresh) curSteer = r.steer;  // komut kesilirse direksiyon olduğu yerde kalır
    if (r.gearReq == 0) {           // otomatik vites: hızın işaretine göre
      if (v > 0.001f) wantGear = mk::GEAR_D;
      else if (v < -0.001f) wantGear = mk::GEAR_R;
      want = fabsf(v);
    } else {                        // sabit vites: ters yöndeki hız yok sayılır
      wantGear = r.gearReq;
      if ((wantGear == mk::GEAR_D && v > 0) || (wantGear == mk::GEAR_R && v < 0)) want = fabsf(v);
    }
    if (r.estop) {
      wantGear = mk::GEAR_P;
      want = 0;
    }
  }

  // Araç tarafı durma koşulları. Bunlar bitince hız rampayla sıfırdan başlar.
  bool hold = r.estop || fb.bumperFront || fb.bumperRear || fb.faultLevel >= 3 || !alive ||
              fb.mode != mk::MODE_AUTO;
  if (hold) want = 0;
  if (wantGear == mk::GEAR_P || wantGear == mk::GEAR_N) want = 0;
  if (want > cfg::MAX_SPEED_MPS) want = cfg::MAX_SPEED_MPS;

  // Vites değişimi: önce dur, sonra değiştir, sonra kısa süre bekle
  float measured = alive ? fb.speed : 0;
  if (wantGear != curGear) {
    bool moving = measured > cfg::STOPPED_SPEED_MPS && (curGear == mk::GEAR_D || curGear == mk::GEAR_R);
    if (!moving) {
      curGear = wantGear;
      gearChangeMs = now;
    }
    want = 0;
  }
  if (now - gearChangeMs < cfg::GEAR_SETTLE_MS) want = 0;

  // Hızlanma sınırı (yavaşlama anında)
  float up = cfg::MAX_ACCEL_MPS2 * dt;
  if (want > curSpeed + up) want = curSpeed + up;
  curSpeed = want;

  if (curSteer > mk::STEER_LIMIT_DEG) curSteer = mk::STEER_LIMIT_DEG;
  if (curSteer < -mk::STEER_LIMIT_DEG) curSteer = -mk::STEER_LIMIT_DEG;

  out.gear = curGear;
  out.speed = curSpeed;
  out.steer = curSteer;
  out.cmdTimeout = ag && r.lastMs && !fresh;
  out.stopReason = hold && ag && alive && (r.estop || fb.bumperFront || fb.bumperRear || fb.faultLevel >= 3 ||
                                           fb.mode == mk::MODE_STOP);
  out.driving = curSpeed > 0.001f;

  // Işıklar: ROS bir ışık komutu gönderene kadar VCU yönetir
  out.ioSent = ag && r.lightsOwned;
  uint8_t t = r.turn;
  if (t == mk::TURN_AUTO) {
    if (r.estop || vehicle::isAlarm(fb, alive)) t = mk::TURN_HAZARD;
    else if (curSpeed > cfg::STOPPED_SPEED_MPS || measured > cfg::STOPPED_SPEED_MPS)
      t = curSteer > cfg::AUTO_SIGNAL_DEG ? mk::TURN_LEFT : curSteer < -cfg::AUTO_SIGNAL_DEG ? mk::TURN_RIGHT : mk::TURN_OFF;
    else t = mk::TURN_OFF;
  }
  out.turn = t;
  out.clearance = r.clearance;
}

// Odometri: arka teker darbeleriyle yol, direksiyon açısıyla dönüş (bisiklet modeli)
void odomStep(uint32_t now, float dt, bool alive) {
  static bool pulseInit = false;
  static int32_t lastL = 0, lastR = 0;

  bool wheels = recent(lastLrMs, now, 100) && recent(lastRrMs, now, 100);
  float ds = 0, v = 0;
  if (wheels) {
    if (pulseInit) {
      int32_t dl = fb.lrPulse - lastL, dr = fb.rrPulse - lastR;
      if (abs(dl) < 4000 && abs(dr) < 4000) ds = (dl + dr) * 0.5f * mk::M_PER_PULSE;  // sıçrama filtresi
    }
    lastL = fb.lrPulse;
    lastR = fb.rrPulse;
    pulseInit = true;
    v = (fb.lrSpeed + fb.rrSpeed) * 0.5f;
  } else {
    pulseInit = false;
    v = alive ? fb.speed * (fb.gear == mk::GEAR_R ? -1.0f : 1.0f) : 0;
    ds = v * dt;
  }

  float k = (alive ? tanf(fb.steer * DEG_TO_RAD) : 0) / cfg::WHEELBASE_M;
  double dyaw = ds * k;
  double mid = odom.yaw + dyaw * 0.5;
  odom.x += ds * cos(mid);
  odom.y += ds * sin(mid);
  odom.yaw += dyaw;
  if (odom.yaw > PI) odom.yaw -= 2 * PI;
  else if (odom.yaw < -PI) odom.yaw += 2 * PI;
  odom.v = v;
  odom.wz = v * k;
  odom.fromPulses = wheels;
}

void canTask(void*) {
  TickType_t last = xTaskGetTickCount();
  uint32_t prevMs = millis();
  uint8_t alive = 0, ioAlive = 0, ioTick = 0;
  uint8_t d[8];

  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
    uint32_t now = millis();
    float dt = (now - prevMs) * 0.001f;
    prevMs = now;

    bool running = false;
    if (can.started) {
      twai_message_t m;
      while (twai_receive(&m, 0) == ESP_OK) handleRx(m, now);

      twai_status_info_t s;
      if (twai_get_status_info(&s) == ESP_OK) {
        can.state = s.state;
        can.tec = s.tx_error_counter;
        can.rec = s.rx_error_counter;
        if (s.state == TWAI_STATE_BUS_OFF) twai_initiate_recovery();  // hat kapandı: toparla
        else if (s.state == TWAI_STATE_STOPPED) twai_start();
        running = s.state == TWAI_STATE_RUNNING;
      }
    }

    bool vehAlive = recent(lastCtrlFbMs, now, cfg::VEHICLE_FB_TIMEOUT_MS);
    controlStep(now, dt, vehAlive);
    odomStep(now, dt, vehAlive);

    if (running) {
      // Kılavuz: ctrl_cmd 10 ms'de bir kesintisiz, sayaç 0-15 dönerek
      mk::encodeCtrl(d, out.gear, out.speed, out.steer, alive);
      alive = (alive + 1) & 0x0F;
      canSend(mk::ID_CTRL_CMD, d);

      if (++ioTick >= 5) {  // io_cmd 50 ms
        // Hep gönderilir: kesilirse VCU "IO CAN iletişim hatası" (1. seviye) verir.
        // enable=0 iken ışıkları VCU yönetir.
        ioTick = 0;
        mk::encodeIo(d, out.ioSent, out.ioSent ? out.turn : 0, out.ioSent && out.clearance, ioAlive);
        ioAlive = (ioAlive + 1) & 0x0F;
        canSend(mk::ID_IO_CMD, d);
      }
    }

    portENTER_CRITICAL(&mux);
    shared.fb = fb;
    shared.alive = vehAlive;
    shared.usAlive = recent(lastUsMs, now, 1000);
    shared.out = out;
    shared.odom = odom;
    shared.can = can;
    portEXIT_CRITICAL(&mux);
  }
}

}  // namespace

namespace vehicle {

bool begin() {
  can.started = canBegin();
  xTaskCreatePinnedToCore(canTask, "can", 4096, nullptr, 10, nullptr, 1);
  return can.started;
}

void setAgentConnected(bool on) {
  portENTER_CRITICAL(&mux);
  agent = on;
  if (!on) {
    // Bağlantı koptu: komutları sıfırla, ışıkları VCU'ya geri ver
    ros.v = 0;
    ros.lastMs = 0;
    ros.lightsOwned = false;
  }
  portEXIT_CRITICAL(&mux);
}

void setCmdVel(float v, float wz) {
  if (!isfinite(v) || !isfinite(wz)) v = wz = 0;
  v = constrain(v, -cfg::MAX_SPEED_MPS, cfg::MAX_SPEED_MPS);
  // Ackermann: tan(açı) = aks * wz / v. Çok küçük hızda alt sınır kullanılır.
  float vv = fabsf(v) < cfg::STEER_MIN_SPEED ? (v < 0 ? -cfg::STEER_MIN_SPEED : cfg::STEER_MIN_SPEED) : v;
  float steer = atanf(cfg::WHEELBASE_M * wz / vv) * RAD_TO_DEG;
  steer = constrain(steer, -mk::STEER_LIMIT_DEG, mk::STEER_LIMIT_DEG);
  portENTER_CRITICAL(&mux);
  ros.v = v;
  ros.steer = steer;
  ros.lastMs = millis();
  if (ros.lastMs == 0) ros.lastMs = 1;
  portEXIT_CRITICAL(&mux);
}

void setGearRequest(uint8_t g) {
  if (g > mk::GEAR_D) return;
  portENTER_CRITICAL(&mux);
  ros.gearReq = g;
  portEXIT_CRITICAL(&mux);
}

void setEstop(bool on) {
  portENTER_CRITICAL(&mux);
  ros.estop = on;
  portEXIT_CRITICAL(&mux);
}

void setTurn(uint8_t t) {
  if (t > mk::TURN_AUTO && t != 255) return;
  portENTER_CRITICAL(&mux);
  if (t == 255) {
    ros.lightsOwned = false;
  } else {
    ros.turn = t;
    ros.lightsOwned = true;
  }
  portEXIT_CRITICAL(&mux);
}

void setClearance(bool on) {
  portENTER_CRITICAL(&mux);
  ros.clearance = on;
  ros.lightsOwned = true;
  portEXIT_CRITICAL(&mux);
}

void snapshot(VehicleSnapshot& s) {
  portENTER_CRITICAL(&mux);
  s = shared;
  s.ros = ros;
  s.agent = agent;
  portEXIT_CRITICAL(&mux);
}

bool isAlarm(const mk::Feedback& f, bool alive) {
  return f.estop || f.bumperFront || f.bumperRear || f.faultLevel >= 2 || (alive && f.mode == mk::MODE_STOP);
}

const char* busStateName(uint8_t st) {
  switch (st) {
    case TWAI_STATE_RUNNING: return "running";
    case TWAI_STATE_BUS_OFF: return "bus_off";
    case TWAI_STATE_RECOVERING: return "recovering";
    default: return "stopped";
  }
}

}  // namespace vehicle
