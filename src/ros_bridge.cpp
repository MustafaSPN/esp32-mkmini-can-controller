// micro-ROS köprüsü: seri (USB) üzerinden micro_ros_agent'a bağlanır.
// Bağlantı koparsa kartı yeniden başlatmadan tekrar bağlanır.
#include "ros_bridge.h"
#include "config.h"
#include "vehicle.h"

#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/battery_state.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/string.h>
#include <std_msgs/msg/u_int8.h>

#define RCCHECK(fn)                          \
  {                                          \
    if ((fn) != RCL_RET_OK) return false;    \
  }

namespace {

rclc_support_t support;
rcl_node_t node;
rcl_timer_t timer;
rclc_executor_t executor;
rcl_allocator_t allocator;

rcl_publisher_t pubOdom, pubSteer, pubGear, pubMode, pubEstop, pubBatt, pubUs, pubStatus;
rcl_subscription_t subCmd, subGear, subEstop, subTurn, subClr;

geometry_msgs__msg__Twist inCmd;
std_msgs__msg__UInt8 inGear, inTurn;
std_msgs__msg__Bool inEstop, inClr;

nav_msgs__msg__Odometry odomMsg;
std_msgs__msg__Float32 steerMsg;
std_msgs__msg__UInt8 gearMsg, modeMsg;
std_msgs__msg__Bool estopMsg;
sensor_msgs__msg__BatteryState battMsg;
std_msgs__msg__Float32MultiArray usMsg;
std_msgs__msg__String statusMsg;

float usBuf[8];
char statusBuf[640];
char emptyStr[1] = "";
char odomFrame[] = ODOM_FRAME;
char baseFrame[] = BASE_FRAME;

rosbridge::Phase phase_ = rosbridge::Phase::WAITING;
uint32_t tick = 0;
uint32_t lastPingMs = 0, lastSyncMs = 0;
bool selfTestOk = false;

void setStr(rosidl_runtime_c__String& s, char* p) {
  s.data = p;
  s.size = strlen(p);
  s.capacity = s.size + 1;
}

void stamp(builtin_interfaces__msg__Time& t) {
  int64_t ns = rmw_uros_epoch_nanos();
  t.sec = (int32_t)(ns / 1000000000LL);
  t.nanosec = (uint32_t)(ns % 1000000000LL);
}

// ---------- abonelikler ----------
void onCmd(const void* m) {
  auto* t = (const geometry_msgs__msg__Twist*)m;
  vehicle::setCmdVel(t->linear.x, t->angular.z);
}
void onGear(const void* m) { vehicle::setGearRequest(((const std_msgs__msg__UInt8*)m)->data); }
void onEstop(const void* m) { vehicle::setEstop(((const std_msgs__msg__Bool*)m)->data); }
void onTurn(const void* m) { vehicle::setTurn(((const std_msgs__msg__UInt8*)m)->data); }
void onClr(const void* m) { vehicle::setClearance(((const std_msgs__msg__Bool*)m)->data); }

// ---------- yayınlar ----------
void publishOdom(const VehicleSnapshot& s) {
  stamp(odomMsg.header.stamp);
  odomMsg.pose.pose.position.x = s.odom.x;
  odomMsg.pose.pose.position.y = s.odom.y;
  odomMsg.pose.pose.orientation.z = sin(s.odom.yaw * 0.5);
  odomMsg.pose.pose.orientation.w = cos(s.odom.yaw * 0.5);
  odomMsg.twist.twist.linear.x = s.odom.v;
  odomMsg.twist.twist.angular.z = s.odom.wz;
  rcl_publish(&pubOdom, &odomMsg, NULL);
}

void publishBattery(const VehicleSnapshot& s) {
  const mk::Feedback& f = s.fb;
  stamp(battMsg.header.stamp);
  battMsg.voltage = f.battV;
  battMsg.current = f.battA;
  battMsg.charge = f.battAh;
  battMsg.temperature = f.tempMax;
  battMsg.percentage = f.soc * 0.01f;
  battMsg.power_supply_status = f.charging ? (uint8_t)sensor_msgs__msg__BatteryState__POWER_SUPPLY_STATUS_CHARGING
                                           : (uint8_t)sensor_msgs__msg__BatteryState__POWER_SUPPLY_STATUS_DISCHARGING;
  uint8_t h = sensor_msgs__msg__BatteryState__POWER_SUPPLY_HEALTH_GOOD;
  if (f.bmsProtect & 0x0F)  // bit0/2 aşırı gerilim, bit1/3 düşük gerilim
    h = (f.bmsProtect & 0x05) ? (uint8_t)sensor_msgs__msg__BatteryState__POWER_SUPPLY_HEALTH_OVERVOLTAGE
                              : (uint8_t)sensor_msgs__msg__BatteryState__POWER_SUPPLY_HEALTH_DEAD;
  else if (f.bmsProtect & 0xF0) h = sensor_msgs__msg__BatteryState__POWER_SUPPLY_HEALTH_OVERHEAT;
  else if (f.bmsProtect) h = sensor_msgs__msg__BatteryState__POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
  battMsg.power_supply_health = h;
  battMsg.present = s.alive;
  rcl_publish(&pubBatt, &battMsg, NULL);
}

void publishStatus(const VehicleSnapshot& s) {
  const mk::Feedback& f = s.fb;
  const VehicleOut& o = s.out;
  snprintf(statusBuf, sizeof(statusBuf),
           "{\"veh\":%d,\"mode\":%u,\"gear\":%u,\"v\":%.3f,\"steer\":%.2f,\"lw\":%.3f,\"rw\":%.3f,\"odo_m\":%.1f,"
           "\"cmd\":{\"gear\":%u,\"v\":%.3f,\"steer\":%.2f,\"timeout\":%d,\"gear_req\":%u,\"lights\":%d,\"turn\":%u,"
           "\"clear\":%d},"
           "\"stop\":{\"hw_estop\":%d,\"sw_estop\":%d,\"bumper_f\":%d,\"bumper_r\":%d},"
           "\"fault\":{\"level\":%u,\"ctrl_can\":%d,\"io_can\":%d,\"bms_can\":%d,\"eps\":%u,\"motor_l\":%u,"
           "\"motor_r\":%u,\"rc_off\":%d,\"rc_lost\":%d},"
           "\"bat\":{\"v\":%.2f,\"a\":%.2f,\"soc\":%u,\"chg\":%u,\"prot\":%u,\"low\":%d,\"tmax\":%.1f,\"tmin\":%.1f},"
           "\"lamp\":{\"brake\":%d,\"turn\":%u,\"clear\":%d,\"io\":%d},"
           "\"can\":{\"st\":\"%s\",\"tec\":%lu,\"rec\":%lu,\"rx\":%lu,\"bad\":%lu,\"tx\":%lu,\"txf\":%lu},"
           "\"odom_src\":\"%s\",\"selftest\":%d}",
           s.alive, f.mode, f.gear, f.speed, f.steer, f.lrSpeed, f.rrSpeed, f.odoM, o.gear, o.speed, o.steer,
           o.cmdTimeout, s.ros.gearReq, o.ioSent, o.turn, o.clearance, f.estop, s.ros.estop, f.bumperFront,
           f.bumperRear, f.faultLevel, f.ctrlCanErr, f.ioCanErr, f.bmsCanErr, f.epsFaults, f.leftMotorFault,
           f.rightMotorFault, f.rcClosed, f.rcRecvLost, f.battV, f.battA, f.soc, f.charging, f.bmsProtect,
           f.socLow || f.capLow, isnan(f.tempMax) ? 0.0f : f.tempMax, isnan(f.tempMin) ? 0.0f : f.tempMin,
           f.brakeLamp, f.turnLamp, f.clearanceLamp, f.ioEnable, s.can.started ? vehicle::busStateName(s.can.state) : "fail",
           (unsigned long)s.can.tec, (unsigned long)s.can.rec, (unsigned long)s.can.rx, (unsigned long)s.can.bad,
           (unsigned long)s.can.tx, (unsigned long)s.can.txFail, s.odom.fromPulses ? "pulse" : "speed", selfTestOk);
  statusMsg.data.size = strlen(statusBuf);
  rcl_publish(&pubStatus, &statusMsg, NULL);
}

// 50 ms'lik tek zamanlayıcı, yayın sıklıkları bölerek ayarlanır
void onTimer(rcl_timer_t* t, int64_t) {
  if (!t) return;
  tick++;
  VehicleSnapshot s;
  vehicle::snapshot(s);

  publishOdom(s);

  steerMsg.data = s.fb.steer;
  rcl_publish(&pubSteer, &steerMsg, NULL);

  if (tick % (cfg::PUB_STATE_MS / 50) == 0) {
    gearMsg.data = s.alive ? s.fb.gear : 0;
    rcl_publish(&pubGear, &gearMsg, NULL);
    modeMsg.data = s.alive ? s.fb.mode : mk::MODE_UNKNOWN;
    rcl_publish(&pubMode, &modeMsg, NULL);
    estopMsg.data = s.ros.estop || vehicle::isAlarm(s.fb, s.alive);
    rcl_publish(&pubEstop, &estopMsg, NULL);
  }
  if (s.usAlive && tick % (cfg::PUB_US_MS / 50) == 0) {
    for (int i = 0; i < 8; i++) usBuf[i] = s.fb.us[i] * 0.001f;
    rcl_publish(&pubUs, &usMsg, NULL);
  }
  if (tick % (cfg::PUB_STATUS_MS / 50) == 0) publishStatus(s);
  if (tick % (cfg::PUB_BATTERY_MS / 50) == 0) publishBattery(s);
}

void initMessages() {
  setStr(odomMsg.header.frame_id, odomFrame);
  setStr(odomMsg.child_frame_id, baseFrame);
  // Kovaryanslar (robot_localization için). Ackermann araçta yanal hız ~0.
  for (int i = 0; i < 36; i++) odomMsg.pose.covariance[i] = odomMsg.twist.covariance[i] = 0;
  odomMsg.pose.covariance[0] = 0.01;   // x
  odomMsg.pose.covariance[7] = 0.01;   // y
  odomMsg.pose.covariance[14] = 1e6;   // z (ölçülmüyor)
  odomMsg.pose.covariance[21] = 1e6;   // roll
  odomMsg.pose.covariance[28] = 1e6;   // pitch
  odomMsg.pose.covariance[35] = 0.05;  // yaw
  odomMsg.twist.covariance[0] = 0.0025;  // vx
  odomMsg.twist.covariance[7] = 0.001;   // vy
  odomMsg.twist.covariance[14] = 1e6;
  odomMsg.twist.covariance[21] = 1e6;
  odomMsg.twist.covariance[28] = 1e6;
  odomMsg.twist.covariance[35] = 0.01;   // wz

  setStr(battMsg.header.frame_id, baseFrame);
  setStr(battMsg.location, emptyStr);
  setStr(battMsg.serial_number, emptyStr);
  battMsg.capacity = NAN;
  battMsg.design_capacity = NAN;
  battMsg.power_supply_technology = sensor_msgs__msg__BatteryState__POWER_SUPPLY_TECHNOLOGY_LION;

  usMsg.data.data = usBuf;
  usMsg.data.size = 8;
  usMsg.data.capacity = 8;

  statusMsg.data.data = statusBuf;
  statusMsg.data.size = 0;
  statusMsg.data.capacity = sizeof(statusBuf);
}

bool createEntities() {
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, ROS_NODE_NAME, ROS_NAMESPACE, &support));

  RCCHECK(rclc_publisher_init_default(&pubOdom, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), TOPIC_ODOM));
  RCCHECK(rclc_publisher_init_default(&pubSteer, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "mkmini/steering_angle"));
  RCCHECK(rclc_publisher_init_default(&pubGear, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8), "mkmini/gear"));
  RCCHECK(rclc_publisher_init_default(&pubMode, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8), "mkmini/control_mode"));
  RCCHECK(rclc_publisher_init_default(&pubEstop, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "mkmini/estop_state"));
  RCCHECK(rclc_publisher_init_default(&pubBatt, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, BatteryState), "mkmini/battery"));
  RCCHECK(rclc_publisher_init_default(&pubUs, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "mkmini/ultrasonic"));
  RCCHECK(rclc_publisher_init_default(&pubStatus, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "mkmini/status"));

  // cmd_vel best-effort: hem reliable hem best-effort yayıncılarla eşleşir
  RCCHECK(rclc_subscription_init_best_effort(&subCmd, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), TOPIC_CMD_VEL));
  RCCHECK(rclc_subscription_init_default(&subGear, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8), "mkmini/gear_cmd"));
  RCCHECK(rclc_subscription_init_default(&subEstop, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "mkmini/estop"));
  RCCHECK(rclc_subscription_init_default(&subTurn, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8), "mkmini/turn_signal"));
  RCCHECK(rclc_subscription_init_default(&subClr, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "mkmini/clearance_light"));

  RCCHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(50), onTimer));

  executor = rclc_executor_get_zero_initialized_executor();
  RCCHECK(rclc_executor_init(&executor, &support.context, 6, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));
  RCCHECK(rclc_executor_add_subscription(&executor, &subCmd, &inCmd, &onCmd, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &subGear, &inGear, &onGear, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &subEstop, &inEstop, &onEstop, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &subTurn, &inTurn, &onTurn, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &subClr, &inClr, &onClr, ON_NEW_DATA));

  rmw_uros_sync_session(1000);  // zaman damgaları ROS saatine uysun
  lastSyncMs = lastPingMs = millis();
  return true;
}

void destroyEntities() {
  rmw_context_t* ctx = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);

  rcl_publisher_fini(&pubOdom, &node);
  rcl_publisher_fini(&pubSteer, &node);
  rcl_publisher_fini(&pubGear, &node);
  rcl_publisher_fini(&pubMode, &node);
  rcl_publisher_fini(&pubEstop, &node);
  rcl_publisher_fini(&pubBatt, &node);
  rcl_publisher_fini(&pubUs, &node);
  rcl_publisher_fini(&pubStatus, &node);
  rcl_subscription_fini(&subCmd, &node);
  rcl_subscription_fini(&subGear, &node);
  rcl_subscription_fini(&subEstop, &node);
  rcl_subscription_fini(&subTurn, &node);
  rcl_subscription_fini(&subClr, &node);
  rcl_timer_fini(&timer);
  rclc_executor_fini(&executor);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
}

}  // namespace

namespace rosbridge {

void begin() {
  selfTestOk = mk::selfTest();
  initMessages();
  set_microros_transports();
}

Phase phase() { return phase_; }

void spin() {
  uint32_t now = millis();
  switch (phase_) {
    case Phase::WAITING:
      if (now - lastPingMs > 500) {
        lastPingMs = now;
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) phase_ = Phase::CONNECTING;
      }
      break;

    case Phase::CONNECTING:
      if (createEntities()) {
        phase_ = Phase::CONNECTED;
        vehicle::setAgentConnected(true);
      } else {
        destroyEntities();
        phase_ = Phase::WAITING;
      }
      break;

    case Phase::CONNECTED:
      if (now - lastPingMs > 1000) {
        lastPingMs = now;
        if (rmw_uros_ping_agent(50, 3) != RMW_RET_OK) {
          vehicle::setAgentConnected(false);  // önce aracı durdur
          destroyEntities();
          phase_ = Phase::WAITING;
          break;
        }
      }
      if (now - lastSyncMs > 60000) {
        lastSyncMs = now;
        rmw_uros_sync_session(50);
      }
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
      break;
  }
}

}  // namespace rosbridge
