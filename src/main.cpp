// MK-mini Ackermann şasesi için micro-ROS + CAN alt seviye kontrolcüsü
// ESP32-S3 (N16R8) + SN65HVD230, ROS 2 Humble.
//
// USB seri hattı micro-ROS'a ayrılmıştır; buraya Serial.print YAZMAYIN,
// agent bağlantısını bozar. Durum için karttaki LED'e ve mkmini/status
// topic'ine bakın.

#include <Arduino.h>
#include "ros_bridge.h"
#include "status_led.h"
#include "vehicle.h"

void setup() {
  led::begin();
  vehicle::begin();   // CAN görevi hemen başlar, araç P vitesinde bekler
  rosbridge::begin();
}

void loop() {
  rosbridge::spin();
  led::update();
}
