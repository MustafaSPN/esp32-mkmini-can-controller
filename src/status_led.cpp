#include "status_led.h"
#include <Adafruit_NeoPixel.h>
#include "config.h"
#include "ros_bridge.h"
#include "vehicle.h"
#include "driver/twai.h"

namespace {
Adafruit_NeoPixel px(1, STATUS_LED_PIN, NEO_GRB + NEO_KHZ800);
uint32_t shown = 0xFFFFFFFF;
uint32_t lastMs = 0;

constexpr uint32_t OFF = 0x000000, RED = 0xFF0000, BLUE = 0x0000FF, GREEN = 0x00FF00, CYAN = 0x00FFFF,
                   YELLOW = 0xFFB000, ORANGE = 0xFF4000;

void show(uint32_t c) {
  if (c == shown) return;
  shown = c;
  px.setPixelColor(0, c);
  px.show();
}
}  // namespace

namespace led {

void begin() {
  px.begin();
  px.setBrightness(STATUS_LED_BRIGHTNESS);
  show(OFF);
}

void update() {
  uint32_t now = millis();
  if (now - lastMs < 50) return;
  lastMs = now;

  VehicleSnapshot s;
  vehicle::snapshot(s);
  bool blink = (now / 250) & 1;
  bool canOk = s.can.started && s.can.state == TWAI_STATE_RUNNING;
  auto phase = rosbridge::phase();

  uint32_t c;
  if (s.ros.estop || vehicle::isAlarm(s.fb, s.alive)) c = RED;
  else if (phase == rosbridge::Phase::WAITING) c = blink ? RED : OFF;
  else if (phase == rosbridge::Phase::CONNECTING) c = BLUE;
  else if (!canOk) c = blink ? ORANGE : OFF;
  else if (!s.alive) c = blink ? YELLOW : OFF;
  else if (s.fb.mode == mk::MODE_REMOTE) c = YELLOW;
  else if (s.out.driving) c = CYAN;
  else c = GREEN;
  show(c);
}

}  // namespace led
