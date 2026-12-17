#pragma once
#include <Arduino.h>

namespace rosbridge {
enum class Phase : uint8_t { WAITING, CONNECTING, CONNECTED };
void begin();
void spin();     // loop() içinden çağrılır
Phase phase();
}  // namespace rosbridge
