// micro-ROS seri taşıma katmanı (kütüphanedeki zayıf tanımların yerine geçer).
//
// Neden: Arduino core 2.0.5'te HWCDC::end() kuyruğu iki kez serbest bırakıyor.
// Kütüphanenin varsayılan close() fonksiyonu Serial.end() çağırdığı için agent
// bulunamadığında her ping denemesinde kart çöküyordu. Burada port bir kez
// açılır ve hiç kapatılmaz.
#include <Arduino.h>
#include <uxr/client/transport.h>

extern "C" {

bool arduino_transport_open(struct uxrCustomTransport*) {
  static bool started = false;
  if (!started) {
    Serial.setRxBufferSize(2048);
    Serial.begin(115200);
    started = true;
  }
  return true;
}

bool arduino_transport_close(struct uxrCustomTransport*) { return true; }

size_t arduino_transport_write(struct uxrCustomTransport*, const uint8_t* buf, size_t len, uint8_t* err) {
  (void)err;
  return Serial.write(buf, len);
}

size_t arduino_transport_read(struct uxrCustomTransport*, uint8_t* buf, size_t len, int timeout, uint8_t* err) {
  (void)err;
  Serial.setTimeout(timeout);
  return Serial.readBytes((char*)buf, len);
}

}  // extern "C"
