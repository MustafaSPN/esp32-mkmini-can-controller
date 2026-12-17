// Karttaki RGB LED ile durum gösterimi
//   Sabit kırmızı       : acil stop / tampon / stop modu / 2+ seviye arıza
//   Kırmızı yanıp sönen : micro-ROS agent bekleniyor
//   Mavi                : agent bulundu, bağlanıyor
//   Turuncu yanıp sönen : CAN hattı çalışmıyor (bus-off, başlatılamadı)
//   Sarı yanıp sönen    : araçtan geri bildirim gelmiyor
//   Sabit sarı          : araç kumanda modunda (SWA yukarıda)
//   Camgöbeği           : ROS aracı sürüyor
//   Yeşil               : her şey hazır, beklemede
#pragma once

namespace led {
void begin();
void update();  // loop() içinden sık sık çağrılır
}
