// Tüm ayarlar burada. Değiştirdikten sonra yeniden derleyip yükleyin.
#pragma once
#include <Arduino.h>

// ---------------- Donanım ----------------
// SN65HVD230: modülün CTX/TX ucu -> CAN_TX_PIN, CRX/RX ucu -> CAN_RX_PIN
#define CAN_TX_PIN GPIO_NUM_4
#define CAN_RX_PIN GPIO_NUM_5

// Karttaki RGB LED (ESP32-S3-DevKitC-1: GPIO48, bazı v1.1 kartlarda GPIO38)
#define STATUS_LED_PIN 48
#define STATUS_LED_BRIGHTNESS 40  // 0-255

// ---------------- micro-ROS ----------------
// Bağlantı: kartın USB portu (native USB) -> bilgisayar /dev/ttyACM0
#define ROS_NODE_NAME "mkmini_base"
#define ROS_NAMESPACE ""

// Eski Pathfinder yığınıyla uyumlu olsun diye bu iki isim korunuyor
#define TOPIC_CMD_VEL "cmd_vel_out"
#define TOPIC_ODOM "odom_esp"

#define ODOM_FRAME "odom"
#define BASE_FRAME "base_link"

namespace cfg {

// Araç ölçüleri (kılavuz V3.0.0)
constexpr float WHEELBASE_M = 0.600f;  // ön-arka aks arası
constexpr float TRACK_M = 0.518f;      // sol-sağ teker arası

// Hız sınırları
constexpr float MAX_SPEED_MPS = 2.7f;   // aracın en yüksek hızı ~2,7 m/s
constexpr float MAX_ACCEL_MPS2 = 1.5f;  // hız artışı bununla sınırlı, yavaşlama anında

// cmd_vel -> direksiyon: açı = atan(aks * wz / v). v bu değerin altındayken
// bu değer kullanılır; böylece araç dururken de direksiyon döndürülebilir.
constexpr float STEER_MIN_SPEED = 0.10f;

// Güvenlik zamanlayıcıları (ms)
constexpr uint32_t ROS_CMD_TIMEOUT_MS = 500;   // cmd_vel kesilirse dur
constexpr uint32_t VEHICLE_FB_TIMEOUT_MS = 300; // araçtan geri bildirim gelmiyor sayılır

// Vites değişimi: araç bu hızın altına inmeden vites değiştirilmez,
// değiştikten sonra bu süre boyunca hız sıfır tutulur.
constexpr float STOPPED_SPEED_MPS = 0.05f;
constexpr uint32_t GEAR_SETTLE_MS = 150;

// Otomatik sinyal: direksiyon bu açıyı geçince sinyal yanar
constexpr float AUTO_SIGNAL_DEG = 8.0f;

// ROS yayın periyotları (ms)
constexpr uint32_t PUB_ODOM_MS = 50;      // 20 Hz
constexpr uint32_t PUB_FAST_MS = 50;      // direksiyon açısı
constexpr uint32_t PUB_STATE_MS = 200;    // vites, mod, acil stop
constexpr uint32_t PUB_US_MS = 100;       // ultrasonik
constexpr uint32_t PUB_STATUS_MS = 500;   // JSON durum
constexpr uint32_t PUB_BATTERY_MS = 1000;

}  // namespace cfg
