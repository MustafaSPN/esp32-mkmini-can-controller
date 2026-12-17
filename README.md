# 🚗 ESP32 MK-mini CAN Rover Controller

**Low-level micro-ROS ↔ CAN bus bridge for the Yuhesen MK-mini Ackermann drive-by-wire chassis, running on an ESP32-S3.**

![micro-ROS](https://img.shields.io/badge/micro--ROS-Humble-blue) ![ESP32-S3](https://img.shields.io/badge/Board-ESP32--S3-green) ![CAN](https://img.shields.io/badge/CAN-500k%20%7C%202.0B-orange) ![PlatformIO](https://img.shields.io/badge/Build-PlatformIO-f5822a) ![License](https://img.shields.io/badge/License-MIT-yellow)

This firmware is the hardware interface of the **Pathfinder** autonomous rover on its new MK-mini chassis. It takes `cmd_vel` from ROS 2, turns it into Ackermann gear / speed / steering commands on the chassis CAN bus, and publishes wheel-encoder odometry, battery, fault and safety state back to ROS.

It replaces the earlier [RoboClaw differential-drive controller](https://github.com/MustafaSPN/esp32-roboclaw-rover-controller) and keeps its topic names (`cmd_vel_out`, `odom_esp`), so the existing stack keeps working.

### At a glance

* **Platform:** ESP32-S3 (N16R8) + SN65HVD230 CAN transceiver, micro-ROS over native USB to a `micro_ros_agent` host.
* **Vehicle:** Yuhesen MK-mini, CAN2.0B extended frames, 500 kbit/s, protocol per *MK-mini User Manual V3.0.0*.
* **Kinematics:** `Twist` → Ackermann steering angle (`atan(L·ω / v)`, ±27°) with automatic D/R gear selection.
* **Odometry:** rear-wheel encoder pulses (4096 pulses/rev, Ø320 mm) + measured steering angle, bicycle model, 20 Hz.
* **Safety:** 500 ms command watchdog, stop-before-shift, acceleration limit, bumper / e-stop / fault handling, CAN bus-off recovery, all in a dedicated 100 Hz task that keeps running even if micro-ROS stalls.
* **Feedback:** onboard RGB LED status, optional automatic turn signals / hazard lights on the vehicle.

---

## 🧭 Architecture

```mermaid
flowchart LR
    subgraph Host["ROS 2 host (Raspberry Pi)"]
        NAV["Nav2 / teleop"] -- cmd_vel_out --> AG["micro_ros_agent"]
        AG -- odom_esp, mkmini/* --> EKF["EKF / Nav2 / UI"]
    end
    AG <== "USB (native, /dev/ttyACM0)" ==> ROS
    subgraph ESP["ESP32-S3"]
        ROS["ros_bridge<br/>(loop, core 1)"] -- commands --> VEH["vehicle task<br/>100 Hz, prio 10"]
        VEH -- snapshot --> ROS
        VEH --> LED["status LED"]
    end
    VEH <== "TWAI GPIO4/5 → SN65HVD230" ==> VCU["MK-mini VCU<br/>CAN2"]
```

The CAN task owns everything safety-related: command arbitration, the watchdog, gear sequencing, ramping and odometry. The micro-ROS side only writes requests and reads snapshots, so a stuck USB link can never leave the vehicle driving.

## 📁 Project layout

| File | Purpose |
| :--- | :--- |
| [`src/config.h`](src/config.h) | All settings: pins, limits, timeouts, topic names, publish rates |
| [`src/mkmini_protocol.h`](src/mkmini_protocol.h) | CAN frame encoding / decoding, self-test against the manual's example frames |
| [`src/vehicle.cpp`](src/vehicle.cpp) | CAN task: control logic, safety, gear changes, lights, odometry |
| [`src/ros_bridge.cpp`](src/ros_bridge.cpp) | micro-ROS node, topics, agent reconnection, time sync |
| [`src/uros_transport.cpp`](src/uros_transport.cpp) | Serial transport (works around an Arduino core 2.0.5 `HWCDC::end()` crash) |
| [`src/status_led.cpp`](src/status_led.cpp) | Onboard RGB LED |
| [`tools/mk_drive.sh`](tools/mk_drive.sh) | Quick drive test from the ROS host |

---

## 🔌 Hardware

| ESP32-S3 | SN65HVD230 | MK-mini (CAN2 harness / 19M-15 connector) |
| :--- | :--- | :--- |
| GPIO 4 | CTX / TX | |
| GPIO 5 | CRX / RX | |
| 3V3 | 3V3 | |
| GND | GND | GND (pins 9 / 10 / 15) |
| | CANH | red **CAN2_H** (pin 13) |
| | CANL | black **CAN2_L** (pin 14) |

* Use **CAN2**. CAN1 is reserved for the ultrasonic radar.
* The vehicle CAN port is **non-isolated**: double-check the wiring before powering up.
* The ESP connects to the ROS host via the board's **native USB port** (Espressif `303a:1001`, labelled *USB*), **not** the CH343 *COM/UART* port.
* Status LED: onboard WS2812 on GPIO 48 (some v1.1 boards use GPIO 38; change it in `config.h`).

### Vehicle constants (manual V3.0.0)

| Parameter | Value |
| :--- | :--- |
| Wheelbase / track | 0.600 m / 0.518 m |
| Wheel diameter | 320 mm, 4096 pulses/rev |
| Max speed | 2.7 m/s |
| Steering limit | ±27° (left positive) |
| Min. turning radius | 1.6 m |

---

## 📡 ROS 2 interface

Node name: `mkmini_base`. Only standard message types are used, so no custom packages are needed on the host.

### Subscribed topics

| Topic | Type | Description |
| :--- | :--- | :--- |
| `cmd_vel_out` | `geometry_msgs/Twist` | `linear.x` m/s (negative = reverse), `angular.z` rad/s. Best-effort QoS, compatible with any publisher. |
| `mkmini/gear_cmd` | `std_msgs/UInt8` | `0` auto (default), `1` P, `2` R, `3` N, `4` D |
| `mkmini/estop` | `std_msgs/Bool` | `true` = software e-stop: stop, shift to P, latch. `false` releases. |
| `mkmini/turn_signal` | `std_msgs/UInt8` | `0` off, `1` left, `2` right, `3` hazard, `4` auto, `255` hand lights back to the VCU |
| `mkmini/clearance_light` | `std_msgs/Bool` | Clearance / position lamp |

### Published topics

| Topic | Type | Rate | Description |
| :--- | :--- | :--- | :--- |
| `odom_esp` | `nav_msgs/Odometry` | 20 Hz | `odom` → `base_link` (rear-axle centre). No TF broadcast (leave that to the EKF). |
| `mkmini/steering_angle` | `std_msgs/Float32` | 20 Hz | Measured steering angle, degrees, left positive |
| `mkmini/gear` | `std_msgs/UInt8` | 5 Hz | Actual gear (`0` disabled, `1` P, `2` R, `3` N, `4` D) |
| `mkmini/control_mode` | `std_msgs/UInt8` | 5 Hz | `0` CAN/auto, `1` remote, `2` stop, `255` vehicle not responding |
| `mkmini/estop_state` | `std_msgs/Bool` | 5 Hz | Hardware e-stop, bumper, stop mode, level ≥2 fault or software e-stop |
| `mkmini/battery` | `sensor_msgs/BatteryState` | 1 Hz | Voltage, current, Ah, SOC, temperature, charging and health |
| `mkmini/ultrasonic` | `std_msgs/Float32MultiArray` | 10 Hz | 8 ranges in metres (`0` = none). Only when the radar is fitted. |
| `mkmini/status` | `std_msgs/String` (JSON) | 2 Hz | Full diagnostics: faults, bumpers, CAN counters, command state |

<details>
<summary>Example <code>mkmini/status</code></summary>

```json
{"veh":1,"mode":0,"gear":4,"v":0.152,"steer":0.00,"lw":-0.155,"rw":-0.149,"odo_m":0.6,
 "cmd":{"gear":2,"v":0.150,"steer":0.00,"timeout":0,"gear_req":0,"lights":0,"turn":0,"clear":0},
 "stop":{"hw_estop":0,"sw_estop":0,"bumper_f":0,"bumper_r":0},
 "fault":{"level":0,"ctrl_can":0,"io_can":0,"bms_can":0,"eps":0,"motor_l":0,"motor_r":0,"rc_off":1,"rc_lost":0},
 "bat":{"v":49.37,"a":-0.50,"soc":79,"chg":0,"prot":0,"low":0,"tmax":17.0,"tmin":17.0},
 "lamp":{"brake":1,"turn":0,"clear":1,"io":0},
 "can":{"st":"running","tec":0,"rec":0,"rx":8365,"bad":0,"tx":1858,"txf":0},
 "odom_src":"pulse","selftest":1}
```
</details>

### Twist → Ackermann

```
steering = atan(wheelbase · ω / v)        clamped to ±27°
```

* `v > 0` → gear **D**, `v < 0` → gear **R**, `v = 0` keeps the current gear.
* Below 0.1 m/s a minimum speed is used in the formula, so the wheels can be steered while standing still (e.g. with `teleop_twist_keyboard`).
* When commands stop, the steering angle is held; only the speed drops to zero.

---

## 🛡️ Safety behaviour

| Situation | Reaction |
| :--- | :--- |
| No `cmd_vel_out` for 500 ms | Speed → 0 (steering held) |
| micro-ROS agent lost | Speed → 0, shift to **P** once stopped, lights back to the VCU |
| Direction change (D ↔ R) | Brake to < 0.05 m/s first, then shift, then hold 0 for 150 ms |
| Acceleration | Ramped at 1.5 m/s², deceleration is immediate |
| Bumper contact, stop mode, level-3 fault, remote mode, vehicle silent | Speed held at 0; ramps up from zero once cleared (no lurch) |
| CAN bus-off | Automatic recovery |
| Always | `ctrl_cmd` (10 ms) and `io_cmd` (50 ms) heartbeats never stop, as the manual requires. Without ROS the ESP sends *P, 0 m/s*. |

> ⚠️ The FS-i6S remote **always has priority**. Keep it on with **SWA down** (command mode) while testing; flipping SWA up takes control back instantly. Test with the wheels off the ground first.

## 💡 Lights

The VCU keeps control of the lights until ROS sends a light command (`io_cmd` is still sent with *enable = 0* as a heartbeat). The brake lamp is always VCU-controlled and blinks the fault level.

In **auto** mode (`mkmini/turn_signal = 4`): the turn signal follows the steering (> 8°) while moving, and the **hazard lights** come on for e-stop, bumper contact, stop mode or a level ≥2 fault, so the robot's state is visible from outside.

## 🚦 Status LED

| Colour | Meaning |
| :--- | :--- |
| 🔴 blinking | Waiting for the micro-ROS agent |
| 🔵 solid | Agent found, creating entities |
| 🟢 solid | Connected, vehicle ready, idle |
| 🩵 cyan | ROS is driving the vehicle |
| 🟡 blinking | No feedback from the vehicle (CAN wiring, vehicle off) |
| 🟡 solid | Vehicle in remote-control mode (SWA up) |
| 🟠 blinking | CAN bus not running (bus-off / init failure) |
| 🔴 solid | E-stop, bumper, stop mode or serious fault |

---

## 🛠️ Build & flash

Requires [PlatformIO](https://platformio.org/).

```bash
pio run                 # build
pio run -t upload       # flash (see note below)
```

* The platform is pinned to **`espressif32@5.2.0`** (Arduino core 2.0.5): the precompiled `micro_ros_arduino` (Humble) library requires it. Don't upgrade.
* `platformio.ini` overrides the RISC-V (ULP) toolchain with `8.4.0+2021r2-patch5`, because the version 5.2.0 asks for is no longer in the registry.
* The esptool bundled with 5.2.0 (v4.2.1) can drop the connection on the native USB port. If uploading fails, either use the *COM/UART* port, or flash with a newer esptool:

```bash
esptool --chip esp32s3 --port /dev/ttyACM0 write-flash -z 0x10000 .pio/build/esp32s3_n16r8/firmware.bin
```

This also works from the ROS host, so the board can be updated in place on the robot.

> The USB serial line belongs to micro-ROS. **Do not use `Serial.print`**: it corrupts the agent link. Use the LED and `mkmini/status` for diagnostics.

## 🚀 Run

1. Start the agent on the ROS host:
   ```bash
   ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200
   ```
2. Wait for the LED to turn **green**.
3. Check the link:
   ```bash
   ros2 topic list | grep -E "mkmini|odom_esp"
   ros2 topic echo /mkmini/status
   ros2 topic hz /odom_esp        # ~20 Hz
   ```
4. Drive (wheels lifted, remote in hand):
   ```bash
   ros2 topic pub -r 10 /cmd_vel_out geometry_msgs/msg/Twist "{linear: {x: 0.15}}"
   ```
   or use the helper: `tools/mk_drive.sh <speed m/s> <seconds> [omega rad/s]`.

### Other examples

```bash
ros2 topic pub --once /mkmini/turn_signal std_msgs/msg/UInt8 "{data: 4}"      # auto signals
ros2 topic pub --once /mkmini/clearance_light std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /mkmini/estop std_msgs/msg/Bool "{data: true}"          # software e-stop
ros2 topic pub --once /mkmini/estop std_msgs/msg/Bool "{data: false}"         # release
```

## ✅ Verified on the vehicle

| Test | Result |
| :--- | :--- |
| Forward 0.15 m/s | Shifted P → D, moved, stopped by the watchdog |
| Reverse −0.15 m/s | Shifted D → R, measured 0.152 m/s, both rear wheels negative, `odom_esp` x = −0.39 m |
| Steering ±15° (standing) | +15.05° / −15.03°, back to 0.00° |
| Odometry rate | 20.0 Hz |
| CAN | 0 checksum errors, 0 TX failures, fault level 0 |

Not yet verified: turning odometry while moving, light topics, the meaning of the hardware e-stop bit (the manual is ambiguous; it should read `hw_estop: 1` when pressed).

## 🩺 Troubleshooting

| Symptom | Check |
| :--- | :--- |
| LED stays red blinking | Agent not running, or ESP plugged into the CH343 port instead of native USB |
| LED yellow blinking | CANH/CANL swapped, wired to CAN1, no common GND, vehicle off |
| `control_mode` = 1 | Remote SWA lever is up (remote mode) |
| Nothing moves, `cmd.timeout` = 0 | `cmd_vel_out` isn't reaching the ESP: check the topic name and that the agent is up |
| Fault `io_can` / `ctrl_can` | Heartbeat lost: CAN wiring or bus-off |

## 🔗 Related

* [**Pathfinder**](https://github.com/MustafaSPN/pathfinder): the autonomous rover platform this controller is part of
* [esp32-roboclaw-rover-controller](https://github.com/MustafaSPN/esp32-roboclaw-rover-controller): the previous RoboClaw-based controller

## 📦 Dependencies

* [micro_ros_arduino](https://github.com/micro-ROS/micro_ros_arduino) `v2.0.8-humble`
* [Adafruit NeoPixel](https://github.com/adafruit/Adafruit_NeoPixel)
* ESP-IDF TWAI driver (bundled with the Arduino core)

## 📄 License

[MIT](LICENSE)
