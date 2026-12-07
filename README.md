# ROS 2 Cone Robot Control Workspace

This repository contains the ROS 2 control workspace and hardware interface for a **Modular Differential Drive (Tank / Skid Steering) Robot** powered by a **Raspberry Pi 5** and controlled remotely over Wi-Fi DDS.

The system uses a **Remote-Brain + Onboard State-Driven Motion Primitive Architecture**: high-level mission planning, fleet monitoring, and visualization run on the remote station, while the Raspberry Pi 5 executes **closed-loop, state-driven motion primitives (`STRAIGHT`, `ROTATE`, `ARC`)** using its 50 Hz BNO08x IMU and pluggable distance sensor (`RTK GPS` or `LiDAR Odometry`).

---

## 1. Documentation Index

| Guide | Description |
| :--- | :--- |
| 🏗️ **[Remote-Brain Architecture](documentation/ARCHITECTURE.md)** | Deep dive into the Remote-Brain paradigm, state-driven control loops, topic registry, and single-parameter GPS/LiDAR switching. |
| 🚀 **[Motion Primitive Architecture](documentation/MOTION_PRIMITIVE_ARCHITECTURE.md)** | High-level Action interface (`/execute_motion`), state-based velocity profiling, and dual-rate IMU + GPS/LiDAR feedback. |
| 🧭 **[Navigation, Waypoint Homing & Field Testing](documentation/NAVIGATION_AND_WAYPOINT_TESTING.md)** | Complete guide to `test_action_motion.py` and `test_waypoint_navigation.py`, RTK Base `(0, 0)` auto-origin, 25-sample startup compass, and dual-sensor (`GPS + LiDAR`) handover. |
| 🍓 **[Raspberry Pi 5 Setup & Wiring Guide](documentation/RPI5_SETUP.md)** | Hardware setup for Pi 5, swap memory, udev GPIO rules, I2C speed, and Cytron MDD10 / BNO08x wiring pinouts. |
| ⚡ **[Raspberry Pi Zero Setup Guide](documentation/RPI_ZERO_SETUP.md)** | Headless Pi Zero OS configuration, PL011 hardware UART (`dtoverlay=disable-bt`), and Wi-Fi optimization. |
| 📡 **[GPS/RTK Setup Guide](documentation/GPS_RTK_SETUP.md)** | Waveshare LC29H(DA) Dual-band GPS/RTK setup, Pi 5 `/dev/ttyAMA0` serial config, NTRIP rover client, and ROS 2 `/fix` topic. |
| 🏰 **[RTK Base Station Setup Guide](documentation/BASE_STATION_SETUP.md)** | Dedicated Raspberry Pi Zero RTK Base Station setup, LC29H(BS) UART configuration, and local NTRIP caster server. |
| 🦊 **[Foxglove Telemetry Guide](documentation/FOXGLOVE_SETUP.md)** | Cross-platform WebSocket telemetry setup (`ws://<PI5_IP>:8765`) and live sensor visualization. |
| 🖥️ **[Fleet Web Dashboard Guide](tools/fleet_dashboard/README.md)** | 13-robot live telemetry dashboard, 2D Cartesian Waypoint Planner, satellite map, LiDAR overlay, and GNSS/Wi-Fi diagnostics (0 MB extra RAM on Pi 5). |
| 📦 **[Archive / Legacy Guides](documentation/archive/)** | Historical guides including WSL 2 setup (`documentation/archive/WSL2_SETUP.md`) and Wi-Fi hotspot setup (`documentation/archive/rpi_wifi_hotspot_guide.md`). |

---

## 2. Remote-Brain & Unified Motion Architecture

```text
+------------------------------------------+         +--------------------------------------------------+
|          Remote Computer / Brain         |         |        Raspberry Pi 5 (Smart Motion Gateway)     |
|                                          |         |                                                  |
|  - Mission / Waypoint Planner            |         |  - Unified Motion Primitive Controller (50 Hz)   |
|  - 13-Robot Fleet Dashboard & Foxglove   |========>|  - Cytron MDD10 Motor Driver (Deadband + Trim)   |
|  - Dispatches High-Level Goals:          | (Wi-Fi) |  - BNO08x 6-DOF IMU + INA219 Battery (/imu/data) |
|    /execute_motion (Straight/Rotate/Arc) |         |  - Pluggable Position Sensor:                    |
|    /cmd_primitive, /cmd_step             |         |    * GPS Robot:   LC29H RTK GNSS (/fix)          |
|                                          |         |    * LiDAR Robot: YDLIDAR + rf2o (/odom)         |
+------------------------------------------+         +--------------------------------------------------+
                     |                                                        |
                     +----------- ROS DDS Network (ROS_DOMAIN_ID = 42) -------+
```

---

## 3. Hardware Wiring Quick Reference

### Cytron MDD10 Rev 2.0 (Dual Motor Driver — Grouped on Pins 29–34)
| Cytron MDD10 Pin | Raspberry Pi 5 Pin | GPIO Number | Function |
| :--- | :--- | :--- | :--- |
| **DIR1** | Pin 29 | GPIO 5 | Left Motor Direction |
| **DIR2** | Pin 31 | GPIO 6 | Right Motor Direction |
| **PWM1** | Pin 32 | GPIO 12 | Left Motor Speed (PWM) |
| **PWM2** | Pin 33 | GPIO 13 | Right Motor Speed (PWM) |
| **GND** | Pin 30 (or Pin 34) | GND | Common Ground |
| **M1A / M1B** | Left Motor Terminals | - | Left DC Motor Output |
| **M2A / M2B** | Right Motor Terminals | - | Right DC Motor Output |
| **POWER (+/-)** | External Battery (7V–30V DC)| - | Motor Power Input |

### MikroE BNO08x IMU & INA219 (I2C1 on Pins 19 & 23 — 4 Wires Only)
| MikroE Click Pin | Raspberry Pi 5 Pin | Function | Notes |
| :--- | :--- | :--- | :--- |
| **3V3** | Pin 1 (or Pin 17) | 3.3V Power | Clean 3.3V power rail |
| **GND** | Pin 9 (or Pin 25) | Ground | Common Ground |
| **SDA** | Pin 19 | GPIO 10 (I2C1 SDA1) | Shared with INA219 (`dtoverlay=i2c1-pi5,pins_10_11,baudrate=100000`) |
| **SCL** | Pin 23 | GPIO 11 (I2C1 SCL1) | Shared with INA219 (`dtoverlay=i2c1-pi5,pins_10_11,baudrate=100000`) |

*(Note: `INT` and `RST` pins are left completely unconnected. The sensor uses automatic hardware Power-On Reset and 50 Hz I2C polling).*

> [!CAUTION]
> **Common Ground**: Always connect the Raspberry Pi 5 GND pin to the Cytron MDD10 GND pin. Do NOT connect battery positive voltage to the RPi 5 GPIO pins!

---

## 4. Quickstart & Launch Commands

### On Raspberry Pi 5 (SSH):
```bash
# Build workspace:
colcon build --symlink-install --parallel-workers 2
source install/setup.bash

# Option A: Launch Dual-Sensor Robot (Default — Motors + IMU + RTK GPS + LiDAR Auto-Fallback)
ros2 launch cone_robot_control robot.launch.py robot_type:=all

# Option B: Launch GPS-Only Robot (Motors + IMU + RTK GPS)
ros2 launch cone_robot_control robot.launch.py robot_type:=gps

# Option C: Launch LiDAR-Only Robot (Motors + IMU + YDLIDAR + rf2o Odom)
ros2 launch cone_robot_control robot.launch.py robot_type:=lidar
```

### On Your Laptop / Remote PC — Start the Fleet Web Dashboard (0 MB RAM on Pi):
The dashboard uses only the Python standard library (no extra pip packages required) and auto-discovers online robots on port `8765` (Foxglove WebSocket):

**Windows (PowerShell / CMD):**
Double-click `tools/fleet_dashboard/run_dashboard.bat`, or run:
```powershell
cd tools/fleet_dashboard
python app.py
```

**Linux / macOS:**
```bash
cd tools/fleet_dashboard
python3 app.py
```

Then open in your browser:
- **Fleet Monitoring Dashboard:** `http://localhost:8000`
- **2D Waypoint Planner (Satellite + LiDAR):** `http://localhost:8000/waypoint.html`
- **Phone / Tablet on same Wi-Fi:** `http://<LAPTOP_IP>:8000`
- *(Remote access over Tailscale: add the Pi's `100.x.y.z` Tailscale IP into `"ip"` in [`tools/fleet_dashboard/fleet_config.json`](tools/fleet_dashboard/fleet_config.json) or via **Settings** in the browser.)*

### Safe CLI Motion & Waypoint Testing (`scripts/test_action_motion.py` & `scripts/test_waypoint_navigation.py`):
```bash
# 1. Drive Straight 4.0m (with 1 Hz RTK telemetry table & Ctrl+C auto-cancel)
python3 scripts/test_action_motion.py straight --distance 4.0 --speed 0.25

# 2. Check Startup 25-Sample Compass & Decoded RTK Base Station (0, 0) Coordinate
python3 scripts/test_waypoint_navigation.py status

# 3. Drive +3.0m East, +2.0m North from current spot & automatically return to start
python3 scripts/test_waypoint_navigation.py offset --east 3.0 --north 2.0 --speed 0.25 --return-start

# 4. Navigate to RTK Base Station (0, 0) Meter Coordinates (X_East, Y_North)
python3 scripts/test_action_motion.py goto --x 4.0 --y 2.5 --speed 0.25

# 5. Navigate to Global WGS84 (Lat, Lon) Coordinates
python3 scripts/test_action_motion.py goto --lat 47.4484520 --lon 18.7532365 --speed 0.25

# Quick Topic Testing via /cmd_primitive (Vector3: x=distance_m, z=delta_yaw_rad):
ros2 topic pub --once /cmd_primitive geometry_msgs/msg/Vector3 "{x: 3.0, y: 0.0, z: 0.7854}"

# Quick Topic Testing via /cmd_step (Vector3: x=distance_cm, z=delta_yaw_deg):
ros2 topic pub --once /cmd_step geometry_msgs/msg/Vector3 "{x: 300.0, y: 0.0, z: 45.0}"
```
