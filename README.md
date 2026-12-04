# mobilerobot-depth-perception (Stage 1 Foundation)

Fondasi simulasi **ROS 2 Lyrical Luth + Gazebo Jetty** untuk Tugas Akhir **TA 1: Depth-Based 3D Obstacle Detection for Autonomous Mobile Robot Navigation**.

## Ruang Lingkup Tahap 1
- **Model Robot:** Modular **TurtleBot 4 Standard** (`description/*.xacro`) berbasis chasis iRobot Create 3 (`Ø 0.342 m`, `wheel_separation = 0.233 m`, `wheel_radius = 0.036 m`, tinggi total `~0.351 m`).
- **Sensor Suite TA 1:**
  - **2D LiDAR (RPLIDAR A1M8):** `360°`, `720` samples, `0.15–12.0 m`, `10 Hz` → `/scan` (`rplidar_link`).
  - **OAK-D RGB-D Depth Camera:** `75°` HFOV, `640×480`, `15 Hz`, `0.2–10.0 m` → `/oakd/rgb/image_raw`, `/oakd/depth/image_raw`, `/oakd/rgb/camera_info`, `/oakd/depth/camera_info`, `/oakd/points` (`oakd_rgb_camera_optical_frame`, konvensi optik ROS Z-forward, X-right, Y-down).
  - **IMU + Differential Drive:** `/imu`, `/odom`, `/tf` (`odom → base_footprint`), `/joint_states`, `/cmd_vel`.
- **Arena Simulasi:** Ruang laboratorium kustom `7.50 × 13.00 m` (`worlds/lab_room.sdf`) lengkap dengan 3 pintu kuning, 4 zona meja berstruktur *overhang* berkaki terbuka (termasuk klaster 6 kubikel PC), dan 19 kursi 3D.
- **Dokumentasi:** Laporan tutorial Microsoft Word di `docs/Laporan_Tutorial_Setup_Simulasi_MobileRobot_ROS2.docx` beserta screenshot terverifikasi di `docs/screenshots/`.

## Quickstart (Ubuntu 26.04 / WSL2 + ROS 2 Lyrical + Gazebo Jetty)

```bash
# 1. Build workspace (gunakan system /usr/bin/python3, pastikan tidak ada virtualenv aktif)
unset VIRTUAL_ENV CONDA_DEFAULT_ENV
source /opt/ros/lyrical/setup.bash
cd ~/mobilerobot_ws
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash

# 2. Jalankan Gazebo Jetty + RViz2
ros2 launch mobilerobot_depth_perception sim.launch.py

# 3. (Terminal 2) Kontrol manual dengan keyboard
source /opt/ros/lyrical/setup.bash
source ~/mobilerobot_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
