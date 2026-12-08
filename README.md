# Mobile Robot Depth Perception — Stage 1 Foundation (`mobilerobot-depth-perception`)

Fondasi simulasi **ROS 2 Lyrical Luth** + **Gazebo Jetty** untuk **TA 1: Depth-Based 3D Obstacle Detection for Autonomous Mobile Robot Navigation** & Proyek Mata Kuliah **KPSO** (Departemen Teknik Elektro, FTEIC, Institut Teknologi Sepuluh Nopember Surabaya).

- **Tim Penyusun:** Bryan Christian Dirly Pratama (`5022241012`), Ahmad Fauzil Karim (`5022241024`), Awaliya Firmansyah (`5022241027`)
- **Dosen Pengampu:** Prof. Dr. Trihastuti Agustinah, S.T., M.T.
- **Laporan Lengkap (`.docx`):** [`docs/Laporan_Tutorial_Setup_Simulasi_MobileRobot_ROS2.docx`](docs/Laporan_Tutorial_Setup_Simulasi_MobileRobot_ROS2.docx)

---

## Galeri Simulasi & Verifikasi

### 1. Arena Ruang Laboratorium Kontrol dan Otomasi B104 (`worlds/lab_room.sdf`)
Model kustom `7.50 × 13.00 m` lengkap dengan dinding partisi, 3 pintu kuning (`h = 2.10 m`), 4 zona meja berstruktur *3D overhang* berkaki terbuka (termasuk klaster 6 kubikel PC desktop), dan 19 kursi 3D (`models/lab_chair`).

![Overview Ruang Lab B104 di Gazebo Jetty](docs/screenshots/05_gazebo_lab_overview.png)

### 2. Close-Up TurtleBot 4 Standard & Sensor Suite (2D LiDAR + OAK-D RGB-D)
Chasis iRobot Create 3 (`Ø 0.342 m`, `wheel_separation = 0.233 m`, `wheel_radius = 0.036 m`, massa total `4.33 kg`, tinggi total `~0.351 m`) dengan **RPLIDAR A1M8** (`360°`, `720` samples) di top deck dan kamera stereo kedalaman **OAK-D** menghadap kursi & meja *overhang* Zona 2.

![Close-Up TurtleBot 4 Standard di Gazebo Jetty](docs/screenshots/06_gazebo_tb4_closeup.png)

### 3. Visualisasi RViz2: Perbandingan 2D LiDAR vs 3D Depth PointCloud2 & TF Tree
Titik merah **2D LaserScan (`/scan`)** pada `Z = 0.32 m` hanya mengenai kaki kursi/meja, sedangkan **3D RGB PointCloud2 (`/oakd/points`)**, **OAK-D RGB (`/oakd/rgb/image_raw`)**, dan **OAK-D Depth (`/oakd/depth/image_raw`)** menangkap dudukan kursi, sandaran, dan daun meja *overhang* pada `Z = 0.75 m` secara utuh.

![Visualisasi RViz2 Sensor dan TF Tree](docs/screenshots/07_rviz2_sensors_tf.png)

### 4. Pengembangan di Visual Studio Code (Mode WSL2) & Verifikasi CLI
| Tampilan VS Code (Remote-WSL) | Verifikasi Topic, TF Optical Frame & `/cmd_vel` |
| :---: | :---: |
| ![VS Code Workspace](docs/screenshots/10_vscode_workspace_code.png) | ![Verifikasi Topic TF dan cmd_vel](docs/screenshots/08_terminal_topics_tf_cmdvel.png) |

<details>
<summary>Lihat screenshot terminal tambahan (Verifikasi Lingkungan, Struktur Workspace, Build, Launch, & GitHub Sync)</summary>

- **Verifikasi Lingkungan WSL2 + ROS 2 Lyrical + Gazebo Jetty + OpenGL 4.6:**
  ![Verifikasi Lingkungan](docs/screenshots/01_terminal_env_verification.png)
- **Struktur Workspace & Package:**
  ![Struktur Workspace](docs/screenshots/02_terminal_workspace_structure.png)
- **Build `colcon build --symlink-install`:**
  ![Colcon Build](docs/screenshots/03_terminal_colcon_build.png)
- **Log Peluncuran `sim.launch.py`:**
  ![Launch Log](docs/screenshots/04_terminal_sim_launch.png)

</details>

---

## Arsitektur Package & Lokasi Kode

```text
mobilerobot_ws/
├── docs/
│   ├── screenshots/                                       # 10 screenshot terverifikasi (Terminal, VS Code, Gazebo, RViz2)
│   └── Laporan_Tutorial_Setup_Simulasi_MobileRobot_ROS2.docx
└── src/mobilerobot_depth_perception/
    ├── description/
    │   ├── turtlebot4_standard.urdf.xacro                 # Entry Xacro (arg oakd_pitch:=0.0)
    │   ├── inertial_macros.xacro                          # Makro tensor inersia positif-definit
    │   ├── create3_base.xacro                             # Chasis Create 3, roda, caster, damping & gesekan
    │   ├── tb4_shell_deck.xacro                           # Shell, HMI OLED, 4 standoff, top deck
    │   └── sensors_and_plugins.xacro                      # RPLIDAR A1M8, OAK-D (+ optical frame), IMU, DiffDrive
    ├── worlds/lab_room.sdf                                # Arena Laboratorium B104 (7.50 × 13.00 m)
    ├── models/
    │   ├── lab_chair/                                     # Model kursi 3D berkaki terbuka (19 unit)
    │   └── lab_workstation_pc/                            # Model workstation PC desktop (6 unit)
    ├── config/gz_bridge.yaml                              # Pemetaan 12 topic Gazebo Jetty <-> ROS 2
    ├── launch/sim.launch.py                               # Launch terpadu Gazebo + RSP + Spawn + Bridge + RViz2
    ├── env_hooks/                                         # Auto-export GZ_SIM_RESOURCE_PATH
    └── rviz/perception_setup.rviz                         # Preset RViz2 (Fixed Frame: odom)
```

---

## Ringkasan Model Plant & State-Space (DDMR TurtleBot 4 Standard)

Dari parameter fisik URDF (`r = 0.036 m`, `L = 0.233 m`, `M = 4.330 kg`, `I_z = 0.057559 kg·m²`, `M_eff = 4.5300 kg`, `I_eff = 0.060274 kg·m²`, `b_j = 0.050 N·m·s/rad`):

- **State-Space Dinamika Kecepatan (2-State Numerik)** dengan $x_d = [v,\; \omega]^T$ dan $u_\tau = [\tau_R,\; \tau_L]^T$:

$$\begin{bmatrix}\dot{v} \\ \dot{\omega}\end{bmatrix} = \begin{bmatrix}-17.0332 & 0 \\ 0 & -17.3748\end{bmatrix}\begin{bmatrix}v \\ \omega\end{bmatrix} + \begin{bmatrix}6.1320 & 6.1320 \\ 53.6904 & -53.6904\end{bmatrix}\begin{bmatrix}\tau_R \\ \tau_L\end{bmatrix}$$

- **State-Space Linearisasi Tracking-Error (3-State untuk sintesis LQR)** di sekitar lintasan referensi $(v_r, \omega_r)$ dengan $e = [e_x,\; e_y,\; e_\theta]^T$:

$$\begin{bmatrix}\dot{e}_x \\ \dot{e}_y \\ \dot{e}_\theta\end{bmatrix} = \begin{bmatrix}0 & \omega_r & 0 \\ -\omega_r & 0 & v_r \\ 0 & 0 & 0\end{bmatrix}\begin{bmatrix}e_x \\ e_y \\ e_\theta\end{bmatrix} + \begin{bmatrix}1 & 0 \\ 0 & 0 \\ 0 & 1\end{bmatrix}\begin{bmatrix}\tilde{u}_1 \\ \tilde{u}_2\end{bmatrix}$$

---

## Quickstart (Ubuntu 26.04 / WSL2 + ROS 2 Lyrical + Gazebo Jetty)

```bash
# 1. Clone & build workspace (gunakan system /usr/bin/python3, pastikan tidak ada virtualenv aktif)
git clone https://github.com/bryandirly/mobilerobot-depth-perception.git ~/mobilerobot_ws
unset VIRTUAL_ENV CONDA_DEFAULT_ENV
source /opt/ros/lyrical/setup.bash
cd ~/mobilerobot_ws
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash

# 2. Jalankan simulasi penuh (Gazebo Jetty + TurtleBot 4 + RViz2)
#    (Di WSLg, pastikan export QT_QPA_PLATFORM=xcb aktif)
ros2 launch mobilerobot_depth_perception sim.launch.py

# 3. (Terminal 2) Kontrol manual dengan keyboard
source /opt/ros/lyrical/setup.bash
source ~/mobilerobot_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

---

## Sumber & Atribusi
- **Kode Orisinal:** Seluruh file dalam `src/mobilerobot_depth_perception/` (`description/*.xacro`, `worlds/lab_room.sdf`, `models/lab_chair`, `models/lab_workstation_pc`, `config/gz_bridge.yaml`, `launch/sim.launch.py`, `rviz/perception_setup.rviz`) ditulis secara modular untuk proyek ini.
- **Referensi & Paket Open-Source:** Spesifikasi dimensi mengacu [Clearpath Robotics TurtleBot 4 User Manual](https://turtlebot.github.io/turtlebot4-user-manual/); simulator & middleware menggunakan [ROS 2 Lyrical Luth](https://docs.ros.org/en/lyrical/), [Gazebo Sim Jetty](https://gazebosim.org/docs/jetty/), [`ros_gz`](https://github.com/gazebosim/ros_gz), dan [`teleop_twist_keyboard`](https://github.com/ros2/teleop_twist_keyboard).
