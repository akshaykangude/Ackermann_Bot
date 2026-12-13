# ackermann_bot — Hiwonder Ackermann chassis on Raspberry Pi 5 (ROS 2)

Real-robot drivers + URDF + Gazebo Harmonic + RViz + a live web dashboard, all from one package.

| Hardware | Driver in this package |
|---|---|
| 2× 12 V JGB37 1:90 encoder motors on the **Hiwonder 4-ch I²C encoder motor driver** (M3 = left, M1 = right) | `base_driver` – I²C 0x34, board speed PID, encoder totals → odometry |
| *(alternative)* GPIO motor driver (Cytron MDD3A) | `base_driver` with `motor_backend: gpio` – lgpio PWM + x4 quadrature |
| LD-1501MG steering servo (front Ackermann linkage) | `base_driver` – Pi 5 hardware PWM on GPIO12 |
| RPLidar C1 | `sllidar_ros2` (Slamtec) |
| Hiwonder IMU (WitMotion protocol) or MPU6050 | `wit_imu` |
| Pi Camera | `camera_ros` (libcamera) |
| INA219 (optional) | `base_driver` → `/battery_state` |

Wiring: **[docs/WIRING.md](docs/WIRING.md)** and the colour diagram **docs/wiring.html**.
Full step-by-step guide: **docs/Ackermann_Bot_User_Manual.pdf** (wiring, Pi setup, calibration, mapping, Nav2, app).

## Control Center app (PyQt5)
```bash
ros2 run ackermann_bot control_center          # live: map + LiDAR + camera + IMU + steering + telemetry + teleop
ros2 run ackermann_bot control_center --demo   # built-in simulator, no ROS needed
```
One-click buttons start the robot, Gazebo, SLAM mapping/localization, Nav2 and RViz; *save map* writes the
Nav2 map (.pgm/.yaml) and the SLAM pose-graph. Right-drag on the map = Nav2 goal, Shift+right-drag = initial pose.

## Mapping & navigation
```bash
ros2 launch ackermann_bot slam.launch.py                                    # build a map
ros2 run nav2_map_server map_saver_cli -f ~/maps/room                       # save (or the app button)
ros2 launch ackermann_bot slam.launch.py mode:=localization map:=~/maps/room
ros2 launch ackermann_bot nav.launch.py                                     # Smac Hybrid-A* + RPP
```

## Versions
Raspberry Pi 5 is officially supported by **Ubuntu 24.04 → ROS 2 Jazzy + Gazebo Harmonic**, which is what this targets.
On a Humble/Ubuntu 22.04 laptop everything except Gazebo works as-is; for Gazebo with Humble install `ros-humble-ros-gzharmonic` (or edit the plugin names to `ignition-gazebo-*` for Fortress).

## 1 · Try it on your laptop first (no hardware)
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src && unzip ~/Downloads/ackermann_bot.zip
sudo apt install ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui ros-jazzy-ros-gz \
                 ros-jazzy-robot-localization ros-jazzy-teleop-twist-keyboard python3-opencv
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash

ros2 launch ackermann_bot display.launch.py          # RViz + mock motors + figure-8 + dashboard
ros2 launch ackermann_bot sim.launch.py demo:=true   # Gazebo arena + RViz + dashboard
```
Dashboard: **http://localhost:8080** (joystick, WASD/arrow keys, Space = E-STOP).
Demo patterns: `pattern:=figure8 | slalom | square | reverse_park`.

## 2 · Real robot (on the Pi 5)
```bash
cd ~/ros2_ws/src/ackermann_bot && bash scripts/pi_setup.sh && sudo reboot
ros2 launch ackermann_bot robot.launch.py
#   options: camera:=false  ekf:=false  imu_protocol:=mpu6050  imu_port:=/dev/imu imu_baud:=115200
```
On the laptop (same Wi-Fi, same `ROS_DOMAIN_ID`): `ros2 launch ackermann_bot monitor.launch.py` → RViz shows the live robot,
and **http://<pi-ip>:8080** gives the dashboard from any phone.

## Topics
| Topic | Type | From |
|---|---|---|
| `/cmd_vel` | Twist | you / dashboard / teleop |
| `/odom` | Odometry | base_driver (wheel odom) or Gazebo |
| `/odometry/filtered` + TF `odom→base_footprint` | Odometry | robot_localization EKF (real robot) |
| `/joint_states` | JointState | base_driver / Gazebo → animated wheels + steering in RViz |
| `/scan` | LaserScan | RPLidar C1 / Gazebo |
| `/imu`, `/imu/rpy` | Imu, Vector3Stamped | wit_imu / Gazebo |
| `/camera/image_raw[/compressed]` | Image | camera_ros / Gazebo |
| `/base/debug` | Float32MultiArray | `[v_target, v_meas, steer, duty_l, duty_r, v_left, v_right]` |
| `/battery_state` | BatteryState | INA219 (optional) |

## Calibration (do once)
1. **Geometry** – measure wheel diameter, wheelbase and track and put them in `config/geometry.yaml`. URDF, odometry, Gazebo and the dashboard all read this file.
2. **Steering centre** – wheels off the ground, `ros2 param set /base_driver servo_center_us 1520` until the front wheels point straight.
3. **Steering gain** – command a left turn of known radius: `ros2 topic pub -r 10 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.15}, angular: {z: 0.3}}"` (R = 0.5 m). Measure the circle's real radius and scale `servo_us_per_rad` by `R_real / 0.5`.
4. **Encoder counts** – push the robot exactly 1 m; `/odom` x should read 1.00. If not, multiply `encoder_cpr` by `odom_reading / 1.0`.
5. **Speed loop** – watch `ros2 topic echo /base/debug`; raise `ki` if v_meas lags v_target, lower `kp` if it oscillates.

## Notes
* x4 decoding gives 3 960 counts per wheel revolution (11 PPR × 4 × 90). At full speed that is ~13 k edges/s, which lgpio handles on the Pi 5. If you later need higher-rate control, move the encoders/PWM to a Pico or ESP32 and keep the same ROS interface.
* An Ackermann car cannot turn on the spot: with `linear.x = 0` and `angular.z ≠ 0` the driver only pre-steers the wheels.
* Nav2: use the **Regulated Pure Pursuit** or **MPPI (Ackermann motion model)** controller and the **Smac Hybrid-A\*** planner with `minimum_turning_radius = wheelbase / tan(max_steer)` (≈ 0.35 m with the defaults).

## 3 · One-command Pi setup + gamepad
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone -b pi-setup https://github.com/akshaykangude/ackermann_bot.git
cd ackermann_bot && bash scripts/pi_full_setup.sh      # ROS 2 Jazzy, drivers, fan, SSH, Tailscale, RustDesk
sudo tailscale up --ssh && sudo reboot
```
Gamepad (Nexus / Xbox-layout USB receiver): `ros2 launch ackermann_bot joy.launch.py` —
hold **LB** to drive (left stick = speed, right stick = steering), **LB+RB** = turbo. Mapping in `config/joy_teleop.yaml`.
