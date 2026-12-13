#!/usr/bin/env bash
# One-time setup on the Raspberry Pi 5 (Ubuntu 24.04 + ROS 2 Jazzy).
# Run from the package folder:  bash scripts/pi_setup.sh   then reboot.
set -euo pipefail
PKG_DIR="$(cd "$(dirname "$0")/.." && pwd)"
WS="${WS:-$HOME/ros2_ws}"
CFG=/boot/firmware/config.txt

echo "== apt packages =="
sudo apt update
sudo apt install -y python3-lgpio python3-smbus2 python3-serial python3-opencv i2c-tools \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-robot-localization \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-camera-ros ros-jazzy-image-transport-plugins \
  ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup python3-pyqt5 python3-numpy

echo "== RPLidar C1 driver (sllidar_ros2) =="
mkdir -p "$WS/src"
[ -d "$WS/src/sllidar_ros2" ] || git clone https://github.com/Slamtec/sllidar_ros2.git "$WS/src/sllidar_ros2"
[ -e "$WS/src/ackermann_bot" ] || ln -s "$PKG_DIR" "$WS/src/ackermann_bot"

echo "== boot config: UART, I2C, hardware PWM on GPIO12, USB current =="
add_line() { grep -qxF "$1" "$CFG" || echo "$1" | sudo tee -a "$CFG" >/dev/null; }
add_line "# --- ackermann_bot ---"
add_line "dtparam=i2c_arm=on"
add_line "dtparam=uart0=on"            # GPIO14/15 → /dev/ttyAMA0 for the IMU
add_line "dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4" # GPIO12 = PWM0 ch0 (servo); GPIO13 spare
add_line "usb_max_current_enable=1"    # ONLY with a real 5 V / 5 A supply
# free the UART from the serial console
sudo sed -i 's/console=serial0,[0-9]* //' /boot/firmware/cmdline.txt || true

echo "== permissions + udev =="
sudo groupadd -f gpio
sudo usermod -aG dialout,gpio,i2c,video "$USER"
sudo cp "$PKG_DIR/scripts/99-ackermann-bot.rules" /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
# lgpio needs access to /dev/gpiochip*
echo 'SUBSYSTEM=="gpio", KERNEL=="gpiochip*", GROUP="gpio", MODE="0660"' | \
  sudo tee /etc/udev/rules.d/60-gpiochip.rules >/dev/null

echo "== build =="
cd "$WS"
set +u; source /opt/ros/jazzy/setup.bash; set -u   # ROS setup files use unset variables
rosdep install --from-paths src --ignore-src -y --skip-keys "ros_gz_sim ros_gz_bridge joint_state_publisher_gui rviz2" || true
colcon build --symlink-install
grep -qxF "source $WS/install/setup.bash" ~/.bashrc || echo "source $WS/install/setup.bash" >> ~/.bashrc

echo
echo "Done. REBOOT now, then:  ros2 launch ackermann_bot robot.launch.py"
echo "Dashboard: http://$(hostname -I | awk '{print $1}'):8080"
