#!/usr/bin/env bash
# ─────────────────────────────────────────────────────────────────────────────
#  ackermann_bot – COMPLETE Raspberry Pi 5 setup (Ubuntu Desktop 24.04 + ROS 2 Jazzy)
#
#  1. ROS 2 Jazzy desktop + dev tools        5. Gamepad teleop (joy + teleop_twist_joy)
#  2. Your package + drivers (pi_setup.sh)   6. Remote access: SSH, Tailscale, RustDesk
#  3. Fan curve (Active Cooler)              7. ROS_DOMAIN_ID + bash shortcuts
#  4. Workspace build
#
#  Put the package at ~/ros2_ws/src/ackermann_bot, then:
#      cd ~/ros2_ws/src/ackermann_bot && bash scripts/pi_full_setup.sh
#  Safe to run again – every step skips what is already done.
# ─────────────────────────────────────────────────────────────────────────────
set -eo pipefail
PKG_DIR="$(cd "$(dirname "$0")/.." && pwd)"
export WS="${WS:-$HOME/ros2_ws}"
CFG=/boot/firmware/config.txt
DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
step() { echo; echo "════════ $* ════════"; }
add_cfg() { grep -qxF "$1" "$CFG" || echo "$1" | sudo tee -a "$CFG" >/dev/null; }

[ "$(uname -m)" = "aarch64" ] || { echo "Run this on the Raspberry Pi (aarch64)."; exit 1; }
. /etc/os-release
[ "$VERSION_ID" = "24.04" ] || echo "WARNING: expected Ubuntu 24.04, found $VERSION_ID – continuing."

step "1/7  System update"
sudo apt update
sudo DEBIAN_FRONTEND=noninteractive apt full-upgrade -y
sudo apt install -y curl git software-properties-common locales openssh-server joystick evtest
sudo locale-gen en_US en_US.UTF-8 >/dev/null
sudo systemctl enable --now ssh

step "2/7  ROS 2 Jazzy"
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  sudo add-apt-repository -y universe
  V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | awk -F'"' '{print $4}')
  curl -L -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.${VERSION_CODENAME}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
  sudo apt update
  sudo apt install -y ros-jazzy-desktop ros-dev-tools
else
  echo "ROS 2 Jazzy already installed."
fi
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update

step "3/7  Robot package + drivers (your scripts/pi_setup.sh)"
sudo apt install -y ros-jazzy-joy ros-jazzy-teleop-twist-joy
# ROS setup files reference these variables; define them so 'set -u' in pi_setup.sh is happy
export AMENT_TRACE_SETUP_FILES="" AMENT_PYTHON_EXECUTABLE="" COLCON_TRACE="" COLCON_PYTHON_EXECUTABLE="" \
       COLCON_CURRENT_PREFIX="" _colcon_prefix_chain_bash_source_script=""
bash "$PKG_DIR/scripts/pi_setup.sh"

step "4/7  Fan (Pi 5 Active Cooler on the FAN header)"
# Earlier, quieter-to-full curve than the default (temps in milli-°C, speed 0-255)
add_cfg "# --- fan curve (ackermann_bot) ---"
add_cfg "dtparam=fan_temp0=45000,fan_temp0_hyst=5000,fan_temp0_speed=90"
add_cfg "dtparam=fan_temp1=55000,fan_temp1_hyst=5000,fan_temp1_speed=150"
add_cfg "dtparam=fan_temp2=62000,fan_temp2_hyst=5000,fan_temp2_speed=200"
add_cfg "dtparam=fan_temp3=68000,fan_temp3_hyst=5000,fan_temp3_speed=255"

step "5/7  Gamepad"
sudo usermod -aG input "$USER"
echo "Gamepad devices now:"; ls /dev/input/js* 2>/dev/null || echo "  (none yet – plug in the Nexus USB receiver)"

step "6/7  Remote access"
# Tailscale (reach the Pi from anywhere)
command -v tailscale >/dev/null || curl -fsSL https://tailscale.com/install.sh | sh
# RustDesk needs X11, an auto-logged-in desktop, and its service
GDM=/etc/gdm3/custom.conf
# (desktop stays on Wayland – switching to X11 blanked the Pi 5 screen)
sudo sed -i "s/^#\?\s*AutomaticLoginEnable\s*=.*/AutomaticLoginEnable = true/" "$GDM"
sudo sed -i "s/^#\?\s*AutomaticLogin\s*=.*/AutomaticLogin = $USER/" "$GDM"
grep -q '^AutomaticLoginEnable' "$GDM" || sudo sed -i "/^\[daemon\]/a AutomaticLoginEnable = true\nAutomaticLogin = $USER" "$GDM"
if ! command -v rustdesk >/dev/null; then
  URL=$(curl -s https://api.github.com/repos/rustdesk/rustdesk/releases/latest | grep -o 'https://[^"]*aarch64\.deb' | head -1)
  [ -n "$URL" ] || { echo "Could not find the RustDesk aarch64 .deb – install it by hand from github.com/rustdesk/rustdesk/releases"; }
  [ -n "$URL" ] && curl -L -o /tmp/rustdesk.deb "$URL" && sudo apt install -y /tmp/rustdesk.deb
fi
sudo systemctl enable --now rustdesk 2>/dev/null || true
if command -v rustdesk >/dev/null; then
  read -rsp "Choose a permanent RustDesk password (min 8 chars, Enter to skip): " RDPW; echo
  [ -n "$RDPW" ] && sudo rustdesk --password "$RDPW" && echo "RustDesk password set."
fi

step "7/7  Shell shortcuts"
grep -q "ROS_DOMAIN_ID" ~/.bashrc || echo "export ROS_DOMAIN_ID=$DOMAIN_ID" >> ~/.bashrc
grep -q "alias robot=" ~/.bashrc || cat >> ~/.bashrc <<'ALIASES'
alias robot='ros2 launch ackermann_bot robot.launch.py'
alias joy='ros2 launch ackermann_bot joy.launch.py'
alias slam='ros2 launch ackermann_bot slam.launch.py'
alias nav='ros2 launch ackermann_bot nav.launch.py'
alias cc='ros2 run ackermann_bot control_center'
alias rbuild='cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash'
ALIASES

echo
echo "══════════════════════════════════════════════════════════════"
echo " DONE.  Next:"
echo "  1. sudo tailscale up --ssh      (open the link it prints, sign in)"
echo "  2. sudo reboot"
echo "  3. RustDesk ID:  sudo rustdesk --get-id"
echo "  4. Terminal 1: robot     Terminal 2: joy     (hold LB + sticks)"
echo "  ROS_DOMAIN_ID=$DOMAIN_ID – use the same number on your laptop."
echo "══════════════════════════════════════════════════════════════"
