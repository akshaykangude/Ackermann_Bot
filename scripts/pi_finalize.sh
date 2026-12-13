#!/usr/bin/env bash
# Make the Pi 5 display/boot settings permanent and safe (run once, then reboot).
#  - boot the normal (latest) kernel again instead of the pinned .bak copy
#  - re-enable the robot boot settings (UART for IMU, servo PWM, USB current, fan curve)
#  - keep the HDMI force-on line, keep the desktop on Wayland (X11 blanked the screen)
#  - stop Ubuntu offering the 26.04 upgrade (project targets 24.04 + ROS 2 Jazzy)
set -e
CFG=/boot/firmware/config.txt
CMD=/boot/firmware/cmdline.txt
sudo cp "$CFG" "$CFG.before-finalize"
sudo cp "$CMD" "$CMD.before-finalize"

# 1. normal kernel again
sudo sed -i 's/^kernel=vmlinuz\.bak$/kernel=vmlinuz/; s/^initramfs initrd\.img\.bak followkernel$/initramfs initrd.img followkernel/' "$CFG"
sudo sed -i '/^# REVERTED to previous kernel/d' "$CFG"
# 2. robot + fan settings back on
sudo sed -i 's/^#\(dtparam=uart0=on\)$/\1/; s/^#\(dtoverlay=pwm-2chan,.*\)$/\1/; s/^#\(usb_max_current_enable=1\)$/\1/; s/^#\(dtparam=fan_temp[0-3]=.*\)$/\1/' "$CFG"
sudo sed -i 's/  (temporarily disabled)$//' "$CFG"
# 3. HDMI force-on stays, text-mode boot removed
grep -q 'video=HDMI-A-1' "$CMD" || sudo sed -i 's/$/ video=HDMI-A-1:1920x1080@60D/' "$CMD"
sudo sed -i 's/ systemd.unit=multi-user.target//' "$CMD"
# 4. desktop on Wayland
sudo sed -i 's/^WaylandEnable=false/#WaylandEnable=false/' /etc/gdm3/custom.conf
# 5. no 26.04 upgrade prompts
sudo sed -i 's/^Prompt=.*/Prompt=never/' /etc/update-manager/release-upgrades

echo "== config.txt (boot + robot lines) =="; grep -nE '^(kernel|initramfs)|uart0|pwm-2chan|usb_max|fan_temp' "$CFG"
echo "== cmdline.txt =="; cat "$CMD"
echo
echo "Done. Backups: $CFG.before-finalize, $CMD.before-finalize"
echo "Now: sudo reboot"
echo "If the screen is blank after reboot, SSH in and run:  bash ~/ros2_ws/src/ackermann_bot/scripts/pi_finalize_undo.sh"
