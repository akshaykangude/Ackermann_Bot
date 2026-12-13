#!/usr/bin/env bash
# Quick HDMI / display diagnostics for the Pi 5 (prints a one-screen summary).
echo "== kernel ==";        uname -r
echo "== installed kernels =="; ls /lib/modules/
echo "== HDMI connectors =="; for f in /sys/class/drm/card*-HDMI-A-*/status; do echo "$(basename $(dirname $f)): $(cat $f)"; done
echo "== gpu modules ==";   lsmod | grep -E '^(vc4|v3d)' || echo "vc4/v3d NOT loaded"
echo "== display manager =="; systemctl is-active gdm3; grep -E '^\s*#?\s*WaylandEnable|AutomaticLogin' /etc/gdm3/custom.conf
echo "== default target =="; systemctl get-default
echo "== eeprom config =="; sudo rpi-eeprom-config | grep -vE '^\s*$'
echo "== kernel log (hdmi/drm/vc4) =="; sudo dmesg | grep -iE 'hdmi|drm|vc4|v3d' | tail -15
