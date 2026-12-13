#!/usr/bin/env bash
# Put back the boot files exactly as they were before pi_finalize.sh, then reboot.
set -e
sudo cp /boot/firmware/config.txt.before-finalize /boot/firmware/config.txt
sudo cp /boot/firmware/cmdline.txt.before-finalize /boot/firmware/cmdline.txt
echo "Restored. Rebooting..."; sudo reboot
