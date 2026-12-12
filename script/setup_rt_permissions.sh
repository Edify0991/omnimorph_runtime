#!/usr/bin/env bash
set -euo pipefail

# One-time host setup to eliminate running OmniMorph Runtime under `sudo -E`.
# Configures:
#   1) /etc/security/limits.d/99-omnimorph-rt.conf  (SCHED_FIFO rtprio + mlockall memlock)
#   2) /etc/udev/rules.d/99-omnimorph-hardware.rules (serial IMU, joystick, RealSense access)
#   3) Adds the target user to the `realtime`, `dialout`, `input`, and `video` groups.

TARGET_USER="${1:-${SUDO_USER:-${USER}}}"

if [[ "${EUID}" -ne 0 ]]; then
  echo "Run this one-time setup script with sudo: sudo $0 [username]" >&2
  exit 1
fi

groupadd -f realtime
usermod -aG realtime,dialout,input,video "${TARGET_USER}"

cat >/etc/security/limits.d/99-omnimorph-rt.conf <<'EOF'
# Allow OmniMorph Runtime real-time threads and memory locking without root.
@realtime   soft   rtprio     95
@realtime   hard   rtprio     95
@realtime   soft   memlock    unlimited
@realtime   hard   memlock    unlimited
@realtime   soft   nice       -20
@realtime   hard   nice       -20
EOF

cat >/etc/udev/rules.d/99-omnimorph-hardware.rules <<'EOF'
# Serial IMU / USB-UART adapters (CP210x, FTDI, CH340, CDC-ACM)
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", MODE="0660", GROUP="dialout"
SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", MODE="0660", GROUP="dialout"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", MODE="0660", GROUP="dialout"
# Intel RealSense cameras
SUBSYSTEM=="usb", ATTRS{idVendor}=="8086", MODE="0660", GROUP="video"
# Gamepad / Joystick input devices
SUBSYSTEM=="input", KERNEL=="js*", MODE="0660", GROUP="input"
SUBSYSTEM=="input", KERNEL=="event*", MODE="0660", GROUP="input"
EOF

udevadm control --reload-rules && udevadm trigger || true

echo "[OK] Configured non-sudo RT and device permissions for user '${TARGET_USER}'."
echo "[NOTE] Log out and log back in (or run 'newgrp realtime') for group limits to take effect."
echo "       Verify with: ulimit -r -l"
