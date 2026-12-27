#!/usr/bin/env bash
# One-time Jetson setup + health check for the ROV PID bench. Safe to re-run.
# Prints OK / FIX lines; fixes what it can without sudo, tells you the rest.
HERE="$(cd "$(dirname "$0")" && pwd)"
PROJ="$(cd "$HERE/../.." && pwd)"
ok()  { echo "  OK   $*"; }
fix() { echo "  FIX  $*"; FAIL=1; }
FAIL=0

echo "== UART (40-pin header pins 8/10 -> /dev/ttyTHS1)"
[[ -e /dev/ttyTHS1 ]] && ok "/dev/ttyTHS1 exists" || fix "/dev/ttyTHS1 missing - enable UART1 in jetson-io or check JetPack"
id -nG | grep -qw dialout && ok "user in dialout" || fix "sudo usermod -aG dialout $USER  (then log out/in)"
if systemctl is-active --quiet nvgetty 2>/dev/null; then
  fix "nvgetty uses the UART: sudo systemctl disable --now nvgetty"
else ok "no serial console on the UART (nvgetty off)"; fi
if fuser /dev/ttyTHS1 >/dev/null 2>&1; then echo "  NOTE /dev/ttyTHS1 is open by: $(fuser /dev/ttyTHS1 2>&1)"; fi

echo "== ST-Link"
command -v st-flash >/dev/null && ok "stlink-tools $(st-flash --version 2>&1)" || fix "sudo apt install stlink-tools"
ls /lib/udev/rules.d/49-stlinkv2*.rules >/dev/null 2>&1 && ok "ST-Link udev rules" || fix "ST-Link udev rules missing (reinstall stlink-tools)"
id -nG | grep -qw plugdev && ok "user in plugdev" || fix "sudo usermod -aG plugdev $USER"
if lsusb | grep -qi '0483:37'; then ok "ST-Link plugged in: $(lsusb | grep -i '0483:37' | cut -d' ' -f7-)"
else echo "  ...  ST-Link not plugged in right now (needed only for flashing)"; fi

echo "== toolchain / python"
command -v arm-none-eabi-gcc >/dev/null && ok "arm-none-eabi-gcc $(arm-none-eabi-gcc -dumpversion)" || fix "sudo apt install gcc-arm-none-eabi"
python3 -c "import serial" 2>/dev/null && ok "pyserial" || fix "sudo apt install python3-serial"
python3 -c "import numpy, pandas, matplotlib" 2>/dev/null && ok "numpy/pandas/matplotlib" || fix "sudo apt install python3-numpy python3-pandas python3-matplotlib"

echo "== network (how the laptop reaches this Jetson)"
systemctl is-active --quiet ssh && ok "SSH server running" || fix "sudo systemctl enable --now ssh"
ip -4 -br addr | awk '$1!="lo" && $1!~/^docker/ && $3!="" {print "       "$1"  "$3}'
echo "       USB-C cable to laptop -> ssh $USER@192.168.55.1   (no Wi-Fi needed)"
echo "       same Wi-Fi           -> ssh $USER@$(hostname).local"

echo "== rov command on PATH"
mkdir -p "$HOME/.local/bin"
ln -sf "$HERE/rov" "$HOME/.local/bin/rov" && ok "~/.local/bin/rov -> $HERE/rov"
case ":$PATH:" in *":$HOME/.local/bin:"*) ok "~/.local/bin on PATH";; *) fix "add to ~/.bashrc: export PATH=\$HOME/.local/bin:\$PATH";; esac

echo "== firmware builds"
if make -C "$PROJ" -f Makefile.linux -j"$(nproc)" >/tmp/rov_build.log 2>&1; then
  ok "build OK: $(tail -1 /tmp/rov_build.log | awk '{print "text="$1" bss="$3}')"
else fix "build failed, see /tmp/rov_build.log"; fi

echo
[[ $FAIL -eq 0 ]] && echo "All good. Next: rov start" || echo "Fix the FIX lines above, then re-run."
