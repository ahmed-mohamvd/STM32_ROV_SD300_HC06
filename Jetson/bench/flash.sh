#!/usr/bin/env bash
# Build the STM32 firmware on the Jetson and flash it over the ST-Link (SWD).
#   Jetson/bench/flash.sh            build + flash
#   Jetson/bench/flash.sh --no-build flash the last build
#   Jetson/bench/flash.sh --u6       USART6 (A11/A12) raw build + RTT  <- current wiring
#   Jetson/bench/flash.sh --teleop   --u6 + keyboard teleop, tethered use only
#   Jetson/bench/flash.sh --teleop-stlink   same, commands over the ST-Link instead of the UART
#   Jetson/bench/flash.sh --raw      Jetson raw-logging build (230400 baud,
#                                    RD/RI/RP stream). Default = original 9600.
# Safety: if the bridge is running, it is put in EMERGENCY STOP first, so the
# freshly booted STM32 never receives an "armed" command frame.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
PROJ="$(cd "$HERE/../.." && pwd)"
ROV="$HERE/rov"
RAW=0; U6=0; TELE=0; SWD=0; BUILD_IT=1
for a in "$@"; do
  case "$a" in --raw) RAW=1;; --u6) RAW=1; U6=1;; --teleop) RAW=1; U6=1; TELE=1;; --teleop-stlink) RAW=1; U6=1; TELE=1; SWD=1;; --no-build) BUILD_IT=0;; *) echo "unknown option $a"; exit 1;; esac
done
OUT=build; MK=""
if [[ $RAW -eq 1 ]]; then OUT=build_jetson_raw; MK="JETSON_RAW=1"; fi
# --u6: Jetson wired to Black Pill A11/A12 (USART6, 8N1) + ST-Link RTT fallback.
if [[ $U6 -eq 1 ]]; then OUT=build_jetson_raw_u6_rtt; MK="JETSON_RAW=1 JETSON_USART6=1 RTT=1"; fi
# --teleop: --u6 + keyboard teleop (stops on link loss, 1200..1800 us horizontal, 1300..1700 vertical).
if [[ $SWD -eq 1 ]]; then OUT+=_swd; MK+=" SWD_LINK=1"; fi
if [[ $TELE -eq 1 ]]; then OUT+=_teleop; MK+=" TELEOP=1"; fi
if [[ $U6 -eq 0 ]] && grep -q -- "--parity none" "$HOME/.config/rov/bridge_args" 2>/dev/null; then
  echo "WARNING: the bridge is set up for the USART6 wire (A11/A12), but this build talks on"
  echo "         USART1 (PA9/PA10). You probably want: rov flash --u6   (Ctrl-C to cancel, 5 s)"
  sleep 5
fi
BIN="$PROJ/$OUT/STM32_ROV_SD300_HC06.bin"
ELF="$PROJ/$OUT/STM32_ROV_SD300_HC06.elf"
if [[ $U6 -eq 1 ]]; then echo "== variant: Jetson raw logging on USART6 A11/A12, 230400 8N1, + RTT"
else echo "== variant: $([[ $RAW -eq 1 ]] && echo 'Jetson raw logging, 230400 baud' || echo 'original, 9600 8E1 (HC-06 compatible)')"; fi

if [[ $BUILD_IT -eq 1 ]]; then
  echo "== build"
  make -C "$PROJ" -f Makefile.linux -j"$(nproc)" $MK | grep -v '^CC ' || { echo "BUILD FAILED"; exit 1; }
fi
[[ -f "$BIN" ]] || { echo "no $BIN - build first"; exit 1; }

BRIDGE=0
if "$ROV" st >/dev/null 2>&1; then
  BRIDGE=1
  echo "== bridge running: EMERGENCY STOP before flashing"
  "$ROV" estop >/dev/null
  "$ROV" mark "flash start $(sha256sum "$BIN" | cut -c1-12)" >/dev/null
  sleep 0.3
fi

echo "== ST-Link probe"
if ! st-info --probe 2>&1 | tee /dev/stderr | grep -q "chipid"; then
  echo "No ST-Link / target found. Check: ST-Link USB in the Jetson, SWDIO/SWCLK/GND"
  echo "wired to the Black Pill, Black Pill powered (3V3 from ST-Link or its own USB)."
  exit 1
fi

echo "== flash"
if ! st-flash --reset write "$BIN" 0x08000000; then
  echo "st-flash failed, retrying with connect-under-reset"
  if ! st-flash --connect-under-reset --reset write "$BIN" 0x08000000; then
    echo "st-flash failed again, trying openocd"
    openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
      -c "program $ELF verify reset exit"
  fi
fi
echo "== flashed OK"

if [[ $BRIDGE -eq 1 ]]; then
  sleep 5   # bridge auto-detects the new baud within ~3 s
  "$ROV" mark "flash done ($OUT)" >/dev/null
  echo "== firmware version / raw stream check"
  "$ROV" ver || true
  "$ROV" raw || true
fi
