# STM32 ROV (Black Pill) + Jetson bench

- Firmware: STM32F411 + FreeRTOS. Settings and gains in `Core/Inc/app_mode.h`. Main logic in `Core/Src/freertos.c`.
  Build on Linux/Jetson with `make -f Makefile.linux` (original 9600 build) or `make -f Makefile.linux JETSON_RAW=1`
  (230400 + raw sensor stream). Current robot wiring is USART6 (A11/A12): flash with `rov flash --u6`
  (JETSON_RAW=1 JETSON_USART6=1 RTT=1); bridge defaults in `~/.config/rov/bridge_args`. STM32CubeIDE `Debug/` still works on Windows.
- Do not change control behaviour without being asked: a colleague depends on it. Adding telemetry/logging is fine.
- Jetson bench tools: `Jetson/bench/` (`rov` CLI, `rov_bridge.py`, `analyze.py`, `plans/`). See its README.
- Pool flow (exact steps): `Docs/POOL_DAY_FLOW.md`. Bridge fsyncs logs every 0.5 s (physical E-stop cuts power).
- PID tuning / testing with a person: use the `rov-pid-tuning` skill and `Docs/PID_RETUNE_GUIDE.md`.
- Safety: ask before anything that can spin thrusters or flash. `rov estop` immediately if told to stop.
