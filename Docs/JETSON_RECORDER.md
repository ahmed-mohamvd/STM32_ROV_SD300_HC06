# Jetson sensor recorder (Bluetooth control unchanged)

- Laptop -> HC-06 Bluetooth -> Black Pill USART1 (9600 8E1): commands + telemetry, same Python console as before.
- Black Pill USART6 TX (A11) -> Jetson pin 10 (RX), GND -> pin 6: one-way raw IMU/depth stream, 230400 8N1.
- ST-Link: flashing only.

## Build + flash (ST-Link on the Jetson)
    make -f Makefile.linux JETSON_LOG=1
    st-flash --reset write build_jetson_log/STM32_ROV_SD300_HC06.bin 0x08000000
(Stop the old bridge first if it runs: `Jetson/bench/rov stop`.) The original build is `make -f Makefile.linux` -> build/.

## Record
Manual:  `python3 Jetson/record_sensors.py`   (Ctrl+C to stop)
At boot: `sudo cp Jetson/rov-recorder.service /etc/systemd/system/ && sudo systemctl enable --now rov-recorder`
Every start = new folder `~/rov_logs/YYYYmmdd_HHMMSS/` with raw.log, imu.csv, depth.csv, pid.csv (fsync every 0.5 s).

## Get the data on the laptop (robot at the surface, Wi-Fi or USB-C)
    scp -r ahmed@<jetson-ip>:~/rov_logs ./rov_logs        # USB-C: 192.168.55.1
