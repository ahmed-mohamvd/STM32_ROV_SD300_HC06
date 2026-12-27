# ROV PID testing: quick start for the tester

You need a laptop with a browser and a terminal. Nothing to install.
The Jetson inside the robot does the work: it talks to the STM32, records everything,
runs the tests, and analyses them. Your laptop only watches and gives orders.

## Before the session (2 min)

1. Power the robot. The Jetson joins any known Wi-Fi by itself (phone hotspot works).
   Your laptop must be on **the same Wi-Fi**.
2. Open a terminal (Windows: PowerShell; Mac/Linux: Terminal) and type:
   ```
   ssh -L 8765:localhost:8765 ahmed@deeptech-jetson.local
   ```
   (If the name is not found, use the Jetson's IP from the hotspot's device list.)
3. In that terminal:
   ```
   tmux new -A -s rov
   rov start
   rov st
   ```
   `rov st` must say **link ok**. It should also show `imu[sys3 gyr3 acc3 mag3]`;
   if the numbers aren't 3, move the robot slowly in a figure-8 until they are.
4. Open **http://localhost:8765** in the browser. That's the dashboard: live depth,
   PID, IMU and thruster plots, the red **ESTOP** button (or the **Esc** key), PID boxes,
   and the plan button.
5. Optional: type `claude` in the terminal. Claude Code then guides you step by step
   ("what do I do next?", "run the depth test", "why did it overshoot?").

## One tuning run (repeat this)

| # | Where | What you do |
|---|---|---|
| 1 | dashboard | Type Kp / Ki / Kd in **DEPTH PID**, press **send pid**, then **read** to confirm |
| 2 | dashboard | Choose a plan (e.g. **depth_steps**), press **start plan**, confirm |
| 3 | pool | Robot dives, does the test by itself (about 2 min), comes back up and disarms. **Wi-Fi is lost underwater: that's normal.** |
| 4 | laptop | When it's back up, run the same `ssh ...` command again, then `tmux new -A -s rov` |
| 5 | dashboard | Reload the page. **LAST RUN** shows the result: overshoot, settle time, final error, spikes, suggested next change |
| 6 | | Change **one** gain by 20-30 % and go back to step 1 |

Terminal equivalents: `rov pid 2.0 0.05 1.5`, `rov plan depth_steps`, `rov last`.

## Plans (all end at the surface, disarmed)

| Plan | Where | What it tells you |
|---|---|---|
| `bench_noise` | **dry**, props clear | do sensors spike when a thruster runs? |
| `depth_hold` | pool | is the hover bias right (I term), steady noise |
| `depth_steps` | pool | step response, to tune Kp, Kd, Ki |
| `yaw_hold` | pool | heading hold, to tune the yaw PID |

## Rules

- **ESTOP** = red button / Esc / `rov estop`. A running plan stops too.
- Start plans only at the surface. Nothing can be sent while the robot is underwater.
- **Reset button** on the Black Pill: OK at the surface. The board goes to ESTOP, any plan
  is cancelled, and **live PID values are lost** (re-send them). Don't press it mid-dive.
- Good gains found? Ask Claude Code to write them into the firmware and flash
  (`rov flash --u6`). Otherwise they are lost at the next reset.
- Write each run in the tuning log at the end of `Docs/PID_RETUNE_GUIDE.md` (Claude can do it).

## If something's wrong

| You see | Do |
|---|---|
| `ssh` can't connect | robot still underwater / Wi-Fi not back: wait 30 s and retry |
| dashboard "bridge not reachable" | in the terminal: `rov start` |
| `link STALE` / NO DATA | STM32 not talking: check its power and the UART wires, then press reset |
| sensor "NOT DETECTED" | check the BNO055 / MS5837 cables |
| robot did something odd | `rov estop`, then `rov last` and ask Claude |
