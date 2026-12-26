# Wheel Control GUI — The Complete Guide

A from-scratch manual for the **Interplanetar swerve rover control system**
(`wheel_control_gui/`). This guide assumes no prior knowledge. It starts with
what the rover is, then covers running it, driving it, how it works inside,
every setting, and how to debug it.

> Written against commit `26de86b` (2026-09-30). The code is the final word.
> If this guide and the code disagree, trust the code, and then fix this file.

---

## Table of contents

1. [What is this?](#1-what-is-this)
2. [Words you will see everywhere](#2-words-you-will-see-everywhere)
3. [The hardware](#3-the-hardware)
4. [The software at a glance](#4-the-software-at-a-glance)
5. [Installing and running](#5-installing-and-running)
6. [Command-line reference](#6-command-line-reference)
7. [Your first drive, step by step](#7-your-first-drive-step-by-step)
8. [The web GUI, screen by screen](#8-the-web-gui-screen-by-screen)
9. [Drive modes explained](#9-drive-modes-explained)
10. [Input devices: keyboard, gamepad, RC handset](#10-input-devices-keyboard-gamepad-rc-handset)
11. [Safety: how the rover decides whether it may move](#11-safety-how-the-rover-decides-whether-it-may-move)
12. [Homing and calibration](#12-homing-and-calibration)
13. [Inside the controller: kinematics and control law](#13-inside-the-controller-kinematics-and-control-law)
14. [Configuration reference (`config.local.json`)](#14-configuration-reference-configlocaljson)
15. [The CAN bus and the motor protocol](#15-the-can-bus-and-the-motor-protocol)
16. [The ROS 2 (`ros2_control`) backend](#16-the-ros-2-ros2_control-backend)
17. [HTTP and WebSocket API reference](#17-http-and-websocket-api-reference)
18. [The self-test](#18-the-self-test)
19. [Debug tools](#19-debug-tools)
20. [Troubleshooting](#20-troubleshooting)
21. [Known issues and quirks](#21-known-issues-and-quirks)
22. [Checklists and procedures](#22-checklists-and-procedures)
23. [File map](#23-file-map)

---

## 1. What is this?

The **Interplanetar rover** is a four-wheeled robot. Each wheel is a
**swerve module**, which has two motors:

- a **steering motor** that turns the whole wheel assembly left and right, and
- a **drive motor** that spins the wheel to move the rover.

That makes **8 motors**. All of them talk over one **CAN bus**, a two-wire
network common in cars and robots. The CAN bus plugs into an **NVIDIA Jetson
Orin NX**, the rover's onboard computer.

`wheel_control_gui` is the program that runs on the Jetson. It:

1. works out what every motor should do, many times a second,
2. sends those orders to the motors over CAN,
3. reads back what the motors report (angle, speed, temperature, faults),
4. serves a **web page** (the GUI) that you open in a browser to drive and
   monitor the rover, and
5. reads a **SIYI UniRC 7 Pro** radio handset through a **Pixhawk** flight
   controller, so the rover can also be driven by radio.

You can drive with the web GUI (keyboard or gamepad plugged into the laptop
running the browser) or with the RC handset. The program can also run with
**no hardware at all** (`--sim`), which is the best way to learn.

---

## 2. Words you will see everywhere

| Term | Meaning |
|---|---|
| **Module / wheel** | One corner of the rover, made of one steering motor and one drive motor. |
| **FL / FR / RL / RR** | Front-Left, Front-Right, Rear-Left, Rear-Right. In the ROS 2 view, RL/RR are called **BL/BR** (Back-Left/Right). |
| **Steer / steering motor** | Motor model **GIM6010-36**. It holds an **angle** (position control). |
| **Drive / drive motor** | Motor model **GIM8108-9**. It holds a **speed** in rpm (speed control). |
| **CAN / SocketCAN / `can0`** | The motor network. Linux exposes it as a network interface called `can0`. |
| **CAN id / Dev_addr** | Each motor's address on the bus (1–254). |
| **Frame** | One CAN message: an id plus up to 8 bytes of data. |
| **Body frame** | The rover's own coordinates: **x forward, y left**, angles counter-clockwise positive. |
| **vx, vy, ω (omega)** | Chassis velocity: forward m/s, leftward m/s, and yaw (turn) rate in rad/s. Positive ω turns left. |
| **Twist** | The (vx, vy, ω) triple. |
| **Home / zero** | The steering angle the motor calls 0°, which should be "wheel pointing straight ahead". It is stored in the steering driver's flash memory. |
| **Set Home** | Command `0xB1`: "wherever you are right now is 0°". It writes to flash. |
| **Go Home** | Command `0xC4`: "drive back to your stored 0°". |
| **Enable / Disable** | Whether the server is allowed to send motion commands. When disabled, every motor is sent "disable" (free-wheeling). |
| **E-STOP** | Emergency stop. It disables every motor and **stays latched** until you clear it. |
| **Watchdog** | If no drive command arrives for 600 ms, drive speed is forced to zero. |
| **Mirroring** | Pointing a wheel 180° the other way and spinning it backwards. It is the same motion, reached with less steering. |
| **Slew** | Rate-limiting a change so it happens smoothly and not in one jump. |
| **ENOBUFS / error 105** | "No buffer space available": Linux's CAN transmit queue is full. Usually a motor is unpowered and not acknowledging frames. |
| **One-shot** | A CAN controller mode that tries each frame once and drops it if nobody acknowledges it. It stops ENOBUFS storms. |
| **Scale** | A 10–100% multiplier on every speed command, shared by every input device. |
| **Sim** | The simulator: fake motors in software, used with `--sim`. |

---

## 3. The hardware

### 3.1 The pieces

```
  laptop / phone browser  ──WiFi/Ethernet──►  Jetson Orin NX  (runs main.py, port 8080)
                                                │         │
                                    CAN (can0,  │         │ USB serial (MAVLink, 921600 baud)
                                    1 Mbit/s)   │         ▼
                                                │     Pixhawk 6C  ◄── SIYI air unit ◄── radio ◄── SIYI UniRC 7 Pro handset
                                                ▼
        ┌──────────────┬──────────────┬──────────────┬──────────────┐
        │   FL module  │   FR module  │   RL module  │   RR module  │
        │ steer + drive│ steer + drive│ steer + drive│ steer + drive│
        └──────────────┴──────────────┴──────────────┴──────────────┘
```

### 3.2 Motors

| Group | Model | Controlled as | Key limits (config) |
|---|---|---|---|
| Steering | GIM6010-36 (36:1 geared) | Absolute position (`0xC2`) | max 100 rpm, 5 A (peak 20.05 A), position-mode speed 60 rpm |
| Drive | GIM8108-9 (9:1 geared) | Speed (`0xC1`) | max 200 rpm, 10 A (peak 56.01 A), accel 100 rpm/s |

Steering encoders report **16384 counts per revolution** of the steering axis
(`steer.counts_per_rev`, with `steer.gear_ratio = 1`, meaning the driver
already reports output-side angle).

### 3.3 CAN ids: the wiring on *this* rover

The ids **in use** are the ones in `wheel_control_gui/config.local.json`,
which overrides the built-in defaults:

| Wheel | Steer id (saved config) | Drive id (saved config) | Drive inverted? |
|---|---|---|---|
| FL | **5** | **3** | yes |
| FR | **6** | **4** | no |
| RL | **7** | **2** | yes |
| RR | **8** | **1** | no |

> **Heads-up:** the built-in *defaults* in `rover/config.py` have the front
> steering ids the other way round (**FL = 6, FR = 5**), and the self-test's
> "rover profile" check guards those defaults. The saved config swaps them.
> If you ever **Reset** the Steering or Per-wheel section, the steering ids go
> back to 6/5. Check the Per-wheel tab against the table above before you
> drive.

The **left-hand drive motors are mounted mirrored**, so they are inverted
(`drive.invert` FL/RL = true). This was measured on the rover, not assumed.

### 3.4 The radio path

The SIYI handset does **not** talk to the Jetson directly:

```
handset ──radio──► SIYI air unit ──► Pixhawk 6C ──MAVLink RC_CHANNELS──► Jetson (rover/rc.py)
```

The Pixhawk republishes the stick positions as MAVLink `RC_CHANNELS` messages
over USB. The default port is
`/dev/serial/by-id/usb-Holybro_Pixhawk6C_2B0038001051333532333638-if00`
at 921600 baud.

---

## 4. The software at a glance

### 4.1 Big picture

```
                     ┌──────────────────────── main.py ────────────────────────┐
                     │ 1 load config.local.json      (rover/config.py)          │
                     │ 2 pre-flight: CAN link + RC port (rover/preflight.py)    │
                     │ 3 Controller                   (rover/controller.py)     │
                     │ 4 HTTP + WebSocket API + GUI   (rover/api.py, rover/web) │
                     │ 5 auto-connect, then serve until Ctrl+C                  │
                     └──────────────────────────────────────────────────────────┘

 Browser (app.js) ──WebSocket /ws, 20 Hz commands──► api.py ──► Controller.set_command()
        ▲                                                            │
        └──────────── state snapshot ~20 Hz ◄── Controller.snapshot()│
                                                                     ▼
 RC handset ─► RcLink thread (rc.py) ─► RcMapper ─► Controller.set_command(source="rc")
                                                                     │
                                         control thread (50 Hz): safety chain → kinematics
                                         → mirroring → slew → alignment gate → CAN frames
                                                                     │
                                                    transport: RealBus | SimBus | RosBus
                                                                     │
                                                       can0  /  simulator  /  ros2_control
```

### 4.2 Threads inside the server

| Thread | Rate | Job |
|---|---|---|
| `control` | `can.control_hz` = 50 Hz | Safety chain, kinematics, sends steering positions and drive speeds. Also watches RC freshness and runs the ROS bridge tick. |
| `can-rx` | as frames arrive | Decodes motor replies into `MotorState`. Detects bus-flooding ("jam") nodes. |
| `poll` | `can.poll_hz` = 5 Hz per motor | Round-robin status reads (`0xAE` by default). Marks motors offline after 1 s of silence. |
| `rc-link` | as MAVLink arrives | Reads the Pixhawk and maps channels to commands at once. Retries forever, every 3 s. |
| `cfg-save` | debounced 0.4 s | Writes `config.local.json` after edits (autosave). |
| `can-log` | background | Optional candump-format trace writer. |
| `recover` | on demand | Automatic recovery after motors come back from a power cut. |
| `sudo-keepalive` | every 60 s | Refreshes the sudo timestamp so the GUI's CAN buttons keep working. |

### 4.3 Three backends, one controller

The controller talks to "a bus" with only `send / recv / shutdown`, so the
same code runs on:

| Backend | Selected by | What "the bus" is |
|---|---|---|
| **RealBus** | default (`--backend can`) | Kernel SocketCAN on `can0`, through python-can. |
| **SimBus** | `--sim` or `--backend sim` | Software motors that answer every protocol command. |
| **RosBus** | `--backend ros2_control` | Frames are translated into ros2_control joint commands and services. `steadywin_hardware` owns `can0`. |

---

## 5. Installing and running

### 5.1 Requirements

- Python 3 (the Jetson has 3.12)
- `pip install fastapi "uvicorn[standard]" python-can pymavlink pyserial`
- On the real rover: a `can0` interface (the Jetson's `mttcan` driver or a USB
  CAN adapter)
- For the ROS 2 backend only: a sourced ROS 2 workspace that provides
  `rover_bringup`, `steadywin_hardware`, the controllers and (optionally)
  `rover_exploration` and Nav2

If a package is missing, `main.py` stops with:

```
missing dependency: <name> -- pip install fastapi "uvicorn[standard]" python-can pymavlink
```

### 5.2 Try it with no hardware first

```bash
cd wheel_control_gui
python3 main.py --self-test      # ~all checks against the simulator; must end "all checks passed"
python3 main.py --sim            # open http://localhost:8080
```

In `--sim`, everything works (modes, test bench, homing, config) except the
OS-level CAN buttons, which are disabled.

### 5.3 On the rover: it is already a service

On the rover Jetson, the program runs **automatically at boot** as the systemd
service `wheel-control`. You normally just open
`http://<jetson-ip>:8080` in a browser.

The service file (`wheel-control.service` in the repo root):

| Setting | Value | Why |
|---|---|---|
| User | *(none, so it runs as **root**)* | `ip link` and `modprobe` work with no password prompt |
| WorkingDirectory | `.../wheel_control_gui` | |
| `Environment=PYTHONUSERBASE=/home/intp/.local` | | Lets root use intp's pip packages |
| `Environment=PYTHONUNBUFFERED=1` | | Log lines appear immediately in the journal |
| `ExecStartPre=-/usr/sbin/modprobe can / can_raw / mttcan` | | Loads the CAN drivers. The `-` means a failure is ignored. |
| `ExecStart=/usr/bin/python3 main.py` | no flags | can0, RC on, auto-connect, port 8080 |
| `KillSignal=SIGINT`, `TimeoutStopSec=15` | | Stops like Ctrl+C: E-STOP and disable every motor on the way out |
| `Restart=on-failure`, `RestartSec=3` | | |
| `ExecStopPost=chown -R intp:intp .../wheel_control_gui` | | Hands `config.local.json`, `can_logs/` and friends back to intp |

Managing it:

```bash
sudo cp wheel-control.service /etc/systemd/system/     # install / update
sudo systemctl daemon-reload
sudo systemctl enable --now wheel-control              # start now and at every boot
systemctl status wheel-control                         # is it running?
journalctl -u wheel-control -f                         # live log (same lines as the GUI event log)
sudo systemctl restart wheel-control
sudo systemctl stop wheel-control                      # BEFORE running main.py by hand
```

> **Only one copy may run.** Two copies fight over port 8080 **and** the CAN
> bus. Always `sudo systemctl stop wheel-control` before starting `main.py`
> yourself, and before starting the ROS 2 drivetrain on real CAN.

### 5.4 Running by hand (for development)

```bash
sudo systemctl stop wheel-control
cd ~/Documents/steadywin-swerve-drive-control-system/wheel_control_gui
python3 main.py
```

If `can0` needs changing (it is down, has the wrong bitrate, or has a wrong
one-shot setting), the pre-flight asks for your sudo password **once**. Press
Ctrl+C to skip; the server still starts and prints the commands to fix it
yourself. After that, nothing ever prompts again (`sudo -n` is used
everywhere).

The GUI files (`rover/web/*`) are read on **every request**. If you edit
`app.js`, `index.html` or `style.css`, just refresh the browser; no restart is
needed. Python changes do need a restart.

---

## 6. Command-line reference

`python3 main.py [options]`

| Option | Default | Effect |
|---|---|---|
| `--sim` | off | Simulated rover, no hardware. |
| `--backend {can,sim,ros2_control}` | `can` | `can`: own `can0`. `sim`: same as `--sim`. `ros2_control`: drive through controller_manager / steadywin_hardware (see §16). |
| `--attach` | off | ros2_control: the drivetrain is already running (e.g. `real_bringup`). Do not start or stop it. |
| `--mock-hardware` | off | ros2_control: start the drivetrain on mock_components (no motors, no CAN). |
| `--channel NAME` | from config (`can0`) | SocketCAN interface, for this run only. |
| `--bitrate N` | from config (1000000) | CAN bitrate, for this run only. |
| `--bring-up-can` | off | Force (re)configuring the link before connecting. Exits with code 1 if the link is still not up. |
| `--config PATH` | `config.local.json` next to `main.py` | Use a different config file. |
| `--host` / `--port` | `0.0.0.0` / `8080` | Where the web server listens. |
| `--no-connect` | off | Start the server without opening the bus (press Connect later). |
| `--auto-home` | **off** | Run Set Home on connect. **Dangerous**: it re-zeroes the steering wherever the wheels are sitting at every connect. |
| `--no-rc` | off | Do not read the MAVLink RC link this run. |
| `--rc-port SRC` | from config | A serial port, or `udp:host:port` / `udpin:` / `udpout:` / `tcp:`. |
| `--ask-sudo` | off | Ask for sudo up front even if the link is fine, so the GUI's CAN buttons work later. |
| `--no-sudo` | off | Never ask for sudo. Only report problems and the commands that fix them. |
| `--self-test` | – | Run all checks against the simulator, then exit with 0 (pass) or 1 (fail). |
| `--rc`, `--no-auto-home` | – | Hidden. Accepted only so old command lines still work. |

Useful combinations:

```bash
python3 main.py --sim --no-connect                    # GUI only, press Connect yourself
python3 main.py --sim --rc-port udp:127.0.0.1:14550   # sim motors + real RC over UDP
python3 main.py --channel can1 --bring-up-can         # a different adapter, forced setup
python3 main.py --backend ros2_control --mock-hardware
```

---

## 7. Your first drive, step by step

**Safety first:** for a first session, put the rover **on stands** with the
wheels off the ground. Keep a hand near the physical kill switch.

> **Auto-start is on for this rover** (`safety.auto_start`). The first time
> all 8 motors answer after the server starts, whether at boot or when you
> switch the motors on later, the server runs **Connect → Set Home → Enable**
> by itself. The rover is **armed** within a couple of seconds of power-up, and
> the wheels' position at that moment becomes 0°. So **park the wheels straight
> before powering up**, and expect a live rover (and a live RC handset).
> Steps 4–7 below are then already done for you. Turn it off in
> `Setup → Safety → First power-up` if you want to do them by hand.

1. **Power the motors** (kill switch on).
2. **Open the GUI** at `http://<jetson-ip>:8080`. The header shows pills such
   as `can0 @ 1000000 bps · ERROR-ACTIVE`, `disabled`, `homed` or `NOT HOMED`,
   and `wd ok`.
3. **Check telemetry.** All 8 rows in the telemetry table should be bright
   (online), with sensible voltages. A dimmed row means that motor is not
   answering.
4. **If you powered the motors after the server started, press Connect.** The
   drivers forget their tuning (PID gains, limits) on every power cycle.
   Connect clears faults and re-pushes every volatile parameter.
5. **Homing.** If the pill says `homed`, the drivers' stored zero is trusted
   (`safety.trust_driver_home`). If it says `NOT HOMED` or `RE-HOME …`, align
   all four wheels **straight ahead by hand/eye** and press
   **Set Home (zero here)**. See §12.
6. **Pick a mode.** Click **Swerve** (or press `1`).
7. **Enable.** Click **Enable** in the header (or press **Enter**). The pill
   turns to `ENABLED`.
8. **Drive with the keyboard.** Click an empty part of the page first, so no
   input box has focus. Then:
   - `W`/`S` forward/back, `A`/`D` strafe, `Q`/`E` rotate
   - `Shift` boost, `Space` brake, `C` stop, `X` E-STOP
   - `-` / `=` lower or raise the speed scale (starts at 60%)
9. **Stop.** Release the keys, press `C`, or click **Disable**. In an
   emergency, press `X` or **E-STOP**, or hit the physical kill switch.

> The on-screen XY pad and speed sliders in the Drive view currently do not
> drive the rover (see §21). Use the keyboard, a gamepad or the RC handset.

---

## 8. The web GUI, screen by screen

The page has a **header** and four **views** (tabs): **Drive**,
**Test bench**, **Setup**, and **ROS 2** (visible only on the ros2_control
backend).

Switching view or mode always calls "stop all" first, so the rover stops. The
server's mode follows the view: opening the Test bench puts the server in
`test` mode.

### 8.1 Header

**Buttons**

| Button | Does | Confirm? |
|---|---|---|
| **Connect** | `POST /api/connect`: (re)opens the bus, clears faults, reads the drivers, re-pushes all parameters, captures unset gains | no |
| **Explore** | (ROS 2 only) start/stop frontier exploration with Nav2 | no |
| **Enable / Disable** | Arms or disarms the rover | no |
| **E-STOP / CLEAR E-STOP** | Latches or clears the emergency stop | no |

**Status pills**

| Pill | Values and meaning |
|---|---|
| Bus | `<bus> · <state>` (e.g. `ERROR-ACTIVE`, `SIM`, `ROS2_CONTROL`). `bus offline` in red means not connected. |
| Enabled | `ENABLED` / `disabled` |
| Homed | `homed` / `NOT HOMED` (warn) / `RE-HOME FL,…` (red: a wheel faulted since its last home) |
| Ready | `aligned` / `slewing` / `centring` / `braking` |
| Watchdog | `wd ok` / `wd tripped` (no drive command within 600 ms) |
| Scale | e.g. `60%`, plus ` BOOST` / ` SLOW` when active |
| Pad | `pad <name>` / `no pad` |
| RC | `RC DRIVING · N Hz` / `rc off` / `rc no signal` / `rc <state>` |
| Saved | `autosave`, flashing `saved` after each config write |
| TXQ | `txq N`. **`TXQ N · FIX`** in red means the transmit queue is too short; click it to fix. Hidden in sim. |
| ROS | (ROS 2 only) `ros2_control · <hw state> · owner <owner>` |

### 8.2 Drive view

It has three columns.

**Left column: modes and actions**

- **Mode tabs:** Swerve · Acker · Crab · Spin · Diff · Manual, each with its
  own pane (see §9).
- **Key hint line:** the keys bound for the current mode.
- **RC banner** (orange): "RC IN CONTROL — the handset is driving…". While it
  shows, GUI drive inputs are ignored.
- **Drift banner:** appears when a steering motor faulted since its last home.
  It has two buttons: **Set Home now** and **Acknowledge, don't re-home**.
  While motors are missing or recovering, it shows that status instead.
- **Button rows:**

| Button | Does |
|---|---|
| **Set Home (zero here)** | Asks for confirmation, then writes the current wheel positions as 0° into every steering driver's flash. Disables the rover. |
| **Recentre (sweep to 0°)** | A smooth, rate-limited sweep of every module to straight. |
| **Steer → Home** | Tells the drivers to go to their stored zero at *their own* speed (not rate-limited by the server). |
| **Clear Faults** | `0xAF` to all 8 motors. |
| **Recover** | Disable → (Set Home) → Connect → Enable, as one sequence. |
| **Stop** | Zeroes the command and stops bench motion. |
| **Brake (hold)** | Intended to hold the brake. Use the Space key instead (see §21). |

**Centre column: telemetry**

The telemetry table has one row per wheel. A row is dimmed if either of its
motors is offline.

| Column | Meaning |
|---|---|
| Steer ° / Cmd ° / Err ° | Measured angle, commanded angle, and the difference |
| Mir | `↺` when the module is mirrored (steered to the opposite direction, driving backwards) |
| Drive rpm / Cmd rpm | Measured and commanded wheel rpm |
| Iq A | Motor current |
| Volt | Bus voltage |
| °C | Hotter of the two motors |
| Mode | Driver run modes, steer/drive: OFF, VOLT, IQ, SPD, POS |
| Fault | Fault names in red: voltage, current, temperature, encoder, hardware, software |

The meta line above the table reads, for example,
`50 Hz · rx N · tx err N · queue full xN · dropped N · TX PAUSED · one-shot · txqueuelen N · wheel ceiling X m/s`.

Below the table is the **Event log**: the last 300 lines, coloured info
(grey), warn (orange) and error (red). It is the same text the server prints
to the terminal or journal.

**Right column: wheel orientation**

A top-down drawing. Each module shows its **measured** angle (solid), its
**commanded** angle (dashed), and a **drive speed** bar. It is cyan when
mirrored and red when faulted. An orange dot marks the instant centre of
rotation.

### 8.3 Test bench view

The bench exercises **individual motors**, with the rover on stands. **Nothing
moves unless it is armed**, and anything not armed holds its steering angle
with its drive at zero.

- **Master bar:** Arm steer All/None, Arm drive All/None, "All wheels to"
  −90/−45/0/45/90°, a Drive **Speed | Torque** switch, and **STOP ALL**.
- **Four wheel cards (FL FR / RL RR):**
  - Online dots for steer and drive.
  - The **steer** checkbox arms steering. The slider and number box set the
    angle; moving either auto-arms. Quick buttons: −90…90° and **home**.
  - The **drive** checkbox arms the drive. The slider sets rpm (or amps in
    Torque mode); moving it auto-arms. Quick buttons: −50/−25/0/25/50% and
    **stop**.
- **Routines** run on whatever is armed:
  - **Steer sweep:** a triangle wave between ±amplitude.
  - **Steer step:** a square wave between ±amplitude.
  - **Drive ramp:** a triangle 0 → rpm → 0.
  - **Drive pulse:** +rpm, pause, −rpm, pause.

  Parameters: Sweep ±°, Test rpm, Period s, Cycles (0 = forever). **Stop
  routine** hands control back to the sliders.
- **Selected wheel panel** (click a wheel in the drawing):
  - **Settings:** steer/drive CAN id, trim, speed scale, travel limits, wheel
    radius, invert steer/drive.
  - **Actions:** **Set home here** (with confirmation), Go home, Clear faults,
    Read driver, Push steer/drive params, and **Free steer/drive motor**
    (disable just that one).
- **Steering and Drive group settings:** limits, ramps, current, accel, gear,
  brake mode, **Push to motors**.

Bench keyboard: `A`/`D` jog the selected wheel's angle, `W`/`S` set its drive
speed (if drive is armed), and `[` / `]` select the wheel.

> The bench drive speed set by `W`/`S` is **not reset when you release the
> key**. The wheel keeps spinning at the last value until you press stop,
> **STOP ALL**, `C`, or leave the page.

The bench status line tells you plainly if the rover is DISABLED: "nothing
will move until you press Enable".

### 8.4 Setup view

The title reads: "every change is applied and written to config.local.json as
you make it".

- **CAN Up / CAN Down:** OS-level `ip link` control. CAN Down E-STOPs first and
  asks for confirmation. Both are disabled in sim and in ros2_control.
- **Sub-tabs:** Geometry, Motion, Steering, Drive, Per-wheel,
  CAN & protocol, Safety, Controls. Every field is described in §14.
- **How editing works:** a field gets a cyan border while you type. It is sent
  on **change** (Enter or leaving the field), never per keystroke, and then
  autosaved. If a CAN id or bus setting changed, the log says
  "press Connect to re-open the bus with them".
- **Bottom buttons:**
  - **Re-apply all:** re-send every visible field.
  - **Push to motors:** re-send volatile driver parameters over CAN.
  - **Read Kp/Ki:** ask every driver for its gains.
  - **Save to disk** / **Reload from disk**.
  - **Reset section:** built-in defaults for this tab. It is **not saved**
    until you press Save to disk, but beware that autosave may save it
    anyway (see §21).
- **Steering / Drive tabs:** **Push … params** and **Capture current gains**
  (adopts the drivers' live Kp/Ki for any gain you never set; see §12.5).
- **CAN & protocol tab:**
  - **Bus logger:** Start / Stop / Download trace.
  - **Transmit queue:** **Fix now**, **Recover bus**, **One-shot ON/off**.
  - **"Who is talking":** frames per second per CAN id, which is the jam
    detector.
  - All protocol command codes, editable in hex.
- **Controls tab:** remap everything:
  - Keyboard: click a chip to unbind it, or click **+** and press a key.
  - Gamepad axes and buttons, with **Learn**.
  - RC handset link settings, **Reconnect RC link**, RC axes (with Learn and
    **Centre**), RC switch windows (Learn), and live bars for all 16 RC
    channels and the gamepad.

### 8.5 ROS 2 view

This view appears only with `--backend ros2_control`. See §16.

---

## 9. Drive modes explained

In every mode the server turns your command into a **steering angle and a
wheel speed per module**. Modes 1–5 can be cycled with **Tab** (next) or the
gamepad D-pad; Manual is not in the cycle.

| # | Mode | Key | What the rover does | Inputs used |
|---|---|---|---|---|
| 1 | **Swerve** | `1` | Drive forward and strafe sideways in any direction, and bend the path into an arc with yaw. Each module is solved independently. Yaw is scaled by translation speed (tightest arc `motion.swerve_min_turn_radius_m`, 0 = Ackermann's tightest four-wheel-steer turn), so swerve never turns on the spot — use Spin for that. Yaw with no translation aims the wheels into the arc straight away (wheels stopped, Ackermann style); driving then rolls along it. Yaw only acts while travelling within ±30° of forward/backward (`motion.swerve_yaw_window_deg`), fading to nothing over the next 15° (`swerve_yaw_fade_deg`): strafing sideways, yaw is ignored. | vx (W/S), vy (A/D), ω (Q/E) |
| 2 | **Ackermann** ("Acker") | `2` | Car-like steering. All wheels aim at one turning centre. The steering self-centres when released. | speed (W/S), steering angle (A/D or stick) |
| 3 | **Crab** | `3` | All four wheels at the same angle and speed: the rover slides without turning. The heading snaps to **0° or ±90°** only (`crab_snap_deg` = 90). Entering crab sets the heading to 90°, so the wheels turn sideways at once, ready to strafe. | speed (W/S), heading (A/D) |
| 4 | **Spin** | `4` | Rotate on the spot around the wheel centroid. Entering spin aims the wheels into the spin pattern at once (wheels stopped), and they hold it at rest; **R** straightens them until the next spin command. | ω (Q/E, or A/D) |
| 5 | **Differential** ("Diff") | `5` | Skid-steer like a tank: wheels locked straight, left and right sides at different speeds. | vx (W/S), ω (Q/E or A/D) |
| 6 | **Manual** | `6` | Jog each module's steering angle by hand. Drive stays at zero. | per-wheel sliders; A/D jogs the selected wheel; `[` `]` select |
| 7 | **Test** | `7` | The Test bench view (§8.3). | bench controls |

Details that matter:

- **Ackermann rear steer ratio** (`geometry.ackermann_rear_ratio`, slider
  "Rear steer ratio"):
  - `0`: only the front wheels steer; the turning centre is on the rear axle.
    This is the **saved setting on this rover**.
  - `1`: the rear wheels counter-steer equally, which halves the turning
    circle.
- **Ackermann max steer** is 35° at full input. The wheels return to straight
  at 180°/s when nothing is steering (`motion.ackermann_return_deg_s`).
- **Ackermann and crab** command an *angle*, so the wheels turn even at zero
  speed. You can aim first and then drive.
- **Crab heading snapping** is enforced in the kinematics too, so no input
  path (not even a raw API call) can crab at 37°.
- **Spin and differential** accept a sideways push (A/D, or the strafe stick)
  as rotation when the yaw input is idle.

---

## 10. Input devices: keyboard, gamepad, RC handset

### 10.1 How inputs combine

- Every input writes to the **same command**. For each axis, the key pair and
  the gamepad axis are **not added**: whichever has the larger magnitude wins.
- **Final speeds:**
  - vx = forward input × `max_linear_speed_ms` (1.5) × **scale** × slow ×
    boost
  - vy = strafe input × `max_strafe_speed_ms` (1.2) × scale × slow × boost
  - ω = yaw input × `max_yaw_rate_rads` (1.5) × scale × slow. Boost does not
    affect yaw.
- **Boost** multiplies by `boost_multiplier` (2.0) but can never exceed the
  hard safety ceilings (1.5 m/s, 1.5 rad/s). **Slow** multiplies by 0.35 and
  never raises anything. If both are held, boost wins.
- **Scale** (10–100%, in 10% steps) is **one server-side value** shared by
  GUI, gamepad and handset. **Every page load resets it to 60%.**
- Keys do nothing while a text or number field has focus, and nothing in the
  Setup view.
- If the browser window loses focus or the tab is hidden, the GUI stops
  everything on purpose.

### 10.2 Keyboard (saved bindings on this rover)

| Keys | Action |
|---|---|
| `W` / `↑`, `S` / `↓` | forward / back (hold) |
| `A` / `←`, `D` / `→` | strafe left/right **and** steer left/right (the meaning depends on the mode) |
| `Q` / `E` | yaw left / right (hold) |
| `Shift` | boost (hold) |
| `Space` | brake (hold) |
| `C` | stop |
| `X` | E-STOP toggle (latch / clear) |
| `F` | clear faults |
| `Enter` | enable toggle |
| `1`–`6` | swerve, ackermann, crab, spin, differential, manual |
| `7` | Test bench |
| `Tab` | next mode |
| `=` / `-` | scale +10% / −10% |
| `R` | recentre |
| `H` | Steer → Home |
| `]` / `[` | next / previous wheel (manual and bench) |
| `Z` | zero the current angle (bench wheel, manual wheel, ackermann steer, crab heading) |
| `V` | field_toggle: reserved, does nothing |

Unbound but available: `slow`, `mode_prev`, `enable`, `disable`, `set_home`.

Key names are lowercase `KeyboardEvent.key` values (`"w"`, `"arrowup"`,
`"shift"`, `" "`, `"enter"`, `"tab"`). A key can be bound to several actions,
and an action to several keys.

> A **held** key auto-repeats press actions. Holding `X` toggles E-STOP on
> and off, and holding `Enter` toggles Enable repeatedly. Tap them.

### 10.3 Gamepad

- The browser reads the pad with the W3C Gamepad API. **Press a button once**
  after plugging in, or the browser will not expose the pad.
- `Setup → Controls` has a live tester and **Learn** buttons.
- **Axis processing:** invert → deadzone (0.12, rescaled) → expo 0.35
  (`(1−e)v + e·v³`) → × scale → clamp.

Axes (saved config):

| Action | Axis index | Invert |
|---|---|---|
| axis_forward | 1 (left stick Y) | yes |
| axis_strafe | 0 (left stick X) | yes |
| axis_yaw | 2 (right stick X) | no |
| axis_steer | 0 (left stick X) | yes |
| axis_throttle | 1 | yes |

Buttons (saved config, standard mapping):

| Button | Action(s) |
|---|---|
| 0 (A) | brake **and** enable_toggle |
| 1 (B) | estop |
| 2 (X) | recenter |
| 3 (Y) | field_toggle (no-op) |
| 4 (LB) | clear_faults **and** wheel_prev |
| 5 (RB) | wheel_next |
| 8 (Back) | slow **and** stop |
| 9 (Start) | boost |
| 12 / 13 (D-pad ↑/↓) | scale up / down |
| 14 / 15 (D-pad ←/→) | mode prev / next |

> Several saved gamepad buttons carry **two actions**. For example, pressing A
> both brakes and toggles Enable. That is how the file is saved today; review
> it in `Setup → Controls` if it surprises you. The built-in defaults are
> different: brake 0, estop 1, recenter 2, clear_faults 6 (LT), boost 7 (RT),
> stop 8, enable_toggle 9 (Start).

### 10.4 RC handset (SIYI UniRC 7 Pro via Pixhawk)

**Who drives?** When fresh RC frames are arriving and RC is enabled, **the
handset drives**. The GUI's drive inputs are then ignored, and an orange
banner says so. The GUI keeps E-STOP, Enable, mode, scale and the bench. To
drive from the GUI instead:

- switch the handset off, or
- untick **RC input enabled** in `Setup → Controls`, or
- start with `--no-rc`.

If RC frames stop for longer than `rc.stale_ms` (400 ms), control is released
and the command is **zeroed**, not held.

**Mapping happens on the Jetson** (`RcMapper`), the moment each frame lands,
because a round trip through the browser added about 76 ms of lag.

Channels (saved config):

| Channel | Function |
|---|---|
| CH3 (left stick Y) | forward / back (inverted in the saved config) |
| CH4 (left stick X) | strafe |
| CH1 (right stick X) | yaw **and** steering (ackermann/crab) |
| CH2 | free |
| CH5 (6-position knob M1–M6) | mode: 900–1100 swerve · 1100–1300 ackermann · 1300–1500 crab · 1500–1700 spin · 1700–1900 differential · 1900–2100 manual |
| CH7 (1850–2050) | enable toggle |
| CH8 (1850–2050) | clear faults |
| CH9 (1600–2200) | boost |
| CH10 (1600–2200) | slow |
| CH13 (1850–2050) | **Set Home + Connect** |
| CH14 (1850–2050) | recentre |

How RC inputs are read:

- **Sticks:** each half is scaled against its own end point
  (min/mid/max = 1000/1500/2000 µs), then deadzone 0.05 and expo 0.35. An
  off-centre trim still gives full travel both ways.
- **Switches:** a switch is "on" while its channel is inside a window
  `[lo, hi)`. **Press actions fire only on entering the window.** The first
  frame after the link comes up only records where the switches are, so a
  switch already in the "E-STOP" position never fires by itself on reconnect.
- **No signal:** a channel below `rc.pwm_floor` (800 µs) is "no signal", not
  "full reverse".
- **Set Home on the handset** does two things: Set Home, then **Connect**. It
  homes, re-opens the bus and re-pushes every driver parameter. The rover is
  left **disabled**. This is the recommended move after powering the motors
  on.
- **The Test bench is never reachable from the handset.**
- **In Manual mode**, the strafe stick jogs the selected wheel at 90°/s.

RC link diagnostics live in `Setup → Controls`: state, Hz, age, receiver
health, and the live channel bars. A stream below 25 Hz is flagged as
**SLOW STREAM**, because it adds lag.

---

## 11. Safety: how the rover decides whether it may move

### 11.1 The safety chain (every control tick, in order)

1. **E-STOP latched** → send *disable* to all 8 motors. Nothing else runs. It
   stays latched until **Clear E-STOP**, and the rover stays disabled after
   clearing.
2. **Not enabled** → *disable* to all 8, repeated at 5 Hz so a motor powered
   up later is still caught.
3. **Motor lost** (a motor that was answering went silent for more than 1 s) →
   the rover is force-disabled immediately and *disable* keeps going out.
   (`safety.disable_on_motor_loss` is **off** in the saved config, but the
   motor-health tracker force-disables on a *new* loss regardless.)
4. **Watchdog** → no command for 600 ms means drive speeds go to zero.
   Steering angles are held, because an angle is a position, not a velocity.
5. **Brake held** → the chassis command collapses to zero *immediately* (no
   ramp). Drive is held per `drive.brake_mode`: `zero` (0 rpm; the motor can
   still roll on a slope), `can_brake` (`0xCE`, a real holding brake) or
   `disable` (motors cut).
6. **Alignment gate** (`motion.align_gate = both`):
   - each wheel's speed is scaled by cos(steering error), **and**
   - all drive is held at zero until every module is within
     `safety.steer_ready_deg` (8°) of its target.

   So wheels never haul the rover sideways while still turning.

### 11.2 When Enable is refused

The log explains each refusal:

| Log line | Why | Fix |
|---|---|---|
| `enable refused: E-STOP is latched` | E-STOP is on | Clear E-STOP |
| `enable refused: bus is not connected` | No bus open | Connect (and check CAN) |
| `enable refused: steering not homed yet -- no position yet from FL/…` | `require_home` is on and not every steering motor has reported a position | Power / check those motors, or Set Home |
| `enable refused: FL faulted since the last home and their zero is not trusted …` | A steering motor reported an encoder or hardware fault (typically a kill-switch brownout) | Align and **Set Home**, or **Acknowledge** the drift |

On every Enable, each module's commanded angle is re-seated on its
**measured** angle, so arming never starts with a jump.

### 11.3 Homing trust

- `safety.trust_driver_home` (on): the steering drivers keep their zero in
  flash. So if all four steering motors are online and reporting positions,
  the rover counts as **homed** after a reboot, and you do **not** need to
  press Set Home.
- Pressing Set Home "just to get past NOT HOMED" is **harmful**: it rewrites
  the zero to wherever the wheels happen to be standing.
- If a steering motor reports an **encoder (bit 3) or hardware (bit 6)**
  fault, that wheel's zero becomes **untrusted** (`needs_rehome_ack`). Enable
  is then blocked until you Set Home for it or press **Acknowledge, don't
  re-home**.

### 11.4 First power-up: auto-start

With `safety.auto_start` on (the saved setting on this rover), the controller
watches for the **first moment all 8 motors are answering** after the process
starts. That happens at boot if the motors are already powered, or later when
they are switched on. Then, once:

1. waits `safety.recovery_settle_s` (1.0 s),
2. **Connect**: clear faults, re-read the drivers, re-push every volatile
   parameter,
3. **Set Home**: the current wheel positions become 0° (written to flash),
4. **Enable**.

Log lines: `all 8 motors answering -- auto-start: connect -> set home -> enable`
… `auto-start: connected, homed and enabled`.

- It never runs while E-STOP is latched
  (`auto-start skipped: E-STOP is latched …`).
- It runs only once per server start. Later power cuts are handled by the
  kill-switch recovery below.
- It is off in the code defaults (so a fresh config never arms itself). It is
  turned on in this rover's `config.local.json`.

### 11.5 Kill switch and power-cut recovery

The kill switch cuts **motor** power only, so the Jetson and `can0` stay up.
The server handles it like this:

1. **Power cut:** the motors stop answering and are marked offline after 1 s.
   The log shows `motor(s) off the bus: …`. The rover is **disabled at once**
   and the disable frames keep going out, so a driver that boots back up finds
   itself switched off.
2. **Power back:** every missing motor answers again. After
   `safety.recovery_settle_s` (1.0 s in the saved config), and if
   `safety.auto_recover` is on, the recovery runs:
   **disable → Set Home (if `auto_home_on_recover`) → Connect → Enable**.
3. Connect re-pushes the PID gains and limits, which the drivers lose on power
   loss.

> **Important:** with `auto_home_on_recover` on (the saved setting), recovery
> **re-zeroes the steering wherever the wheels stopped**. That is correct only
> if the wheels were straight when the power went. If they were turned, the
> new zero will be wrong. Re-home properly afterwards, or turn that option off
> in `Setup → Safety`.

The **Recover** button runs the same sequence on demand.

### 11.6 Other protections

- **Fault reaction:** when a motor reports a new fault, its commanded angle is
  re-seated on the measured one (for steering) or its target is zeroed (for
  drive), so it never snaps when the fault clears.
- `safety.estop_on_fault` (off by default) latches E-STOP on any driver fault.
- **Hard ceilings:** `safety.max_body_speed_ms` (1.5) and
  `max_body_omega_rads` (1.5) clamp every command, whatever its source.
- **Watchdog:** the browser sends a command every 50 ms, which keeps it fed.
  If you close the tab or lose WiFi, the rover stops within 600 ms.
- **Shutdown:** stopping the server (Ctrl+C or `systemctl stop`) E-STOPs and
  disables every motor.

---

## 12. Homing and calibration

### 12.1 What "home" is

Each steering driver stores one number in flash: the encoder position that
means 0°. **Set Home** (`0xB1`) stores "right now" as 0°. It survives power
cycles. It is the **only** parameter the drivers persist; everything else is
volatile.

### 12.2 Homing all four wheels

1. Put the rover on flat ground or stands.
2. Disable (Set Home disables automatically anyway).
3. **Align every wheel straight ahead**: parallel to the chassis, rolling
   forward. Use a straight edge if you can.
4. Press **Set Home (zero here)** and confirm (or use the RC CH13 switch).
5. Check the telemetry: all Steer ° readings should be about 0.
6. Enable. Drive straight forward slowly and confirm the rover tracks
   straight.

### 12.3 Homing one wheel

`Test bench` → click the wheel → **Set home here**. Or use the API:
`POST /api/home {"wheel": "FL"}`.

### 12.4 Fine alignment without re-homing

Use **trim** (`Per-wheel → Trim °`, or `steer.trim_deg`). A software offset
added to every commanded angle takes out the last degree or two.

### 12.5 Tuning and "the rover is stiff and jerky after the kill switch"

- Driver PID gains and limits are **volatile**. The server re-pushes them on
  every Connect (`push_all_params`), individually per CAN id, never
  broadcast.
- A gain of **0 in the config means "leave the driver's own value alone"**. It
  is not written.
- The steering position-loop **Ki is 0.0001** on this rover. The firmware
  default of 0.5 makes the steering hunt and shake. **Do not set it to exactly
  0**, because 0 means "keep the driver's value", and the 0.5 would come back
  after a power cycle.
- **Capture current gains:** for any gain still at 0 (never set), adopt the
  driver's live value as the config value. After that it is actively restored
  on every connect. This runs automatically on every Connect too, and it
  never overwrites a value you set.

Saved gains on this rover:

| | pos_kp | pos_ki | spd_kp | spd_ki |
|---|---|---|---|---|
| Steer | 1.0 | 0.0001 | 0.5 | 0.005 |
| Drive | 1.0 | 0.5 | 0.5 | 0.005 |

### 12.6 Checking steering direction and scale

The following all use the **Test bench**:

- Arm one wheel's steer and command +45°. The wheel should turn **left**
  (counter-clockwise seen from above), because positive angle means left. If
  it goes right, tick **Invert steer** for that wheel.
- Measure that the actual angle equals the command. If a 45° command gives
  1.25°, the driver is reporting motor-side counts: set `steer.gear_ratio` to
  36.
- Arm one wheel's drive at +25% with the module at 0°. The wheel should roll
  the rover **forward**. If not, flip **Invert drive**.

---

## 13. Inside the controller: kinematics and control law

This section is for people changing the code or tuning the feel.

### 13.1 Geometry

Module positions in the body frame (x forward, y left). With
`use_module_positions` off, they come from the wheelbase L = 0.60 m and the
track W = 0.50 m:

```
        FL (+L/2, +W/2)      FR (+L/2, -W/2)
        RL (-L/2, +W/2)      RR (-L/2, -W/2)
```

Wheel radius is 0.11 m (per-wheel override possible).

### 13.2 Per-tick pipeline (`controller._control_step`)

1. **Slew the chassis command** (`_slew_twist`): each axis ramps to its target
   over `velocity_slew_time_s` (0.35 s from zero to full). The brake collapses
   it instantly; watchdog expiry targets zero.
2. **Idle recentring** (`_update_centering`): if nothing has been commanded
   for `idle_center_delay_s` (0.6 s), the modules sweep back to 0°. Once
   started, the sweep latches and runs all the way to exactly 0. Any real
   command cancels it. The brake and manual mode suppress it.
3. **Solve** (`kinematics.solve`):
   - **Swerve:** first ω is coupled to the translation
     (`swerve_arc_omega`: ω × min(1, |v| / (R_min·ω_max))), so the rotation
     centre stays at least R_min from the body and never falls inside the
     wheels — swerve arcs, it never point-turns. Then each module's velocity
     is v + ω × r.
     - Yaw held with no translation aims the modules for the arc, wheels
       stopped (`swerve_arc_aim`), in the direction last driven (forward once
       the rover is at rest). The angles are those the arc's first crawl
       uses, so pulling away does not re-steer.
     - ω is also faded by the travel direction (`swerve_yaw_window`): full
       within `swerve_yaw_window_deg` of fore/aft, linear to zero across
       `swerve_yaw_fade_deg`, none beyond. 90 restores yaw in every direction.
     - If any module would exceed the ceiling, *all* are scaled by one factor,
       so the motion keeps its shape.
     - A module barely moving holds its last **commanded** angle instead of
       chasing `atan2` noise.
   - **Ackermann:** one instant centre of rotation is placed by the rear ratio
     k (`centre_x = half_wb·(k−1)/(1+k)`). Each wheel is aimed perpendicular
     to its line to that centre, and its speed is ω projected onto its
     heading.
   - **Crab:** snap the heading, then use the same angle and speed on every
     wheel.
   - **Spin:** swerve with (0, 0, ω) about the wheel centroid.
   - **Differential:** speeds = vx − ω·y, angles 0, desaturated.
4. **Desaturate against the motors** (`desaturate_rpm`): if any wheel would
   exceed `drive.limits.max_speed_rpm`, scale them all.
5. **Mirror resolution** (`_resolve_into_range`), for swerve and spin only:
   - Each travel direction can be reached by steering to it, or to its mirror
     (±180°) and driving backwards. With ±90° travel, usually only one is
     reachable.
   - When both are reachable, the module takes whichever needs less steering.
     It keeps its current choice within `hysteresis_deg` (6°), so it doesn't
     chatter.
   - Ackermann, crab, differential and centring are **never** mirrored: they
     command literal angles.
6. **Steering slew** (`_slew_steer`): the target angle moves like a real
   actuator:
   - top rate `max_rate_deg_s` (240°/s) and acceleration `accel_deg_s2`
     (720°/s²);
   - it decelerates into the target using the discrete-time stopping curve,
     so it lands gently without overshoot.
7. **Alignment gate** (`_commit`): cos(error) scaling plus the hard 8° gate
   (see §11.1).
8. **Transmit** (`_should_transmit`):
   - A changed value goes out immediately.
   - An unchanged value (within 0.05° / 0.5 rpm) is refreshed at 20 Hz.
   - A silent motor is probed at 2 Hz instead of being hammered at 50 Hz.
     This is what prevents ENOBUFS storms.

### 13.3 Angle ↔ counts

```
counts_per_deg = counts_per_rev (16384) × steer.gear_ratio (1) / 360
commanded counts = round( (angle + trim) × (invert ? −1 : 1) × counts_per_deg )
```

### 13.4 Speed ↔ rpm

```
rpm = speed_ms / (2π·r) × 60 × drive.gear_ratio × speed_scale[wheel]   (sign flipped if drive.invert)
```

The **wheel ceiling** shown in the telemetry meta line is the slowest wheel's
`max_speed_rpm` converted to m/s. With 200 rpm and r = 0.11 m, that is about
2.3 m/s.

---

## 14. Configuration reference (`config.local.json`)

- **Where it lives:** the whole rover is one JSON tree in
  `wheel_control_gui/config.local.json`.
- **Loading:** it is read at start-up, and a broken file is ignored with a
  warning. Keys missing from the file take the built-in defaults from
  `rover/config.py`.
- **Editing:** the GUI edits it live (`PATCH /api/config` with a *partial*
  tree), and `autosave` writes it back about 0.4 s later.
- **Tip:** edit it through the GUI. If you hand-edit the file, stop the server
  first, or use **Reload from disk**, because autosave will overwrite your
  edit otherwise.

A patch only touches what it names. For example,
`{"steer": {"ids": {"FL": 11}}}` changes one id and nothing else. Lists (key
bindings) are replaced wholesale.

### 14.1 `geometry`

| Key | Saved | Meaning |
|---|---|---|
| `wheelbase_m` / `track_m` | 0.60 / 0.50 | Front–rear and left–right wheel spacing |
| `wheel_radius_m` | 0.11 | Rolling radius |
| `use_module_positions`, `module_x`, `module_y` | false | Explicit per-module positions instead of a rectangle |
| `wheel_radius_override` | 0 (none) | Per-wheel radius (0 = use the global value) |
| `scrub_radius_m` | 0.077 | Display only |
| `ackermann_max_steer_deg` | 35 | Steer angle at full input |
| `ackermann_rear_ratio` | **0.0** | 0 = front-only steering, 1 = full counter-steer |
| `spin_about_centroid` | true | Spin pivot is the wheel centroid (not the body origin) |

### 14.2 `steer` and `drive`

| Key | Steer (saved) | Drive (saved) | Meaning |
|---|---|---|---|
| `ids` | FL5 FR6 RL7 RR8 | FL3 FR4 RL2 RR1 | CAN ids |
| `invert` | all false | FL, RL true | Mounting sign |
| `trim_deg` | 0 | – | Steering trim |
| `speed_scale` | – | 1.0 | Per-wheel rpm multiplier |
| `limit_deg`, `min_deg`, `max_deg` | ±90, 0/0 | – | Travel. Per-wheel min/max of 0/0 means use ±limit. |
| `max_rate_deg_s`, `accel_deg_s2` | 240, 720 | – | Steering slew |
| `hysteresis_deg`, `allow_mirror` | 6, true | – | Mirroring |
| `counts_per_rev`, `gear_ratio` | 16384, 1 | –, 1 | Encoder scaling / extra reduction |
| `brake_mode` | – | `zero` | `zero` / `can_brake` / `disable` |
| `limits.max_speed_rpm` | 100 | 200 | |
| `limits.max_iq_A` / `peak_iq_A` | 5 / 20.05 | 10 / 56.01 | Current limit (clamped to the datasheet peak) |
| `limits.accel_rpm_s` | 400 | 100 | `0xB5`, speed mode |
| `limits.pos_max_speed_rpm` | 60 | 100 | `0xB2`, position mode |
| `limits.iq_ramp_A_s` | 0 | 0 | `0xB4` (0 = don't write) |
| `limits.pos_kp/pos_ki/spd_kp/spd_ki` | see §12.5 | see §12.5 | 0 = leave the driver's value |

### 14.3 `motion`

| Key | Saved | Meaning |
|---|---|---|
| `max_linear_speed_ms` / `max_strafe_speed_ms` / `max_yaw_rate_rads` | 1.5 / 1.2 / 1.5 | Full-stick speeds at 100% scale |
| `boost_multiplier` / `slow_multiplier` | 2.0 / 0.35 | |
| `velocity_slew_time_s` | 0.35 | 0 → full ramp time (0 = off) |
| `steer_hold_threshold_ms` | 0.02 | Below this chassis speed, hold angles |
| `idle_center_delay_s` | 0.6 | Auto-recentre after idle (0 = off) |
| `centered_tolerance_deg` | 1.5 | Don't start a sweep if already this close |
| `ackermann_return_deg_s` | 180 | Ackermann self-centring rate (0 = hold) |
| `swerve_min_turn_radius_m` | 0 | Swerve's tightest arc (0 = Ackermann's tightest four-wheel-steer turn) |
| `swerve_yaw_window_deg` / `swerve_yaw_fade_deg` | 30 / 15 | Swerve yaw acts only within this band of fore/aft, fading out over the next band (90 = every direction) |
| `align_gate` | `both` | `cosine` / `hard` / `both` / `none` |
| `crab_snap_deg` | 90 | 90 = four-way, 45 = with diagonals, 0 = continuous |

### 14.4 `safety`

| Key | Saved | Meaning |
|---|---|---|
| `watchdog_ms` | 600 | Command timeout |
| `steer_ready_deg` | 8 | Hard alignment gate |
| `max_body_speed_ms` / `max_body_omega_rads` | 1.5 / 1.5 | Absolute ceilings |
| `require_home` | true | Refuse Enable until homed |
| `trust_driver_home` | true | Online steering motors count as homed |
| `disable_on_motor_loss` | **false** | Disable while any motor is missing |
| `auto_recover` / `auto_home_on_recover` | true / true | Kill-switch recovery (§11.5) |
| `recovery_settle_s` | 1.0 | Wait after motors reappear (also used by auto-start) |
| `auto_start` | **true** (code default false) | First power-up: connect → set home → enable (§11.4) |
| `estop_on_fault` | false | Latch E-STOP on any driver fault |
| `temp_warn_C`, `temp_trip_C`, `voltage_min_V`, `voltage_max_V` | 70, 0, 0, 0 | Monitoring thresholds (0 = off) |

### 14.5 `can`

| Key | Saved | Meaning |
|---|---|---|
| `channel` / `bitrate` | can0 / 1000000 | |
| `control_hz` / `poll_hz` | 50 / 5 | Control loop / telemetry poll per motor |
| `poll_command` | `status` | `status` (0xAE) / `fast` (0xA4) / `angle` (0xA3) |
| `offline_after_s` | 1.0 | Silence before a motor is marked offline |
| `tx_deadband_deg` / `tx_deadband_rpm` | 0.05 / 0.5 | "Unchanged" thresholds |
| `idle_refresh_hz` / `offline_probe_hz` / `disabled_refresh_hz` | 20 / 2 / 5 | Transmit pacing |
| `tx_queue_target` / `tx_queue_warn_below` | 1000 / 100 | Kernel transmit queue depth |
| `auto_fix_tx_queue` | **false** | Raise the queue automatically on connect (needs passwordless sudo) |
| `one_shot` | false | CAN one-shot mode (see §15.4) |
| `tx_drop_on_full` / `tx_backoff_ms` / `tx_max_fps` | true / 200 / 0 | Full-queue handling |
| `protocol.*` | see §15.2 | Command codes (hex in the GUI, decimal in the JSON) |
| `log_enabled` / `log_dir` | false / `can_logs` | candump trace |

### 14.6 `rc`

| Key | Saved | Meaning |
|---|---|---|
| `enabled` | true (forced by the CLI unless `--no-rc`) | |
| `port` / `baud` | Pixhawk by-id path / 921600 | |
| `udp` | "" | e.g. `udp:127.0.0.1:14550` (wins over the port) |
| `stream_hz` | 50 | Rate requested from the autopilot |
| `stale_ms` | 400 | RC older than this stops driving |
| `pwm_floor` | 800 | Below this = no signal |

### 14.7 `bindings`

- `keyboard`, `buttons`, `axes`, `gamepad_enabled`, `gamepad_index`,
  `rc_enabled`, `rc_axes`, `rc_buttons`: see §10.
- **New actions:** an action added in a later code version gets its default
  binding automatically if your saved list for it is empty
  (`adopt_new_bindings`).

### 14.8 `autosave`

On by default. Every change is written to disk. Turn it off in
`Setup → Safety` if you want to experiment and then **Save to disk**
deliberately.

---

## 15. The CAN bus and the motor protocol

### 15.1 Frame format

The motors use the SteadyWin **Custom CAN Protocol Rev.3.07b0**
(`can/Custom_CAN_Protocol_V3_07b0_EN.pdf`).

- Standard 11-bit ids, 1 Mbit/s, little-endian values.
- **Master → motor:** id = `0x100 | Dev_addr` (the `tx_id_flag`), so the
  server's own frames are easy to tell apart.
- **Motor → master:** id = `Dev_addr`.
- Data byte 0 is the command code, and the rest is the payload.
- **Nothing is ever broadcast to 0x00.** Steer and drive are different motor
  models, and a broadcast tuning write would push steering gains onto the
  drive motors.

Examples:

```
103#C1 10 27 00 00      → id 3 (FL drive): speed 100.00 rpm (10000 = 0x2710, units 0.01 rpm)
105#C2 00 10 00 00      → id 5 (FL steer): absolute position 4096 counts (= 90°)
005#AE ...              ← reply from id 5 to a status read
```

### 15.2 Command codes

| Code | Name | Payload / reply |
|---|---|---|
| `0x00` | reset | `00 FF 00 FF 00 FF 00 FF`, no reply |
| `0xA0` | read version | |
| `0xA1` / `0xA2` / `0xA3` | read Iq / speed / angle | angle reply: u16 single-turn + i32 multi-turn counts |
| `0xA4` | read fast | temp, Iq (0.001 A), speed (0.01 rpm), single-turn angle |
| `0xAE` | read status | voltage (0.01 V), bus current (0.01 A), temp, run mode, fault byte |
| `0xAF` | clear faults | |
| `0xB0` | read motor info | pole pairs, torque constant (float), gear ratio |
| `0xB1` | **set home** (persisted to flash) | |
| `0xB2` | position-mode max speed | u32, 0.01 rpm |
| `0xB3` | max Iq | u32, 0.001 A |
| `0xB4` | Iq ramp | u32, 0.001 A/s |
| `0xB5` | acceleration | u32, 0.01 rpm/s |
| `0xB6`–`0xB9` | pos Kp, pos Ki, spd Kp, spd Ki | float32 |
| `0xC0` | torque | i32, 0.001 A |
| `0xC1` | speed | i32, 0.01 rpm |
| `0xC2` / `0xC3` | absolute / relative position | i32 counts |
| `0xC4` | go home | |
| `0xCE` | brake | `01` on / `00` off |
| `0xCF` | disable (free) | reply = status |
| `0xBA` | set Dev_addr | not used by the server (see §19.3) |

Run modes: 0 OFF, 1 VOLT, 2 IQ, 3 SPD, 4 POS.

Fault bits: 0 voltage, 1 current, 2 temperature, 3 encoder, 6 hardware,
7 software.

The command codes are editable in `Setup → CAN & protocol`, in case a firmware
revision moves them.

### 15.3 The link at start-up (pre-flight)

When not in sim or ROS mode, `main.py` checks `ip -details link show can0`:

- **Missing interface:**
  `!! can0 does not exist -- CAN driver not loaded, or the wrong --channel.`
  The server still starts. Press Connect when the interface exists.
- **Link fine:** `ok -- up @ 1000000 bps`.
- **Needs changing** (down, wrong bitrate, one-shot mismatch, or queue under
  100): asks for sudo once, then runs:

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000 restart-ms 100 one-shot off
sudo ip link set can0 txqueuelen 1000
sudo ip link set can0 up
```

If you skip it (Ctrl+C, or `--no-sudo`), the pre-flight prints exactly those
commands for you to run. Under the systemd service it runs as root, so it
just fixes the link.

### 15.4 ENOBUFS, "No buffer space available"

**Why it happens:** every CAN frame must be acknowledged by a receiver. When
motor power is cut, nobody acknowledges, and the CAN controller retransmits
forever. The kernel's transmit queue fills (the SocketCAN default is only 10
frames), and every write fails with error 105.

**What the server already does:**

- It probes silent motors slowly and refreshes unchanged commands at 20 Hz.
- It drops frames on a full queue instead of raising errors.
- It pauses transmitting for 200 ms after a full queue.
- It logs one useful line every few seconds instead of hundreds.

**What you can do, in order:**

1. **Check motor power and wiring.** This is almost always the real cause.
2. **Fix now:** raise `txqueuelen` to 1000 live (or click the red `TXQ` pill).
3. **One-shot ON:** the controller tries each frame once and drops it if
   unacknowledged. The queue can then never back up. Every command is resent
   next tick anyway. The link cycles, E-STOP is triggered, and the rover comes
   back disabled.
4. **Recover bus:** E-STOP, restart the controller, rebuild the link from
   config, reconnect. Use it after a bus-off.

### 15.5 Jam detection: one node flooding the bus

The rx thread counts frames per id. Anything sending **≥ 300 frames/s** is
named in the log:

```
id 7 (RL steer) is flooding the bus at 2,400 frames/s -- nothing else can get a frame out. Power-cycle that node or unplug it from the bus.
```

A bigger queue cannot fix this. `Setup → CAN & protocol → Who is talking`
shows the live rate per id.

### 15.6 Bus logging (candump format)

`Setup → CAN & protocol → Bus logger → Start logging` (or set
`can.log_enabled` to log on every Connect). Each session writes a new file:
`wheel_control_gui/can_logs/candump-YYYYmmdd-HHMMSS.log`. Lines look like:

```
(1790758032.049191) can0 102#AE
```

Download it from the GUI (`GET /api/can/log/download`), then replay or inspect
it with `canplayer -I file.log` or any candump tool. Both directions are
logged: frames with id ≥ 0x100 are the server's; the others are motor replies.

### 15.7 Handy `ip` / can-utils commands

```bash
ip -details -statistics link show can0     # state (ERROR-ACTIVE / ERROR-PASSIVE / BUS-OFF), bitrate, errors
candump can0                               # watch live traffic (install can-utils)
cansend can0 105#AE                        # ask motor 5 for status; the reply appears on id 005
sudo ip link set can0 type can restart     # recover from bus-off
cat /sys/class/net/can0/tx_queue_len       # queue depth
```

---

## 16. The ROS 2 (`ros2_control`) backend

### 16.1 What changes

With `--backend ros2_control`, **this process does not open `can0`**. The
drivetrain is ROS 2: `controller_manager` plus the `steadywin_hardware` plugin,
which owns `can0`, launched from `rover_bringup/drivetrain.launch.py`. The
same GUI, kinematics, safety chain, homing, bench and RC all keep working.
The frames they produce are translated by `RosBus` (`rover/ros2_bus.py`):

| GUI frame | Becomes |
|---|---|
| `0xC2`/`0xC3` position | steering joint command (`/manual_steer_controller/commands`) |
| `0xC1` speed | wheel joint command (`/wheel_velocity_controller/commands`) |
| `0xCF` disable (all motors) | hardware release latch `<hw_node>/estop` (SetBool) |
| `0xB1` set home | `<hw_node>/capture_zero` |
| `0xC4` go home | `<hw_node>/go_home` |
| `0xAF` clear faults | `<hw_node>/clear_faults` |
| `0xB2`, `0xB3`, `0xB5`, `0xB6`–`0xB9` | hardware-node parameters, then `<hw_node>/push_params` |
| reads (`0xAE`, `0xA1`–`0xA4`) | replies synthesised from `/joint_states` + the telemetry topic |
| `0xC0` torque | **not supported** (no effort interface); drive held at 0 |

CAN ids are mapped to joints by parsing `/robot_description`'s
`<ros2_control>` block. If the GUI's ids and the URDF disagree, you get:

```
ros2_control has no joint for CAN id(s) [...] -- GUI ids and ros2_control.xacro disagree
```

### 16.2 The drive owner

The **drive owner** is whoever holds the wheels:

| Owner | Active controllers | Modes | Path |
|---|---|---|---|
| **ros** | `swerve_drive_controller` | swerve, ackermann, crab, spin | GUI inputs → `geometry_msgs/Twist` on `/cmd_vel_web` + `/swerve_drive_controller/set_mode` → twist_mux → controller. Nav2 and `/cmd_vel` drive the same way. |
| **gui** | `manual_steer_controller` + `wheel_velocity_controller` | diff, manual, test | The GUI's own kinematics; joint commands directly |

The owner follows the mode automatically. You can pin it in the ROS 2 view
(**Follow mode / ROS · cmd_vel / GUI · joints**).

In ackermann and crab, the Twist fields carry **angles**: `linear.y` = heading
or rear ratio, `angular.z` = steer. The GUI never sends one until the
controller confirms it is in that mode. When idle it hands the controller back
in swerve mode after 0.25 s, so Nav2's plain velocities work.

### 16.3 twist_mux priorities

These are shown in the ROS 2 view:

| Topic | Priority | Source |
|---|---|---|
| `/cmd_vel_web` | 110 | this GUI |
| `/cmd_vel_joy` | 100 | joystick |
| `/cmd_vel_key` | 90 | keyboard teleop |
| `/cmd_vel` | 50 | scripts, `ros2 topic pub` |
| `/cmd_vel_nav` | 10 | Nav2 |

**Safety stays with the GUI.** While the GUI is disabled or E-STOPped, the
hardware release latch is set, so *no* cmd_vel from anywhere moves a motor.
`/e_stop` (the twist_mux lock) mirrors the GUI's E-STOP and is republished at
1 Hz.

### 16.4 Running it

```bash
sudo systemctl stop wheel-control                        # it owns can0 otherwise
python3 main.py --backend ros2_control                   # starts the drivetrain itself
python3 main.py --backend ros2_control --attach          # drivetrain already running (e.g. real_bringup)
python3 main.py --backend ros2_control --mock-hardware   # no motors, no CAN
```

- **Where it starts:** the GUI launches
  `ros2 launch rover_bringup drivetrain.launch.py can_interface:=can0 use_mock_hardware:=false|true`.
- **Its log:** `~/.local/state/wheel_control_gui/drivetrain.log`.
- **Controller manager already running:** it attaches instead of starting a
  second one.
- **Service conflict:** it refuses to start on real CAN while
  `wheel-control.service` is active.
- **Port:** the `main.py` docstring notes that when started through ROS
  (`ros2 run wheel_control_gui wheel_control_gui`, or real_bringup), the GUI
  listens on **8081**. That entry point lives in the ROS workspace, not in
  this repo.

### 16.5 ROS 2 view contents

- **Drivetrain:**
  - Status rows: controller_manager up, started by, hardware type, hardware
    node, release latch, CAN link state, `wheel-control.service` (red if
    active), controller mode, joint_states Hz, last exit code.
  - Buttons: Start (real CAN) / Start (mock) / Restart / Stop.
  - The live drivetrain log.
- **Drive owner** selector.
- **Frontier exploration** (`rover_exploration`):
  - Needs controller_manager, Nav2 (`navigate_to_pose`) and **Enable**.
  - It switches to swerve and lets go of the wheels, so Nav2 drives.
  - Any GUI, RC or joystick input overrides it (higher mux priority).
  - Disable or E-STOP stops exploration and cancels every Nav2 goal.
  - Log: `~/.local/state/wheel_control_gui/exploration.log`.
- **Controllers** table with Activate / Deactivate, **Hardware components**,
  the **cmd_vel / twist_mux** table (winning input highlighted, e_stop lock
  state), **Joints** (`/joint_states` plus telemetry: online, V, A, °C,
  status), and **Odometry** (`/swerve_drive_controller/odom`).

Test driving through ROS (after Enable):

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
```

---

## 17. HTTP and WebSocket API reference

Everything the GUI does is plain HTTP, so you can script the rover with
`curl`. The base URL is `http://<jetson-ip>:8080`.

### 17.1 WebSocket `/ws`

- **Server → client:** a full state snapshot (`GET /api/state` format, plus
  new `log` entries) roughly every 50 ms.
- **Client → server:** the drive command, sent 20 times a second:
  `{"mode","vx","vy","omega","steer_deg","speed","rear_ratio","heading_deg","boost","brake"}`.
  Bench commands carry `"_test": true`. Each message feeds the watchdog.

### 17.2 REST endpoints

| Method + path | Body | Purpose |
|---|---|---|
| `GET /api/state` | – | Full snapshot |
| `GET /api/config` / `PATCH /api/config` | partial tree | Read / deep-merge config. Reply includes `reconnect_required`, `duplicate_ids`. |
| `POST /api/config/save` / `load` / `reset` | `{section?}` | Persist / reload / defaults |
| `POST /api/config/push` | `{group?: "steer"\|"drive"}` | Re-send driver params |
| `GET /api/meta` | – | Wheels, modes, action lists, defaults |
| `GET /api/log?limit=100` | – | Event log |
| `POST /api/connect` / `disconnect` | `{auto_home?}` | Open/close the bus |
| `POST /api/can/up` / `down` | – | `ip link` up/down (down E-STOPs first) |
| `POST /api/can/fix-queue` | – | txqueuelen → target |
| `POST /api/can/one-shot` | `{on: bool}` | Toggle one-shot (cycles the link) |
| `POST /api/can/recover` | – | Rebuild the link after a jam or bus-off |
| `POST /api/can/log/start` / `stop`, `GET /api/can/log/download` | `{path?}` | candump trace |
| `POST /api/enable` | `{on: bool}` | Enable/disable. Reply `{ok, enabled}`. |
| `POST /api/estop` / `estop/clear` | `{reason?}` | Latch / clear |
| `POST /api/faults/clear` | – | `0xAF` to all |
| `POST /api/faults/acknowledge` | `{wheel?}` | Trust a faulted wheel's zero |
| `POST /api/home` | `{wheel?}` or `{wheels:[…]}` | **Set Home** |
| `POST /api/home/go` | `{wheel?}` | Go Home |
| `POST /api/recenter` | – | Rate-limited sweep to 0 |
| `POST /api/recover` | – | Disable → set home → connect → enable |
| `POST /api/mode` | `{mode}` | swerve, ackermann, crab, spin (or "spot"), differential, manual, test |
| `POST /api/drive` | command fields | Drive (ignored while RC drives) |
| `POST /api/scale` | `{scale: 0.1–1.0}` | Shared scale |
| `POST /api/stop` | – | Zero the command, stop the bench |
| `POST /api/steer/manual` | `{wheel, angle}` | Manual jog |
| `POST /api/test` | bench fields | Bench setpoints (`angle`, `rpm`, `iq`, `steer_on`, `drive_on`, `drive_mode` …) |
| `POST /api/test/routine` | `{kind, amplitude_deg, target_rpm, period_s, cycles}` | steer_sweep, steer_step, drive_ramp, drive_pulse |
| `POST /api/test/routine/stop`, `/api/test/stop` | – | |
| `POST /api/motor` | `{group, wheel, action}` | One motor: disable, clear_faults, stop, brake_on, brake_off, set_home, go_home, read, push_params, reset |
| `POST /api/gains/read` / `gains/capture` | `{group?}` | Read / adopt driver gains |
| `POST /api/rc/reconnect` | – | Re-open the MAVLink link |
| `GET /api/ros`, `GET /api/ros/log`, `POST /api/ros/drivetrain {action, mock?}`, `POST /api/ros/controller {name, activate}`, `POST /api/ros/owner {owner}`, `POST /api/ros/explore {on}`, `GET /api/ros/explore/log` | | ROS 2 backend only (HTTP 409 otherwise) |

### 17.3 Examples

```bash
H=http://localhost:8080
curl -s $H/api/state | python3 -m json.tool | less
curl -s -XPOST $H/api/estop
curl -s -XPOST $H/api/estop/clear
curl -s -XPOST $H/api/enable -H 'content-type: application/json' -d '{"on":true}'
curl -s -XPOST $H/api/mode   -H 'content-type: application/json' -d '{"mode":"swerve"}'
# /api/drive must be repeated faster than every 600 ms or the watchdog zeroes it:
while true; do curl -s -XPOST $H/api/drive -H 'content-type: application/json' \
  -d '{"vx":0.2}' >/dev/null; sleep 0.2; done
curl -s -XPATCH $H/api/config -H 'content-type: application/json' -d '{"motion":{"crab_snap_deg":45}}'
curl -s -XPOST $H/api/motor -H 'content-type: application/json' -d '{"group":"steer","wheel":"FL","action":"read"}'
```

---

## 18. The self-test

```bash
python3 main.py --self-test
```

- **What it runs:** hundreds of checks against the **simulator**, including a
  real HTTP server on a random local port. No hardware is touched, and the
  real `config.local.json` is never written (temp files are used).
- **Output:** one line per check, `PASS  <name>  <detail>` or
  `FAIL  <name>  <detail>`.
- **Result:** it ends with `all checks passed` (exit 0) or
  `N FAILED: [...]` (exit 1). An exception aborts with a traceback.

| Suite | What a failure means |
|---|---|
| kinematics | A solver or geometry regression: the wrong angles or speeds in some mode |
| rover profile | Someone changed the *default* ids or inverts in `config.py` (it checks defaults, not your saved file) |
| control law | Mirroring, slew/overshoot, transmit pacing, ENOBUFS detection or config merge broke |
| rc bindings / rc mapping | Channel defaults, stick maths, switch edges or RC/GUI arbitration broke |
| rc set home, shared scale, one-shot, crab snapping | Those specific features regressed |
| api + simulator | End-to-end server behaviour: connect, modes, centring, brake, bench, re-numbering, autosave, bus load, motor loss, fault resync, drift acknowledge, gain capture, auto-recover, CAN log, E-STOP |

Run it **after every code change** and before taking the rover out.

---

## 19. Debug tools

### 19.1 Built into the GUI

- **Event log:** the first place to look. Every refusal and fault explains
  itself.
- **Telemetry table and the wheel drawing:** compare commanded with measured.
- **Test bench:** one motor at a time, with routines for repeatable traces.
- **Selected wheel → Read driver:** requests status, angle, speed, motor info
  and version from one motor.
- **CAN & protocol:** **Who is talking** (per-id rates), the bus logger, the
  queue tools.
- **Controls:** the live RC channel bars and gamepad tester.

### 19.2 `can/debug scripts/can_scanner.py`: find motors, change an id

This is a Tkinter desktop app. Run it with `python3 can_scanner.py`. **Stop the
wheel-control service first**, and make sure `can0` is already up (the script
does not bring the link up).

- **Auto-scan:** every 1.5 s it sends version (`0xA0`) and status (`0xAE`) to
  the public address `0xFF`, so every motor answers. The table lists Dev_addr,
  protocol, firmware, voltage, temperature, fault and last seen. Rows are
  never removed, so check "Last Seen".
- **Set ID** (`0xBA`):
  1. Enter the old and new ids **in decimal** (1–254).
  2. Isolate the motor, or tick "Force Multi-device Write".
  3. **Power-cycle** the motor afterwards to apply the new id.

  It refuses firmware with a protocol below `0x08`.
- After changing an id, update `Setup → Per-wheel → CAN device ids` and press
  **Connect**.

### 19.3 `can/debug scripts/can_guide.md`

A how-to for changing a driver's address with `0xBA` using can-utils or
python-can. It needs protocol **Rev.3.08b1 or later**, and the new address
takes effect only after a reset (`0x00`) or power cycle. Addresses there are
written in **hex** (`00A#BA0B` = set id 10 → 11).

### 19.4 `can/debug scripts/test_gui.py`: standalone motor test bench

An older, independent Tkinter tool:

- **Run:** `python3 test_gui.py [--channel can0] [--no-auto-init]`
- **CAN setup:** its "Init CAN Bus" runs plain `sudo ip link …` (no
  one-shot).
- **Controls:** two motor groups with W/S/A/D and I/M/J/L, telemetry CSV logs
  in `~/rover_logs/`, and HARD E-STOP (`X`).

> Its built-in id layout (Group A = ids 5–8 as GIM6010, Group B = ids 1–4 with
> FL1 FR2 RL3 RR4) **does not match** this rover's swerve wiring. Treat it as
> a raw per-motor exerciser, and verify directions before trusting it. Never
> run it while the main server is running.

### 19.5 Debugging parts of the code in isolation

```bash
cd wheel_control_gui
python3 -c "from rover.protocol import Protocol; print(Protocol().enc_speed_rpm(100).hex())"   # c110270000
python3 -c "from rover.preflight import read_link; print(read_link('can0'))"
python3 -c "from rover.config import RoverConfig; c=RoverConfig.load(); print(c.steer.ids, c.steer.limits)"
python3 main.py --sim --no-connect
```

### 19.6 Logs at a glance

| What | Where |
|---|---|
| Server log (service) | `journalctl -u wheel-control -f` |
| Server log (manual run) | the terminal; also the GUI event log (`GET /api/log`) |
| CAN traces | `wheel_control_gui/can_logs/candump-*.log` |
| ROS drivetrain | `~/.local/state/wheel_control_gui/drivetrain.log` |
| ROS exploration | `~/.local/state/wheel_control_gui/exploration.log` |
| `test_gui.py` | `~/rover_logs/` |

---

## 20. Troubleshooting

Find your symptom, then work down its list.

### 20.1 The GUI will not load

- Is the server running? Check `systemctl status wheel-control`, or look at
  your terminal.
- Is it the right IP and port? Use `http://<jetson-ip>:8080` (or 8081 when
  started through ROS).
- If you started `main.py` while the service was running, the port is busy.
  Stop one of them.
- If you see `missing dependency: …`, install the packages from §5.1.

### 20.2 "bus offline" / Connect fails

- `bus open failed: can0 -> …`: the interface is missing or down.
  - Run `ip link show can0`.
  - If missing, load the drivers (`sudo modprobe can can_raw mttcan`) or check
    the USB adapter.
  - If down, press **CAN Up**, or restart the service (root fixes it
    automatically).
- In ros2_control mode, the bus is ROS's. Check the ROS 2 view.

### 20.3 Motors show offline / dimmed rows

- Motor power off (kill switch)? Check the supply voltage.
- Wiring or termination? A CAN bus needs 120 Ω at both ends.
- Wrong id in config? Compare with `can_scanner.py` and `Setup → Per-wheel`.
- A `duplicate CAN ids in config` error means two motors share an id in the
  config.
- Bus state `ERROR-PASSIVE` or `BUS-OFF` (`ip -details link show can0`):
  **Recover bus**.
- Wrong bitrate: all devices must be at 1 Mbit/s.

### 20.4 Enable does nothing

Read the event log. It always says why (see the table in §11.2). Common
causes:

- E-STOP latched.
- Not connected.
- Not homed, or a wheel needs re-home or acknowledge.
- RC Set Home in progress.

### 20.5 Enabled, but the rover does not move

- **Using the on-screen pad or sliders?** They are overwritten each tick. Use
  keys, a gamepad or RC (§21).
- **Input box has focus?** Click the page background.
- **RC in control?** The orange banner says so, and GUI drive inputs are
  ignored. Switch the handset off, or untick "RC input enabled".
- **Watchdog tripped?** A slow network or a hidden browser tab.
- **Pill says `slewing`?** Drive is held until every wheel is within 8° of its
  target. A steering motor that cannot reach its angle (mechanical block,
  wrong gear_ratio, inverted) holds everything.
- **Scale at 10%?** Press `=` a few times.
- **Brake held?** A stuck Space key, or a gamepad button bound to brake. Note
  that button 0 is bound to brake in the saved config.
- **In Manual mode?** Drive is always zero there.

### 20.6 Wheels point the wrong way / the rover drives crooked

- One wheel turns the opposite way: **Invert steer** for it.
- One wheel drives backwards: **Invert drive** for it.
- All wheels are consistently off by a few degrees: re-home (§12.2).
- One wheel is off by a degree or two: **trim**.
- Commanded 45° gives a tiny motion: `steer.gear_ratio` is wrong (try 36).
- Left and right are swapped: the FL/FR (or RL/RR) ids are swapped. The
  saved-config ids differ from the defaults (§3.3).

### 20.7 Steering shakes, hunts or oscillates

- `steer.limits.pos_ki` must be small (0.0001), **not 0** and not the firmware
  default of 0.5.
- If the motors were power-cycled, press **Connect** (or use the RC Set Home
  switch) to re-push the gains.

### 20.8 Motors are stiff or jerky after the kill switch

The drivers came back with firmware-default gains. Press **Connect**, or rely
on auto-recover. Use **Capture current gains** once, so every unset gain has a
value to restore.

### 20.9 Wheels "drift" off straight after a power cut

- With `auto_home_on_recover` on, recovery re-zeroed the steering wherever the
  wheels stopped. Re-align and Set Home.
- `RE-HOME FL,…` after a fault: align and **Set Home now**, or
  **Acknowledge** if the wheel is visibly fine.

### 20.10 `CAN transmit queue full` / ENOBUFS / error 105

Go through §15.4:

1. Check motor power and wiring.
2. **Fix now**.
3. **One-shot ON**.
4. **Recover bus**.

If the log names a flooding id, power-cycle or unplug that node.

### 20.11 RC handset does nothing

The RC pill and `Setup → Controls → RC link` show the state. Match the log
line:

| Log line / state | Fix |
|---|---|
| `pymavlink is not installed` | `pip install pymavlink` |
| `Permission denied` | `sudo usermod -aG dialout $USER`, then log out and back in (not needed as root) |
| `No such file` / `could not open port` | Pixhawk unplugged, or a different port (`--rc-port`, or the `...-if02` interface) |
| `no heartbeat within 10 s` | The port opens but no MAVLink: try the other USB interface, check nothing else holds it |
| `busy` / `multiple access` | Mission Planner, QGC, MAVProxy or ModemManager holds the port |
| `rc no signal` | The link is up but the channels are below 800 µs: the handset is off, or the receiver is not bound |
| `SLOW STREAM` | The autopilot is streaming below 25 Hz: noticeable lag |
| `receiver reports UNHEALTHY` | The Pixhawk says the RC receiver is unhealthy |

After re-plugging, press **Reconnect RC link**. The link also retries by
itself every 3 s.

### 20.12 Sudo prompts / CAN Up button says a password is required

- The service runs as root, so this only affects manual runs.
- Start with `--ask-sudo` to grant it up front, or add a passwordless sudoers
  rule for `ip`. The module README suggests
  `<user> ALL=(root) NOPASSWD: /usr/sbin/ip link set can0 *`. Be aware that the
  server checks readiness with `sudo -n true`, which that narrow rule does not
  cover, so you may still be asked at start-up. Test it on the Jetson.

### 20.13 ROS 2 backend problems

| Message | Fix |
|---|---|
| `wheel-control.service is running and owns can0 -- stop it first` | `sudo systemctl stop wheel-control.service` |
| `drivetrain launch exited (code N) -- see …drivetrain.log` | Read that log. It is usually an unsourced workspace or a missing package. |
| `ros2_control has no joint for CAN id(s) …` | Make the GUI ids match `ros2_control.xacro` |
| `hardware service '…' not available (mock hardware has none)` | Expected on mock hardware |
| `ros2_control: torque mode is not available` | Use speed mode on the bench |
| `explore refused: …` | Needs ros2_control up, Nav2 running (`real_bringup`) and Enable |

---

## 21. Known issues and quirks

These come from reading the current code. Fix them in the code, then update
this list.

1. **The on-screen drive controls are overwritten.** `applyInputs()` in
   `rover/web/app.js` runs every tick *before* the command is sent, and it
   rewrites `vx/vy/omega/speed` (and `brake`) from the keyboard or gamepad,
   which is 0 when nothing is held. Affected controls:
   - the Swerve XY pad and "Yaw rate" slider,
   - the Spin slider and ⟲/⟳ buttons,
   - both Diff sliders,
   - the Ackermann and Crab "Speed" sliders,
   - the "Brake (hold)" button.

   These do **not** reach the rover. Controls that do work: the Ackermann
   steering slider, the rear ratio slider, the crab heading slider and
   buttons, the Manual sliders, and everything on the Test bench.
2. **Every page load resets the shared scale to 60%**, for the handset too.
3. **Held keys auto-repeat press actions**, so holding `X` or `Enter` toggles
   repeatedly.
4. **Bench drive speed from `W`/`S` is sticky.** It is not zeroed on key
   release.
5. **No explicit "disconnected" indicator.** If the WebSocket drops, the page
   retries every second and falls back to REST. The pills just freeze, but the
   server watchdog stops the rover.
6. **Saved config differs from the defaults** in several places:
   - front steering ids (5/6 vs 6/5),
   - rear ratio 0,
   - `disable_on_motor_loss` off,
   - `auto_fix_tx_queue` off,
   - RC channel inverts, extra RC switches (CH7/8/13/14),
   - gamepad buttons with double bindings.

   **Reset section** restores the defaults, and autosave may write them
   straight to disk.
7. **`test_gui.py`**: its docstring says `rover_gui.py`, its motor layout is
   not this rover's, and it uses plain `sudo`.
8. **`can_scanner.py`** takes decimal ids, while `can_guide.md` uses hex. An
   unknown protocol byte can raise an error in its dialog.
9. **Self-test count:** `wheel_control_gui/README.md` mentions 263 checks. The
   exact number varies as checks are added; what matters is
   `all checks passed`.

---

## 22. Checklists and procedures

### 22.1 Daily start-up

1. Rover on stands (or in a clear area), kill switch **off**, **wheels
   parked straight**.
2. Power the Jetson and wait for the service. The GUI opens at
   `http://<jetson-ip>:8080`.
3. Kill switch **on** (motors powered).
4. **Auto-start** runs Connect → Set Home → Enable by itself. Watch for
   `auto-start: connected, homed and enabled` in the event log, and check
   that all 8 rows are online.
   (With auto-start off: press **Connect**, align and **Set Home** if needed,
   then **Enable**.)
5. Choose a mode and drive slowly first.
6. Check temperatures and faults in the telemetry now and then.

### 22.2 Shut-down

1. Stop and **Disable**.
2. Kill switch off.
3. Optionally `sudo systemctl stop wheel-control`. It E-STOPs and frees every
   motor on the way out.

### 22.3 After the kill switch was used

- **With auto-recover on:** wait for "auto-recover: back up and enabled" in
  the log. Then check the wheels are straight at rest; if not, re-home.
- **With it off:** press **Connect**, then **Enable**.
- **If `RE-HOME …` shows:** align and Set Home, or Acknowledge.

### 22.4 Replacing a motor / changing a CAN id

1. `sudo systemctl stop wheel-control`.
2. Use `can_scanner.py` to find the new motor, then **Set ID** (decimal) and
   power-cycle it.
3. Start the server and put the ids in `Setup → Per-wheel`. Press
   **Connect** and look for `duplicate CAN ids` errors.
4. **Test bench:** check the steering direction, the drive direction and the
   angle scale (§12.6).
5. Home that wheel (**Set home here**).
6. Push params, then enable and drive slowly.

### 22.5 Changing tuning safely

1. Rover on stands.
2. Edit in `Setup → Steering/Drive`. Changes are autosaved and applied on the
   next push.
3. Press **Push … params** (or Connect).
4. Test with bench routines (Steer step shows overshoot clearly), and record
   with the bus logger if needed.
5. Run `python3 main.py --self-test` if you changed code.

### 22.6 Before committing code changes

1. `python3 main.py --self-test` → `all checks passed` (includes the
   auto-start checks).
2. `python3 main.py --sim` and click through the changed feature.
3. Update this guide if you changed behaviour.

---

## 23. File map

```
steadywin-swerve-drive-control-system/
├── README.md                      repo overview
├── wheel-control.service          systemd unit (runs main.py as root at boot)
├── can/
│   ├── Custom_CAN_Protocol_V3_07b0_EN.pdf   motor CAN protocol (Rev.3.07b0)
│   ├── 自定义CAN通信协议_3_eng (1).pdf        same, earlier revision
│   └── debug scripts/
│       ├── can_scanner.py         find motors, change Dev_addr (0xBA)
│       ├── can_guide.md           how to change a motor address by hand
│       └── test_gui.py            standalone two-group motor test GUI
└── wheel_control_gui/
    ├── main.py                    entry point: args, pre-flight, controller, server
    ├── config.local.json          THE rover's saved configuration (autosaved)
    ├── README.md                  module-level notes (split history, sudo, debugging)
    ├── GUIDE.md                   this file
    ├── can_logs/                  candump traces (created on first use)
    └── rover/
        ├── __init__.py            package map
        ├── config.py              config dataclasses, defaults, bindings, load/save/merge
        ├── protocol.py            CAN frame encoders and reply decoder
        ├── kinematics.py          swerve / ackermann / crab / spin / differential solvers
        ├── state.py               MotorState, ModuleState, Command, TestState, mode lists
        ├── controller.py          control loop, safety chain, homing, recovery, bench, snapshot
        ├── transport.py           RealBus (SocketCAN), CanLogger, ENOBUFS helpers, open_bus()
        ├── sim.py                 SimBus: simulated motors
        ├── ros2_bus.py            RosBus: frames → ros2_control joints/services
        ├── ros2_bridge.py         ROS 2 node: controllers, owner, twist_mux, drivetrain, exploration
        ├── canlink.py             `ip link` management (always sudo -n)
        ├── system.py              sudo: ask once, keep-alive
        ├── preflight.py           start-up CAN and RC checks
        ├── rc.py                  RcLink (MAVLink reader) + RcMapper (channels → commands)
        ├── api.py                 FastAPI HTTP + WebSocket, serves web/
        ├── selftest.py            `--self-test`
        └── web/
            ├── index.html         page layout
            ├── style.css          theme (orange / black / cyan / red)
            ├── app.js             GUI logic: inputs, 20 Hz command tick, rendering, setup forms
            └── ros.js             ROS 2 view
```
