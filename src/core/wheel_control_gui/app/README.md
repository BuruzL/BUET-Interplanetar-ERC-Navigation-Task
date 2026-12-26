# Interplanetar rover control

The swerve rover server, split by purpose. The code is the same code that ran
as `siyi_gui.py`: every function and class body was moved as-is, and the
self-test gave the same 205 passing checks as the single file did -- it has
grown to 263 since. Only the start-up handling was changed (see
[What changed](#what-changed)).

```
python3 main.py              # real rover on can0, RC always read
python3 main.py --sim        # no hardware
python3 main.py --self-test  # run the checks
```

Then open `http://<jetson-ip>:8080`.

## Layout

```
main.py               entry point: arguments, pre-flight, then start everything
config.local.json     the rover's configuration (unchanged format)
rover/
  config.py           configuration dataclasses, input bindings, load/save
  protocol.py         CAN protocol codec: frame encoders, reply decoder
  kinematics.py       module solvers for swerve/ackermann/crab/spin/diff
  transport.py        SocketCAN bus, candump logger, backend selection
  sim.py              simulated bus + motors (--sim)
  canlink.py          `ip link` management, always `sudo -n`
  system.py           sudo: ask once at start-up, never block afterwards
  preflight.py        start-up checks: CAN link, sudo, RC port
  state.py            motor / module / command / test-bench records
  rc.py               SIYI handset: Pixhawk MAVLink reader + channel mapper
  controller.py       control loop, safety chain, motor management
  api.py              HTTP + WebSocket API, serves rover/web/
  web/
    index.html        the GUI page
    style.css         its styles
    app.js            its logic
  selftest.py         all self tests
```

Each module imports only from the ones listed next to it, so any of them can
be loaded and tested on its own:

| Module | Imports from |
|---|---|
| protocol, system | nothing in the package |
| config | protocol |
| kinematics | config |
| state | config, protocol |
| transport | protocol (and sim, only when `--sim` opens the bus) |
| sim | protocol, kinematics, transport |
| canlink | system |
| preflight | canlink, config, system |
| rc | config, kinematics, state (the controller only as a type hint) |
| controller | everything above except preflight |
| api | config, state, controller |

## Start-up pipeline

```
main.py
 1. load config.local.json                     rover/config.py
 2. pre-flight (terminal is quiet here)        rover/preflight.py
      CAN: read `ip -details link show can0`
           link fine          -> no prompt at all
           needs changing     -> ask for sudo ONCE, no timeout
                                   granted  -> fix the link here
                                   Ctrl+C   -> leave it untouched, print the
                                               commands to run by hand
      RC:  Pixhawk port present? readable? pymavlink/pyserial installed?
 3. Controller(cfg)                            rover/controller.py
      starts the RC reader thread (always on)  rover/rc.py
 4. create_app(ctl)                            rover/api.py + rover/web/
 5. uvicorn: auto-connect, then serve until Ctrl+C
```

## What changed

**1. sudo never interrupts start-up.** Before, `connect()` ran `sudo ip link …`
with a 5 s timeout. If sudo wanted a password, the prompt appeared in the middle
of the log, and if nobody typed in time start-up carried on with the link half
reconfigured. Now:

- A password is only ever asked for in the pre-flight, before anything else
  starts, and only if the link actually needs changing. There's no timeout,
  and Ctrl+C means "skip".
- Every later `ip link` call uses `sudo -n`. If no password is cached, it
  fails in milliseconds with a message; it never waits on a prompt.
- If a reconfigure fails after the link was taken down, the link is brought
  straight back up with its old settings instead of being left down.
- While the server runs, the cached password is refreshed every minute, so the
  GUI's CAN Up / Down / one-shot / queue buttons keep working.

Options:

- `--ask-sudo` asks up front even when the link is fine, so the GUI's CAN
  buttons work.
- `--no-sudo` never asks; it only reports problems and prints the fix commands.

To never be asked at all, give `ip` a passwordless rule. Check the path with
`command -v ip`, then:

```
sudo visudo -f /etc/sudoers.d/rover-can
# add this line (replace heat-nx with your user):
heat-nx ALL=(root) NOPASSWD: /usr/sbin/ip link set can0 *
```

**2. RC is always read.** The MAVLink RC link starts on every run (`--no-rc`
turns it off for one run). Who drives is still your choice while it runs:
switch the handset off, or untick **RC input enabled** in Setup → Controls, and
the GUI drives. Enable and E-STOP stay on the GUI.

**3. RC link errors are printed.** Each distinct failure is printed to the
console once, with a hint. For example, `Permission denied` points you to
`sudo usermod -aG dialout $USER`. Before, these only turned the pill red.

**4. The GUI is three plain files.** They're read on every request, so an edit
to `rover/web/app.js` shows up on the next browser refresh, with no restart.

**5. Set Home can be bound to a handset switch** (or a key or pad button).
It's unbound by default; pick the switch in Setup -> Controls. From the
handset, one press does the GUI's two steps: **Set Home, then Connect**. It
homes the wheels, re-opens the bus, and pushes every driver parameter (current
and speed limits, PID gains) to all eight motors. The rover is left disabled;
Enable and disable stay separate actions. From the keyboard or a gamepad,
`set_home` is the plain GUI Set Home button.

Nothing else changed. `config.local.json` has the same format and is still
found next to `main.py`, and `can_logs/` is still created next to it.

## Debugging a part on its own

```
python3 -c "from rover.protocol import Protocol; print(Protocol().enc_speed_rpm(100).hex())"
python3 -c "from rover.preflight import read_link; print(read_link('can0'))"
python3 -c "from rover.config import RoverConfig; c=RoverConfig.load(); print(c.steer.limits)"
python3 main.py --sim --no-connect        # API + GUI only, no bus traffic
python3 main.py --sim --rc-port udp:127.0.0.1:14550   # RC from SITL / MAVProxy
```

Dependencies:

```
pip install fastapi "uvicorn[standard]" python-can pymavlink pyserial
```