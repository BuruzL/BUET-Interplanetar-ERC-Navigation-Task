# Auto-start: connect → set home → enable

When the rover is first powered on, the server now arms it by itself.
It runs this sequence, once:

```
Connect  →  Set Home  →  Enable
```

Before this change, all three steps had to be done by hand in the GUI after
every power-up.

## When it runs

The server watches for the first moment all **8 motors** are answering after
it starts. That happens in one of two ways:

- **The motors are already powered when the Jetson boots.** The sequence runs
  a second or two after the service starts.
- **The motors are switched on later** (for example, kill switch on after
  boot). The sequence runs as soon as the last motor answers.

Then it:

1. **Waits** `safety.recovery_settle_s` (1.0 s on this rover), so one reply
   isn't mistaken for every motor being stable.
2. **Connects.** It clears faults, re-reads the drivers and re-pushes every
   volatile parameter: current and speed limits, and PID gains, including
   steering Ki = 0.0001. The drivers forget these on every power cycle.
3. **Sets home.** Wherever the steering wheels are sitting becomes 0°, and
   that zero is written to each steering driver's flash.
4. **Enables.** The rover is armed and ready to drive.

It runs **once per server start**. Later power cuts from the kill switch are
still handled by the existing auto-recover sequence, which is unchanged.

## Safety behaviour

- **E-STOP:** if E-STOP is latched, it does not run
  (`auto-start skipped: E-STOP is latched`).
- **E-STOP during the sequence:** the wheels are homed, but the rover is left
  disabled.
- **Enable refused:** the reason is logged, and the rover stays disabled.
- **What you must do:** **park the wheels straight before powering up.** Set
  Home commits the wheels' current position as the new zero.
- **What to expect:** the rover is **live within a couple of seconds of
  power-up**. If the RC handset is on, its sticks drive immediately.

## What you see in the log

```
[info ] all 8 motors answering -- auto-start: connect -> set home -> enable
[info ] CAN up: ...
[info ] fault clear sent to all 8
[info ] steer: parameters pushed to ids [5, 6, 7, 8]
[info ] drive: parameters pushed to ids [3, 4, 2, 1]
[info ] homed FL/FR/RL/RR: current position is now 0 deg
[info ] ENABLED
[info ] auto-start: connected, homed and enabled
```

## Turning it on or off

- **GUI:** Setup → Safety → **First power-up** → "Auto-start: connect → set
  home → enable". The change is autosaved.
- **Config:** `"safety": {"auto_start": true}` in `config.local.json`.
- **API:**
  `curl -XPATCH http://<jetson-ip>:8080/api/config -H 'content-type: application/json' -d '{"safety":{"auto_start":false}}'`

It is **on** in this rover's `config.local.json`. The **code default is off**,
so a fresh config, or **Reset section** on the Safety tab, never arms a rover
by itself.

## What changed in the code

| File | Change |
|---|---|
| `rover/config.py` | New setting `Safety.auto_start` (default `False`). |
| `rover/controller.py` | `_track_motor_health()` detects the first time all 8 motors are online, latched with `_startup_seen`. It then starts `_auto_start_worker()` on its own thread, which runs settle → connect → set_home → enable. |
| `rover/controller.py` | `connect()` is serialised with a new `_connect_lock`, so the boot-time auto-connect, auto-start, auto-recover and the Connect button can't tear the bus down in the middle of each other's parameter push. The old body is now `_connect()`. |
| `rover/web/app.js` | New "First power-up" checkbox in Setup → Safety. |
| `rover/selftest.py` | New `_test_auto_start()` suite (see below). |
| `config.local.json` | `safety.auto_start: true` for this rover. |
| `GUIDE.md` | Documented in §7 (first drive), §11.4 (new section), §14.4 (config table) and §22.1 (daily start-up). |

## Tests

`python3 main.py --self-test` passes all 269 checks. The new ones:

- `auto-start: enables the rover with nobody pressing anything`
- `auto-start: it homed explicitly on the way`
- `auto-start: the order is connect -> set home -> enable`
- `auto-start: runs once, not again while the motors stay up`
- `auto-start: off by default -- connecting does not enable or home`
- `auto-start: a latched E-STOP stops it before anything happens`

I also booted the simulator with this rover's saved config. The log showed the
start-up connect finishing first, followed by connect → set home → enable in
order.

It has **not yet been run on the real rover**. To pick up the new code:

```bash
sudo systemctl restart wheel-control     # or: sudo systemctl start wheel-control
journalctl -u wheel-control -f           # watch for "auto-start: connected, homed and enabled"
```
