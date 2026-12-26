/* Interplanetar rover GUI. Talks to the server over /ws (state in, commands
   out) with plain fetch() for one-shot verbs.

   Everything here is presentation and input. All kinematics, the mirroring,
   the steering slew and the whole safety chain live server-side, so a dropped
   browser cannot leave the rover driving: the command watchdog expires and the
   drive speeds go to zero on their own. */

const WHEELS = ["FL", "FR", "RL", "RR"];
const TICK_MS = 50;              // command rate, 20 Hz
const ANGLE_RATE = 90;           // deg/s while a steering key is held
const $ = (s) => document.querySelector(s);
const $$ = (s) => Array.from(document.querySelectorAll(s));
const el = (t, a = {}, kids = []) => {
  const n = document.createElementNS(a.ns || "http://www.w3.org/1999/xhtml", t);
  for (const [k, v] of Object.entries(a)) if (k !== "ns") n.setAttribute(k, v);
  for (const c of [].concat(kids)) if (c !== null && c !== undefined) n.append(c);
  return n;
};
const svgEl = (t, a = {}) => el(t, { ...a, ns: "http://www.w3.org/2000/svg" });
const clamp = (v, m) => Math.max(-m, Math.min(m, v));
const clamp2 = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const dig = (obj, path) => path.split(".").reduce((o, k) => (o || {})[k], obj);

let state = null;        // last snapshot from the server
let config = null;       // live config
let meta = null;         // static vocabulary from /api/meta
let mode = "swerve";      // the DRIVE mode; the bench is a view, not a mode
let view = "drive";      // drive | test | setup | ros (ros2_control backend)
let ws = null;
/* Command scale, 10..100 %. The server owns it -- this is a mirror kept for
   the tick that builds the command, refreshed from every state snapshot. It
   used to be the source of truth here, which meant the browser and the handset
   each had their own percentage and neither could see the other's: a page
   reload reset this one to its default while the handset's stayed where it
   was, and the rover quietly drove at two different speeds depending on who
   was holding what. setScale() posts, the snapshot confirms. */
let scale = 0.6;
let boostActive = false; // boost in force, whoever asserted it (incl. handset)
let manualWheel = 0;     // index into WHEELS, for manual jogging
let selWheel = "FL";     // which module the bench settings panel is showing
let testDriveMode = "speed";
let cfgTab = "geometry";

/* Bench setpoints are owned by the GUI and pushed on the same 20 Hz tick as a
   drive command, so they are covered by the same watchdog: close the tab and
   every armed motor stops. The one exception is a running routine, where the
   server owns the setpoints and the GUI reads them back. */
const bench = {
  angle: { FL: 0, FR: 0, RL: 0, RR: 0 },
  rpm: { FL: 0, FR: 0, RL: 0, RR: 0 },
  iq: { FL: 0, FR: 0, RL: 0, RR: 0 },
  steer_on: { FL: false, FR: false, RL: false, RR: false },
  drive_on: { FL: false, FR: false, RL: false, RR: false },
};
const routineRunning = () => !!(state && state.test && state.test.routine);

const cmd = {
  vx: 0, vy: 0, omega: 0, steer_deg: 0, speed: 0,
  rear_ratio: -1, heading_deg: 0, boost: false, brake: false,
};

/* ───────────────────────────── transport ───────────────────────────── */
function connectWS() {
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  ws = new WebSocket(`${proto}//${location.host}/ws`);
  ws.onmessage = (e) => { onState(JSON.parse(e.data)); };
  ws.onclose = () => { setTimeout(connectWS, 1000); };
  ws.onerror = () => ws.close();
}

const post = (url, body) =>
  fetch(url, {
    method: "POST", headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body || {}),
  }).then((r) => r.json().catch(() => ({})));

const patchCfg = (body) =>
  fetch("/api/config", {
    method: "PATCH", headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  }).then((r) => r.json());

/* Send the current command at 20 Hz. On a fixed tick rather than on every
   input event: that is what keeps the server watchdog fed. */
function sendTick() {
  const dt = TICK_MS / 1000;
  pollGamepad();
  pollRc();
  applyInputs(dt);

  const payload = view === "test" ? benchPayload() : { mode, ...cmd };

  if (ws && ws.readyState === 1) ws.send(JSON.stringify(payload));
  else if (view === "test") post("/api/test", payload);
  else post("/api/drive", payload);
}

const num = (v, d = 0) => {
  const f = parseFloat(v);
  return Number.isFinite(f) ? f : d;
};

/* ═══════════════════════════ INPUT ENGINE ═══════════════════════════
   One action table drives keyboard and gamepad alike. A HOLD action is read
   every tick; a PRESS action fires once on the edge, from either device. The
   bindings themselves live in the server config, so they persist with
   everything else and can be reset from the same button. */

const keysDown = new Set();
let padButtonsPrev = [];
let padAxesLive = [];
let padButtonsLive = [];
let padId = "";
let capture = null;      // {kind:"key"|"button"|"axis"|"rcaxis"|"rcswitch", action}

/* ── RC (SIYI handset) ──────────────────────────────────────────────
   The channels arrive in the state snapshot, so the handset is just another
   device feeding the one action table below -- no separate control path, no
   second definition of what "forward" means. */
let rcState = null;      // the "rc" block of the last snapshot
let rcChan = [];         // raw microseconds, index 0 = CH1
let slowHeld = false;    // shown on the scale pill, so "why is it crawling" is answerable

const bindings = () => (config && config.bindings) || { keyboard: {}, axes: {}, buttons: {} };

const ACTION_HELP = {
  drive_forward: "forward (swerve/diff throttle, ackermann & crab speed)",
  drive_back: "backward",
  strafe_left: "strafe left (swerve/crab); steers in the car-like modes",
  strafe_right: "strafe right",
  yaw_left: "rotate left",
  yaw_right: "rotate right",
  steer_left: "steering angle left — a position, held keys integrate it",
  steer_right: "steering angle right",
  boost: "hold for the boost multiplier on the speed ceilings",
  slow: "hold to scale the whole command down — precision, not a speed limit",
  brake: "hold to collapse the command and hold the wheels (brake_mode)",
  stop: "zero every command and stop any running test",
  estop: "latch / clear the E-STOP",
  clear_faults: "clear driver faults on all eight motors",
  enable_toggle: "enable / disable the rover",
  enable: "enable the rover — one-way, so a switch position can assert it",
  disable: "disable the rover — one-way, the other half of a two-position switch",
  mode_swerve: "mode: swerve", mode_ackermann: "mode: ackermann",
  mode_crab: "mode: crab", mode_spin: "mode: spin",
  mode_differential: "mode: differential", mode_manual: "mode: manual jog",
  mode_test: "mode: per-wheel test bench",
  mode_next: "next drive mode", mode_prev: "previous drive mode",
  scale_up: "command scale +10%", scale_down: "command scale −10%",
  field_toggle: "reserved — heading-relative driving",
  recenter: "sweep every module back to straight",
  home_go: "steer every module to its stored home",
  set_home: "Set Home: current wheel positions become 0° (saved in the drivers' flash)",
  wheel_next: "select the next wheel (manual / test)",
  wheel_prev: "select the previous wheel",
  zero_angle: "zero the angle being jogged",
};

const AXIS_HELP = {
  axis_forward: "forward / back",
  axis_strafe: "strafe left / right (and yaw in spin & differential)",
  axis_yaw: "rotate",
  axis_steer: "absolute steering position (ackermann & crab)",
  axis_throttle: "extra throttle axis, added to forward",
};

function activePad() {
  const pads = navigator.getGamepads ? navigator.getGamepads() : [];
  const b = bindings();
  if (!b.gamepad_enabled) return null;
  const want = b.gamepad_index;
  if (want >= 0) return pads[want] || null;
  for (const p of pads) if (p) return p;
  return null;
}

function pollGamepad() {
  const gp = activePad();
  if (!gp) {
    padAxesLive = []; padButtonsLive = []; padButtonsPrev = []; padId = "";
    return;
  }
  padId = gp.id;
  padAxesLive = Array.from(gp.axes);
  const now = gp.buttons.map((b) => b.pressed);

  if (capture && capture.kind === "button") {
    const i = now.findIndex((p, n) => p && !padButtonsPrev[n]);
    if (i >= 0) { finishCapture(i); padButtonsPrev = now; return; }
  }
  if (capture && capture.kind === "axis") {
    // Whichever axis moved furthest from where it sat when we started asking.
    let best = -1, bestMag = 0.45;
    padAxesLive.forEach((v, i) => {
      const d = Math.abs(v - (capture.rest[i] ?? 0));
      if (d > bestMag) { bestMag = d; best = i; }
    });
    if (best >= 0) {
      const invert = padAxesLive[best] - (capture.rest[best] ?? 0) < 0;
      finishCapture({ index: best, invert });
      padButtonsPrev = now;
      return;
    }
  }

  if (!capture) {
    const b = bindings();
    for (const act of (meta ? meta.press_actions : [])) {
      for (const i of (b.buttons[act] || [])) {
        if (now[i] && !padButtonsPrev[i]) doAction(act);
      }
    }
  }
  padButtonsLive = now;
  padButtonsPrev = now;
}

/* ── RC channels, for setup only ─────────────────────────────────────
   The handset does NOT drive from here. Its channels arrive on the Jetson
   from the Pixhawk and are mapped to a command there, in RcMapper, because
   sending them out to a browser and back before anything moved measured 76 ms
   on localhost -- before the radio link, the control loop, or any WiFi between
   the rover and whoever is holding the laptop. What is left below is what the
   Controls tab needs: showing the channels, learning a binding from a stick
   that moved, and reporting who is driving. */
function rcFresh() {
  if (!rcState || rcState.state !== "connected") return false;
  const stale = (config && config.rc ? config.rc.stale_ms : 400) / 1000;
  return rcState.age !== null && rcState.age !== undefined && rcState.age <= stale;
}

/* The server's own verdict, which is the one that actually decides. */
const rcDriving = () => !!(rcState && rcState.driving);

const rcFloor = () => (config && config.rc ? config.rc.pwm_floor : 800);

/* Raw microseconds for a 1-based channel, or null for unbound / not reported /
   below the floor (which is the receiver saying "no signal", not a stick). */
function rcRaw(channel) {
  if (!channel || channel < 1 || channel > rcChan.length) return null;
  const v = rcChan[channel - 1];
  if (v === null || v === undefined || v < rcFloor()) return null;
  return v;
}

/* A switch position is live while its channel sits inside [lo, hi). Half-open
   so the windows of a 6-position knob can be written back to back without two
   of them claiming the same microsecond. */
function rcSwitchOn(trig) {
  if (!trig) return false;
  const raw = rcRaw(trig.channel);
  return raw !== null && raw >= trig.lo && raw < trig.hi;
}

/* Channel bookkeeping and the learn-a-control capture. No driving happens
   here -- the server has already acted on this frame. */
function pollRc() {
  rcChan = (rcState && rcState.channels) || [];
  if (!rcFresh()) return;

  if (capture && (capture.kind === "rcaxis" || capture.kind === "rcswitch")) {
    // Whichever channel moved furthest from where it sat when we started
    // asking. The threshold is well past the jitter of a gimbal at rest but
    // far below one switch step.
    let best = -1, bestMag = capture.kind === "rcaxis" ? 150 : 80;
    for (let i = 0; i < rcChan.length; i++) {
      const now = rcRaw(i + 1), was = capture.rest[i];
      if (now === null || was === null || was === undefined) continue;
      const d = Math.abs(now - was);
      if (d > bestMag) { bestMag = d; best = i; }
    }
    if (best >= 0) {
      const now = rcRaw(best + 1);
      if (capture.kind === "rcaxis") {
        finishCapture({ channel: best + 1, invert: now < capture.rest[best] });
      } else {
        // A window centred on where the switch landed. 100 us either side is
        // half a step of a six-position knob, so neighbouring positions cannot
        // both be live, and a two-position toggle still lands well inside.
        finishCapture({ channel: best + 1,
                        lo: Math.round(now) - 100, hi: Math.round(now) + 100 });
      }
      return;
    }
  }
}

/* Deadzone, expo and scale, in that order. Expo keeps the centre of a stick
   soft without losing the ends: 0 is linear, 1 is fully cubic. */
function padAxis(name) {
  const spec = (bindings().axes || {})[name];
  if (!spec || spec.index < 0 || spec.index >= padAxesLive.length) return 0;
  let v = padAxesLive[spec.index];
  if (spec.invert) v = -v;
  const dz = spec.deadzone || 0;
  if (Math.abs(v) <= dz) return 0;
  v = ((Math.abs(v) - dz) / (1 - dz)) * Math.sign(v);
  const e = clamp2(spec.expo || 0, 0, 1);
  v = (1 - e) * v + e * v * v * v;
  return clamp(v * (spec.scale || 1), 1);
}

const keyHeld = (act) =>
  ((bindings().keyboard || {})[act] || []).some((k) => keysDown.has(k));
const padHeld = (act) =>
  ((bindings().buttons || {})[act] || []).some((i) => padButtonsLive[i]);
const held = (act) => keyHeld(act) || padHeld(act);

/* A keyboard pair and a gamepad axis both feeding one command: take whichever
   is asking for more, rather than summing, so a resting stick cannot cancel a
   held key and two inputs cannot add up past full scale. */
function mixAxis(negAct, posAct, axisName) {
  const k = (held(posAct) ? 1 : 0) - (held(negAct) ? 1 : 0);
  const g = axisName ? padAxis(axisName) : 0;
  return Math.abs(g) > Math.abs(k) ? g : k;
}

addEventListener("keydown", (e) => {
  const k = (e.key || "").toLowerCase();
  if (capture) {
    e.preventDefault();
    if (k === "escape") cancelCapture();
    else if (capture.kind === "key") finishCapture(k === "spacebar" ? " " : k);
    return;
  }
  const t = e.target;
  if (t && t.matches && t.matches("input,textarea,select")) return;

  let hit = false;
  const kb = bindings().keyboard || {};
  for (const act of (meta ? meta.press_actions : [])) {
    if ((kb[act] || []).includes(k)) { doAction(act); hit = true; }
  }
  for (const act of (meta ? meta.hold_actions : [])) {
    if ((kb[act] || []).includes(k)) { keysDown.add(k); hit = true; }
  }
  if (hit) e.preventDefault();
});

addEventListener("keyup", (e) => keysDown.delete((e.key || "").toLowerCase()));
addEventListener("blur", () => { keysDown.clear(); stopAll(); });
/* A hidden tab has its timers throttled to ~1 Hz, so the command loop would
   stall and the watchdog would stop the rover anyway. Stop deliberately
   instead of waiting to time out. */
document.addEventListener("visibilitychange", () => {
  if (document.hidden) stopAll();
});
addEventListener("gamepadconnected", (e) => {
  addLog({ t: Date.now() / 1000, level: "info",
           msg: `gamepad ${e.gamepad.index}: ${e.gamepad.id}` });
});

/* ───────────────────────── action dispatch ─────────────────────────── */
function doAction(act) {
  switch (act) {
    case "stop": stopAll(); post("/api/stop"); break;
    case "estop":
      post(state && state.estop ? "/api/estop/clear" : "/api/estop"); break;
    case "clear_faults": post("/api/faults/clear"); break;
    case "enable_toggle":
      post("/api/enable", { on: !(state && state.enabled) }); break;
    case "enable": post("/api/enable", { on: true }); break;
    case "disable": post("/api/enable", { on: false }); break;
    case "mode_next": cycleMode(1); break;
    case "mode_prev": cycleMode(-1); break;
    case "scale_up": setScale(scale + 0.1); break;
    case "scale_down": setScale(scale - 0.1); break;
    case "recenter": recenterModules(); break;
    case "home_go": post("/api/home/go", {}); break;
    case "set_home": post("/api/home", {}); break;
    case "field_toggle": break;
    case "wheel_next": stepWheel(1); break;
    case "wheel_prev": stepWheel(-1); break;
    case "zero_angle": zeroAngle(); break;
    case "mode_test": selectView("test"); break;
    default:
      if (act.startsWith("mode_")) { selectView("drive"); selectMode(act.slice(5)); }
  }
}

/* Sweep every module back to straight, rate-limited, the way the reference
   controller's R key does. Distinct from "Steer -> Home", which hands the job
   to the drivers and lets them snap there at their own rate. */
function recenterModules() {
  cmd.vx = cmd.vy = cmd.omega = cmd.speed = 0;
  setAckSteer(0);
  setCrabHeading(0);
  moveKnob(0, 0);
  WHEELS.forEach((w) => setManual(w, 0));
  post("/api/recenter", {});
}

function cycleMode(dir) {
  const list = (meta && meta.cycle_modes) || ["swerve"];
  const i = list.indexOf(mode);
  const next = list[((i < 0 ? 0 : i) + dir + list.length) % list.length];
  selectMode(next);
}

function stepWheel(dir) {
  if (view === "test") {
    selectBenchWheel(WHEELS[(WHEELS.indexOf(selWheel) + dir + 4) % 4]);
  } else {
    selectWheel((manualWheel + dir + 4) % 4);
  }
}

function zeroAngle() {
  if (view === "test") setBenchAngle(selWheel, 0);
  else if (mode === "manual") setManual(WHEELS[manualWheel], 0);
  else if (mode === "ackermann") setAckSteer(0);
  else if (mode === "crab") setCrabHeading(0);
}

/* ────────────────────── command assembly per mode ──────────────────── */
const motion = () => (config ? config.motion : {
  max_linear_speed_ms: 1.5, max_strafe_speed_ms: 1.2, max_yaw_rate_rads: 1.5,
  boost_multiplier: 2 });
const steerLimit = () => (config ? config.steer.limit_deg : 90);
const ackLimit = () =>
  Math.min(steerLimit(), config ? config.geometry.ackermann_max_steer_deg : 35);

function applyInputs(dt) {
  const m = motion();
  if (view === "setup") { slowHeld = false; return; }
  cmd.boost = held("boost");
  cmd.brake = held("brake");
  const boost = cmd.boost ? (m.boost_multiplier || 1) : 1;
  /* Slow only ever shrinks the command the GUI sends -- it does not touch a
     ceiling, so it cannot be a way of going faster, and boost wins if both are
     somehow held at once. */
  const wasSlow = slowHeld;
  slowHeld = held("slow") && !cmd.boost;
  if (slowHeld !== wasSlow) renderScalePill();
  const sc = scale * (slowHeld ? (m.slow_multiplier || 1) : 1);
  const v = m.max_linear_speed_ms * sc * boost;
  const vy = m.max_strafe_speed_ms * sc * boost;
  const w = m.max_yaw_rate_rads * sc;

  let fwd = mixAxis("drive_back", "drive_forward", "axis_forward");
  const thr = padAxis("axis_throttle");
  if (Math.abs(thr) > Math.abs(fwd)) fwd = thr;
  const side = mixAxis("strafe_right", "strafe_left", "axis_strafe");
  const yaw = mixAxis("yaw_right", "yaw_left", "axis_yaw");
  const jog = (held("steer_right") ? 1 : 0) - (held("steer_left") ? 1 : 0);

  if (view === "test") {
    /* handled below */
  } else if (mode === "swerve") {
    cmd.vx = fwd * v; cmd.vy = side * vy; cmd.omega = yaw * w;
    moveKnob(fwd, side);
    setSlider("#s-omega", "#v-omega", cmd.omega, 2);
  } else if (mode === "spin") {
    // Either the dedicated rotate axis or a sideways push spins the rover.
    const spin = Math.abs(yaw) > 0.01 ? yaw : side;
    cmd.omega = spin * w;
    setSlider("#s-spin", "#v-spin", cmd.omega, 2);
  } else if (mode === "differential") {
    const turn = Math.abs(yaw) > 0.01 ? yaw : side;
    cmd.vx = fwd * v; cmd.omega = turn * w;
    setSlider("#s-diff-v", "#v-diff-v", cmd.vx, 2);
    setSlider("#s-diff-w", "#v-diff-w", cmd.omega, 2);
  } else if (mode === "ackermann") {
    cmd.speed = fwd * v;
    setSlider("#s-ack-speed", "#v-ack-speed", cmd.speed, 2);
    const abs = padAxis("axis_steer");
    if (Math.abs(abs) > 0.02) {
      // The stick IS the steering wheel position, centre included -- which is
      // what makes letting go of it come back to straight.
      setAckSteer(abs * ackLimit());
    } else if (jog) {
      setAckSteer(clamp(cmd.steer_deg + jog * ANGLE_RATE * dt, ackLimit()));
    } else if (!ackSliderHeld) {
      // Nothing is steering: the wheel returns to centre on its own.
      const back = (motion().ackermann_return_deg_s || 0) * dt;
      if (back > 0 && cmd.steer_deg !== 0) {
        setAckSteer(Math.abs(cmd.steer_deg) <= back
          ? 0
          : cmd.steer_deg - Math.sign(cmd.steer_deg) * back);
      }
    }
  } else if (mode === "crab") {
    cmd.speed = fwd * v;
    setSlider("#s-crab-s", "#v-crab-s", cmd.speed, 2);
    const abs = padAxis("axis_steer");
    if (Math.abs(abs) > 0.02) setCrabHeading(abs * steerLimit());
    else if (jog) setCrabHeading(crabRaw + jog * ANGLE_RATE * dt);
  } else if (mode === "manual") {
    const d = jog || side;
    const wn = WHEELS[manualWheel];
    const s = $(`#man-${wn}`);
    if (d && s) setManual(wn, clamp(num(s.value) + d * ANGLE_RATE * dt, steerLimit()));
  }

  // On the bench the keys jog whichever module is selected, so a pad or a
  // keyboard can walk a single wheel without touching the sliders.
  if (view === "test" && !routineRunning()) {
    const d = jog || side;
    if (d) setBenchAngle(selWheel,
                         clamp(bench.angle[selWheel] + d * ANGLE_RATE * dt,
                               steerLimit()));
    if (Math.abs(fwd) > 0.02 && bench.drive_on[selWheel]) {
      if (testDriveMode === "torque") {
        const lim = config
          ? Math.min(config.drive.limits.max_iq_A, config.drive.limits.peak_iq_A)
          : 10;
        setBenchIq(selWheel, fwd * lim * sc);
      } else {
        const lim = config ? config.drive.limits.max_speed_rpm : 200;
        setBenchRpm(selWheel, fwd * lim * sc);
      }
    }
  }
}

function setScale(v) {
  // Move the local mirror at once so the pill and the next command tick
  // respond immediately, then let the server's answer be the last word.
  scale = Math.max(0.1, Math.min(1, Math.round(v * 10) / 10));
  renderScalePill();
  post("/api/scale", { scale }).then((r) => {
    if (r && typeof r.scale === "number") { scale = r.scale; renderScalePill(); }
  }).catch(() => {});
}

function renderScalePill() {
  const p = $("#p-kb");
  if (!p) return;
  // BOOST is shown from the server's view of the command, not from held():
  // on the handset boost is a latching switch, so it can be on without anyone
  // touching this browser. That was invisible here, and a latched switch made
  // the rover 1.67x faster than the GUI with nothing on screen to say why.
  const boost = boostActive || !!cmd.boost;
  p.textContent = `${Math.round(scale * 100)}%`
    + (boost ? " BOOST" : "") + (slowHeld ? " SLOW" : "");
  p.classList.toggle("warn", slowHeld || boost);
  p.title = boost
    ? "Command scale — BOOST active"
      + (rcDriving() ? " (handset switch)" : "")
    : "Command scale";
}

function stopAll() {
  keysDown.clear();
  cmd.vx = cmd.vy = cmd.omega = cmd.speed = 0;
  cmd.boost = cmd.brake = false;
  moveKnob(0, 0);
  [["#s-omega", "#v-omega"], ["#s-spin", "#v-spin"],
   ["#s-ack-speed", "#v-ack-speed"], ["#s-crab-s", "#v-crab-s"],
   ["#s-diff-v", "#v-diff-v"], ["#s-diff-w", "#v-diff-w"]]
    .forEach(([s, l]) => setSlider(s, l, 0, 2));
  if (view === "test") {
    WHEELS.forEach((w) => { bench.rpm[w] = 0; bench.iq[w] = 0; });
    syncBenchInputs();
  }
}

/* ───────────────────────────── XY pad ──────────────────────────────── */
function moveKnob(nx, ny) {         // nx = forward, ny = left, both −1..1
  const k = $("#knob");
  if (!k) return;
  k.style.left = `${50 - ny * 44}%`;
  k.style.top = `${50 - nx * 44}%`;
}

function initPad() {
  const pad = $("#pad");
  let dragging = false;
  const move = (ev) => {
    const b = pad.getBoundingClientRect();
    const nx = clamp(-(((ev.clientY - b.top) / b.height) * 2 - 1), 1);
    const ny = clamp(-(((ev.clientX - b.left) / b.width) * 2 - 1), 1);
    const m = motion();
    cmd.vx = nx * m.max_linear_speed_ms * scale;
    cmd.vy = ny * m.max_strafe_speed_ms * scale;
    moveKnob(nx, ny);
  };
  pad.addEventListener("pointerdown", (e) => {
    dragging = true;
    try { pad.setPointerCapture(e.pointerId); } catch { /* ignore */ }
    move(e);
  });
  pad.addEventListener("pointermove", (e) => dragging && move(e));
  const end = () => { dragging = false; cmd.vx = cmd.vy = 0; moveKnob(0, 0); };
  pad.addEventListener("pointerup", end);
  pad.addEventListener("pointercancel", end);
}

/* ───────────────────────────── sliders ─────────────────────────────── */
function setSlider(id, labelId, value, digits) {
  const s = $(id), l = $(labelId);
  if (s) s.value = value;
  if (l) l.textContent = value.toFixed(digits);
}
function setAckSteer(deg) {
  cmd.steer_deg = deg;
  $("#s-ack-steer").value = deg;
  $("#v-ack-steer").textContent = deg.toFixed(0);
}
/* The server snaps this too (kinematics.snap_crab_heading is the one that
   actually decides), but doing it here as well keeps the slider, the readout
   and the command the browser sends all showing the same number -- otherwise
   the stick would read 37 degrees while the rover crabbed at 0. */
function snapCrab(deg) {
  const step = Math.abs((motion().crab_snap_deg ?? 90));
  const lim = steerLimit();
  if (!(step > 0)) return clamp(deg, lim);
  return clamp(Math.round(deg / step) * step, lim);
}

/* The heading a held key is integrating, before snapping. cmd.heading_deg is
   the snapped one, so it cannot be used as the accumulator: adding a few
   degrees to 0 and snapping rounds back to 0 for ever and the key does
   nothing. This crosses the half-step and the heading flips to the next axis. */
let crabRaw = 0;

function setCrabHeading(deg) {
  crabRaw = clamp(deg, steerLimit());
  const snapped = snapCrab(crabRaw);
  cmd.heading_deg = snapped;
  $("#s-crab-h").value = snapped;
  $("#v-crab-h").textContent = snapped.toFixed(0);
}
function bindSlider(id, label, key, digits = 2) {
  const s = $(id), l = $(label);
  if (!s) return;
  s.addEventListener("input", () => {
    const v = num(s.value);
    cmd[key] = v;
    l.textContent = v.toFixed(digits);
  });
}

function selectMode(m) {
  if (!m || m === "test") return;
  mode = m;
  $$("#modetabs .tab").forEach((x) => x.classList.toggle("active", x.dataset.mode === m));
  $$(".modepane").forEach((p) => p.classList.toggle("hidden", p.dataset.pane !== m));
  stopAll();
  // Crab enters sideways, as the server does (CRAB_ENTRY_HEADING_DEG), so the
  // modules turn for a strafe at once -- this tick's command must agree.
  if (m === "crab") setCrabHeading(90);
  post("/api/mode", { mode: m });
  renderKeyHint();
}

function selectWheel(i) {
  manualWheel = i;
  $$("#wheelsel button").forEach((b, n) => b.classList.toggle("sel", n === i));
}

/* ───────────────────────────── manual jog ──────────────────────────── */
function setManual(w, angle) {
  const s = document.getElementById(`man-${w}`);
  if (s) {
    s.value = angle;
    document.getElementById(`manv-${w}`).textContent = angle.toFixed(0);
  }
  post("/api/steer/manual", { wheel: w, angle });
}

/* Slow +-30 sweep, one wheel at a time -- the quickest way to confirm that a
   positive command really points the module left and that counts_per_rev and
   the gear ratio are right. */
async function sweep() {
  for (const w of WHEELS) {
    for (const a of [0, 30, 0, -30, 0]) {
      if (mode !== "manual") return;
      setManual(w, a);
      await new Promise((r) => setTimeout(r, 900));
    }
  }
}

function initManual() {
  const sel = $("#wheelsel");
  sel.textContent = "";
  WHEELS.forEach((w, i) => {
    const b = el("button", i === 0 ? { class: "sel" } : {});
    b.append(w);
    b.onclick = () => selectWheel(i);
    sel.append(b);
  });

  const box = $("#manual-sliders");
  box.textContent = "";
  WHEELS.forEach((w) => {
    const lab = el("label", { class: "slider" });
    lab.append(`${w} `);
    const b = el("b");
    b.append(el("span", { id: `manv-${w}` }, "0"), "°");
    const s = el("input", { type: "range", id: `man-${w}`, min: "-90", max: "90",
                            step: "1", value: "0" });
    s.addEventListener("input", () => {
      document.getElementById(`manv-${w}`).textContent = s.value;
      post("/api/steer/manual", { wheel: w, angle: num(s.value) });
    });
    lab.append(b, s);
    box.append(lab);
  });
}

/* ═════════════════════════ TEST BENCH ══════════════════════════════
   One card per wheel, laid out FL FR / RL RR the same way round as the rover.
   Each card arms its steering and its drive independently, so any combination
   of the eight motors can be live at once and everything else holds still.

   The setpoints ride on the same 20 Hz tick as a drive command, so the server
   watchdog covers them: close the tab and every armed motor stops. */

const cards = {};          // wheel -> {refs into its card}

function benchPayload() {
  // A running routine owns the setpoints server-side, so send a bare keepalive
  // and let it drive; anything else would fight it every tick.
  if (routineRunning()) return { _test: true, selected: selWheel };
  return {
    _test: true, selected: selWheel, drive_mode: testDriveMode,
    angle: bench.angle, rpm: bench.rpm, iq: bench.iq,
    steer_on: bench.steer_on, drive_on: bench.drive_on,
  };
}

const driveLimit = () =>
  testDriveMode === "torque"
    ? (config ? Math.min(config.drive.limits.max_iq_A,
                         config.drive.limits.peak_iq_A) : 10)
    : (config ? config.drive.limits.max_speed_rpm : 200);

function setBenchAngle(w, deg) {
  bench.angle[w] = deg;
  const c = cards[w];
  if (!c) return;
  c.steerRange.value = deg;
  c.steerNum.value = deg.toFixed(1);
}

function setBenchRpm(w, rpm) {
  bench.rpm[w] = rpm;
  const c = cards[w];
  if (!c) return;
  c.driveRange.value = rpm;
  c.driveNum.value = rpm.toFixed(0);
}

function setBenchIq(w, a) {
  bench.iq[w] = a;
  const c = cards[w];
  if (!c) return;
  c.driveRange.value = a;
  c.driveNum.value = a.toFixed(1);
}

const setBenchDrive = (w, v) =>
  testDriveMode === "torque" ? setBenchIq(w, v) : setBenchRpm(w, v);
const benchDriveValue = (w) =>
  testDriveMode === "torque" ? bench.iq[w] : bench.rpm[w];

function armWheel(w, axis, on) {
  (axis === "steer" ? bench.steer_on : bench.drive_on)[w] = on;
  const c = cards[w];
  if (c) {
    (axis === "steer" ? c.steerArm : c.driveArm).checked = on;
    c.root.classList.toggle("armed", bench.steer_on[w] || bench.drive_on[w]);
  }
  post("/api/test", benchPayload());
}

function syncBenchInputs() {
  WHEELS.forEach((w) => {
    setBenchAngle(w, bench.angle[w]);
    setBenchDrive(w, benchDriveValue(w));
  });
}

/* ── one wheel card ──────────────────────────────────────────────────── */
function buildCard(w) {
  const root = el("div", { class: "wcard", "data-wheel": w });

  const head = el("div", { class: "wcard-head" });
  const name = el("b", {}, w);
  const ids = el("span", { class: "ids" }, "—");
  const sdot = el("span", { class: "dot", title: "steering motor online" });
  const ddot = el("span", { class: "dot", title: "drive motor online" });
  const pick = el("button", { class: "sel-btn", title: "show this module's settings" },
                  "select");
  pick.onclick = () => selectBenchWheel(w);
  head.append(name, ids, sdot, ddot, pick);
  root.append(head);

  // --- steering ---------------------------------------------------------
  const lim = steerLimit();
  const sTop = el("div", { class: "wsec-top" });
  const sArmLab = el("label");
  const steerArm = el("input", { type: "checkbox" });
  steerArm.onchange = () => armWheel(w, "steer", steerArm.checked);
  sArmLab.append(steerArm, "steer");
  const sMeas = el("span", { class: "meas" }, "—");
  sTop.append(sArmLab, sMeas);

  const sRow = el("div", { class: "wrow" });
  const steerRange = el("input", { type: "range", min: -lim, max: lim,
                                   step: "1", value: "0" });
  const steerNum = el("input", { type: "number", step: "0.5", value: "0" });
  const pushAngle = (v) => {
    setBenchAngle(w, clamp2(num(v), -steerLimit(), steerLimit()));
    if (!bench.steer_on[w]) armWheel(w, "steer", true);
  };
  steerRange.addEventListener("input", () => pushAngle(steerRange.value));
  steerNum.addEventListener("change", () => pushAngle(steerNum.value));
  sRow.append(steerRange, steerNum);

  const sErr = el("div", { class: "errbar" });
  const sErrFill = el("i");
  sErr.append(sErrFill);

  const sQuick = el("div", { class: "quick" });
  [-90, -45, 0, 45, 90].forEach((a) => {
    const b = el("button", {}, `${a}°`);
    b.onclick = () => pushAngle(a);
    sQuick.append(b);
  });
  const homeBtn = el("button", { title: "steer this module to its stored home" }, "home");
  homeBtn.onclick = () => {
    setBenchAngle(w, 0);
    post("/api/motor", { group: "steer", wheel: w, action: "go_home" });
  };
  sQuick.append(homeBtn);

  const sSec = el("div", { class: "wsec" });
  sSec.append(sTop, sRow, sErr, sQuick);
  root.append(sSec);

  // --- drive ------------------------------------------------------------
  const dTop = el("div", { class: "wsec-top" });
  const dArmLab = el("label");
  const driveArm = el("input", { type: "checkbox" });
  driveArm.onchange = () => armWheel(w, "drive", driveArm.checked);
  dArmLab.append(driveArm, "drive");
  const dMeas = el("span", { class: "meas" }, "—");
  dTop.append(dArmLab, dMeas);

  const dRow = el("div", { class: "wrow" });
  const dl = driveLimit();
  const driveRange = el("input", { type: "range", min: -dl, max: dl,
                                   step: "1", value: "0" });
  const driveNum = el("input", { type: "number", step: "1", value: "0" });
  const pushDrive = (v) => {
    setBenchDrive(w, clamp2(num(v), -driveLimit(), driveLimit()));
    if (!bench.drive_on[w]) armWheel(w, "drive", true);
  };
  driveRange.addEventListener("input", () => pushDrive(driveRange.value));
  driveNum.addEventListener("change", () => pushDrive(driveNum.value));
  dRow.append(driveRange, driveNum);

  const dQuick = el("div", { class: "quick" });
  [[-0.5, "−50%"], [-0.25, "−25%"], [0, "0"], [0.25, "25%"], [0.5, "50%"]]
    .forEach(([f, label]) => {
      const b = el("button", {}, label);
      b.onclick = () => pushDrive(f * driveLimit());
      dQuick.append(b);
    });
  const stopBtn = el("button", { title: "zero and disarm this wheel's drive" }, "stop");
  stopBtn.onclick = () => {
    setBenchDrive(w, 0);
    armWheel(w, "drive", false);
    post("/api/motor", { group: "drive", wheel: w, action: "stop" });
  };
  dQuick.append(stopBtn);

  const dSec = el("div", { class: "wsec" });
  dSec.append(dTop, dRow, dQuick);
  root.append(dSec);

  cards[w] = { root, ids, sdot, ddot, pick, steerArm, driveArm, steerRange,
               steerNum, driveRange, driveNum, sMeas, dMeas, sErrFill };
  return root;
}

function buildWheelGrid() {
  const grid = $("#wheelgrid");
  grid.textContent = "";
  WHEELS.forEach((w) => grid.append(buildCard(w)));
  selectBenchWheel(selWheel);
}

/* ── selection: card button or a click on the rover diagram ──────────── */
function selectBenchWheel(w) {
  selWheel = w;
  $("#sel-name").textContent = w;
  WHEELS.forEach((x) => {
    if (cards[x]) cards[x].pick.classList.toggle("on", x === w);
  });
  buildSelectedFields();
  post("/api/test", { selected: w });
}

const SEL_FIELDS = [
  { path: "steer.ids", label: "Steer CAN id", step: "1" },
  { path: "drive.ids", label: "Drive CAN id", step: "1" },
  { path: "steer.trim_deg", label: "Steer trim °", step: "0.1" },
  { path: "drive.speed_scale", label: "Drive speed scale", step: "0.01" },
  { path: "steer.min_deg", label: "Travel min ° (0=global)", step: "1" },
  { path: "steer.max_deg", label: "Travel max ° (0=global)", step: "1" },
  { path: "geometry.wheel_radius_override", label: "Wheel radius m (0=global)",
    step: "0.001" },
  { path: "steer.invert", label: "Invert steer", check: true },
  { path: "drive.invert", label: "Invert drive", check: true },
];

function buildSelectedFields() {
  const box = $("#sel-fields");
  if (!box || !config) return;
  box.textContent = "";
  SEL_FIELDS.forEach((f) => {
    const full = `${f.path}.${selWheel}`;
    box.append(fieldInput(f.check
      ? { path: full, label: f.label, type: "check" }
      : { path: full, label: f.label, step: f.step }));
  });

  const acts = $("#sel-actions");
  acts.textContent = "";
  const act = (label, group, action, confirmText) => {
    const b = el("button", { class: "btn sm" }, label);
    b.onclick = () => {
      if (confirmText && !confirm(confirmText)) return;
      post("/api/motor", { group, wheel: selWheel, action });
    };
    acts.append(b);
  };
  act("Set home here", "steer", "set_home",
      `Store ${selWheel}'s CURRENT position as 0°?\n\n` +
      "Align it first — this writes the zero into that steering driver's flash.");
  act("Go home", "steer", "go_home");
  act("Clear faults", "steer", "clear_faults");
  act("Read driver", "steer", "read");
  act("Push steer params", "steer", "push_params");
  act("Push drive params", "drive", "push_params");
  act("Free steer motor", "steer", "disable");
  act("Free drive motor", "drive", "disable");
}

/* ── group settings: the knobs you actually reach for on a bench ─────── */
const GRP_STEER = () => [
  N("steer.limit_deg", "Angle limit ±", "1", "°"),
  N("steer.max_rate_deg_s", "Soft ramp: rate", "10", "°/s"),
  N("steer.accel_deg_s2", "Soft ramp: accel", "10", "°/s²"),
  N("steer.hysteresis_deg", "Mirror hysteresis", "0.5", "°"),
  N("steer.limits.max_speed_rpm", "Max rpm", "1"),
  N("steer.limits.pos_max_speed_rpm", "Position-mode rpm", "1"),
  N("steer.limits.max_iq_A", "Max current", "0.1", "A"),
  N("steer.limits.accel_rpm_s", "Motor accel", "10", "rpm/s"),
  N("steer.counts_per_rev", "Counts / rev", "1"),
  N("steer.gear_ratio", "Gear ratio", "0.1"),
];

const GRP_DRIVE = () => [
  N("drive.limits.max_speed_rpm", "Max rpm", "1"),
  N("drive.limits.max_iq_A", "Max current", "0.1", "A"),
  N("drive.limits.accel_rpm_s", "Motor accel", "10", "rpm/s"),
  N("drive.gear_ratio", "Gear ratio", "0.1"),
  N("geometry.wheel_radius_m", "Wheel radius", "0.001", "m"),
  S("drive.brake_mode", "Brake mode", ["zero", "can_brake", "disable"]),
];

/* ── master bar and routines ─────────────────────────────────────────── */
const ROUTINE_FIELDS = [
  { key: "amplitude_deg", label: "Sweep ±°", step: "1" },
  { key: "target_rpm", label: "Test rpm", step: "1" },
  { key: "period_s", label: "Period s", step: "0.1" },
  { key: "cycles", label: "Cycles (0=∞)", step: "1" },
];

function initBench() {
  buildWheelGrid();

  $$("[data-master]").forEach((b) => {
    b.onclick = () => {
      const [axis, what] = b.dataset.master.split("-");
      WHEELS.forEach((w) => armWheel(w, axis, what === "all"));
    };
  });
  $$("[data-allangle]").forEach((b) => {
    b.onclick = () => {
      const a = num(b.dataset.allangle);
      WHEELS.forEach((w) => {
        setBenchAngle(w, a);
        if (!bench.steer_on[w]) armWheel(w, "steer", true);
      });
    };
  });

  $$("#t-drive-mode button").forEach((b) => {
    b.onclick = () => {
      testDriveMode = b.dataset.dm;
      $$("#t-drive-mode button").forEach((x) => x.classList.toggle("sel", x === b));
      const dl = driveLimit();
      WHEELS.forEach((w) => {
        const c = cards[w];
        c.driveRange.min = -dl;
        c.driveRange.max = dl;
        c.driveRange.step = testDriveMode === "torque" ? 0.1 : 1;
        c.driveNum.step = testDriveMode === "torque" ? 0.1 : 1;
      });
      syncBenchInputs();
      post("/api/test", benchPayload());
    };
  });

  const box = $("#t-routine-params");
  box.textContent = "";
  ROUTINE_FIELDS.forEach((f) => {
    const lab = el("label");
    lab.append(f.label);
    const inp = el("input", { type: "number", step: f.step, id: `t-${f.key}` });
    inp.value = benchDefault(f.key);
    lab.append(inp);
    box.append(lab);
  });

  $$("[data-routine]").forEach((b) => {
    b.onclick = () => {
      const body = { kind: b.dataset.routine, ...benchPayload() };
      ROUTINE_FIELDS.forEach((f) => { body[f.key] = num($(`#t-${f.key}`).value); });
      post("/api/test/routine", body);
    };
  });
  $("#b-t-routine-stop").onclick = () => post("/api/test/routine/stop", {});
  $("#b-t-stop").onclick = () => {
    WHEELS.forEach((w) => {
      bench.rpm[w] = 0; bench.iq[w] = 0;
      bench.drive_on[w] = false;
      if (cards[w]) cards[w].driveArm.checked = false;
    });
    syncBenchInputs();
    post("/api/test/stop", {});
  };

  $("#b-apply2").onclick = applyTuning;
  $("#b-push2").onclick = () => post("/api/config/push", {});
}

function benchDefault(key) {
  const t = (state && state.test) || {};
  const fallback = { amplitude_deg: 30, target_rpm: 30, period_s: 2, cycles: 3 };
  return t[key] !== undefined ? t[key] : fallback[key];
}

/* ── live readback ───────────────────────────────────────────────────── */
function renderBench(s) {
  if (view !== "test") return;
  const t = s.test || {};
  const running = !!t.routine;

  s.wheels.forEach((w) => {
    const c = cards[w.wheel];
    if (!c) return;
    const st = w.steer, dr = w.drive;

    c.ids.textContent = `S${st.id} / D${dr.id}`;
    c.sdot.classList.toggle("ok", st.online);
    c.ddot.classList.toggle("ok", dr.online);

    const faults = [...st.faults, ...dr.faults];
    c.root.classList.toggle("fault", faults.length > 0);
    c.root.classList.toggle("armed",
      bench.steer_on[w.wheel] || bench.drive_on[w.wheel]);

    c.sMeas.innerHTML = faults.length
      ? `<em>fault</em> ${faults.join(",")}`
      : `${st.angle.toFixed(1)}° <em>err</em> ${st.error.toFixed(1)}°`;
    c.dMeas.innerHTML = `${dr.rpm.toFixed(0)} rpm <em>·</em> ` +
      `${dr.iq.toFixed(2)} A <em>·</em> ${dr.temp}°C`;

    // Error bar: how far this module still is from where it was told to be.
    const frac = Math.min(Math.abs(st.error) / Math.max(steerLimit(), 1), 1);
    c.sErrFill.style.width = `${Math.max(frac * 100, st.error ? 2 : 0)}%`;
    c.sErrFill.classList.toggle("big", Math.abs(st.error) > 5);

    // A routine owns the setpoints, so follow them rather than fighting.
    if (running) {
      bench.angle[w.wheel] = t.angle[w.wheel];
      bench.rpm[w.wheel] = t.rpm[w.wheel];
      bench.iq[w.wheel] = t.iq[w.wheel];
      setBenchAngle(w.wheel, bench.angle[w.wheel]);
      setBenchDrive(w.wheel, benchDriveValue(w.wheel));
      c.steerArm.checked = !!(t.steer_on || {})[w.wheel];
      c.driveArm.checked = !!(t.drive_on || {})[w.wheel];
      bench.steer_on[w.wheel] = c.steerArm.checked;
      bench.drive_on[w.wheel] = c.driveArm.checked;
    }
  });

  const armed = (t.armed || []).join(", ") || "nothing";
  $("#bench-state").textContent =
    `${s.enabled ? "ENABLED" : "DISABLED"} · armed: ${armed}`;
  $("#t-status").textContent = running
    ? `Routine ${t.routine} running — cycle ${t.cycles_done + 1}` +
      (t.cycles > 0 ? ` of ${t.cycles}` : "") +
      ". The sliders follow it; press Stop routine to take back control."
    : (s.enabled
        ? "Armed motors follow their sliders; everything else holds its last " +
          "steering target with its drive at zero."
        : "Rover is DISABLED — nothing will move until you press Enable.");
}

/* ── view switching ──────────────────────────────────────────────────── */
function selectView(v) {
  view = v;
  $$("#views .vtab").forEach((b) => b.classList.toggle("active", b.dataset.view === v));
  $$("main.view").forEach((m) => m.classList.toggle("hidden", m.id !== `view-${v}`));
  stopAll();
  // The server mode follows the view, so leaving the bench cannot leave the
  // rover sitting in a mode whose controls are no longer on screen.
  post("/api/mode", { mode: v === "test" ? "test" : mode });
  if (v === "test") renderKeyHint();
}

/* ═════════════════════════ CONFIGURATION UI ═════════════════════════
   Every field in the config tree is declared once, here, as {path, label}.
   The form is generated from that, Apply walks the DOM back into a nested
   patch, and the server deep-merges it. Nothing is hard-coded twice. */

const N = (path, label, step = "0.01", unit = "") => ({ path, label, step, unit });
const C = (path, label) => ({ path, label, type: "check" });
const S = (path, label, options) => ({ path, label, type: "select", options });
const T = (path, label) => ({ path, label, type: "text" });
const H = (path, label) => ({ path, label, type: "hex" });
const HEAD = (label) => ({ head: label });
const NOTE = (text) => ({ note: text });

const RC_FIELDS = [
  C("rc.enabled", "Read the handset over MAVLink"),
  T("rc.port", "Serial port"),
  N("rc.baud", "Baud", "1", ""),
  T("rc.udp", "UDP / TCP source (wins over the serial port)"),
  N("rc.stream_hz", "Requested stream rate", "1", "Hz"),
  N("rc.stale_ms", "Treat RC as dead after", "10", "ms"),
  N("rc.pwm_floor", "Below this a channel is “no signal”", "10", "µs"),
];

const CFG_FIELDS = {
  geometry: [
    HEAD("Chassis"),
    N("geometry.wheelbase_m", "Wheelbase (length)", "0.005", "m"),
    N("geometry.track_m", "Track (width)", "0.005", "m"),
    N("geometry.wheel_radius_m", "Wheel radius", "0.001", "m"),
    N("geometry.scrub_radius_m", "Scrub radius", "0.001", "m"),
    C("geometry.use_module_positions", "Use per-module x/y instead"),
    C("geometry.spin_about_centroid", "Spin about wheel centroid"),
    HEAD("Ackermann"),
    N("geometry.ackermann_max_steer_deg", "Max steer at full input", "1", "°"),
    N("geometry.ackermann_rear_ratio", "Rear steer ratio (0–1)", "0.05"),
  ],
  motion: [
    HEAD("Speed envelope"),
    N("motion.max_linear_speed_ms", "Max forward", "0.05", "m/s"),
    N("motion.max_strafe_speed_ms", "Max strafe", "0.05", "m/s"),
    N("motion.max_yaw_rate_rads", "Max yaw rate", "0.05", "rad/s"),
    N("motion.boost_multiplier", "Boost multiplier", "0.1", "×"),
    HEAD("Smoothing and gating"),
    N("motion.velocity_slew_time_s", "Velocity slew time", "0.05", "s"),
    N("motion.steer_hold_threshold_ms", "Steer hold threshold", "0.01", "m/s"),
    N("motion.idle_center_delay_s", "Idle recentre delay (0=off)", "0.1", "s"),
    N("motion.centered_tolerance_deg", "Centred tolerance", "0.5", "°"),
    N("motion.ackermann_return_deg_s", "Ackermann self-centre (0=hold)", "10", "°/s"),
    N("motion.swerve_min_turn_radius_m", "Swerve tightest arc (0=auto)", "0.05", "m"),
    N("motion.swerve_yaw_window_deg", "Swerve yaw band ± fore/aft (90=all)", "1", "°"),
    N("motion.swerve_yaw_fade_deg", "Swerve yaw fade past band", "1", "°"),
    S("motion.align_gate", "Drive alignment gate",
      ["cosine", "hard", "both", "none"]),
  ],
  steer: [
    HEAD("Module travel and actuator model"),
    N("steer.limit_deg", "Steer limit ±", "1", "°"),
    N("steer.max_rate_deg_s", "Max steer rate", "10", "°/s"),
    N("steer.accel_deg_s2", "Steer acceleration", "10", "°/s²"),
    N("steer.hysteresis_deg", "Mirror hysteresis", "0.5", "°"),
    C("steer.allow_mirror", "Allow mirrored solutions"),
    HEAD("Encoder scaling"),
    N("steer.counts_per_rev", "Counts / rev", "1"),
    N("steer.gear_ratio", "Steer gear ratio", "0.1"),
    T("steer.model", "Model"),
    HEAD("Driver parameters (volatile — pushed on connect)"),
    N("steer.limits.max_speed_rpm", "Max rpm", "1"),
    N("steer.limits.pos_max_speed_rpm", "Position-mode rpm", "1"),
    N("steer.limits.max_iq_A", "Max Iq", "0.1", "A"),
    N("steer.limits.peak_iq_A", "Peak Iq (ceiling)", "0.1", "A"),
    N("steer.limits.accel_rpm_s", "Accel", "10", "rpm/s"),
    N("steer.limits.iq_ramp_A_s", "Iq ramp (0=skip)", "0.1", "A/s"),
    N("steer.limits.pos_kp", "Pos Kp", "0.1"),
    N("steer.limits.pos_ki", "Pos Ki", "0.01"),
    N("steer.limits.spd_kp", "Spd Kp", "0.01"),
    N("steer.limits.spd_ki", "Spd Ki", "0.001"),
  ],
  drive: [
    HEAD("Drive train"),
    N("drive.gear_ratio", "Extra gear ratio", "0.1"),
    S("drive.brake_mode", "Brake mode", ["zero", "can_brake", "disable"]),
    T("drive.model", "Model"),
    HEAD("Driver parameters (volatile — pushed on connect)"),
    N("drive.limits.max_speed_rpm", "Max rpm", "1"),
    N("drive.limits.max_iq_A", "Max Iq", "0.1", "A"),
    N("drive.limits.peak_iq_A", "Peak Iq (ceiling)", "0.1", "A"),
    N("drive.limits.accel_rpm_s", "Accel", "10", "rpm/s"),
    N("drive.limits.pos_max_speed_rpm", "Position-mode rpm", "1"),
    N("drive.limits.iq_ramp_A_s", "Iq ramp (0=skip)", "0.1", "A/s"),
    N("drive.limits.spd_kp", "Spd Kp", "0.01"),
    N("drive.limits.spd_ki", "Spd Ki", "0.001"),
    N("drive.limits.pos_kp", "Pos Kp", "0.1"),
    N("drive.limits.pos_ki", "Pos Ki", "0.01"),
  ],
  safety: [
    HEAD("Config file"),
    C("autosave", "Autosave every change to config.local.json"),
    HEAD("Chain"),
    N("safety.watchdog_ms", "Command watchdog", "50", "ms"),
    N("safety.steer_ready_deg", "Drive gate (hard)", "0.5", "°"),
    N("safety.max_body_speed_ms", "Hard speed ceiling", "0.1", "m/s"),
    N("safety.max_body_omega_rads", "Hard yaw ceiling", "0.1", "rad/s"),
    C("safety.require_home", "Refuse Enable until homed"),
    C("safety.disable_on_motor_loss", "Disable if a motor drops off the bus"),
    C("safety.estop_on_fault", "E-STOP on any driver fault"),
    HEAD("First power-up"),
    NOTE("The first time all 8 motors answer after the server starts — at " +
         "boot, or when the motors are switched on later — connect, Set " +
         "Home, enable, once. Set Home makes wherever the wheels are sitting " +
         "the new zero, so park them straight before powering up."),
    C("safety.auto_start", "Auto-start: connect → set home → enable"),
    HEAD("Recovery after a kill switch"),
    NOTE("Power cut: every motor is disabled at once and kept disabled, so a " +
         "driver coming back up is switched off rather than live and holding " +
         "— a motor that boots energised moves the wheel before anything " +
         "re-homes it, and that is what walks the zero. Power back: disable, " +
         "Set Home, connect, enable, in that order."),
    C("safety.auto_recover", "Auto-recover when the motors come back"),
    C("safety.auto_home_on_recover", "…including Set Home (before connecting)"),
    N("safety.recovery_settle_s", "Settle before recovering", "0.1", "s"),
    HEAD("Monitoring"),
    N("safety.temp_warn_C", "Temp warning", "1", "°C"),
    N("safety.temp_trip_C", "Temp trip (0=off)", "1", "°C"),
    N("safety.voltage_min_V", "Min bus volts (0=off)", "0.5", "V"),
    N("safety.voltage_max_V", "Max bus volts (0=off)", "0.5", "V"),
  ],
  can: [
    HEAD("Bus"),
    T("can.channel", "SocketCAN channel"),
    N("can.bitrate", "Bitrate", "1000", "bps"),
    N("can.control_hz", "Control rate", "1", "Hz"),
    N("can.poll_hz", "Telemetry poll rate", "0.5", "Hz"),
    S("can.poll_command", "Poll command", ["status", "fast", "angle"]),
    N("can.offline_after_s", "Mark offline after", "0.1", "s"),
    HEAD("Transmit pacing — raise these if you see ENOBUFS / error 105"),
    NOTE("A frame nobody ACKs is retransmitted forever, so an unpowered motor " +
         "fills the transmit queue. These keep the bus quiet enough that it " +
         "cannot. Deadbands of 0 disable the compression."),
    N("can.tx_deadband_deg", "Steer deadband", "0.01", "°"),
    N("can.tx_deadband_rpm", "Drive deadband", "0.1", "rpm"),
    N("can.idle_refresh_hz", "Unchanged-command refresh", "1", "Hz"),
    N("can.offline_probe_hz", "Probe rate, silent motor", "0.5", "Hz"),
    N("can.disabled_refresh_hz", "Disable repeat rate", "0.5", "Hz"),
    HEAD("Protocol"),
    H("can.protocol.tx_id_flag", "Master TX id flag"),
    N("can.protocol.counts_per_rev", "Protocol counts/rev", "1"),
  ],
};

const CANLOG_FIELDS = [
  C("can.log_enabled", "Start logging automatically on every Connect"),
  T("can.log_dir", "Log directory"),
];

const TXQ_FIELDS = [
  N("can.tx_queue_target", "Target queue length", "100", "frames"),
  N("can.tx_queue_warn_below", "Warn / auto-fix below", "10", "frames"),
  C("can.auto_fix_tx_queue", "Fix it automatically on every Connect"),
  HEAD("When a deeper queue is not enough"),
  NOTE("Queue depth only buys time — the frames at the head are being " +
       "retransmitted forever because nothing ACKs them, so the queue never " +
       "drains. These three stop it becoming an error at all: a full queue " +
       "drops the frame (it is resent next tick anyway), pauses transmitting " +
       "briefly so the queue can clear, and optionally caps the whole bus."),
  C("can.tx_drop_on_full", "Drop frames on a full queue instead of erroring"),
  N("can.tx_backoff_ms", "Pause after a full queue", "10", "ms"),
  N("can.tx_max_fps", "Bus-wide frame cap (0 = none)", "50", "fps"),
];

const PROTO_FIELDS = [
  HEAD("Command codes — change these if your firmware moved them"),
  H("can.protocol.read_status", "Read status"),
  H("can.protocol.read_fast", "Read fast"),
  H("can.protocol.read_angle", "Read angle"),
  H("can.protocol.read_speed", "Read speed"),
  H("can.protocol.read_iq", "Read Iq"),
  H("can.protocol.read_version", "Read version"),
  H("can.protocol.read_motor_info", "Read motor info"),
  H("can.protocol.clear_faults", "Clear faults"),
  H("can.protocol.set_home", "Set home"),
  H("can.protocol.go_home", "Go home"),
  H("can.protocol.pos_abs", "Position absolute"),
  H("can.protocol.pos_rel", "Position relative"),
  H("can.protocol.speed", "Speed"),
  H("can.protocol.torque", "Torque"),
  H("can.protocol.brake", "Brake"),
  H("can.protocol.disable", "Disable"),
  H("can.protocol.reset", "Reset"),
  H("can.protocol.max_speed_pos", "Max speed (pos mode)"),
  H("can.protocol.max_iq", "Max Iq"),
  H("can.protocol.accel", "Acceleration"),
  H("can.protocol.iq_ramp", "Iq ramp"),
  H("can.protocol.pos_kp", "Pos Kp"),
  H("can.protocol.pos_ki", "Pos Ki"),
  H("can.protocol.spd_kp", "Spd Kp"),
  H("can.protocol.spd_ki", "Spd Ki"),
];

/* Read one input back into its config value, or null if it is not usable yet
   (a half-typed number, a hex field mid-edit). */
function readField(inp) {
  if (inp.type === "checkbox") return inp.checked;
  if (inp.dataset.hex) {
    const v = parseInt(String(inp.value).trim(), 16);
    return Number.isFinite(v) ? v : null;
  }
  if (inp.tagName === "SELECT" || inp.type === "text") return inp.value;
  const v = parseFloat(inp.value);
  return Number.isFinite(v) ? v : null;
}

/* Send a single field the moment it changes, and let the server persist it.
   Bound to "change", never "input": on a number box "input" fires per
   keystroke, so typing 12 would briefly commit 1 — which on a CAN id field
   means briefly talking to the wrong motor. */
function applyOneField(inp) {
  const val = readField(inp);
  if (val === null) return;
  const patch = {};
  let node = patch;
  const parts = inp.dataset.path.split(".");
  parts.slice(0, -1).forEach((k) => { node = node[k] = node[k] || {}; });
  node[parts.at(-1)] = val;
  patchCfg(patch).then((res) => {
    config = res.config || res;
    inp.classList.remove("dirty");
    flashSaved();
    syncLimits();
    if (res.reconnect_required) noteReconnect();
  });
}

function autoApply(inp) {
  inp.addEventListener("input", () => inp.classList.add("dirty"));
  inp.addEventListener("change", () => applyOneField(inp));
  return inp;
}

function fieldInput(f) {
  if (f.type === "check") {
    const lab = el("label", { class: "chk" });
    const c = el("input", { type: "checkbox", "data-path": f.path });
    c.checked = !!dig(config, f.path);
    autoApply(c);
    lab.append(c, f.label);
    return lab;
  }
  const lab = el("label");
  lab.append(f.label);
  if (f.unit) lab.append(el("span", { class: "u" }, ` ${f.unit}`));
  let inp;
  if (f.type === "select") {
    inp = el("select", { "data-path": f.path });
    f.options.forEach((o) => {
      const opt = el("option", { value: o }, o);
      inp.append(opt);
    });
    inp.value = dig(config, f.path);
  } else if (f.type === "text") {
    inp = el("input", { type: "text", "data-path": f.path });
    inp.value = dig(config, f.path) ?? "";
  } else if (f.type === "hex") {
    inp = el("input", { type: "text", "data-path": f.path, "data-hex": "1" });
    inp.value = toHex(dig(config, f.path));
  } else {
    inp = el("input", { type: "number", step: f.step, "data-path": f.path });
    inp.value = dig(config, f.path) ?? 0;
  }
  autoApply(inp);
  lab.append(inp);
  return lab;
}

const toHex = (v) => `0x${Number(v || 0).toString(16).toUpperCase().padStart(2, "0")}`;

function buildFields(containerId, fields) {
  const box = $(containerId);
  if (!box) return;
  box.textContent = "";
  fields.forEach((f) => {
    if (f.head) { box.append(el("div", { class: "head" }, f.head)); return; }
    if (f.note) { box.append(el("div", { class: "note" }, f.note)); return; }
    box.append(fieldInput(f));
  });
}

/* ── per-wheel matrix: ids, direction, trim, travel, radius, position ── */
function buildWheelMatrix() {
  const box = $("#cfg-wheels");
  box.textContent = "";

  const table = (title, cols, cell) => {
    box.append(el("div", { class: "panel-title tight" }, title));
    const t = el("table", { class: "wmat" });
    const head = el("tr");
    head.append(el("th", {}, "Wheel"));
    cols.forEach((c) => head.append(el("th", {}, c.label)));
    t.append(el("thead", {}, head));
    const body = el("tbody");
    WHEELS.forEach((w) => {
      const tr = el("tr");
      tr.append(el("td", {}, w));
      cols.forEach((c) => {
        const td = el("td");
        td.append(cell(w, c));
        tr.append(td);
      });
      body.append(tr);
    });
    t.append(body);
    box.append(t);
  };

  const numCell = (w, c) => {
    const path = `${c.prefix}.${w}`;
    const inp = el("input", { type: "number", step: c.step || "0.1",
                              "data-path": path });
    inp.value = dig(config, path) ?? 0;
    return autoApply(inp);
  };
  const chkCell = (w, c) => {
    const path = `${c.prefix}.${w}`;
    const inp = el("input", { type: "checkbox", "data-path": path });
    inp.checked = !!dig(config, path);
    return autoApply(inp);
  };
  const cell = (w, c) => (c.check ? chkCell(w, c) : numCell(w, c));

  table("CAN device ids", [
    { label: "Steer id", prefix: "steer.ids", step: "1" },
    { label: "Drive id", prefix: "drive.ids", step: "1" },
  ], cell);

  table("Direction and trim", [
    { label: "Steer invert", prefix: "steer.invert", check: true },
    { label: "Drive invert", prefix: "drive.invert", check: true },
    { label: "Trim °", prefix: "steer.trim_deg", step: "0.1" },
    { label: "Speed scale", prefix: "drive.speed_scale", step: "0.01" },
  ], cell);

  table("Travel limits (0/0 = use the global ± limit)", [
    { label: "Min °", prefix: "steer.min_deg", step: "1" },
    { label: "Max °", prefix: "steer.max_deg", step: "1" },
  ], cell);

  table("Module position and radius (x forward, y left)", [
    { label: "x m", prefix: "geometry.module_x", step: "0.005" },
    { label: "y m", prefix: "geometry.module_y", step: "0.005" },
    { label: "Radius m (0 = global)", prefix: "geometry.wheel_radius_override",
      step: "0.001" },
  ], cell);

  box.append(el("p", { class: "hint" },
    "Module x/y only take effect with “Use per-module x/y” switched on in " +
    "Geometry. A per-wheel radius of 0 falls back to the global wheel radius; " +
    "set one to calibrate out a mismatched or worn tyre. Changing a CAN id " +
    "needs a Connect afterwards to re-open the bus."));
}

/* ── apply / reset ──────────────────────────────────────────────────── */
function applyTuning() {
  const patch = {};
  // Only the visible view contributes. The bench's selected-wheel panel and
  // the Setup per-wheel matrix address the same config paths, so collecting
  // both would let a stale hidden field clobber what you just typed.
  $$("main.view:not(.hidden) [data-path]").forEach((inp) => {
    let val;
    if (inp.type === "checkbox") val = inp.checked;
    else if (inp.dataset.hex) {
      val = parseInt(String(inp.value).trim(), 16);
      if (!Number.isFinite(val)) return;
    } else if (inp.tagName === "SELECT" || inp.type === "text") val = inp.value;
    else {
      val = parseFloat(inp.value);
      if (!Number.isFinite(val)) return;
    }
    let node = patch;
    const parts = inp.dataset.path.split(".");
    parts.slice(0, -1).forEach((p) => { node = node[p] = node[p] || {}; });
    node[parts.at(-1)] = val;
  });
  patchCfg(patch).then((res) => {
    config = res.config || res;
    $$("[data-path]").forEach((i) => i.classList.remove("dirty"));
    buildSelectedFields();
    syncLimits();
    flashSaved();
    if (res.reconnect_required) noteReconnect();
  });
}

let reconnectNoted = false;
function noteReconnect() {
  // Once per stretch of editing, not once per digit.
  if (reconnectNoted) return;
  reconnectNoted = true;
  setTimeout(() => { reconnectNoted = false; }, 4000);
  addLog({ t: Date.now() / 1000, level: "warn",
           msg: "CAN ids or bus settings changed — press Connect to re-open "
                + "the bus with them" });
}

/* True while the Ackermann steering slider is actually being dragged, so the
   self-centring below leaves it alone until it is let go. Without this the
   slider would spring out from under the pointer. */
let ackSliderHeld = false;

let savedTimer = null;
function flashSaved() {
  const p = $("#p-saved");
  if (!p) return;
  p.textContent = "saved";
  p.className = "pill ok";
  clearTimeout(savedTimer);
  savedTimer = setTimeout(() => {
    p.textContent = "autosave";
    p.className = "pill";
  }, 1200);
}

const CFG_SECTIONS = {
  geometry: "geometry", motion: "motion", steer: "steer", drive: "drive",
  can: "can", safety: "safety", controls: "bindings", wheels: null,
};

function resetSection() {
  const section = CFG_SECTIONS[cfgTab];
  const what = section || "geometry, steer and drive (per-wheel)";
  if (!confirm(`Reset ${what} to the built-in defaults?\n\n` +
               "This is not saved until you press Save to disk.")) return;
  const body = section ? { section } : {};
  post("/api/config/reset", body).then((res) => {
    config = res.config || res;
    rebuildConfigUI();
  });
}

function rebuildConfigUI() {
  Object.entries(CFG_FIELDS).forEach(([k, f]) => buildFields(`#cfg-${k}`, f));
  buildFields("#cfg-canlog", CANLOG_FIELDS);
  buildFields("#cfg-txq", TXQ_FIELDS);
  buildFields("#cfg-proto", PROTO_FIELDS);
  buildWheelMatrix();
  buildControlsUI();
  buildFields("#grp-steer", GRP_STEER());
  buildFields("#grp-drive", GRP_DRIVE());
  buildSelectedFields();
  syncLimits();
}

function syncLimits() {
  const m = motion();
  const lim = steerLimit();
  const v = m.max_linear_speed_ms, w = m.max_yaw_rate_rads;
  [["#s-omega", w], ["#s-spin", w], ["#s-diff-w", w], ["#s-ack-speed", v],
   ["#s-crab-s", v], ["#s-diff-v", v], ["#s-ack-steer", ackLimit()],
   ["#s-crab-h", lim]].forEach(([id, mx]) => {
    const s = $(id);
    if (s) { s.min = -mx; s.max = mx; }
  });
  const dl = driveLimit();
  WHEELS.forEach((w) => {
    const c = cards[w];
    if (!c) return;
    c.steerRange.min = -lim; c.steerRange.max = lim;
    c.driveRange.min = -dl; c.driveRange.max = dl;
  });
  $("#s-ack-rear").value = config ? config.geometry.ackermann_rear_ratio : 1;
  $("#v-ack-rear").textContent = num($("#s-ack-rear").value).toFixed(2);
  WHEELS.forEach((w2) => {
    const s = document.getElementById(`man-${w2}`);
    if (s) { s.min = -lim; s.max = lim; }
  });
}

/* ═══════════════════════ CONTROLS (bindings) UI ═════════════════════
   Keyboard keys and gamepad buttons are chips: click one to unbind it, click
   "+" and press the control to bind it. Axes are learned the same way — the
   axis that moves furthest wins, and which way you pushed it sets the invert
   flag. Edits go to the server immediately so you can try them straight away;
   Save to disk keeps them. */

function keyLabel(k) {
  return { " ": "Space", "arrowup": "↑", "arrowdown": "↓", "arrowleft": "←",
           "arrowright": "→", "escape": "Esc", "enter": "Enter", "tab": "Tab",
           "shift": "Shift", "control": "Ctrl", "alt": "Alt" }[k] || k.toUpperCase();
}

function saveBindings(patch) {
  patchCfg({ bindings: patch }).then((res) => {
    config = res.config || res;
    buildControlsUI();
    renderKeyHint();
  });
}

function chipRow(values, labelFn, onRemove, onAdd, liveFn) {
  const row = el("div", { class: "chips" });
  values.forEach((v) => {
    const live = liveFn && liveFn(v);
    const c = el("span", { class: `chip${live ? " live" : ""}`,
                           title: "click to unbind" }, labelFn(v));
    c.onclick = () => onRemove(v);
    row.append(c);
  });
  const add = el("span", { class: "chip add" }, "+");
  add.onclick = onAdd;
  row.append(add);
  return row;
}

function buildControlsUI() {
  const box = $("#cfg-controls");
  if (!box || !meta) return;
  box.textContent = "";
  const b = bindings();

  // ---- keyboard --------------------------------------------------------
  box.append(el("div", { class: "panel-title tight" }, "Keyboard"));
  const kt = el("table", { class: "bindtable" });
  kt.append(el("thead", {}, el("tr", {}, [
    el("th", {}, "Action"), el("th", {}, "Keys"), el("th", {}, "What it does")])));
  const kb = el("tbody");
  const allActions = [...meta.hold_actions, ...meta.press_actions];
  allActions.forEach((act) => {
    const tr = el("tr");
    tr.append(el("td", { class: "act" }, act));
    const td = el("td");
    td.append(chipRow(
      b.keyboard[act] || [], keyLabel,
      (k) => saveBindings({ keyboard: {
        [act]: (b.keyboard[act] || []).filter((x) => x !== k) } }),
      () => startCapture("key", act),
      (k) => keysDown.has(k)));
    tr.append(td);
    tr.append(el("td", { class: "desc" }, ACTION_HELP[act] || ""));
    kb.append(tr);
  });
  kt.append(kb);
  box.append(kt);

  // ---- gamepad ---------------------------------------------------------
  box.append(el("div", { class: "panel-title tight" }, "Gamepad"));
  const opts = el("div", { class: "tunegrid" });
  const enab = el("label", { class: "chk" });
  const enabIn = el("input", { type: "checkbox" });
  enabIn.checked = !!b.gamepad_enabled;
  enabIn.onchange = () => saveBindings({ gamepad_enabled: enabIn.checked });
  enab.append(enabIn, "Gamepad enabled");
  opts.append(enab);

  const idxLab = el("label");
  idxLab.append("Pad index (−1 = first)");
  const idxIn = el("input", { type: "number", step: "1" });
  idxIn.value = b.gamepad_index;
  idxIn.onchange = () => saveBindings({ gamepad_index: parseInt(idxIn.value, 10) });
  idxLab.append(idxIn);
  opts.append(idxLab);
  box.append(opts);

  // axes
  const at = el("table", { class: "bindtable" });
  at.append(el("thead", {}, el("tr", {}, [
    el("th", {}, "Axis"), el("th", {}, "Index"), el("th", {}, "Invert"),
    el("th", {}, "Deadzone"), el("th", {}, "Expo"), el("th", {}, "Scale"),
    el("th", {}, ""), el("th", {}, "What it does")])));
  const ab = el("tbody");
  meta.axis_actions.forEach((act) => {
    const spec = b.axes[act] || {};
    const tr = el("tr");
    tr.append(el("td", { class: "act" }, act));

    const field = (key, step, wide) => {
      const inp = el("input", { type: "number", step });
      inp.style.width = wide || "56px";
      inp.value = spec[key];
      inp.onchange = () =>
        saveBindings({ axes: { [act]: { [key]: num(inp.value) } } });
      return el("td", {}, inp);
    };
    tr.append(field("index", "1"));

    const inv = el("input", { type: "checkbox" });
    inv.checked = !!spec.invert;
    inv.onchange = () => saveBindings({ axes: { [act]: { invert: inv.checked } } });
    tr.append(el("td", {}, inv));

    tr.append(field("deadzone", "0.01"));
    tr.append(field("expo", "0.05"));
    tr.append(field("scale", "0.05"));

    const learn = el("button", { class: "btn sm" }, "Learn");
    learn.onclick = () => startCapture("axis", act);
    tr.append(el("td", {}, learn));
    tr.append(el("td", { class: "desc" }, AXIS_HELP[act] || ""));
    ab.append(tr);
  });
  at.append(ab);
  box.append(at);

  // buttons
  const bt = el("table", { class: "bindtable" });
  bt.append(el("thead", {}, el("tr", {}, [
    el("th", {}, "Action"), el("th", {}, "Buttons"), el("th", {}, "What it does")])));
  const bb = el("tbody");
  [...meta.hold_actions, ...meta.press_actions].forEach((act) => {
    const tr = el("tr");
    tr.append(el("td", { class: "act" }, act));
    const td = el("td");
    td.append(chipRow(
      b.buttons[act] || [], (i) => `btn ${i}`,
      (i) => saveBindings({ buttons: {
        [act]: (b.buttons[act] || []).filter((x) => x !== i) } }),
      () => startCapture("button", act),
      (i) => padButtonsLive[i]));
    tr.append(td);
    tr.append(el("td", { class: "desc" }, ACTION_HELP[act] || ""));
    bb.append(tr);
  });
  bt.append(bb);
  box.append(bt);

  // ---- SIYI / MAVLink RC ------------------------------------------------
  buildRcUI(box, b);

  // live tester
  box.append(el("div", { class: "panel-title tight" }, "Live gamepad"));
  const view = el("div", { class: "padview" });
  view.append(el("div", { class: "padbars", id: "padbars" }));
  view.append(el("div", { class: "padbtns", id: "padbtns" }));
  box.append(view);
  box.append(el("p", { class: "hint", id: "padinfo" },
    "Connect a pad and press a control — the bars and the lit buttons below " +
    "tell you which index it is. Gamepads only appear to a browser after the " +
    "first button press."));
}

/* ── RC (SIYI handset) bindings ──────────────────────────────────────
   Everything the gamepad section offers, in the units a transmitter actually
   speaks: channels rather than axis indices, and microsecond windows rather
   than button numbers. Learn works the same way — move the control and the
   channel that moved is the one that gets bound. */
function buildRcUI(box, b) {
  box.append(el("div", { class: "panel-title tight" },
                "RC handset (SIYI UniRC / MAVLink)"));
  box.append(el("p", { class: "hint" },
    "The handset is read off the Pixhawk as MAVLink RC_CHANNELS and mapped to " +
    "a command on the rover itself, on the frame that carries it — not here. " +
    "That is what keeps it responsive: doing this in the browser cost a " +
    "measured 76 ms before the rover moved, plus WiFi. It also means the " +
    "handset drives with no browser open, and that while its link is live it " +
    "is the only thing driving — the sliders on the Drive tab are ignored. " +
    "Channels are numbered from 1. If the radio drops, the command is put " +
    "down rather than held at whatever it was last doing."));

  const en = el("label", { class: "chk" });
  const enIn = el("input", { type: "checkbox" });
  enIn.checked = !!b.rc_enabled;
  enIn.onchange = () => saveBindings({ rc_enabled: enIn.checked });
  en.append(enIn, "RC input enabled (hands control to the handset)");
  box.append(el("div", { class: "tunegrid" }, en));

  box.append(el("div", { class: "tunegrid", id: "cfg-rc" }));

  const row = el("div", { class: "btnrow wrap" });
  const rec = el("button", { class: "btn sm" }, "Reconnect RC link");
  rec.onclick = () => post("/api/rc/reconnect", {});
  row.append(rec);
  row.append(el("span", { class: "hint", id: "rc-link-status" }, ""));
  box.append(row);

  // ---- axes -------------------------------------------------------------
  const at = el("table", { class: "bindtable" });
  at.append(el("thead", {}, el("tr", {}, [
    el("th", {}, "Axis"), el("th", {}, "CH"), el("th", {}, "Reverse"),
    el("th", {}, "Min µs"), el("th", {}, "Mid µs"), el("th", {}, "Max µs"),
    el("th", {}, "Deadzone"), el("th", {}, "Expo"), el("th", {}, "Scale"),
    el("th", {}, ""), el("th", {}, "What it does")])));
  const ab = el("tbody");
  meta.axis_actions.forEach((act) => {
    const spec = (b.rc_axes || {})[act] || {};
    const tr = el("tr");
    tr.append(el("td", { class: "act" }, act));

    const field = (key, step, width) => {
      const inp = el("input", { type: "number", step });
      inp.style.width = width || "56px";
      inp.value = spec[key];
      inp.onchange = () =>
        saveBindings({ rc_axes: { [act]: { [key]: num(inp.value) } } });
      return el("td", {}, inp);
    };
    tr.append(field("channel", "1", "46px"));

    const inv = el("input", { type: "checkbox" });
    inv.checked = !!spec.invert;
    inv.onchange = () => saveBindings({ rc_axes: { [act]: { invert: inv.checked } } });
    tr.append(el("td", {}, inv));

    tr.append(field("min", "5", "58px"));
    tr.append(field("mid", "5", "58px"));
    tr.append(field("max", "5", "58px"));
    tr.append(field("deadzone", "0.01"));
    tr.append(field("expo", "0.05"));
    tr.append(field("scale", "0.05"));

    const cell = el("td", { class: "rcchips" });
    const learn = el("button", { class: "btn sm" }, "Learn");
    learn.onclick = () => startCapture("rcaxis", act);
    /* Centre is worth its own button: a gimbal's rest position is a fact about
       that handset, and typing it in by eye is how you end up with a rover
       that creeps. */
    const ctr = el("button", { class: "btn sm" }, "Centre");
    ctr.onclick = () => {
      const raw = rcRaw(spec.channel);
      if (raw === null) { alert("No live signal on that channel."); return; }
      saveBindings({ rc_axes: { [act]: { mid: Math.round(raw) } } });
    };
    cell.append(learn, ctr);
    tr.append(cell);
    tr.append(el("td", { class: "desc" }, AXIS_HELP[act] || ""));
    ab.append(tr);
  });
  at.append(ab);
  box.append(at);

  // ---- switches ---------------------------------------------------------
  const bt = el("table", { class: "bindtable" });
  bt.append(el("thead", {}, el("tr", {}, [
    el("th", {}, "Action"), el("th", {}, "Switch positions"),
    el("th", {}, "What it does")])));
  const bb = el("tbody");
  [...meta.hold_actions, ...meta.press_actions].forEach((act) => {
    const list = (b.rc_buttons || {})[act] || [];
    const tr = el("tr");
    tr.append(el("td", { class: "act" }, act));
    const td = el("td");
    td.append(chipRow(
      list,
      (t) => `CH${t.channel} ${t.lo}–${t.hi}`,
      (t) => saveBindings({ rc_buttons: { [act]: list.filter((x) => x !== t) } }),
      () => startCapture("rcswitch", act),
      (t) => rcFresh() && rcSwitchOn(t)));
    tr.append(td);
    tr.append(el("td", { class: "desc" }, ACTION_HELP[act] || ""));
    bb.append(tr);
  });
  bt.append(bb);
  box.append(bt);
  box.append(el("p", { class: "hint" },
    "A position is live while its channel reads at or above the low edge and " +
    "below the high edge, so the six windows of an M1–M6 knob can be written " +
    "back to back without two of them claiming the same microsecond. Hold " +
    "actions (boost, slow, brake) are live for as long as the switch sits in " +
    "the window; the rest fire once, as the switch enters it. Click a chip to " +
    "remove it, “+” then move the control to add one. The bench is " +
    "deliberately not reachable from the handset: it drives one motor at a " +
    "time with the rover on stands, which is not something to switch into " +
    "from a radio."));

  box.append(el("div", { class: "panel-title tight" }, "Live RC channels"));
  box.append(el("div", { class: "rcbars", id: "rcbars" }));
  box.append(el("p", { class: "hint", id: "rcinfo" }, ""));
  buildFields("#cfg-rc", RC_FIELDS);
}

/* Which actions a channel currently feeds — so the monitor below can say what
   CH4 is for without anyone cross-referencing two tables. */
function rcChannelUsers(ch) {
  const b = bindings(), out = [];
  Object.entries(b.rc_axes || {}).forEach(([act, s]) => {
    if (s && s.channel === ch) out.push(act.replace("axis_", ""));
  });
  Object.entries(b.rc_buttons || {}).forEach(([act, list]) => {
    if ((list || []).some((t) => t.channel === ch) && !out.includes(act)) {
      out.push(act);
    }
  });
  return out;
}

function renderRcTester() {
  const bars = $("#rcbars");
  if (!bars || cfgTab !== "controls") return;
  const n = (meta && meta.rc_channels) || 16;
  bars.textContent = "";
  for (let i = 1; i <= n; i++) {
    const raw = rcChan[i - 1];
    const users = rcChannelUsers(i);
    const row = el("div", { class: `rcbar${users.length ? " bound" : ""}` });
    row.append(el("span", {}, `CH${i}`));
    const track = el("div", { class: "track" });
    track.append(el("div", { class: "mid" }));
    if (raw !== null && raw !== undefined) {
      const pin = el("div", { class: "pin" });
      pin.style.left = `${clamp2((raw - 1000) / 10, 0, 100)}%`;
      track.append(pin);
    }
    row.append(track);
    row.append(el("span", {}, raw === null || raw === undefined ? "–" : String(raw)));
    if (users.length) row.append(el("span", { class: "who" }, users.join(", ")));
    bars.append(row);
  }
  const info = $("#rcinfo");
  if (info) info.textContent = rcSummary();
  const link = $("#rc-link-status");
  if (link) link.textContent = rcSummary();
}

function rcSummary() {
  if (!rcState) return "No RC status yet.";
  const bits = [rcState.msg || rcState.state];
  if (rcState.state === "connected") {
    bits.push(`${rcState.hz.toFixed(1)} Hz`, `${rcState.packets} packets`);
    bits.push(rcState.age === null ? "no RC frames yet"
                                   : `last frame ${rcState.age.toFixed(2)} s ago`);
    if (rcState.health === false) bits.push("receiver reports UNHEALTHY");
    if (rcState.hz && rcState.hz < 25) {
      bits.push(`SLOW STREAM — ${rcState.hz.toFixed(0)} Hz adds ` +
                `~${Math.round(1000 / rcState.hz)} ms of lag on its own; ` +
                `raise SR*_RC_CHAN / the stream rate on the autopilot`);
    }
  }
  if (!rcState.wanted) bits.push("RC input switched off");
  if (rcState.driving) {
    bits.push(`DRIVING — scale ${Math.round((rcState.scale || 0) * 100)}%` +
              (rcState.boost ? " · BOOST" : "") +
              (rcState.slow ? " · SLOW" : ""));
  }
  return bits.join(" · ");
}

/* While the handset is driving, the GUI's sticks and sliders do nothing --
   the server ignores them. Saying so is better than letting someone drag a
   slider and wonder why the rover will not move. */
function renderRcBanner() {
  const el2 = $("#rc-banner");
  if (!el2) return;
  const on = rcDriving();
  el2.classList.toggle("hidden", !on);
  if (on) {
    el2.textContent =
      `RC IN CONTROL — the handset is driving (${(rcState.hz || 0).toFixed(0)} Hz, ` +
      `scale ${Math.round((rcState.scale || 0) * 100)}%` +
      (rcState.boost ? ", boost" : "") + (rcState.slow ? ", slow" : "") +
      "). The controls below are ignored until the radio stops or RC input is " +
      "switched off in Setup → Controls.";
  }
}

function renderRcPill() {
  const p = $("#p-rc");
  if (!p) return;
  const st = rcState;
  if (!st || st.state === "off") { p.classList.add("hidden"); return; }
  p.classList.remove("hidden");
  if (st.driving) {
    // The rate matters enough to live on the pill: an autopilot streaming
    // RC_CHANNELS at its 4-10 Hz default is 100-250 ms of lag on its own, and
    // that is invisible unless it is put somewhere you look.
    pill("#p-rc", `RC DRIVING · ${st.hz.toFixed(0)} Hz`,
         st.hz >= 25 ? "ok" : "warn");
  } else if (!st.wanted) {
    pill("#p-rc", "rc off", "");
  } else if (st.state === "connected") {
    pill("#p-rc", "rc no signal", "bad");
  } else {
    pill("#p-rc", `rc ${st.state}`, st.state === "connecting" ? "warn" : "bad");
  }
}

function renderPadTester() {
  const bars = $("#padbars");
  if (!bars || cfgTab !== "controls") return;
  bars.textContent = "";
  padAxesLive.forEach((v, i) => {
    const row = el("div", { class: "padbar" });
    row.append(el("span", {}, `axis ${i}`));
    const track = el("div", { class: "track" });
    const fill = el("div", { class: "fill" });
    const pct = Math.abs(v) * 50;
    fill.style.left = `${v < 0 ? 50 - pct : 50}%`;
    fill.style.width = `${pct}%`;
    track.append(fill);
    row.append(track, el("span", {}, v.toFixed(2)));
    bars.append(row);
  });
  const btns = $("#padbtns");
  btns.textContent = "";
  padButtonsLive.forEach((on, i) => {
    btns.append(el("span", { class: on ? "on" : "" }, String(i)));
  });
  const info = $("#padinfo");
  if (info && padId) info.textContent = `Connected: ${padId}`;
}

/* ── capture overlay ────────────────────────────────────────────────── */
function startCapture(kind, action) {
  const isRc = kind === "rcaxis" || kind === "rcswitch";
  // Rest is whatever the device was showing the instant we started asking, so
  // "which control moved" is answerable without knowing anything about it.
  capture = { kind, action, rest: isRc ? rcChan.slice() : padAxesLive.slice() };
  const titles = {
    key: "Press a key…", button: "Press a gamepad button…",
    axis: "Move an axis fully one way…",
    rcaxis: "Move a stick on the handset fully one way…",
    rcswitch: "Move a switch on the handset to the position you want…",
  };
  const subs = {
    axis: " — the direction you push sets the invert flag",
    rcaxis: " — the direction you push sets the reverse flag",
    rcswitch: " — a window is set around wherever it lands",
  };
  $("#capture-title").textContent = titles[kind];
  $("#capture-sub").textContent = `binding to ${action}${subs[kind] || ""}` +
    (isRc && !rcFresh() ? " · NO LIVE RC — check the link first" : "");
  $("#capture").classList.remove("hidden");
}

function cancelCapture() {
  capture = null;
  $("#capture").classList.add("hidden");
}

function finishCapture(value) {
  const cap = capture;
  capture = null;
  $("#capture").classList.add("hidden");
  if (!cap) return;
  const b = bindings();
  if (cap.kind === "key") {
    const cur = b.keyboard[cap.action] || [];
    if (!cur.includes(value)) saveBindings({ keyboard: { [cap.action]: [...cur, value] } });
  } else if (cap.kind === "button") {
    const cur = b.buttons[cap.action] || [];
    if (!cur.includes(value)) saveBindings({ buttons: { [cap.action]: [...cur, value] } });
  } else if (cap.kind === "axis") {
    saveBindings({ axes: { [cap.action]: value } });
  } else if (cap.kind === "rcaxis") {
    saveBindings({ rc_axes: { [cap.action]: value } });
  } else if (cap.kind === "rcswitch") {
    const cur = (bindings().rc_buttons || {})[cap.action] || [];
    // Two identical windows on one action would just fight each other.
    const dup = cur.some((t) => t.channel === value.channel &&
                                t.lo === value.lo && t.hi === value.hi);
    if (!dup) saveBindings({ rc_buttons: { [cap.action]: [...cur, value] } });
  }
}

/* ───────────────────────────── rendering ───────────────────────────── */
function onState(s) {
  state = s;
  rcState = s.rc || null;
  // The scale and boost in force come from the server, so the handset's
  // switches and the GUI's buttons are showing the same one number.
  if (typeof s.scale === "number" && s.scale !== scale) {
    scale = s.scale;
    renderScalePill();
  }
  if (!!s.boost !== boostActive) { boostActive = !!s.boost; renderScalePill(); }
  renderPills(s);
  if (view === "drive") { renderTable(s); renderViz(s, "#viz", false); }
  if (view === "test") { renderViz(s, "#viz2", true); renderBench(s); }
  if (view === "setup") { renderPadTester(); renderRcTester(); }
  if (view === "ros" && typeof renderRos === "function") renderRos(s);   // ros.js
  (s.log || []).forEach(addLog);
}

function pill(id, text, cls) {
  const p = $(id);
  p.textContent = text;
  p.className = `pill${cls ? " " + cls : ""}`;
}

function renderCanLog(s) {
  const el2 = $("#canlog-status");
  if (!el2) return;
  const l = s.can_log || {};
  el2.textContent = l.enabled
    ? `— recording ${l.frames} frames to ${l.path}` +
      (l.dropped ? ` (${l.dropped} dropped)` : "")
    : (l.path ? `— stopped, last trace: ${l.path}` : "— not running");
}

function renderTxQueuePill(s) {
  const p = $("#p-txq");
  const status = $("#txq-status");
  if (s.sim || s.tx_queue_len === null || s.tx_queue_len === undefined) {
    p.classList.add("hidden");
    if (status) status.textContent = "(not applicable in --sim)";
    return;
  }
  p.classList.remove("hidden");
  if (s.tx_queue_low) {
    p.textContent = `TXQ ${s.tx_queue_len} · FIX`;
    p.className = "pill bad";
    p.onclick = () => post("/api/can/fix-queue", {}).then((r) => {
      if (!r.ok) alert(r.msg || "Could not raise the queue -- see the event log.");
    });
    p.style.cursor = "pointer";
  } else {
    p.textContent = `txq ${s.tx_queue_len}`;
    p.className = "pill";
    p.onclick = null;
    p.style.cursor = "default";
  }
  if (status) {
    status.textContent = s.tx_queue_low
      ? `— currently ${s.tx_queue_len} frames, below the ${s.tx_queue_target ?? "?"} target. This is very likely the cause of any ENOBUFS error.`
      : `— currently ${s.tx_queue_len} frames (target ${s.tx_queue_target ?? "?"}), healthy.`;
  }
}

function renderBusHealth(s) {
  const btn = $("#b-one-shot");
  if (btn) {
    btn.textContent = `One-shot: ${s.one_shot ? "ON" : "off"}`;
    btn.classList.toggle("on", !!s.one_shot);
    btn.disabled = !!s.sim;
  }
  const recover = $("#b-can-recover");
  if (recover) recover.disabled = !!s.sim;

  // The jam banner is the whole point of the rate table: it names the node
  // rather than leaving you to read eight identical ENOBUFS lines.
  const warn = $("#jam-warn");
  if (warn) {
    if (s.jam_id !== null && s.jam_id !== undefined) {
      warn.classList.remove("hidden");
      warn.textContent =
        `id ${s.jam_id}${s.jam_name ? " (" + s.jam_name + ")" : ""} is ` +
        `flooding the bus at ${Math.round(s.jam_rate).toLocaleString()} ` +
        `frames/s — nothing else can get a frame out. Power-cycle that node ` +
        `or unplug it from the bus. A bigger queue cannot fix this.`;
    } else {
      warn.classList.add("hidden");
    }
  }

  const tb = $("#rxrate tbody");
  if (!tb) return;
  tb.textContent = "";
  const rates = s.rx_rate_by_id || {};
  const ids = Object.keys(rates).sort((a, b) => Number(a) - Number(b));
  if (!ids.length) {
    tb.appendChild(el("tr", {}, [el("td", {}, "nothing received yet")]));
    return;
  }
  ids.forEach((id) => {
    const jam = String(s.jam_id) === String(id);
    tb.appendChild(el("tr", {}, [
      el("td", jam ? { class: "jam" } : {}, id),
      el("td", jam ? { class: "jam" } : {}, Math.round(rates[id]).toLocaleString() + " f/s"),
    ]));
  });
}

/* A steering fault that may have moved the wheel's zero -- typically the
   kill switch cutting motor power mid-move -- blocks Enable until the
   operator makes a call. Surfaced right where they are already looking to
   drive, not buried in Setup. */
function renderDriftBanner(s) {
  const banner = $("#drift-banner");
  const flagged = s.needs_rehome_ack || [];
  // Recovery in flight takes the banner over: it is the more immediate news,
  // and it may well clear the drift flag itself if auto-home is on.
  if (s.recovering || (s.lost_motors || []).length) {
    banner.classList.remove("hidden");
    $("#drift-text").textContent = s.recovering
      ? "Motors are back — reconnecting and re-enabling automatically…"
      : `${(s.lost_motors || []).join(", ")} off the bus — disabled. ` +
        "Waiting for them to answer again.";
    $("#b-drift-home").classList.add("hidden");
    $("#b-drift-ack").classList.add("hidden");
    return;
  }
  $("#b-drift-home").classList.remove("hidden");
  $("#b-drift-ack").classList.remove("hidden");
  if (!flagged.length) { banner.classList.add("hidden"); return; }
  banner.classList.remove("hidden");
  $("#drift-text").textContent =
    `${flagged.join(", ")}: faulted since the last home (kill switch?) -- ` +
    "the zero may have shifted. Align and Set Home, or acknowledge to keep " +
    "driving on the possibly-drifted zero.";
  $("#b-drift-home").onclick = () => post("/api/home", { wheels: flagged });
  $("#b-drift-ack").onclick = () => {
    if (confirm(`Trust ${flagged.join(", ")}'s current zero without ` +
                "re-homing?\n\nOnly do this if you have checked the wheel " +
                "and it looks straight -- a real drift will stay baked in " +
                "until the next Set Home."))
      post("/api/faults/acknowledge", {});
  };
}

function renderPills(s) {
  if (typeof renderRosPill === "function") renderRosPill(s);            // ros.js
  renderTxQueuePill(s);
  renderCanLog(s);
  renderBusHealth(s);
  const busText = s.connected
    ? `${s.bus}${s.bus_state ? " · " + s.bus_state : ""}`
    : "bus offline";
  pill("#p-bus", busText, s.connected ? "ok" : "bad");
  pill("#p-enabled", s.enabled ? "ENABLED" : "disabled", s.enabled ? "ok" : "");
  if (s.needs_rehome_ack && s.needs_rehome_ack.length) {
    pill("#p-homed", `RE-HOME ${s.needs_rehome_ack.join(",")}`, "bad");
  } else {
    pill("#p-homed", s.homed ? "homed" : "NOT HOMED", s.homed ? "ok" : "warn");
  }
  renderDriftBanner(s);
  const align = s.braking ? "braking"
    : (s.recentering ? "centring" : (s.steer_ready ? "aligned" : "slewing"));
  pill("#p-ready", align, s.steer_ready && !s.braking ? "ok" : "warn");
  pill("#p-wd", s.watchdog_tripped ? "wd tripped" : "wd ok",
       s.watchdog_tripped ? "warn" : "");
  pill("#p-pad", padId ? `pad ${padId.slice(0, 16)}` : "no pad", padId ? "ok" : "");
  renderRcPill();
  renderRcBanner();
  renderScalePill();
  $("#b-can-up").disabled = !!s.sim;
  $("#b-can-down").disabled = !!s.sim;
  $("#b-enable").classList.toggle("on", s.enabled);
  $("#b-enable").textContent = s.enabled ? "Disable" : "Enable";
  $("#b-estop").classList.toggle("latched", s.estop);
  $("#b-estop").textContent = s.estop ? "CLEAR E-STOP" : "E-STOP";
  $("#b-brake").classList.toggle("on", !!s.braking);
  const q = s.tx_queue_len;
  $("#tel-meta").textContent =
    `${s.loop_hz} Hz · rx ${s.rx_count} · tx err ${s.tx_errors}` +
    (s.tx_full ? ` · queue full x${s.tx_full}` : "") +
    (s.tx_dropped ? ` · dropped ${s.tx_dropped}` : "") +
    (s.tx_holding ? " · TX PAUSED" : "") +
    (s.one_shot ? " · one-shot" : "") +
    (q !== null && q !== undefined ? ` · txqueuelen ${q}` : "") +
    ` · wheel ceiling ${s.max_wheel_ms} m/s`;
}

function renderTable(s) {
  const tb = $("#tel tbody");
  tb.textContent = "";
  const armed = new Set(view === "test" ? (s.test.armed || []) : []);
  s.wheels.forEach((w) => {
    const st = w.steer, dr = w.drive;
    const faults = [...st.faults, ...dr.faults].join(",");
    const cls = [st.online && dr.online ? "" : "offline",
                 armed.has(w.wheel) ? "armed" : ""].filter(Boolean).join(" ");
    const tr = el("tr", cls ? { class: cls } : {});
    const cells = [
      w.wheel, st.angle.toFixed(1), st.target.toFixed(1), st.error.toFixed(1),
      w.mirrored ? "↺" : "·",
      dr.rpm.toFixed(0), dr.target_rpm.toFixed(0), dr.iq.toFixed(2),
      `${(dr.volt || st.volt).toFixed(1)}V`,
      Math.max(st.temp, dr.temp), `${st.mode}/${dr.mode}`, faults || "—",
    ];
    cells.forEach((c, i) => {
      const attrs = {};
      if (i === cells.length - 1 && faults) attrs.class = "fault";
      if (i === 4 && w.mirrored) attrs.class = "mir";
      const td = el("td", attrs);
      td.append(String(c));
      tr.append(td);
    });
    tb.append(tr);
  });
}

/* Top view. Body frame x forward, y left; screen y is down, so a body angle θ
   maps to an SVG rotation of −θ and forward maps to screen-up. */
function renderViz(s, target, clickable) {
  const svg = $(target || "#viz");
  if (!svg) return;
  svg.textContent = "";
  const cx = 170, cy = 190;
  const pts = (s.wheels || []).map((w) => [w.x, w.y]);
  if (!pts.length) return;
  const spanX = Math.max(...pts.map((p) => Math.abs(p[0]))) * 2 || 0.6;
  const spanY = Math.max(...pts.map((p) => Math.abs(p[1]))) * 2 || 0.5;
  const scl = 130 / Math.max(spanX, spanY, 0.05);
  const toScreen = (x, y) => [cx - y * scl, cy - x * scl];

  const CH = { body: "#1d1f23", edge: "#3a3e46", grey: "#6c7178",
               orange: "#ff8c1a", white: "#f4f5f7", alert: "#ff3d00",
               cyan: "#35c8d8" };
  const g = svgEl("g");
  svg.append(g);

  const [bx, by] = toScreen(spanX / 2, spanY / 2);
  g.append(svgEl("rect", {
    x: bx, y: by, width: spanY * scl, height: spanX * scl, rx: 10,
    fill: CH.body, stroke: CH.edge, "stroke-width": 1.5,
  }));
  g.append(svgEl("path", { d: `M ${cx} ${by - 20} l 8 15 h -16 z`, fill: CH.grey }));
  const fwd = svgEl("text", { x: cx, y: by - 26, fill: CH.grey, "font-size": "9.5",
                              "text-anchor": "middle", "letter-spacing": "1.5" });
  fwd.textContent = "FORWARD";
  g.append(fwd);

  const icr = solveICR(s.wheels);
  if (icr) {
    const [ix, iy] = toScreen(icr[0], icr[1]);
    if (ix > 6 && ix < 334 && iy > 6 && iy < 394) {
      g.append(svgEl("circle", { cx: ix, cy: iy, r: 4, fill: CH.orange }));
      g.append(svgEl("circle", { cx: ix, cy: iy, r: 10, fill: "none",
                                 stroke: CH.orange, "stroke-opacity": ".45" }));
    }
  }

  const armed = new Set(view === "test" ? (s.test.armed || []) : []);
  const maxRpm = config ? config.drive.limits.max_speed_rpm : 200;

  s.wheels.forEach((w) => {
    const [sx, sy] = toScreen(w.x, w.y);
    const target = w.steer.target, actual = w.steer.angle, rpm = w.drive.rpm;
    const bad = w.steer.faults.length || w.drive.faults.length;

    // commanded angle: dashed outline
    g.append(svgEl("rect", {
      x: sx - 10, y: sy - 22, width: 20, height: 44, rx: 3,
      transform: `rotate(${-target} ${sx} ${sy})`,
      fill: "none", stroke: armed.has(w.wheel) ? CH.cyan : CH.grey,
      "stroke-width": armed.has(w.wheel) ? 1.8 : 1.2, "stroke-dasharray": "4 3",
    }));
    // measured angle: solid
    g.append(svgEl("rect", {
      x: sx - 7, y: sy - 18, width: 14, height: 36, rx: 2,
      transform: `rotate(${-actual} ${sx} ${sy})`,
      fill: bad ? CH.alert : (w.mirrored ? CH.cyan : CH.orange),
    }));
    // drive speed: white bar along the wheel heading
    if (Math.abs(rpm) > 0.5) {
      const len = 16 + Math.min(30, (Math.abs(rpm) / maxRpm) * 30);
      g.append(svgEl("line", {
        x1: sx, y1: sy, x2: sx, y2: sy - Math.sign(rpm) * len,
        transform: `rotate(${-actual} ${sx} ${sy})`,
        stroke: CH.white, "stroke-width": 2.5, "stroke-linecap": "round",
      }));
    }
    const t1 = svgEl("text", { x: sx, y: sy + 38, fill: CH.white, "font-size": "11.5",
                               "text-anchor": "middle", "font-weight": "600" });
    t1.textContent = `${w.wheel} ${actual.toFixed(0)}°`;
    g.append(t1);
    const t2 = svgEl("text", { x: sx, y: sy + 51, fill: CH.grey, "font-size": "10",
                               "text-anchor": "middle" });
    t2.textContent = `${rpm.toFixed(0)} rpm`;
    g.append(t2);

    if (clickable) {
      // A transparent hit target over the whole module, so clicking anywhere
      // near a wheel selects it rather than needing the 14px rectangle.
      const hit = svgEl("rect", { x: sx - 26, y: sy - 30, width: 52, height: 86,
                                  fill: "transparent", cursor: "pointer" });
      hit.addEventListener("click", () => selectBenchWheel(w.wheel));
      if (w.wheel === selWheel) {
        g.append(svgEl("rect", {
          x: sx - 24, y: sy - 28, width: 48, height: 82, rx: 5, fill: "none",
          stroke: CH.cyan, "stroke-width": 1.4, "stroke-dasharray": "3 3",
        }));
      }
      g.append(hit);
    }
  });
}

/* Intersection of the perpendiculars to two commanded wheel headings. */
function solveICR(wheels) {
  const pick = wheels.filter((w) => ["FL", "RR"].includes(w.wheel));
  if (pick.length < 2) return null;
  const lines = pick.map((w) => {
    const th = (w.steer.target * Math.PI) / 180;
    return [[w.x, w.y], [-Math.sin(th), Math.cos(th)]];
  });
  const [[p1, d1], [p2, d2]] = lines;
  const den = d1[0] * d2[1] - d1[1] * d2[0];
  if (Math.abs(den) < 1e-6) return null;          // parallel: crab / straight
  const t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / den;
  return [p1[0] + d1[0] * t, p1[1] + d1[1] * t];
}

function renderKeyHint() {
  const b = bindings().keyboard || {};
  const esc = (t) => String(t).replace(/[&<>]/g,
    (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;" }[c]));
  const show = (act) =>
    (b[act] || []).map((k) => `<kbd>${esc(keyLabel(k))}</kbd>`).join("");
  if (view !== "drive") { $("#keyhint").innerHTML = ""; return; }
  const rows = {
    swerve: [["drive_forward", "fwd"], ["drive_back", "back"],
             ["strafe_left", "strafe L"], ["strafe_right", "strafe R"],
             ["yaw_left", "yaw L"], ["yaw_right", "yaw R"]],
    ackermann: [["drive_forward", "fwd"], ["drive_back", "back"],
                ["steer_left", "steer L"], ["steer_right", "steer R"],
                ["zero_angle", "centre"]],
    crab: [["drive_forward", "fwd"], ["drive_back", "back"],
           ["steer_left", "head L"], ["steer_right", "head R"],
           ["zero_angle", "centre"]],
    spin: [["yaw_left", "left"], ["yaw_right", "right"]],
    differential: [["drive_forward", "fwd"], ["drive_back", "back"],
                   ["yaw_left", "yaw L"], ["yaw_right", "yaw R"]],
    manual: [["wheel_prev", "prev"], ["wheel_next", "next"],
             ["steer_left", "jog −"], ["steer_right", "jog +"],
             ["zero_angle", "zero"]],
  }[mode] || [];
  const common = [["boost", "boost"], ["slow", "slow"], ["brake", "brake"],
                  ["stop", "stop"], ["estop", "e-stop"],
                  ["scale_down", "−"], ["scale_up", "+"]];
  $("#keyhint").innerHTML = [...rows, ...common]
    .map(([act, label]) => `${show(act)} ${label}`)
    .filter((s) => !s.startsWith(" "))
    .join(" · ");
}

const logBox = () => $("#log");
function addLog(e) {
  const d = el("div", { class: e.level });
  const ts = new Date(e.t * 1000).toLocaleTimeString();
  d.append(`${ts}  ${e.msg}`);
  logBox().append(d);
  while (logBox().childElementCount > 300) logBox().firstChild.remove();
  logBox().scrollTop = logBox().scrollHeight;
}

/* ───────────────────────────── wiring ──────────────────────────────── */
function initControls() {
  bindSlider("#s-omega", "#v-omega", "omega");
  bindSlider("#s-spin", "#v-spin", "omega");
  bindSlider("#s-diff-v", "#v-diff-v", "vx");
  bindSlider("#s-diff-w", "#v-diff-w", "omega");
  bindSlider("#s-ack-steer", "#v-ack-steer", "steer_deg", 0);
  bindSlider("#s-ack-speed", "#v-ack-speed", "speed");
  bindSlider("#s-crab-h", "#v-crab-h", "heading_deg", 0);
  bindSlider("#s-crab-s", "#v-crab-s", "speed");

  // The rear-steer ratio is geometry, not a per-tick command, so the slider
  // edits the config directly rather than riding along in every drive frame.
  const ackSlider = $("#s-ack-steer");
  ["pointerdown", "keydown"].forEach((ev) =>
    ackSlider.addEventListener(ev, () => { ackSliderHeld = true; }));
  ["pointerup", "pointercancel", "keyup", "blur"].forEach((ev) =>
    ackSlider.addEventListener(ev, () => { ackSliderHeld = false; }));

  $("#s-ack-rear").addEventListener("input", (e) => {
    const v = num(e.target.value);
    $("#v-ack-rear").textContent = v.toFixed(2);
    cmd.rear_ratio = v;
  });
  $("#s-ack-rear").addEventListener("change", (e) => {
    patchCfg({ geometry: { ackermann_rear_ratio: num(e.target.value) } })
      .then((res) => { config = res.config || res; });
  });

  $("#b-spin-ccw").onclick = () => setSlider("#s-spin", "#v-spin", (cmd.omega = 0.6), 2);
  $("#b-spin-cw").onclick = () => setSlider("#s-spin", "#v-spin", (cmd.omega = -0.6), 2);
  $("#b-spin-stop").onclick = () => setSlider("#s-spin", "#v-spin", (cmd.omega = 0), 2);
  $$("[data-crab]").forEach((b) => {
    b.onclick = () => setCrabHeading(num(b.dataset.crab));
  });

  $$("#modetabs .tab").forEach((t) => { t.onclick = () => selectMode(t.dataset.mode); });
  $$("#views .vtab").forEach((t) => { t.onclick = () => selectView(t.dataset.view); });
  $$("#cfgtabs .tab").forEach((t) => {
    t.onclick = () => {
      cfgTab = t.dataset.cfg;
      $$("#cfgtabs .tab").forEach((x) => x.classList.toggle("active", x === t));
      $$(".cfgpane").forEach((p) =>
        p.classList.toggle("hidden", p.dataset.cfgpane !== cfgTab));
    };
  });

  $("#b-canlog-start").onclick = () => post("/api/can/log/start", {}).then((r) => {
    if (!r.ok) alert(r.error || "Could not start the log -- see the event log.");
  });
  $("#b-canlog-stop").onclick = () => post("/api/can/log/stop", {});
  $("#b-canlog-download").onclick = () => {
    // A plain navigation, so the browser saves it with the server's filename.
    window.location.href = "/api/can/log/download";
  };
  $("#b-fix-txq").onclick = () => {
    post("/api/can/fix-queue", {}).then((r) => {
      if (!r.ok) alert(r.msg || "Could not raise the queue -- see the event log.");
    });
  };
  $("#b-can-recover").onclick = () => {
    if (!confirm("Recover the CAN bus?\n\n" +
                 "E-STOPs the rover, rebuilds the link from the current CAN " +
                 "settings (bitrate, queue length, one-shot) and reconnects. " +
                 "The rover comes back DISABLED and must be re-armed."))
      return;
    post("/api/can/recover", {}).then((r) => {
      if (!r.ok) alert(r.msg || "Recovery failed -- see the event log.");
    });
  };
  $("#b-one-shot").onclick = () => {
    const on = !(state && state.one_shot);
    if (!confirm((on ? "Turn one-shot transmit ON?" : "Turn one-shot transmit OFF?") +
                 "\n\n" +
                 (on
                   ? "The controller will attempt each frame once and drop it " +
                     "if nobody acknowledges, instead of retransmitting for " +
                     "ever. This is what stops a dead node filling the queue. " +
                     "Commands are resent every control tick, so nothing here " +
                     "needs the retries."
                   : "The controller will go back to retransmitting an " +
                     "unacknowledged frame until it succeeds, which is what " +
                     "lets a dead node fill the transmit queue.") +
                 "\n\nThe link is cycled to apply it, so the rover E-STOPs " +
                 "and comes back DISABLED."))
      return;
    post("/api/can/one-shot", { on }).then((r) => {
      if (!r.ok) alert(r.msg || "Could not change one-shot -- see the event log.");
    });
  };
  $("#b-can-up").onclick = () => post("/api/can/up", {});
  $("#b-can-down").onclick = () => {
    if (confirm("Bring the CAN bus down?\n\n" +
                "This E-STOPs the rover first, then kills the SocketCAN link " +
                "at the OS level. You'll need CAN Up (or a re-plug) before " +
                "the rover responds again.")) post("/api/can/down", {});
  };
  $("#b-connect").onclick = () => post("/api/connect", {});
  $("#b-enable").onclick = () => post("/api/enable", { on: !(state && state.enabled) });
  $("#b-estop").onclick = () =>
    post(state && state.estop ? "/api/estop/clear" : "/api/estop");
  $("#b-home").onclick = () => {
    if (confirm("Store the CURRENT wheel positions as 0°?\n\n" +
                "Align the wheels straight ahead first — this writes the zero " +
                "into each steering driver's flash.")) post("/api/home");
  };
  $("#b-recenter").onclick = recenterModules;
  $("#b-gohome").onclick = () => post("/api/home/go", {});
  $("#b-faults").onclick = () => post("/api/faults/clear");
  $("#b-recover").onclick = () => post("/api/recover", {}).then((r) => {
    if (!r.ok) alert(r.msg || "Could not start recovery.");
  });
  $("#b-stop").onclick = () => { stopAll(); post("/api/stop"); };
  $("#b-brake").onclick = () => {
    cmd.brake = !cmd.brake;
    $("#b-brake").classList.toggle("on", cmd.brake);
  };
  $("#b-push").onclick = () => post("/api/config/push", {});
  $("#b-push-steer").onclick = () => post("/api/config/push", { group: "steer" });
  $("#b-push-drive").onclick = () => post("/api/config/push", { group: "drive" });
  const captureGains = (group) => post("/api/gains/capture", { group }).then((r) => {
    config = r.config || config;
    rebuildConfigUI();
    const got = Object.keys(r.captured || {});
    alert(got.length
      ? `Captured: ${got.map((k) => `${k}=${r.captured[k]}`).join(", ")}`
      : "Nothing captured -- every gain already has an explicit value, or " +
        "the motors did not answer in time.");
  });
  $("#b-capture-steer").onclick = () => captureGains("steer");
  $("#b-capture-drive").onclick = () => captureGains("drive");
  $("#b-readgains").onclick = () => post("/api/gains/read");
  $("#b-save").onclick = () => post("/api/config/save");
  $("#b-reload").onclick = () => post("/api/config/load").then((res) => {
    config = res.config || res;
    rebuildConfigUI();
  });
  $("#b-defaults").onclick = resetSection;
  $("#b-apply").onclick = applyTuning;
  $("#b-man-zero").onclick = () => WHEELS.forEach((w) => setManual(w, 0));
  $("#b-man-sweep").onclick = sweep;
  $("#capture-cancel").onclick = cancelCapture;
}

/* ───────────────────────────── boot ────────────────────────────────── */
async function boot() {
  [config, meta] = await Promise.all([
    fetch("/api/config").then((r) => r.json()),
    fetch("/api/meta").then((r) => r.json()),
  ]);
  initPad();
  initControls();
  initManual();
  initBench();
  rebuildConfigUI();
  setScale(scale);
  renderKeyHint();
  const hist = await fetch("/api/log?limit=60").then((r) => r.json());
  hist.entries.forEach(addLog);
  connectWS();
  setInterval(sendTick, TICK_MS);
}
boot();