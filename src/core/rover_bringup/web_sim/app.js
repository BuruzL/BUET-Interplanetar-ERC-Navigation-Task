/* Swerve GUI client - SIMULATION variant.
 *
 * Talks to sim_web_gui.py, which does the mode kinematics and emits a plain
 * Twist, because the simulated controller.py only understands (vx, vy, wz).
 * The real rover's GUI instead switches modes inside swerve_drive_controller.
 * Everything the operator touches behaves identically either way - that is the
 * point of keeping the two in step.
 *
 * No CAN, no motor tuning, no flash zero capture: none of those exist in
 * simulation, and a control that does nothing is worse than one that is absent.
 *
 *
 * LATENCY IS THE DESIGN CONSTRAINT
 * --------------------------------
 * Commands are sent the instant an input changes, over a persistent WebSocket.
 * They are NOT queued for a polling tick: a 20 Hz send loop adds up to 50 ms
 * between a keypress and the wire, which is more than the entire rest of the
 * chain put together.
 *
 * The periodic tick still exists, but only as a KEEPALIVE for the controller's
 * cmd_timeout. It re-sends the last command; it is not how new input travels.
 *
 * Rendering is decoupled from sending and runs on requestAnimationFrame, so a
 * slow repaint can never delay a command.
 *
 * There is deliberately no smoothing here. Ramping is the controller's job
 * (max_linear_accel, max_steer_rate) so that a joystick, a keyboard and the
 * autonomy stack all get the same ride, and so the GUI never adds lag of its
 * own on top of it.
 */

const WHEELS = ["FL", "FR", "BL", "BR"];
const KEEPALIVE_MS = 50;        // feeds cmd_timeout; not the input path
const MIN_SEND_INTERVAL_MS = 8; // ~125 Hz ceiling, so a fast pointer cannot flood
const ANGLE_RATE = 45;          // deg/s while a steering key is HELD
const ANGLE_RETURN_RATE = 120;  // deg/s self-centring once it is RELEASED

const $ = (s) => document.querySelector(s);
const clamp = (v, m) => Math.max(-m, Math.min(m, v));

let ws = null, wsReady = false;
let state = null, dirty = false;
let mode = "swerve";
let kb = 0.5;
let lastSend = 0, pendingTimer = null;
const cmd = { vx: 0, vy: 0, omega: 0, steer_deg: 0, speed: 0, rear_ratio: 0, heading_deg: 0 };
const manual = { FL: 0, FR: 0, BL: 0, BR: 0 };
const keys = new Set();

/* ─────────────────────────── transport ─────────────────────────── */
function connect() {
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  ws = new WebSocket(`${proto}//${location.host}/ws`);
  ws.onopen = () => { wsReady = true; sendNow(); };
  ws.onclose = () => { wsReady = false; setTimeout(connect, 500); };
  ws.onerror = () => ws.close();
  ws.onmessage = (e) => { state = JSON.parse(e.data); dirty = true; };
}

function raw(obj) {
  if (wsReady && ws.readyState === 1) { ws.send(JSON.stringify(obj)); return true; }
  // Fallback only: if the socket is down, do not silently drop the command.
  fetch("/api/cmd", { method: "POST", headers: { "Content-Type": "application/json" },
                      body: JSON.stringify(obj), keepalive: true }).catch(() => {});
  return false;
}

function sendNow() { raw({ t: "cmd", mode, ...cmd }); lastSend = performance.now(); }

/* Send immediately, but never faster than MIN_SEND_INTERVAL_MS. If a burst
   arrives inside that window the LAST value is scheduled, so the wheels always
   end up at the newest input rather than a stale one. */
function send() {
  const now = performance.now();
  const wait = MIN_SEND_INTERVAL_MS - (now - lastSend);
  if (wait <= 0) {
    if (pendingTimer) { clearTimeout(pendingTimer); pendingTimer = null; }
    sendNow();
  } else if (!pendingTimer) {
    pendingTimer = setTimeout(() => { pendingTimer = null; sendNow(); }, wait);
  }
}

/* ─────────────────────────── keyboard ──────────────────────────── */
/* Speed inputs are momentary: held = commanded, released = zero. Angle inputs
   are integrated while held and then stay put, because an angle is a position. */
const maxSpeed = () => 1.5, maxOmega = () => 1.5;
const ackLimit = () => {
  const s = $("#s-ack-steer");
  return s ? Math.abs(parseFloat(s.max)) || 45 : 45;
};
const held = (k) => keys.has(k);
const axis = (neg, pos) => (held(pos) ? 1 : 0) - (held(neg) ? 1 : 0);

function applyKeys(dt) {
  const v = maxSpeed() * kb, w = maxOmega() * kb;
  let changed = false;
  const set = (k, val) => { if (cmd[k] !== val) { cmd[k] = val; changed = true; } };

  if (mode === "swerve") {
    set("vx", axis("s", "w") * v);
    set("vy", axis("d", "a") * v);
    set("omega", axis("e", "q") * w);
    moveKnob(cmd.vx / maxSpeed(), cmd.vy / maxSpeed());
    setSlider("#s-omega", "#v-omega", cmd.omega, 2);
  } else if (mode === "spot") {
    set("omega", (axis("d", "a") || axis("e", "q")) * w);
    setSlider("#s-spot", "#v-spot", cmd.omega, 2);
  } else if (mode === "ackermann") {
    set("speed", axis("s", "w") * v);
    setSlider("#s-ack-speed", "#v-ack-speed", cmd.speed, 2);
    // Self-centring, like a real steering wheel: HOLD winds the angle on at a
    // steady rate up to the limit, RELEASE lets it wind back to straight. The
    // return is faster than the wind-on so the rover settles promptly, and it
    // is rate-based rather than a snap, because a step back to zero would ask
    // the modules for a slam.
    const d = axis("d", "a");
    if (d) {
      setAckSteer(clamp(cmd.steer_deg + d * ANGLE_RATE * dt, ackLimit()));
      changed = true;
    } else if (cmd.steer_deg !== 0) {
      const step = ANGLE_RETURN_RATE * dt;
      const next = Math.abs(cmd.steer_deg) <= step
        ? 0 : cmd.steer_deg - Math.sign(cmd.steer_deg) * step;
      setAckSteer(next);
      changed = true;
    }
    if (held("z") && cmd.steer_deg !== 0) { setAckSteer(0); changed = true; }
  } else if (mode === "crab") {
    set("speed", axis("s", "w") * v);
    setSlider("#s-crab-s", "#v-crab-s", cmd.speed, 2);
    // Crab heading does NOT self-centre. It is a heading you choose and hold
    // while you translate along it; springing back to zero the moment you stop
    // adjusting would make it unusable.
    const d = axis("d", "a");
    if (d) { setCrabHeading(clamp(cmd.heading_deg + d * ANGLE_RATE * dt, 90)); changed = true; }
    if (held("z") && cmd.heading_deg !== 0) { setCrabHeading(0); changed = true; }
  }
  return changed;
}

const MODE_KEYS = { 1: "swerve", 2: "ackermann", 3: "spot", 4: "crab" };
const DRIVE_KEYS = "wasdqez";

addEventListener("keydown", (e) => {
  const t = e.target;
  if (t && t.matches && t.matches("input,textarea,select")) return;
  const k = e.key.toLowerCase();
  if (k === " ") { e.preventDefault(); stopAll(); return; }
  if (MODE_KEYS[k]) { e.preventDefault(); selectMode(MODE_KEYS[k]); return; }
  if (k === "-" || k === "=") { e.preventDefault(); setKb(kb + (k === "=" ? 0.1 : -0.1)); return; }
  if (DRIVE_KEYS.includes(k) && !keys.has(k)) {
    e.preventDefault();
    keys.add(k);
    if (applyKeys(0)) send();     // the press itself goes out now, not on a tick
  }
});
addEventListener("keyup", (e) => {
  const k = e.key.toLowerCase();
  if (keys.delete(k)) { applyKeys(0); send(); }   // release is just as urgent
});
addEventListener("blur", () => { keys.clear(); stopAll(); });
/* A hidden tab is throttled to ~1 Hz, so the keepalive would lapse and the
   controller would time out anyway. Stop deliberately instead of drifting. */
document.addEventListener("visibilitychange", () => { if (document.hidden) stopAll(); });

function setKb(v) {
  kb = Math.max(0.1, Math.min(1, Math.round(v * 10) / 10));
  $("#p-kb").textContent = `kb ${Math.round(kb * 100)}%`;
}

function stopAll() {
  keys.clear();
  cmd.vx = cmd.vy = cmd.omega = cmd.speed = 0;
  moveKnob(0, 0);
  ["#s-omega|#v-omega", "#s-spot|#v-spot", "#s-ack-speed|#v-ack-speed",
   "#s-crab-s|#v-crab-s"].forEach((p) => {
    const [a, b] = p.split("|");
    setSlider(a, b, 0, 2);
  });
  sendNow();
}

/* ─────────────────────────── XY pad ────────────────────────────── */
function moveKnob(nx, ny) {
  $("#knob").style.left = `${50 - ny * 44}%`;
  $("#knob").style.top = `${50 - nx * 44}%`;
}
let padDragging = false;
function initPad() {
  const pad = $("#pad");
  const move = (ev) => {
    const b = pad.getBoundingClientRect();
    const nx = clamp(-((ev.clientY - b.top) / b.height * 2 - 1), 1);
    const ny = clamp(-((ev.clientX - b.left) / b.width * 2 - 1), 1);
    cmd.vx = nx * maxSpeed() * kb;
    cmd.vy = ny * maxSpeed() * kb;
    moveKnob(nx, ny);
    send();
  };
  pad.addEventListener("pointerdown", (e) => {
    padDragging = true;
    try { pad.setPointerCapture(e.pointerId); } catch { /* ignore */ }
    move(e);
  });
  pad.addEventListener("pointermove", (e) => padDragging && move(e));
  const end = () => { padDragging = false; cmd.vx = cmd.vy = 0; moveKnob(0, 0); sendNow(); };
  pad.addEventListener("pointerup", end);
  pad.addEventListener("pointercancel", end);
}

/* ─────────────────────────── controls ──────────────────────────── */
function setSlider(id, labelId, value, digits) {
  const s = $(id); if (!s) return;
  s.value = value;
  $(labelId).textContent = value.toFixed(digits);
}
function setAckSteer(d) { cmd.steer_deg = d; setSlider("#s-ack-steer", "#v-ack-steer", d, 0); }
function setCrabHeading(d) { cmd.heading_deg = d; setSlider("#s-crab-h", "#v-crab-h", d, 0); }

function bindSlider(id, label, key, digits = 2) {
  const s = $(id);
  s.addEventListener("input", () => {
    cmd[key] = parseFloat(s.value);
    $(label).textContent = cmd[key].toFixed(digits);
    send();
  });
}

function selectMode(m) {
  mode = m;
  document.querySelectorAll("#modetabs .tab").forEach((x) =>
    x.classList.toggle("active", x.dataset.mode === m));
  document.querySelectorAll(".modepane").forEach((p) =>
    p.classList.toggle("hidden", p.dataset.pane !== m));
  raw({ t: "mode", mode: m });
  stopAll();
}

const post = (url, body) => fetch(url, {
  method: "POST", headers: { "Content-Type": "application/json" },
  body: JSON.stringify(body || {}),
}).then((r) => r.json().catch(() => ({})));

function initPanels() {
  $("#b-arm").onclick = () => post("/api/arm", { on: !(state && state.armed) });
  $("#b-estop").onclick = () => post("/api/estop", { on: !(state && state.estop) });
  $("#b-manualtoggle").onclick = () =>
    $("#manualbox").classList.toggle("hidden");
}

function initManual() {
  const box = $("#manual-sliders");
  box.innerHTML = "";
  WHEELS.forEach((w) => {
    const lab = document.createElement("label");
    lab.className = "slider";
    lab.innerHTML = `${w} <b><span id="manv-${w}">0</span>°</b>
      <input type="range" id="man-${w}" min="-90" max="90" step="1" value="0">`;
    box.append(lab);
    lab.querySelector("input").addEventListener("input", (e) => {
      manual[w] = parseFloat(e.target.value);
      document.getElementById(`manv-${w}`).textContent = e.target.value;
      raw({ t: "manual", angles: manual });
    });
  });
  $("#b-man-zero").onclick = () => {
    WHEELS.forEach((w) => {
      manual[w] = 0;
      document.getElementById(`man-${w}`).value = 0;
      document.getElementById(`manv-${w}`).textContent = "0";
    });
    raw({ t: "manual", angles: manual });
  };
}

function initControls() {
  bindSlider("#s-omega", "#v-omega", "omega");
  bindSlider("#s-ack-steer", "#v-ack-steer", "steer_deg", 0);
  bindSlider("#s-ack-speed", "#v-ack-speed", "speed");
  bindSlider("#s-ack-rear", "#v-ack-rear", "rear_ratio", 1);
  bindSlider("#s-spot", "#v-spot", "omega");
  bindSlider("#s-crab-h", "#v-crab-h", "heading_deg", 0);
  bindSlider("#s-crab-s", "#v-crab-s", "speed");
  document.querySelectorAll("[data-crab]").forEach((b) => {
    b.onclick = () => { setCrabHeading(parseFloat(b.dataset.crab)); send(); };
  });
  document.querySelectorAll("#modetabs .tab").forEach((t) => {
    t.onclick = () => selectMode(t.dataset.mode);
  });
  $("#b-stop").onclick = stopAll;
  addEventListener("keydown", (e) => {
    if (e.key.toLowerCase() === "x" && !e.target.matches("input,textarea,select")) {
      e.preventDefault();
      post("/api/estop", { on: !(state && state.estop) });
    }
  });
  setKb(kb);
}

/* ─────────────────────────── rendering ─────────────────────────── */
function render() {
  requestAnimationFrame(render);
  if (!dirty || !state) return;
  dirty = false;

  const p = (id, text, cls) => {
    const e = $(id); e.textContent = text; e.className = `pill${cls ? " " + cls : ""}`;
  };
  p("#p-armed", state.armed ? "ARMED" : "disarmed", state.armed ? "ok" : "warn");
  p("#p-mode", state.mode || "?", "ok");

  const tb = $("#tel tbody");
  tb.innerHTML = "";
  (state.wheels || []).forEach((w) => {
    const tr = document.createElement("tr");
    tr.innerHTML = `<td>${w.wheel}</td><td>${w.angle_deg.toFixed(1)}</td>` +
      `<td>${w.wheel_rads.toFixed(2)}</td><td>${(w.speed_ms ?? 0).toFixed(2)}</td>` +
      `<td>${(w.effort ?? 0).toFixed(2)}</td>`;
    tb.append(tr);
  });

  const o = state.odom || {};
  $("#odo tbody").innerHTML =
    `<tr><td>${(o.x || 0).toFixed(2)}</td><td>${(o.y || 0).toFixed(2)}</td>` +
    `<td>${((o.yaw || 0) * 180 / Math.PI).toFixed(1)}</td><td>${(o.vx || 0).toFixed(2)}</td>` +
    `<td>${(o.vy || 0).toFixed(2)}</td><td>${(o.wz || 0).toFixed(2)}</td></tr>`;

  $("#ctrllist").innerHTML = (state.controllers || []).map((c) =>
    `<div class="${c.state}">${c.state === "active" ? "●" : "○"} ${c.name}
       <span style="color:var(--grey-dim)">${c.state}</span></div>`).join("");

  $("#b-arm").textContent = state.armed ? "DISARM" : "ARM";
  $("#b-arm").classList.toggle("on", state.armed);
  $("#b-estop").classList.toggle("latched", !!state.estop);
  $("#b-estop").firstChild.textContent = state.estop ? "CLEAR E-STOP" : "E-STOP";

  // Ground truth vs the EKF estimate - the number that says whether the
  // simulated localisation is actually working.
  const tb2 = $("#truth tbody");
  if (tb2) {
    const t = state.truth, o = state.odom || {};
    tb2.innerHTML = t
      ? `<tr><td>${t.x.toFixed(2)}</td><td>${t.y.toFixed(2)}</td>` +
        `<td>${(t.yaw * 180 / Math.PI).toFixed(1)}</td>` +
        `<td>${Math.hypot(t.x - (o.x || 0), t.y - (o.y || 0)).toFixed(3)} m</td></tr>`
      : `<tr><td colspan="4" style="text-align:center;color:var(--grey-dim)">
           no /ground_truth/odom</td></tr>`;
  }

  // Log
  const lb = $("#log");
  if (lb) {
    lb.innerHTML = (state.log || []).map((e) =>
      `<div class="${e.level}">${new Date(e.t * 1000).toLocaleTimeString()}  ${e.msg}</div>`
    ).join("");
    lb.scrollTop = lb.scrollHeight;
  }

  renderViz(state);
}

/* Top view. Body x forward, y left; screen y is down, so a body angle theta
   maps to an SVG rotation of -theta. */
function renderViz(s) {
  const svg = $("#viz");
  const L = 0.60, W = 0.50, cx = 170, cy = 190, scale = 130 / Math.max(L, W);
  const toScreen = (x, y) => [cx - y * scale, cy - x * scale];
  const pos = { FL: [L / 2, W / 2], FR: [L / 2, -W / 2],
                BL: [-L / 2, W / 2], BR: [-L / 2, -W / 2] };
  const [bx, by] = toScreen(L / 2, W / 2);
  let out = `<rect x="${bx}" y="${by}" width="${W * scale}" height="${L * scale}" rx="10"
      fill="#1d1f23" stroke="#3a3e46" stroke-width="1.5"/>
    <path d="M ${cx} ${by - 20} l 8 15 h -16 z" fill="#6c7178"/>
    <text x="${cx}" y="${by - 26}" fill="#6c7178" font-size="9.5" text-anchor="middle"
      letter-spacing="1.5">FORWARD</text>`;

  const byName = {};
  (s.wheels || []).forEach((w) => (byName[w.wheel] = w));
  for (const [name, [px, py]] of Object.entries(pos)) {
    const w = byName[name] || { angle_deg: 0, wheel_rads: 0 };
    const [sx, sy] = toScreen(px, py);
    const a = w.angle_deg;
    out += `<rect x="${sx - 7}" y="${sy - 18}" width="14" height="36" rx="2"
        transform="rotate(${-a} ${sx} ${sy})" fill="#ff8c1a"/>`;
    if (Math.abs(w.wheel_rads) > 0.05) {
      const len = 16 + Math.min(30, Math.abs(w.wheel_rads) / 15 * 30);
      out += `<line x1="${sx}" y1="${sy}" x2="${sx}" y2="${sy - Math.sign(w.wheel_rads) * len}"
          transform="rotate(${-a} ${sx} ${sy})" stroke="#f4f5f7" stroke-width="2.5"
          stroke-linecap="round"/>`;
    }
    out += `<text x="${sx}" y="${sy + 38}" fill="#f4f5f7" font-size="11.5"
        text-anchor="middle" font-weight="600">${name} ${a.toFixed(0)}°</text>
      <text x="${sx}" y="${sy + 51}" fill="#9ba1a9" font-size="10"
        text-anchor="middle">${w.wheel_rads.toFixed(1)} rad/s</text>`;
  }
  svg.innerHTML = out;
}

/* ─────────────────────────── boot ──────────────────────────────── */
let lastTick = performance.now();
let releaseSends = 0;

/* Is the operator actually driving right now?
 *
 * This decides whether the GUI publishes AT ALL, and it matters because the
 * GUI is the HIGHEST-priority twist_mux input. An idle GUI that keeps sending
 * zeros holds the mux forever and silently starves nav2 and the joystick:
 * autonomy looks broken while every topic looks perfectly healthy.
 *
 * So publish only while there is real input. Let go, and after a few explicit
 * zero commands the GUI falls silent, the mux input times out (0.5 s), and the
 * next priority down - joystick, then nav2 - takes over on its own. Touch a
 * control again and the GUI reclaims the rover immediately. */
function operatorActive() {
  if (keys.size > 0) return true;
  if (padDragging) return true;
  return Math.abs(cmd.vx) > 1e-6 || Math.abs(cmd.vy) > 1e-6 ||
         Math.abs(cmd.omega) > 1e-6 || Math.abs(cmd.speed) > 1e-6;
}

function keepalive() {
  const now = performance.now();
  const dt = (now - lastTick) / 1000;
  lastTick = now;
  // applyKeys() integrates both the steering wind-on and the self-centring
  // return, so it must run even with no key held.
  const changed = applyKeys(dt);

  if (operatorActive()) {
    releaseSends = 3;              // enough zeros to stop cleanly on release
    if (changed || now - lastSend >= KEEPALIVE_MS) sendNow();
    return;
  }
  if (releaseSends > 0) {          // deliver the stop, then go quiet
    releaseSends--;
    sendNow();
  }
  // Otherwise publish NOTHING, so the mux hands control back to nav2.
}

initPad();
initControls();
initManual();
initPanels();
connect();
render();
setInterval(keepalive, KEEPALIVE_MS);
