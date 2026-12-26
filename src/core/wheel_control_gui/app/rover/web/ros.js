/* ROS 2 view -- only in `--backend ros2_control` (rover/ros2_bridge.py).

   Everything is rendered from s.ros, which arrives with every state snapshot
   (the same websocket as the rest of the page). Uses app.js's helpers:
   $, $$, post, pill, state, view. */
"use strict";

const ROS_JOINTS = [
  ["FL_mount_joint", "steer", 0], ["FR_mount_joint", "steer", 1],
  ["BL_mount_joint", "steer", 2], ["BR_mount_joint", "steer", 3],
  ["FL_wheel_joint", "drive", 0], ["FR_wheel_joint", "drive", 1],
  ["BL_wheel_joint", "drive", 2], ["BR_wheel_joint", "drive", 3],
];
const DEG = 180 / Math.PI;
const f2 = (v, d = 2) => (v === null || v === undefined || v === "" || isNaN(+v)) ? "–" : (+v).toFixed(d);
const esc = (t) => String(t ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
let rosLogT = 0;

function rosNotify(r) {
  if (r && r.detail) addLog({ t: Date.now() / 1000, level: "error", msg: r.detail });
}

function renderRosPill(s) {
  const tab = $("#vtab-ros");
  const on = s.backend === "ros2_control" && s.ros;
  tab.classList.toggle("hidden", !on);
  $("#p-ros").classList.toggle("hidden", !on);
  if (!on) return;
  const r = s.ros;
  const hw = (r.hardware || [])[0];
  let txt, cls;
  if (!r.cm_up) {
    txt = r.drivetrain.running ? "ros2_control starting…" : "ros2_control DOWN";
    cls = r.drivetrain.running ? "warn" : "bad";
  } else {
    txt = `ros2_control · ${hw ? hw.state : "no hw"} · owner ${r.owner || "?"}`;
    cls = hw && hw.state === "active" ? "ok" : "warn";
  }
  pill("#p-ros", txt, cls);

  // Explore button (header, every view)
  const ex = r.explore || {};
  const b = $("#b-explore");
  b.classList.remove("hidden");
  b.classList.toggle("on", !!ex.running);
  b.textContent = ex.running ? `Stop exploring${ex.status && ex.status.state ? " · " + ex.status.state : ""}` : "Explore";
  b.disabled = !ex.running && !(r.cm_up && ex.nav2);
  b.title = ex.running ? "Stop: cancels every Nav2 goal" :
    (!r.cm_up ? "ros2_control is not running" : (!ex.nav2 ? "Nav2 is not running -- launch real_bringup" :
     (!s.enabled ? "Press Enable first" : "Start frontier exploration (Nav2 drives)")));
}

function kvRows(tbody, rows) {
  tbody.innerHTML = rows.map(([k, v, c]) =>
    `<tr><td>${esc(k)}</td><td class="${c || ""}">${v}</td></tr>`).join("");
}

function renderRos(s) {
  const r = s.ros;
  if (!r) return;
  const dt = r.drivetrain || {};
  const link = r.can_link || {};
  const hw0 = (r.hardware || [])[0];
  $("#ros-dt-state").textContent = r.cm_up ? "controller_manager up" : "controller_manager down";
  kvRows($("#ros-status tbody"), [
    ["controller_manager", r.cm_up ? "up" : "not reachable", r.cm_up ? "good" : "badc"],
    ["started by", r.attach ? "someone else (attached)" : (dt.running ? `this GUI · pid ${dt.pid}` : "—")],
    ["hardware", dt.mock ? "mock_components (no motors)" : "steadywin_hardware (real CAN)"],
    ["hardware node", esc(r.hw_node || "—")],
    ["hardware release latch", r.hw_release_latched === null || r.hw_release_latched === undefined ? "—"
      : (r.hw_release_latched ? "LATCHED (motors free)" : "clear (motors driven)"),
      r.hw_release_latched ? "badc" : "good"],
    ["CAN link", link.present ? `${link.up ? "UP" : "DOWN"} ${esc(link.state || "")} ${link.bitrate || ""}` : "missing",
      link.up && link.state !== "BUS-OFF" ? "good" : "badc"],
    ["wheel-control.service", esc(r.wheel_control_service || "?"),
      r.wheel_control_service === "active" ? "badc" : "good"],
    ["swerve mode (controller)", esc(r.current_mode || "—")],
    ["joint_states", `${f2(r.joint_hz, 0)} Hz`],
    ["last exit", dt.exit === null || dt.exit === undefined ? "—" : `code ${dt.exit}`, dt.exit ? "badc" : ""],
  ]);
  let hint = "";
  if (r.wheel_control_service === "active" && !dt.mock)
    hint = "wheel-control.service owns can0 — stop it before starting on real CAN: " +
           "sudo systemctl stop wheel-control.service";
  else if (!r.cm_up && !dt.running) hint = "Press Start to bring up ros2_control.";
  else if (!s.enabled) hint = "ros2_control is up. Press Enable (header) to drive — " +
                              "until then the hardware release is latched.";
  $("#ros-dt-hint").textContent = hint;
  $("#ros-start").disabled = r.attach || dt.running || r.cm_up;
  $("#ros-start-mock").disabled = r.attach || dt.running || r.cm_up;
  $("#ros-stop").disabled = r.attach || !dt.running;
  $("#ros-restart").disabled = r.attach || !dt.running;

  // frontier exploration
  const ex = r.explore || {};
  const st = ex.status || {};
  $("#ros-exp-state").textContent = ex.running ? (st.state || "running") : "idle";
  kvRows($("#ros-explore tbody"), [
    ["Nav2 (navigate_to_pose)", ex.nav2 ? "ready" : "not running", ex.nav2 ? "good" : "badc"],
    ["explorer", ex.running ? "running" : (ex.exit === null || ex.exit === undefined ? "not started" : `exited (${ex.exit})`),
      ex.running ? "good" : ""],
    ["state", esc(st.state ? `${st.state}${st.reason ? " — " + st.reason : ""}` : "—"),
      st.state === "complete" ? "good" : ""],
    ["frontiers / reached / blacklisted",
      st.state ? `${st.frontiers ?? "–"} / ${st.reached ?? "–"} / ${st.blacklisted ?? "–"}` : "—"],
    ["current goal (odom)", st.goal ? `${f2(st.goal[0])}, ${f2(st.goal[1])}` : "—"],
  ]);
  if (ex.running && Date.now() - (window.rosExpLogT || 0) > 2000) {
    window.rosExpLogT = Date.now();
    fetch("/api/ros/explore/log?lines=25").then((x) => x.json()).then((d) => {
      const el2 = $("#ros-exp-log");
      el2.textContent = (d.lines || []).filter((l) => l.includes("frontier") || l.includes("goal") ||
        l.includes("ERROR") || l.includes("WARN")).slice(-12).join("\n") || "(no events yet)";
      el2.scrollTop = el2.scrollHeight;
    }).catch(() => {});
  }

  // drive owner
  const ov = r.owner_override || "auto";
  $$("#ros-owner button").forEach((b) => b.classList.toggle("sel", b.dataset.owner === ov));
  $("#ros-owner-hint").textContent =
    `now: ${r.owner || "—"}${r.owner_wanted && r.owner_wanted !== r.owner ? ` (switching to ${r.owner_wanted})` : ""}. ` +
    "Follow mode = swerve/ackermann/crab/spin drive through cmd_vel + swerve_drive_controller; " +
    "diff/manual/test bench drive the joints directly with this GUI's kinematics.";

  // controllers
  $("#ros-ctrls tbody").innerHTML = (r.controllers || []).map((c) => {
    const act = c.state === "active";
    const btn = c.name === "joint_state_broadcaster" ? "" :
      `<button class="btn sm" data-ctrl="${esc(c.name)}" data-act="${act ? 0 : 1}">${act ? "Deactivate" : "Activate"}</button>`;
    return `<tr><td>${esc(c.name)}</td><td>${esc(c.type)}</td>` +
      `<td class="${act ? "good" : ""}">${esc(c.state)}</td><td>${(c.claimed || []).length}</td><td>${btn}</td></tr>`;
  }).join("") || `<tr><td colspan="5">no controllers (controller_manager down)</td></tr>`;
  $$("#ros-ctrls [data-ctrl]").forEach((b) => {
    b.onclick = () => post("/api/ros/controller", { name: b.dataset.ctrl, activate: b.dataset.act === "1" }).then(rosNotify);
  });

  // hardware components + interfaces
  $("#ros-hw").innerHTML = (r.hardware || []).map((h) => {
    const cmd = (h.command || []).map((i) =>
      `<span class="chip ${i.claimed ? "claimed" : ""} ${i.available ? "" : "na"}" title="${i.claimed ? "claimed" : "free"}${i.available ? "" : ", NOT available"}">${esc(i.name)}</span>`).join("");
    return `<div class="hwbox"><b>${esc(h.name)}</b> <small>${esc(h.plugin)} · ${esc(h.type)}</small>
      <span class="${h.state === "active" ? "good" : "badc"}" style="float:right">${esc(h.state)}</span>
      <div style="margin-top:6px">${cmd}</div>
      <small>${(h.state_ifaces || []).length} state interfaces · highlighted = claimed by a controller</small></div>`;
  }).join("") || `<p class="hint">no hardware components reported</p>`;

  // cmd_vel flow
  const mux = r.mux || {};
  $("#ros-mux tbody").innerHTML = (mux.inputs || []).map((i) => {
    const v = i.value || [null, null, null];
    return `<tr class="${i.topic === mux.active ? "rowlive" : ""}"><td>${esc(i.topic)}</td><td>${i.priority}</td>` +
      `<td>${esc(i.source)}</td><td>${f2(v[0])}</td><td>${f2(v[1])}</td><td>${f2(v[2])}</td>` +
      `<td>${f2(i.hz, 0)}</td><td>${f2(i.age, 1)}</td></tr>`;
  }).join("") + (() => {
    const o = mux.out || [null, null, null];
    return `<tr><td>→ controller</td><td></td><td>twist_mux output</td><td>${f2(o[0])}</td><td>${f2(o[1])}</td>` +
      `<td>${f2(o[2])}</td><td>${f2(mux.out_hz, 0)}</td><td>${f2(mux.out_age, 1)}</td></tr>`;
  })();
  $("#ros-mux-meta").textContent =
    `winning: ${mux.active || "nobody"} · e_stop lock: ${mux.estop_lock === null || mux.estop_lock === undefined ? "?" : (mux.estop_lock ? "LOCKED" : "open")}`;

  // joints
  const tel = r.telemetry || {};
  const jm = {};
  (r.joint_map || []).forEach((m) => { jm[m.joint] = m; });
  const jc = r.joint_cmd || { steer: [], wheel: [] };
  $("#ros-joints tbody").innerHTML = ROS_JOINTS.map(([name, kind, i]) => {
    const j = (r.joints || {})[name] || {};
    const t = tel[name] || {};
    const m = jm[name] || {};
    // steadywin_hardware formats every value as a float: "1.000000".
    const on = t.online === undefined ? null : (t.online === "true" || parseFloat(t.online) > 0.5);
    const pos = kind === "steer" ? `${f2(j.pos * DEG, 1)}°` : f2(j.pos, 1);
    const cmd = r.owner === "gui" ? (kind === "steer" ? `${f2(jc.steer[i] * DEG, 1)}°` : f2(jc.wheel[i])) : "–";
    return `<tr class="${on === false ? "offline" : ""}"><td>${name.replace("_joint", "")}</td>` +
      `<td>${m.can_id ?? "–"}${m.invert ? " inv" : ""}</td><td>${pos}</td><td>${f2(j.vel)}</td><td>${cmd}</td>` +
      `<td class="${on === null ? "" : (on ? "good" : "badc")}">${on === null ? "–" : (on ? "yes" : "NO")}</td>` +
      `<td>${f2(t.voltage_V, 1)}</td><td>${f2(t.current_A, 2)}</td><td>${f2(t.temperature_C, 0)}</td>` +
      `<td class="${t.level >= 2 ? "badc" : ""}">${esc(t.message || "")}</td></tr>`;
  }).join("");
  $("#ros-joint-meta").textContent = r.telemetry_topic ? `telemetry: ${r.telemetry_topic}` : "no telemetry (mock?)";

  // odometry
  const o = r.odom;
  kvRows($("#ros-odom tbody"), o ? [
    ["x, y (m)", `${f2(o.x, 3)}, ${f2(o.y, 3)}`], ["yaw (deg)", f2(o.yaw_deg, 1)],
    ["vx, vy (m/s)", `${f2(o.vx)}, ${f2(o.vy)}`], ["wz (rad/s)", f2(o.wz)], ["age (s)", f2(o.age, 1)],
  ] : [["odometry", "none yet"]]);

  // drivetrain log, fetched separately every 2 s while this view is open
  if (Date.now() - rosLogT > 2000) {
    rosLogT = Date.now();
    fetch("/api/ros/log?lines=40").then((x) => x.json()).then((d) => {
      $("#ros-log-path").textContent = d.path || "";
      const el2 = $("#ros-log");
      const atEnd = el2.scrollTop + el2.clientHeight >= el2.scrollHeight - 4;
      el2.textContent = (d.lines || []).join("\n") || "(empty)";
      if (atEnd) el2.scrollTop = el2.scrollHeight;
    }).catch(() => {});
  }
}

function initRos() {
  $("#b-explore").onclick = () => {
    const running = !!(state && state.ros && state.ros.explore && state.ros.explore.running);
    post("/api/ros/explore", { on: !running }).then(rosNotify);
  };
  $("#ros-start").onclick = () => post("/api/ros/drivetrain", { action: "start", mock: false }).then(rosNotify);
  $("#ros-start-mock").onclick = () => post("/api/ros/drivetrain", { action: "start", mock: true }).then(rosNotify);
  $("#ros-restart").onclick = () => post("/api/ros/drivetrain", { action: "restart" }).then(rosNotify);
  $("#ros-stop").onclick = () => post("/api/ros/drivetrain", { action: "stop" }).then(rosNotify);
  $$("#ros-owner button").forEach((b) => {
    b.onclick = () => post("/api/ros/owner", { owner: b.dataset.owner }).then(rosNotify);
  });
}
initRos();
