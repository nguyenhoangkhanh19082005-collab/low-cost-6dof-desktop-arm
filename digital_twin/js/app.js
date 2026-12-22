// robot6dof digital twin: wires the 3D stage, the control panel and the robot (real or simulated).
import { Stage } from "./scene.js";
import * as K from "./kinematics.js";
import { SimRobot } from "./sim.js";
import { RobotLink } from "./link.js";
import { SerialLink, serialSupported } from "./serial.js";

const $ = (id) => document.getElementById(id);
const fmt = (x, d = 1) => (Math.round(x * 10 ** d) / 10 ** d).toFixed(d);
const JOINTS = [
  { name: "J1", label: "Đế xoay", servo: "MG996R" },
  { name: "J2", label: "Vai", servo: "MG996R" },
  { name: "J3", label: "Khuỷu", servo: "MG996R" },
  { name: "J4", label: "Xoay cổ tay", servo: "MG90S" },
  { name: "J5", label: "Gập cổ tay", servo: "MG90S" },
];
const MODE_TEXT = {
  boot: "Đang khởi động", idle: "Đang nghỉ", moving: "Đang di chuyển", playing: "Đang chạy chương trình",
  streaming: "Điều khiển trực tiếp", recovery: "Chờ xử lý mất điện", parked: "Servo đã tắt", fault: "Lỗi, bấm Dừng để xoá",
};
const ERR_TEXT = {
  "target out of reach": "Điểm nằm ngoài tầm với.",
  "joint limit exceeded": "Một khớp sẽ vượt giới hạn quay.",
  "arm would hit the table or the base": "Cánh tay sẽ chạm bàn hoặc đâm vào đế.",
  "path would hit the table or the base": "Đường đi sẽ quét qua bàn hoặc đế. Hãy nâng cánh tay lên trước.",
  "straight path leaves the workspace": "Đường thẳng tới điểm này đi ra ngoài vùng với tới. Dùng Di chuyển thay vì Đi thẳng.",
  "straight path crosses a singularity": "Đường thẳng đi qua điểm suy biến của cổ tay. Dùng Di chuyển thay vì Đi thẳng.",
  "servo command outside 0..180 deg": "Góc servo sau hiệu chỉnh vượt 0–180°.",
  "program is empty": "Chương trình chưa có điểm nào.",
  "a program is playing: stop it first": "Chương trình đang chạy. Bấm Dừng trước.",
  "servos are off: send power_on first": "Servo đang tắt. Vào Hệ thống và bấm Bật servo.",
  "not connected to the robot": "Chưa kết nối được với robot.",
  "no reply from the robot": "Robot không phản hồi.",
  "connection lost": "Mất kết nối với robot.",
  "motion queue full": "Hàng đợi chuyển động đã đầy. Chờ robot làm xong rồi gửi tiếp.",
  "program full": "Chương trình đã đủ 64 điểm.",
  "bad step index": "Điểm này không còn trong chương trình.",
  "not in recovery": "Robot không ở chế độ chờ xử lý mất điện.",
  "servos are already on": "Servo đang bật sẵn.",
  "servo supply is off": "Nguồn 6 V của servo đang tắt. Bật nguồn rồi thử lại.",
  "calibration values out of range": "Số hiệu chỉnh không hợp lệ (hệ số 0,5–2; TRIM trong ±45°). Chưa lưu.",
  "gripper out of range": "Độ mở kẹp ngoài khoảng cho phép.",
  "approach direction change too large for a straight move": "Hướng kẹp đổi quá nhiều để đi thẳng. Dùng Di chuyển.",
  "target too close to the J1 axis": "Điểm quá sát trục đế.",
  booting: "Robot đang khởi động, thử lại sau một giây.",
  "unknown command": "Robot không hiểu lệnh này. Hãy nạp lại firmware mới nhất.",
};
const say = (e) => ERR_TEXT[e] || (e?.startsWith("power was lost") ? "Cần xử lý mất điện trước (thanh cảnh báo phía trên)." : e?.startsWith("fault") ? "Robot đang báo lỗi. Bấm Dừng để xoá lỗi rồi thử lại." : e);

// ---------------------------------------------------------------- state
const stage = new Stage($("view"));
let robot = null;
let last = null;           // last status from the robot
let preview = null;        // {q, j6} being edited in the joint tab
let program = [];
let jogStep = 5;

// ---------------------------------------------------------------- robot connection
const defaultUrl = () => (location.protocol.startsWith("http") && !["127.0.0.1", "localhost"].includes(location.hostname)
  ? `ws://${location.hostname}:81/` : "ws://robot6dof.local:81/");

// Three ways to drive the arm: the in-browser simulator, the USB cable (Web Serial) or Wi-Fi (WebSocket).
let linkKind = "sim";
function attach(r, kind) {
  if (robot) robot.close();
  robot = r;
  linkKind = kind;
  localStorage.setItem("robot6dof.link", kind);
  document.body.classList.toggle("simulated", kind === "sim");
  document.querySelectorAll("[data-link]").forEach((b) => b.setAttribute("aria-pressed", String(b.dataset.link === kind)));
  setLink(kind === "sim" ? "sim" : "offline");
  robot.onMessage(onMessage);
  refreshProgram();
  readCalibration();
}
function useSim() { attach(new SimRobot(), "sim"); }
function useRobot(url) { localStorage.setItem("robot6dof.url", url); attach(new RobotLink(url), "wifi"); }
async function useUsb(askForPort) {
  if (!serialSupported()) {
    toast(location.hostname === "127.0.0.1" || location.hostname === "localhost"
      ? "Trình duyệt này không hỗ trợ USB. Hãy dùng Chrome hoặc Edge."
      : "USB chỉ dùng được khi mở giao diện từ laptop (MO_GIAO_DIEN.cmd) bằng Chrome hoặc Edge.", true);
    return false;
  }
  let port = askForPort ? null : await SerialLink.remembered();
  if (!port) {
    try { port = await SerialLink.choose(); } catch { return false; }   // the user closed the picker
  }
  attach(new SerialLink(port), "usb");
  return true;
}

function setLink(state) {
  $("link").dataset.state = state;
  $("link-text").textContent = {
    sim: "Mô phỏng (chưa nối robot)",
    online: linkKind === "usb" ? "Đã kết nối qua USB" : "Đã kết nối qua Wi-Fi",
    offline: linkKind === "usb" ? "Chưa thấy robot trên cổng USB" : "Đang tìm robot qua Wi-Fi…",
  }[state];
}

async function send(cmd, okText) {
  const r = await robot.send(cmd);
  if (!r.ok) toast(say(r.err), true);
  else if (okText) toast(okText);
  return r;
}

let toastTimer;
function toast(text, error = false) {
  const t = $("toast");
  t.textContent = text;
  t.className = "toast" + (error ? " error" : "");
  t.hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { t.hidden = true; }, error ? 5000 : 2200);
}

// ---------------------------------------------------------------- status from the robot
function onMessage(m) {
  if (m.t === "link") {
    setLink(m.connected ? "online" : "offline");
    if (m.connected) { refreshProgram(); readCalibration(); }
    else if (m.error) toast(`Không mở được cổng USB: ${m.error}. Đóng chương trình khác đang dùng cổng (Arduino, PlatformIO monitor) rồi thử lại.`, true);
    return;
  }
  if (m.t !== "status") return;
  const modeChanged = !last || last.mode !== m.mode;
  last = m;
  stage.setArm(m.q, m.j6);
  if (m.fb) {
    const qMeasured = m.fb.slice(0, 5).map((s, i) => (s - 90 - cal.trim[i]) / (cal.dir[i] * cal.scale[i]));
    stage.setMeasured(qMeasured, m.j6);
  } else stage.setMeasured(null);
  $("mode").textContent = MODE_TEXT[m.mode] || m.mode;
  $("r-x").textContent = fmt(m.tcp[0], 0);
  $("r-y").textContent = fmt(m.tcp[1], 0);
  $("r-z").textContent = fmt(m.tcp[2], 0);
  $("r-gap").textContent = `${fmt(m.gap, 0)} mm`;
  updateJointRows(m);
  updateBanner(m);
  updateDiag(m);
  highlightStep(m.mode === "playing" ? m.step : -1);
  if (m.program !== program.length) refreshProgram();
  // Re-check the coordinate target once the arm has moved: reach and detours depend on the start pose.
  if (modeChanged && !$("tab-cart").hidden) previewCart();
}

function updateBanner(m) {
  const b = $("banner");
  b.hidden = m.mode !== "recovery";
  if (b.hidden) return;
  const r = m.recovery || {};
  $("banner-text").textContent = r.playing && r.step >= 0
    ? `Robot đang chạy bước ${r.step + 1} của chương trình thì mất điện. Cánh tay giữ nguyên tư thế cuối cùng. Chọn cách tiếp tục:`
    : "Cánh tay giữ nguyên tư thế cuối cùng trước khi mất điện. Chọn cách tiếp tục:";
  b.querySelector('[data-recover="resume"]').hidden = !(r.playing && r.step >= 0);
}

function updateDiag(m) {
  const rows = [
    ["Chế độ", MODE_TEXT[m.mode] || m.mode],
    ["Servo (°)", m.servo.map((s) => fmt(s, 0)).join("  ")],
    ["Xung (µs)", m.us.map((s) => fmt(s, 0)).join("  ")],
    ["Nguồn servo", m.vbus != null ? `${fmt(m.vbus, 2)} V` : "không đo"],
    ["Phản hồi góc", m.fb ? "có (bóng xanh ngọc là tư thế đo được)" : "không có, hiển thị góc đã ra lệnh"],
    ["Lỗi", m.fault || "không"],
  ];
  $("diag").innerHTML = rows.map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join("");
}

// ---------------------------------------------------------------- joint tab
function buildJointRows() {
  const rows = [...JOINTS.map((j, i) => ({ ...j, i, min: K.LIMITS[i][0], max: K.LIMITS[i][1], step: 0.5, unit: "°" })),
    { name: "Kẹp", label: "Độ mở", servo: "MG90S", i: 5, min: 1.7, max: 35.5, step: 0.1, unit: "mm" }];
  $("joint-rows").innerHTML = rows.map((r) => `
    <div class="joint" data-i="${r.i}">
      <label for="s${r.i}">${r.name}<small>${r.label}</small></label>
      <span class="val"><input type="number" id="n${r.i}" min="${r.min}" max="${r.max}" step="${r.step}"> ${r.unit}</span>
      <input type="range" id="s${r.i}" min="${r.min}" max="${r.max}" step="${r.step}">
      <div class="meta"><span id="sv${r.i}">servo –</span>${r.i < 5 ? `<span class="load" title="Tải trọng lực / mô-men xoắn kẹt"><i id="ld${r.i}"></i></span><span id="lt${r.i}"></span>` : ""}</div>
    </div>`).join("");
  for (let i = 0; i < 6; i++) {
    const onInput = (src) => () => {
      const val = parseFloat($(src + i).value);
      if (!Number.isFinite(val) || !last) return;   // nothing to edit until the robot has reported
      if (!preview) preview = { q: last.q.slice(), j6: last.j6 };
      if (i < 5) preview.q[i] = val; else preview.j6 = K.gripperJ6ForGap(val);
      $(src === "s" ? "n" + i : "s" + i).value = val;
      showPreview();
      // Live mode sends only targets the robot can reach in a straight line; others wait for release.
      if ($("live").checked && checkJointTarget(preview).kind === "good") robot.send({ cmd: "stream", q: preview.q, j6: preview.j6 });
      if (src === "n") commitLive();
    };
    $("s" + i).addEventListener("input", onInput("s"));
    $("s" + i).addEventListener("change", commitLive);
    $("n" + i).addEventListener("change", onInput("n"));
  }
}

// Live mode, value released (slider let go or number typed): finish with a planned move when a
// detour is needed, then let the sliders follow the robot again.
function commitLive() {
  if (!$("live").checked || !preview) return;
  const c = checkJointTarget(preview);
  if (c.kind === "info") send({ cmd: "move_joints", q: preview.q, j6: preview.j6 });
  else if (c.kind === "bad") toast(c.text, true);
  preview = null;
  showPreview();
}

// Checks a joint-tab target the same way the robot will, so problems show while dragging.
// Returns {ok, text, kind}: kind "bad" blocks the move, "info" explains a detour.
function checkJointTarget(t) {
  const lim = cal.limits || K.LIMITS;
  const bad = (text) => ({ ok: false, kind: "bad", text });
  const name = (i) => `${JOINTS[i].name} ${JOINTS[i].label.toLowerCase()}`;
  for (let i = 0; i < 5; i++) {
    if (t.q[i] < lim[i][0] - 1e-6 || t.q[i] > lim[i][1] + 1e-6) return bad(`${name(i)} vượt giới hạn quay ${lim[i][0]}…${lim[i][1]}°.`);
  }
  const servo = K.jointToServo(cal, t.q, t.j6);
  const off = servo.findIndex((s) => s < 0 || s > 180);
  if (off >= 0) return bad(`Servo J${off + 1} cần quay tới ${Math.round(servo[off])}°, ngoài khoảng 0–180°. Kiểm tra hiệu chỉnh.`);
  const hit = K.collision(t.q);
  if (hit) return bad(hit === "table" ? "Tư thế này làm kẹp chạm mặt bàn." : "Tư thế này làm cánh tay đâm vào đế.");
  const from = last ? { q: last.q, j6: last.j6 } : t;
  const route = K.planJointPath(from, t);
  if (!route) return bad("Không có đường đi an toàn tới tư thế này. Hãy đi qua một tư thế cao hơn trước.");
  if (route.length > 1) return { ok: true, kind: "info", text: "Đường thẳng sẽ quét qua đế, nên robot sẽ nâng tay lên, xoay, rồi hạ xuống." };
  return { ok: true, kind: "good", text: "" };
}

function showPreview() {
  const live = $("live").checked;
  const editing = !!preview && !live;
  $("cancel-joints").disabled = !editing;
  const msg = $("joint-msg");
  if (!preview) {
    stage.setPreview(null);
    $("apply-joints").disabled = true;
    msg.textContent = "";
    return;
  }
  const c = checkJointTarget(preview);
  stage.setPreview(editing ? preview.q : null, preview.j6, !c.ok);
  $("apply-joints").disabled = !editing || !c.ok;
  msg.className = `ik ${c.kind}`;
  msg.textContent = live && c.ok && c.kind === "info" ? "" : c.text;
}

function updateJointRows(m) {
  const shown = preview || m;
  for (let i = 0; i < 6; i++) {
    const v = i < 5 ? shown.q[i] : K.gripperGap(shown.j6);
    if (document.activeElement !== $("s" + i) && document.activeElement !== $("n" + i)) {
      $("s" + i).value = fmt(v, 1);
      $("n" + i).value = fmt(v, 1);
    }
    $("sv" + i).textContent = `servo ${fmt(m.servo[i], 0)}°`;
    if (i < 5) {
      const ratio = Math.abs(m.tau[i]) / K.STALL_KGCM[i];
      const bar = $("ld" + i);
      bar.style.width = `${Math.min(100, ratio * 100)}%`;
      bar.className = ratio > 0.6 ? "bad" : ratio > 0.35 ? "warn" : "";
      $("lt" + i).textContent = `tải ${fmt(ratio * 100, 0)}%`;
    }
  }
}

// ---------------------------------------------------------------- cartesian tab
const approachVector = (x, y) => {
  const kind = $("approach").value;
  const r = Math.hypot(x, y) || 1;
  if (kind === "down") return [0, 0, -1];
  if (kind === "flat") return [x / r, y / r, 0];
  return [x / r / Math.SQRT2, y / r / Math.SQRT2, -1 / Math.SQRT2];
};
function cartTarget() {
  const p = [parseFloat($("cx").value), parseFloat($("cy").value), parseFloat($("cz").value)];
  return { p, a: approachVector(p[0], p[1]), j6: K.gripperJ6ForGap(parseFloat($("cgap").value)) };
}
function previewCart() {
  if (!last) return;
  const t = cartTarget();
  $("cgap-out").textContent = `${$("cgap").value} mm`;
  stage.setTarget(t.p, t.a);
  const s = K.inverse(t.p, t.a, t.j6, { qRef: last.q, limits: cal.limits || K.LIMITS });
  const msg = $("ik-msg");
  const route = s.q && K.planJointPath({ q: last.q, j6: last.j6 }, { q: s.q, j6: t.j6 });
  if (s.q && !route) {
    stage.setPreview(s.q, t.j6, true);
    msg.className = "ik bad";
    msg.textContent = "Tới được điểm này, nhưng không có đường đi an toàn từ tư thế hiện tại. Hãy về READY trước.";
  } else if (s.q) {
    stage.setPreview(s.q, t.j6);
    msg.className = route.length > 1 ? "ik info" : "ik good";
    msg.textContent = `Tới được: J = ${s.q.map((x) => fmt(x, 0)).join(", ")}°` +
      (route.length > 1 ? ". Robot sẽ nâng tay lên trước để tránh đế." : "");
  } else {
    stage.setPreview(null);
    msg.className = "ik bad";
    msg.textContent = { reach: "Ngoài tầm với.", limit: "Cần quay quá giới hạn khớp.", collision: "Sẽ chạm bàn hoặc đế." }[s.error];
  }
}

// ---------------------------------------------------------------- program tab
async function refreshProgram() {
  const r = await robot.send({ cmd: "program_get" });
  if (!r.ok) return;
  program = r.steps || [];
  $("prog-empty").hidden = program.length > 0;
  $("prog-list").innerHTML = program.map((w, i) => {
    const f = K.forward(w.q, w.j6);
    return `<li data-i="${i}"><div>X ${fmt(f.tcp[0], 0)}  Y ${fmt(f.tcp[1], 0)}  Z ${fmt(f.tcp[2], 0)}
      <small>kẹp ${fmt(K.gripperGap(w.j6), 0)} mm${w.linear ? ", đi thẳng" : ""}${w.dwell ? `, dừng ${w.dwell} s` : ""}</small></div>
      <span class="step-actions"><button data-play-from="${i}" aria-label="Chạy từ điểm ${i + 1}">Chạy từ đây</button><button data-delete="${i}" aria-label="Xoá điểm ${i + 1}">Xoá</button></span></li>`;
  }).join("");
}
function highlightStep(i) {
  for (const li of $("prog-list").children) li.classList.toggle("current", Number(li.dataset.i) === i);
}

// ---------------------------------------------------------------- calibration
let cal = { ...K.defaultCalibration(), limits: K.LIMITS };
function buildCalRows() {
  const names = [...JOINTS.map((j) => `${j.name} ${j.label}`), "J6 Kẹp"];
  $("cal-rows").innerHTML = names.map((n, i) => `<tr><td>${n}</td>
    <td><select id="cd${i}"><option value="1">thuận</option><option value="-1">ngược</option></select></td>
    <td><input type="number" id="ct${i}" step="0.1"></td><td><input type="number" id="cs${i}" step="0.001"></td></tr>`).join("");
}
function showCal() {
  for (let i = 0; i < 6; i++) { $("cd" + i).value = String(cal.dir[i]); $("ct" + i).value = cal.trim[i]; $("cs" + i).value = cal.scale[i]; }
}
async function readCalibration() {
  const r = await robot.send({ cmd: "get_calib" });
  if (r.ok) { cal = { ...cal, ...r }; showCal(); }
}

// ---------------------------------------------------------------- wiring
function wire() {
  document.querySelectorAll(".tabs button").forEach((b) => b.addEventListener("click", () => {
    document.querySelectorAll(".tabs button").forEach((x) => x.setAttribute("aria-selected", String(x === b)));
    document.querySelectorAll(".tab").forEach((t) => { t.hidden = t.id !== `tab-${b.dataset.tab}`; });
    const cart = b.dataset.tab === "cart";
    if (cart) previewCart(); else { stage.setTarget(null); showPreview(); }
    $("pick").checked = false;
    stage.onPick = null;
    $("view").classList.remove("picking");
  }));
  document.querySelectorAll("[data-view]").forEach((b) => b.addEventListener("click", () => stage.view(b.dataset.view)));

  const stop = () => { send({ cmd: "stop" }, "Đã dừng."); preview = null; showPreview(); };
  $("stop").addEventListener("click", stop);
  window.addEventListener("keydown", (e) => {
    // Space is the emergency stop everywhere except where it types text.
    const typing = e.target.tagName === "TEXTAREA" || e.target.tagName === "SELECT"
      || (e.target.tagName === "INPUT" && !["range", "checkbox"].includes(e.target.type));
    if (e.code === "Space" && !typing) { e.preventDefault(); stop(); }
  });

  // joints
  $("apply-joints").addEventListener("click", async () => {
    const r = await send({ cmd: "move_joints", q: preview.q, j6: preview.j6 });
    if (r.ok) { preview = null; showPreview(); }
  });
  $("cancel-joints").addEventListener("click", () => { preview = null; showPreview(); });
  $("live").addEventListener("change", () => { if ($("live").checked) { preview = null; } showPreview(); });

  // cartesian
  ["cx", "cy", "cz", "approach", "cgap"].forEach((id) => $(id).addEventListener("input", previewCart));
  $("pick").addEventListener("change", () => {
    stage.onPick = $("pick").checked ? ([x, y]) => { $("cx").value = Math.round(x); $("cy").value = Math.round(y); previewCart(); } : null;
    $("view").classList.toggle("picking", $("pick").checked);
  });
  $("go-pose").addEventListener("click", () => { const t = cartTarget(); send({ cmd: "move_pose", p: t.p, a: t.a, j6: t.j6 }); });
  $("go-line").addEventListener("click", () => { const t = cartTarget(); send({ cmd: "move_linear", p: t.p, a: t.a, j6: t.j6 }); });
  document.querySelectorAll("[data-step]").forEach((b) => b.addEventListener("click", () => {
    jogStep = Number(b.dataset.step);
    document.querySelectorAll("[data-step]").forEach((x) => x.classList.toggle("on", x === b));
  }));
  document.querySelectorAll("[data-jog]").forEach((b) => b.addEventListener("click", () => {
    send({ cmd: "jog_cart", d: b.dataset.jog.split(",").map((x) => Number(x) * jogStep) });
  }));

  // program
  $("rec-add").addEventListener("click", async () => {
    const r = await send({ cmd: "program_add", linear: $("rec-linear").checked, dwell: parseFloat($("rec-dwell").value) || 0 });
    if (r.ok) { toast(`Đã ghi điểm ${r.length}.`); refreshProgram(); }
  });
  $("play").addEventListener("click", () => send({ cmd: "play", loop: false }));
  $("prog-list").addEventListener("click", async (e) => {
    const b = e.target.closest("button");
    if (!b) return;
    if (b.dataset.playFrom) send({ cmd: "play", from: Number(b.dataset.playFrom), loop: false });
    if (b.dataset.delete) {
      const r = await send({ cmd: "program_delete", index: Number(b.dataset.delete) });
      if (r.ok) refreshProgram();
    }
  });
  $("play-loop").addEventListener("click", () => send({ cmd: "play", loop: true }));
  $("prog-clear").addEventListener("click", async () => {
    if (!confirm("Xoá toàn bộ các điểm đã ghi?")) return;
    await send({ cmd: "program_clear" }, "Đã xoá chương trình.");
    refreshProgram();
  });

  // system
  $("park").addEventListener("click", () => send({ cmd: "park" }));
  $("ready").addEventListener("click", () => send({ cmd: "ready" }));
  $("shutdown").addEventListener("click", () => send({ cmd: "shutdown" }, "Đang về PARK, servo sẽ tắt khi tới nơi."));
  $("power-on").addEventListener("click", () => send({ cmd: "power_on" }, "Đã bật servo."));
  $("sim-cut").addEventListener("click", () => send({ cmd: "sim_power_cut" }));
  document.querySelectorAll("[data-recover]").forEach((b) => b.addEventListener("click", () => send({ cmd: "recover", action: b.dataset.recover })));
  $("cal-read").addEventListener("click", readCalibration);
  $("cal-save").addEventListener("click", () => {
    const dir = [], trim = [], scale = [];
    for (let i = 0; i < 6; i++) { dir.push(Number($("cd" + i).value)); trim.push(parseFloat($("ct" + i).value) || 0); scale.push(parseFloat($("cs" + i).value) || 1); }
    send({ cmd: "set_calib", dir, trim_deg: trim, scale }, "Đã lưu hiệu chỉnh vào robot.").then(readCalibration);
  });
  $("ws-url").value = localStorage.getItem("robot6dof.url") || defaultUrl();
  $("ws-url").addEventListener("change", () => { if (linkKind === "wifi") useRobot($("ws-url").value.trim()); });
  $("usb-other").addEventListener("click", () => useUsb(true));
  document.querySelectorAll("[data-link]").forEach((b) => b.addEventListener("click", () => {
    if (b.dataset.link === "sim") useSim();
    else if (b.dataset.link === "usb") useUsb(false);
    else useRobot($("ws-url").value.trim() || defaultUrl());
  }));
}

// ---------------------------------------------------------------- start
buildJointRows();
buildCalRows();
showCal();
wire();
stage.load().then(() => { if (last) stage.setArm(last.q, last.j6); }).catch(() => toast("Không tải được mô hình 3D.", true));
// Start the way it was left; the page served by the robot itself always starts on Wi-Fi.
const servedByRobot = location.protocol.startsWith("http") && !["127.0.0.1", "localhost"].includes(location.hostname);
const lastLink = localStorage.getItem("robot6dof.link");
if (servedByRobot || lastLink === "wifi") useRobot(servedByRobot ? defaultUrl() : localStorage.getItem("robot6dof.url") || defaultUrl());
else if (lastLink === "usb" && serialSupported()) {
  SerialLink.remembered().then((port) => (port ? attach(new SerialLink(port), "usb") : useSim()));
} else useSim();
