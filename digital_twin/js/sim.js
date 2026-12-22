// In-browser simulator of the firmware: same JSON commands, same status messages, same motion
// rules (minimum-jerk segments, joint speed limits, joint limits, collision model, programs,
// power-loss recovery). Lets the digital twin be used before the hardware exists.
import * as K from "./kinematics.js";

const HZ = 50;
const VMAX = [60, 60, 60, 90, 90, 120];
const LINEAR_SPEED = 60;
const MIN_T = 0.25;
const PEAK = 1.875;
const minJerk = (u) => { u = Math.min(1, Math.max(0, u)); return u * u * u * (10 + u * (-15 + 6 * u)); };
const clone = (p) => ({ q: p.q.slice(), j6: p.j6 });
const lerp = (a, b, s) => a.map((x, i) => x + (b[i] - x) * s);
const STORE = "robot6dof.sim";

export class SimRobot {
  constructor() {
    const saved = JSON.parse(localStorage.getItem(STORE) || "{}");
    this.cal = saved.cal || K.defaultCalibration();
    this.limits = saved.limits || K.LIMITS.map((r) => r.slice());
    this.program = saved.program || [];
    this.cmd = clone(K.PARK);
    this.end = clone(this.cmd);
    this.queue = [];
    this.mode = "idle";
    this.fault = "";
    this.outputs = true;
    this.loop = false;
    this.session = { playing: false, step: -1 };
    this.listeners = new Set();
    this.timer = setInterval(() => this.tick(1 / HZ), 1000 / HZ);
    this.statusTimer = setInterval(() => this.emit(this.status()), 50);
  }

  persist() { localStorage.setItem(STORE, JSON.stringify({ cal: this.cal, limits: this.limits, program: this.program })); }
  onMessage(cb) { this.listeners.add(cb); }
  emit(msg) { for (const cb of this.listeners) cb(msg); }

  // ---------------------------------------------------------------- validation
  validate(p) {
    if (!K.inLimits(p.q, this.limits)) return "joint limit exceeded";
    if (p.j6 < K.J6_RANGE[0] - 0.01 || p.j6 > K.J6_RANGE[1] + 0.01) return "gripper out of range";
    if (K.collision(p.q)) return "arm would hit the table or the base";
    if (K.jointToServo(this.cal, p.q, p.j6).some((s) => s < 0 || s > 180)) return "servo command outside 0..180 deg";
    return "";
  }

  acceptMotion() {
    if (this.mode === "recovery") return "power was lost: choose resume, park or dismiss first";
    if (this.mode === "parked") return "servos are off: send power_on first";
    if (this.mode === "fault") return `fault: ${this.fault} (send clear_fault)`;
    if (this.mode === "playing") return "a program is playing: stop it first";
    this.mode = "moving";
    return "";
  }

  // ---------------------------------------------------------------- segments
  // Joint move. When the straight joint path would sweep through the table or the base, the arm
  // retracts first: lift to the zero pose, turn J1 there, then go down to the target.
  moveJoints(t, speed = 1, tag = -1) {
    const err = this.validate(t);
    if (err) return err;
    const route = K.planJointPath(this.end, t, (p) => !this.validate(p));
    if (!route) return "path would hit the table or the base";
    for (const p of route) this.pushJoint(p, speed, tag);
    return "";
  }

  pushJoint(t, speed, tag) {
    let T = MIN_T;
    [...t.q, t.j6].forEach((x, k) => {
      const d = Math.abs(x - (k < 5 ? this.end.q[k] : this.end.j6));
      T = Math.max(T, PEAK * d / (VMAX[k] * Math.min(1.5, speed || 1)));
    });
    this.queue.push({ kind: "joint", from: clone(this.end), to: clone(t), T, t: 0, tag });
    this.end = clone(t);
  }

  // Leaving live (stream) control: later moves start from where the arm really is.
  settle() {
    if (!this.streamTarget) return;
    this.streamTarget = null;
    this.end = clone(this.cmd);
  }

  movePose(p, a, j6, speed = 1, tag = -1) {
    const s = K.inverse(p, a, j6, { qRef: this.end.q, limits: this.limits });
    if (s.error) return { reach: "target out of reach", limit: "joint limit exceeded", collision: "arm would hit the table or the base" }[s.error];
    return this.moveJoints({ q: s.q, j6 }, speed, tag);
  }

  solveAlong(seg, u, ref) {
    const m = minJerk(u);
    const j6 = seg.from.j6 + (seg.to.j6 - seg.from.j6) * m;
    const s = K.inverse(lerp(seg.p0, seg.p1, m), K.vec.unit(lerp(seg.a0, seg.a1, m)), j6, { qRef: ref.q, limits: this.limits });
    return s.q ? { q: s.q, j6 } : null;
  }

  moveLinear(p, a, j6, speed = LINEAR_SPEED, tag = -1) {
    const f = K.forward(this.end.q, this.end.j6);
    const seg = { kind: "linear", from: clone(this.end), p0: f.tcp, a0: f.approach, p1: p, a1: K.vec.unit(a), t: 0, tag };
    if (K.vec.dot(seg.a0, seg.a1) < -0.95) return "approach direction change too large for a straight move";
    let ref = clone(this.end), sol = null;
    for (let i = 1; i <= 25; i++) {
      sol = this.solveAlong({ ...seg, to: { j6 } }, i / 25, ref);
      if (!sol) return "straight path leaves the workspace";
      if (sol.q.some((x, k) => Math.abs(x - ref.q[k]) > 25)) return "straight path crosses a singularity";
      ref = sol;
    }
    seg.to = { q: sol.q, j6 };
    const err = this.validate(seg.to);
    if (err) return err;
    let T = Math.max(MIN_T, PEAK * K.vec.norm(K.vec.sub(p, f.tcp)) / (speed || LINEAR_SPEED));
    [...seg.to.q, j6].forEach((x, k) => {
      T = Math.max(T, PEAK * Math.abs(x - (k < 5 ? seg.from.q[k] : seg.from.j6)) / VMAX[k]);
    });
    seg.T = T;
    this.queue.push(seg);
    this.end = clone(seg.to);
    return "";
  }

  // Stop also acknowledges a fault: the arm is holding a valid pose, so control can resume.
  stop() {
    this.queue = []; this.end = clone(this.cmd); this.streamTarget = null; this.fault = "";
    if (["moving", "playing", "streaming", "fault"].includes(this.mode)) this.mode = "idle";
  }

  setFault(msg) { this.fault = msg; this.queue = []; this.end = clone(this.cmd); this.streamTarget = null; this.mode = "fault"; }

  tick(dt) {
    if (this.mode === "parked") return;
    let next = clone(this.cmd);
    if (this.streamTarget) {
      let done = true;
      [...this.streamTarget.q, this.streamTarget.j6].forEach((goal, k) => {
        const cur = k < 5 ? next.q[k] : next.j6;
        const v = cur + Math.max(-VMAX[k] * dt, Math.min(VMAX[k] * dt, goal - cur));
        if (Math.abs(goal - v) > 1e-6) done = false;
        if (k < 5) next.q[k] = v; else next.j6 = v;
      });
      if (this.validate(next)) { this.settle(); this.mode = "idle"; return; }   // hold before a collision
      this.cmd = next;
      if (done) { this.settle(); this.mode = "idle"; }
      return;
    } else if (this.queue.length) {
      const s = this.queue[0];
      s.t += dt;
      const u = s.T > 0 ? s.t / s.T : 1;
      if (s.kind === "joint") {
        const m = minJerk(u);
        next = { q: lerp(s.from.q, s.to.q, m), j6: s.from.j6 + (s.to.j6 - s.from.j6) * m };
      } else if (s.kind === "linear") {
        const sol = this.solveAlong(s, u, this.cmd);
        if (!sol) return this.setFault("straight move lost its solution");
        next = sol;
      }
      if (u >= 1) { if (s.kind !== "dwell") next = clone(s.to); this.queue.shift(); }
    } else {
      if (this.mode === "playing" && this.loop) this.enqueueProgram(0);
      else if (["moving", "playing", "streaming"].includes(this.mode)) this.mode = "idle";
      if (this.shutdownPending) { this.shutdownPending = false; this.mode = "parked"; this.outputs = false; }
      return;
    }
    const err = this.validate(next);
    if (err) return this.setFault(err);
    this.cmd = next;
  }

  enqueueProgram(from) {
    for (let i = from; i < this.program.length; i++) {
      const w = this.program[i];
      const err = w.linear ? (() => { const f = K.forward(w.q, w.j6); return this.moveLinear(f.tcp, f.approach, w.j6, LINEAR_SPEED, i); })()
        : this.moveJoints({ q: w.q, j6: w.j6 }, 1, i);
      if (err) { this.stop(); return `step ${i + 1}: ${err}`; }
      if (w.dwell > 0) this.queue.push({ kind: "dwell", from: clone(this.end), to: clone(this.end), T: w.dwell, t: 0, tag: i });
    }
    return "";
  }

  // ---------------------------------------------------------------- protocol
  status() {
    const c = this.cmd;
    const f = K.forward(c.q, c.j6);
    const servo = K.jointToServo(this.cal, c.q, c.j6);
    const msg = {
      t: "status", mode: this.mode, ms: Math.round(performance.now()), q: c.q, j6: c.j6, servo,
      us: servo.map((s) => this.cal.pulse_min + Math.min(180, Math.max(0, s)) / 180 * (this.cal.pulse_max - this.cal.pulse_min)),
      tcp: f.tcp, approach: f.approach, gap: K.gripperGap(c.j6), tau: K.gravityTorques(c.q),
      queue: this.queue.length > 0 || !!this.streamTarget, step: this.queue.length ? this.queue[0].tag : -1,
      fault: this.fault, outputs: this.outputs, program: this.program.length, simulated: true,
    };
    if (this.mode === "recovery") msg.recovery = { ...this.session };
    return msg;
  }

  send(o) {
    const reply = { t: "reply", cmd: o.cmd, id: o.id, ok: true };
    if (!["stream", "status", "ping"].includes(o.cmd)) this.settle();
    const fail = (e) => { reply.ok = !e; if (e) reply.err = e; };
    const end = this.end;
    const j6 = o.j6 ?? end.j6;
    const motion = (fn) => { const e = this.acceptMotion(); fail(e || fn()); if (reply.ok === false && this.mode === "moving" && !this.queue.length) this.mode = "idle"; };
    switch (o.cmd) {
      case "ping": reply.fw = "robot6dof simulator"; break;
      case "status": break;
      case "stop": this.stop(); this.shutdownPending = false; break;
      case "clear_fault": this.fault = ""; if (this.mode === "fault") this.mode = "idle"; break;
      case "move_joints": motion(() => this.moveJoints({ q: o.q, j6 }, o.speed)); break;
      case "move_pose": motion(() => this.movePose(o.p, o.a || [0, 0, -1], j6, o.speed)); break;
      case "move_linear": motion(() => this.moveLinear(o.p, o.a || [0, 0, -1], j6, o.speed)); break;
      case "jog_joint": motion(() => { const t = clone(end); if (o.j <= 5) t.q[o.j - 1] += o.d; else t.j6 += o.d; return this.moveJoints(t); }); break;
      case "jog_cart": motion(() => { const f = K.forward(end.q, end.j6); return this.moveLinear(K.vec.add(f.tcp, o.d), f.approach, end.j6); }); break;
      case "gripper": motion(() => this.moveJoints({ q: end.q.slice(), j6: o.gap != null ? K.gripperJ6ForGap(o.gap) : j6 })); break;
      case "stream": {   // live sliders / ROS 2: latest target wins, rejected targets leave the arm still
        const t = { q: o.q.slice(), j6 };
        const e = this.validate(t) || (K.pathCollides(this.cmd.q, t.q) ? "path would hit the table or the base" : "")
          || (this.mode !== "streaming" ? this.acceptMotion() : "");
        if (!e) { this.queue = []; this.streamTarget = t; this.end = clone(t); this.mode = "streaming"; }
        else if (this.mode === "moving" && !this.queue.length) this.mode = "idle";
        fail(e);
        break;
      }
      case "park": if (this.mode === "playing") this.stop(); motion(() => this.moveJoints(clone(K.PARK), 0.7)); break;
      case "ready": motion(() => this.movePose(K.READY.tcp, K.READY.approach, K.READY.j6, 0.8)); break;
      case "shutdown": if (this.mode === "playing") this.stop(); motion(() => { const e = this.moveJoints(clone(K.PARK), 0.7); if (!e) this.shutdownPending = true; return e; }); break;
      case "power_on": if (this.mode !== "parked") fail("servos are already on"); else { this.outputs = true; this.mode = "idle"; } break;
      case "recover": {
        if (this.mode !== "recovery") { fail("not in recovery"); break; }
        if (!["resume", "park", "dismiss"].includes(o.action)) { fail("action must be resume, park or dismiss"); break; }
        this.mode = "moving";
        const f = K.forward(this.cmd.q, this.cmd.j6);
        this.moveLinear(K.vec.add(f.tcp, [0, 0, 40]), f.approach, this.cmd.j6, 30);
        if (o.action === "park") fail(this.moveJoints(clone(K.PARK), 0.7));
        else if (o.action === "resume" && this.session.playing && this.session.step >= 0) {
          const e = this.enqueueProgram(this.session.step);
          if (!e) this.mode = "playing";
          fail(e);
        } else if (o.action === "dismiss") { this.queue = []; this.end = clone(this.cmd); this.mode = "idle"; }
        break;
      }
      case "program_add":
        this.program.push({ q: end.q.slice(), j6: end.j6, linear: !!o.linear, dwell: o.dwell || 0 });
        this.persist(); reply.length = this.program.length; break;
      case "program_clear": this.program = []; this.persist(); break;
      case "program_get": reply.steps = this.program.map((w) => ({ ...w })); break;
      case "program_delete":
        if (!(o.index >= 0 && o.index < this.program.length)) { fail("bad step index"); break; }
        if (this.mode === "playing") { fail("a program is playing: stop it first"); break; }
        this.program.splice(o.index, 1); this.persist(); break;
      case "play": {
        if (!this.program.length) { fail("program is empty"); break; }
        const e = this.acceptMotion();
        if (e) { fail(e); break; }
        const e2 = this.enqueueProgram(o.from || 0);
        if (e2) { this.mode = "idle"; fail(e2); break; }
        this.loop = !!o.loop;
        this.mode = "playing";
        break;
      }
      case "get_calib": Object.assign(reply, { dir: this.cal.dir, scale: this.cal.scale, trim: this.cal.trim, pulse_min: this.cal.pulse_min, pulse_max: this.cal.pulse_max, limits: this.limits }); break;
      case "set_calib":
        if (o.dir) this.cal.dir = o.dir.map((d) => (d < 0 ? -1 : 1));
        if (o.scale) this.cal.scale = o.scale.slice();
        if (o.trim_deg) this.cal.trim = o.trim_deg.slice();
        if (o.pulse_min_us) this.cal.pulse_min = o.pulse_min_us;
        if (o.pulse_max_us) this.cal.pulse_max = o.pulse_max_us;
        if (o.joint_limits_deg) this.limits = o.joint_limits_deg.map((r) => r.slice());
        this.persist(); break;
      case "sim_power_cut": {   // simulator only: cut the power in the middle of the work
        this.session = { playing: this.mode === "playing", step: this.queue.length ? this.queue[0].tag : -1 };
        this.queue = []; this.end = clone(this.cmd); this.streamTarget = null;
        this.mode = "recovery";
        break;
      }
      default: fail(`unknown command: ${o.cmd}`);
    }
    return Promise.resolve(reply);
  }

  close() { clearInterval(this.timer); clearInterval(this.statusTimer); this.listeners.clear(); }
}
