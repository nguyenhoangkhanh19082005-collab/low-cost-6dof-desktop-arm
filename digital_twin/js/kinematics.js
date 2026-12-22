// Closed-form kinematics of the robot6dof arm - JavaScript port of kinematics/kinematics.py.
// Same conventions: base frame x forward, y left, z up; millimetres; public angles in degrees.
// Verified against the Python model by test/test_kinematics.mjs.
import { ROBOT as D } from "./robot_data.js";

const DEG = Math.PI / 180;
const wrapRad = (x) => { x = (x + Math.PI) % (2 * Math.PI); if (x < 0) x += 2 * Math.PI; return x - Math.PI; };
export const wrapDeg = (d) => { d = (d + 180) % 360; if (d < 0) d += 360; return d - 180; };

// ---- small vector / matrix helpers (Mat3 as array of 9, row-major)
const v = {
  add: (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]],
  sub: (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]],
  mul: (a, s) => [a[0] * s, a[1] * s, a[2] * s],
  dot: (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2],
  cross: (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]],
  norm: (a) => Math.hypot(a[0], a[1], a[2]),
  unit: (a) => { const n = Math.hypot(a[0], a[1], a[2]); return n > 0 ? [a[0] / n, a[1] / n, a[2] / n] : a; },
};
export { v as vec };
const mv = (M, a) => [M[0] * a[0] + M[1] * a[1] + M[2] * a[2], M[3] * a[0] + M[4] * a[1] + M[5] * a[2],
  M[6] * a[0] + M[7] * a[1] + M[8] * a[2]];
const mm = (A, B) => {
  const r = new Array(9);
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++)
    r[i * 3 + j] = A[i * 3] * B[j] + A[i * 3 + 1] * B[3 + j] + A[i * 3 + 2] * B[6 + j];
  return r;
};
const mt = (A) => [A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8]];

export function rotation(axis, a) {
  const [x, y, z] = v.unit(axis), c = Math.cos(a), s = Math.sin(a), t = 1 - c;
  return [c + x * x * t, x * y * t - z * s, x * z * t + y * s,
    y * x * t + z * s, c + y * y * t, y * z * t - x * s,
    z * x * t - y * s, z * y * t + x * s, c + z * z * t];
}

const AX_Z = [0, 0, 1], AX_Y = [0, 1, 0];
const AX_J4 = v.unit(D.AX_J4), AX_J5 = D.AX_J5;
const AXES = [AX_Z, AX_Y, AX_Y, AX_J4, AX_J5];
const POINTS = [[0, 0, 0], D.P_J2, D.P_J3, D.P_W, D.P_W];
export const LIMITS = D.LIMITS.map((r) => r.slice());
export const PARK = { q: D.PARK_Q.slice(), j6: D.PARK_J6 };
export const READY = { tcp: D.READY_TCP, approach: D.READY_APPROACH, j6: D.READY_J6 };
export const J6_RANGE = [D.J6_CLOSE_MIN, D.J6_OPEN_MAX];
export const STALL_KGCM = D.STALL_KGCM;

// ---- gripper
const psi = (j6) => (D.GRIP_PSI_REF - j6) * DEG;
export const gripperGap = (j6) => 2 * (D.GRIP_GCD / 2 + D.GRIP_CRANK_L * Math.cos(psi(j6)) - D.GRIP_P_IN);
export function gripperJ6ForGap(gap) {
  const c = Math.max(-1, Math.min(1, (gap / 2 - D.GRIP_GCD / 2 + D.GRIP_P_IN) / D.GRIP_CRANK_L));
  return Math.max(D.J6_CLOSE_MIN, Math.min(D.J6_OPEN_MAX, D.GRIP_PSI_REF - Math.acos(c) / DEG));
}
export const tcpLength = (j6) =>
  D.GRIP_XG + D.GRIP_CRANK_L * Math.sin(psi(j6)) + (D.GRIP_PAD_X0 + D.GRIP_PAD_X1) / 2 - D.GRIP_A_J5;

// ---- forward kinematics. Frames are {R: Mat3, t: Vec3}; link k moves with frames[k-1].
export function jointFrames(q) {
  let R = [1, 0, 0, 0, 1, 0, 0, 0, 1], t = [0, 0, 0];
  const out = [];
  for (let i = 0; i < 5; i++) {
    const Ri = rotation(AXES[i], q[i] * DEG);
    const ti = v.sub(POINTS[i], mv(Ri, POINTS[i]));
    t = v.add(mv(R, ti), t);
    R = mm(R, Ri);
    out.push({ R, t });
  }
  return out;
}
const apply = (F, p) => v.add(mv(F.R, p), F.t);

export function forward(q, j6 = 10) {
  const F = jointFrames(q)[4];
  const a = mv(F.R, AX_J4);
  return { tcp: v.add(apply(F, D.P_W), v.mul(a, tcpLength(j6))), approach: a };
}

// ---- collision against the table and the base (CAD hull points)
const OBST = D.OBSTACLES;
export function collision(q) {
  const F = jointFrames(q);
  let zmin = Infinity;
  for (const [hull, f] of [[D.HULL_FOREARM, F[2]], [D.HULL_WRIST, F[3]], [D.HULL_GRIPPER, F[4]]]) {
    for (const h of hull) {
      const p = apply(f, h);
      if (p[2] < zmin) zmin = p[2];
      const r = Math.hypot(p[0], p[1]);
      for (const [R, H] of OBST) if (r < R && p[2] < H) return "base";
    }
  }
  return zmin < D.TABLE_MARGIN ? "table" : null;
}

// ---- inverse kinematics
const ry = (x, z, th) => [Math.cos(th) * x + Math.sin(th) * z, -Math.sin(th) * x + Math.cos(th) * z];

export function inverseAll(tcp, approach, j6 = 10, q4PrevDeg = 0) {
  const a = v.unit(approach);
  const w = v.sub(tcp, v.mul(a, tcpLength(j6)));
  const dOff = D.P_W[1];
  const r2 = w[0] ** 2 + w[1] ** 2;
  if (r2 < dOff * dOff + 1e-9) return [];
  const rho = Math.sqrt(r2 - dOff * dOff);
  const v2x = D.P_J3[0] - D.P_J2[0], v2z = D.P_J3[2] - D.P_J2[2];
  const v3x = D.P_W[0] - D.P_J3[0], v3z = D.P_W[2] - D.P_J3[2];
  const A = v2x * v3x + v2z * v3z, B = v2x * v3z - v2z * v3x, R = Math.hypot(A, B);
  const XW = AX_J4, ZW = AX_J5, YW = v.cross(ZW, XW);
  const out = [];
  for (const sgn of [1, -1]) {
    const q1 = Math.atan2(w[1], w[0]) - Math.atan2(dOff, sgn * rho);
    const wl = mv(mt(rotation(AX_Z, q1)), w);
    const dx = wl[0] - D.P_J2[0], dz = wl[2] - D.P_J2[2];
    const k = (dx * dx + dz * dz - (v2x * v2x + v2z * v2z) - (v3x * v3x + v3z * v3z)) / 2;
    if (Math.abs(k) > R) continue;
    const base = Math.atan2(B, A), dlt = Math.acos(k / R);
    const pair = [base + dlt, base - dlt].map((q3) => {
      const [ux, uz] = ry(v3x, v3z, q3);
      const q2 = wrapRad(Math.atan2(uz + v2z, ux + v2x) - Math.atan2(dz, dx));
      return { q2, q3: wrapRad(q3), ez: D.P_J2[2] + ry(v2x, v2z, q2)[1] };
    });
    const zmax = Math.max(pair[0].ez, pair[1].ez);
    for (const { q2, q3, ez } of pair) {
      const R3 = mm(rotation(AX_Z, q1), rotation(AX_Y, q2 + q3));
      const al = mv(mt(R3), a);
      const aw = [v.dot(al, XW), v.dot(al, YW), v.dot(al, ZW)];
      const s5 = Math.hypot(aw[1], aw[2]);
      const wr = s5 < 1e-6 ? [[q4PrevDeg * DEG, aw[0] > 0 ? 0 : Math.PI]]
        : [[Math.atan2(aw[2], aw[1]), Math.atan2(s5, aw[0])],
          [wrapRad(Math.atan2(aw[2], aw[1]) + Math.PI), -Math.atan2(s5, aw[0])]];
      for (const [q4, q5] of wr) {
        out.push({ q: [q1, q2, q3, q4, q5].map((x) => wrapDeg(x / DEG)), elbowUp: ez >= zmax - 1e-9 });
      }
    }
  }
  return out;
}

// True when the straight joint-space path a -> b sweeps through the table or the base. Sampled at
// most 1 deg apart on the joint that turns most (same rule as the firmware), finer than one
// control frame, so a move that passes cannot fault on collision half way.
export function pathCollides(a, b) {
  const span = Math.max(...a.map((x, k) => Math.abs(b[k] - x)));
  const n = span < 10 ? 10 : Math.ceil(span);
  for (let i = 1; i < n; i++) if (collision(a.map((x, k) => x + (b[k] - x) * i / n))) return true;
  return false;
}

// Joint-space route from pose `from` to pose `to` ({q, j6}). Direct when the straight path is clear;
// otherwise retract through the zero pose (arm raised), turning J1 while raised.
// `valid(pose)` lets the caller add its own checks (servo range). Returns a list of poses or null.
export function planJointPath(from, to, valid = () => true) {
  if (!pathCollides(from.q, to.q)) return [to];
  const up = (q1) => ({ q: [q1, 0, 0, 0, 0], j6: to.j6 });
  const route = [up(from.q[0]), up(to.q[0]), to];
  let prev = from;
  for (const p of route) {
    if (!valid(p) || collision(p.q) || pathCollides(prev.q, p.q)) return null;
    prev = p;
  }
  return route;
}

export const inLimits = (q, lim = LIMITS) => q.every((x, i) => x >= lim[i][0] - 1e-6 && x <= lim[i][1] + 1e-6);

// Returns {q} or {error: "reach" | "limit" | "collision"}
export function inverse(tcp, approach, j6 = 10, { qRef = [0, 0, 0, 0, 0], elbowUp = true, limits = LIMITS,
  checkCollision = true } = {}) {
  const sols = inverseAll(tcp, approach, j6, qRef[3]);
  if (!sols.length) return { error: "reach" };
  let good = sols.filter((s) => inLimits(s.q, limits));
  if (!good.length) return { error: "limit" };
  if (checkCollision) {
    good = good.filter((s) => !collision(s.q));
    if (!good.length) return { error: "collision" };
  }
  const pref = elbowUp === null ? good : (good.filter((s) => s.elbowUp === elbowUp).length
    ? good.filter((s) => s.elbowUp === elbowUp) : good);
  const dist = (s) => s.q.reduce((acc, x, i) => acc + Math.abs(x - qRef[i]), 0);
  return { q: pref.reduce((b, s) => (dist(s) < dist(b) ? s : b)).q };
}

// ---- statics: gravity torque (kg*cm) about J1..J5
export function gravityTorques(q, payloadG = 0, j6 = 10) {
  const F = jointFrames(q);
  const coms = [D.LINK_COM_MM[0], ...F.map((f, i) => apply(f, D.LINK_COM_MM[i + 1]))];
  const mass = D.LINK_MASS_G.slice();
  if (payloadG > 0) { coms.push(forward(q, j6).tcp); mass.push(payloadG); }
  return AXES.map((ax0, k) => {
    const ax = mv(F[k].R, ax0), p = apply(F[k], POINTS[k]);
    let t = 0;
    for (let j = k + 1; j < mass.length; j++) t += mass[j] * v.dot(v.cross(v.sub(coms[j], p), [0, 0, -1]), ax);
    return t / 10000;
  });
}

// ---- servo mapping: servo = 90 + dir * scale * q + trim
export function jointToServo(cal, q, j6) {
  return [...q, j6].map((x, i) => 90 + cal.dir[i] * cal.scale[i] * x + cal.trim[i]);
}
export const defaultCalibration = () => ({
  dir: [1, 1, 1, 1, 1, 1], scale: [1, 1, 1, 1, 1, 1], trim: [0, 0, 0, 0, 0, 0], pulse_min: 500, pulse_max: 2500,
});
