// node digital_twin/test/test_kinematics.mjs - JS kinematics vs. the Python reference model.
import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import * as K from "../js/kinematics.js";

const V = JSON.parse(readFileSync(fileURLToPath(new URL("./test_vectors.json", import.meta.url)), "utf8"));
let fail = 0;
const worst = {};
const note = (k, e) => { worst[k] = Math.max(worst[k] || 0, e); };
const check = (ok, what, i) => { if (!ok) { fail++; if (fail < 15) console.log(`FAIL ${what} #${i}`); } };
const codes = { reach: 1, limit: 3, collision: 4 };

V.fk.forEach((r, i) => {
  const { tcp, approach } = K.forward(r.slice(0, 5), r[5]);
  const e = Math.hypot(tcp[0] - r[6], tcp[1] - r[7], tcp[2] - r[8]);
  note("fk_mm", e);
  check(e < 1e-6 && Math.hypot(approach[0] - r[9], approach[1] - r[10], approach[2] - r[11]) < 1e-9, "fk", i);
});
V.ik_branch.forEach((r, i) => {
  const ref = r.slice(7, 12);
  const s = K.inverse(r.slice(0, 3), r.slice(3, 6), r[6], { qRef: ref, elbowUp: null, checkCollision: false });
  const e = s.q ? Math.max(...s.q.map((x, k) => Math.abs(x - ref[k]))) : Infinity;
  note("ik_branch_deg", e);
  check(e < 1e-6, "ik_branch", i);
});
V.ik_default.forEach((r, i) => {
  const s = K.inverse(r.slice(0, 3), r.slice(3, 6), 10);
  const code = s.q ? 0 : codes[s.error];
  let ok = code === r[6];
  if (ok && code === 0) { const e = Math.max(...s.q.map((x, k) => Math.abs(x - r[7 + k]))); note("ik_default_deg", e); ok = e < 1e-6; }
  check(ok, `ik_default (want ${r[6]}, got ${code})`, i);
});
V.collision.forEach((r, i) => check(!!K.collision(r.slice(0, 5)) === r[5] > 0.5, "collision", i));
V.gravity.forEach((r, i) => {
  const t = K.gravityTorques(r.slice(0, 5), 50);
  const e = Math.max(...t.map((x, k) => Math.abs(x - r[5 + k])));
  note("gravity_kgcm", e);
  check(e < 1e-9, "gravity", i);
});
V.gripper.forEach((r, i) => check(Math.abs(K.gripperJ6ForGap(r[0]) - r[1]) < 1e-9 && Math.abs(K.gripperGap(r[1]) - r[2]) < 1e-9
  && Math.abs(K.tcpLength(r[1]) - r[3]) < 1e-9, "gripper", i));

const n = Object.fromEntries(Object.entries(V).map(([k, a]) => [k, a.length]));
console.log("cases", JSON.stringify(n));
console.log("worst", JSON.stringify(Object.fromEntries(Object.entries(worst).map(([k, e]) => [k, e.toExponential(2)]))));
console.log(fail ? `RESULT: ${fail} FAILED` : "RESULT: ALL PASSED");
process.exit(fail ? 1 : 0);
