// node digital_twin/test/test_sim.mjs - exercises the in-browser simulator (same protocol as the firmware).
import * as K from "../js/kinematics.js";

globalThis.localStorage = { store: {}, getItem(k) { return this.store[k] ?? null; }, setItem(k, v) { this.store[k] = v; } };
const { SimRobot } = await import("../js/sim.js");

let fail = 0;
const expect = (ok, what) => { console.log(`${ok ? "ok  " : "FAIL"} ${what}`); if (!ok) fail++; };
const r = new SimRobot();
r.close();                                   // drive the clock by hand
const run = (seconds) => { for (let i = 0; i < seconds * 50; i++) r.tick(1 / 50); };
const send = async (o) => r.send(o);
const tcp = () => K.forward(r.cmd.q, r.cmd.j6).tcp;
const near = (a, b, tol) => Math.max(...a.map((x, i) => Math.abs(x - b[i]))) < tol;

expect(near(tcp(), K.forward(K.PARK.q, K.PARK.j6).tcp, 1e-9), "boots at PARK");
expect((await send({ cmd: "ready" })).ok, "ready accepted");
run(4);
expect(near(tcp(), K.READY.tcp, 1e-6) && r.mode === "idle", "reaches READY (160, 0, 90) and goes idle");

// joint speed limit is respected on every control frame
let worst = 0, prev = r.cmd.q.slice();
await send({ cmd: "move_joints", q: [60, 20, -30, 40, 30] });
for (let i = 0; i < 400; i++) { r.tick(0.02); worst = Math.max(worst, ...r.cmd.q.map((x, k) => Math.abs(x - prev[k]) / 0.02 / [60, 60, 60, 90, 90][k])); prev = r.cmd.q.slice(); }
expect(worst <= 1.0 + 1e-9, `joint speed stays within limits (peak ${(worst * 100).toFixed(0)} % of limit)`);

// cartesian moves and rejections
await send({ cmd: "move_pose", p: [180, 40, 60], a: [0, 0, -1] }); run(5);
expect(near(tcp(), [180, 40, 60], 1e-6), "move_pose reaches (180, 40, 60)");
await send({ cmd: "move_linear", p: [180, -40, 60], a: [0, 0, -1] });
let dev = 0;
for (let i = 0; i < 300; i++) { r.tick(0.02); const p = tcp(); dev = Math.max(dev, Math.abs(p[0] - 180), Math.abs(p[2] - 60)); }
expect(near(tcp(), [180, -40, 60], 1e-6) && dev < 1e-6, `move_linear stays on the straight line (max deviation ${dev.toExponential(1)} mm)`);
expect((await send({ cmd: "move_pose", p: [600, 0, 50] })).err === "target out of reach", "unreachable target rejected");
expect(!(await send({ cmd: "move_pose", p: [150, 0, -5] })).ok, "target below the table rejected");

// program record and play, then a power cut in the middle of it
await send({ cmd: "program_clear" });
for (const p of [[170, 60, 50], [170, 60, 15], [170, -60, 50]]) { await send({ cmd: "move_pose", p }); run(5); await send({ cmd: "program_add" }); }
expect(r.program.length === 3, "three waypoints recorded");
expect((await send({ cmd: "play" })).ok && r.mode === "playing", "program starts");
run(1.5);
await send({ cmd: "sim_power_cut" });
expect(r.mode === "recovery" && r.session.playing, `power cut during step ${r.session.step + 1} enters recovery`);
expect(!(await send({ cmd: "move_pose", p: [150, 0, 80] })).ok, "motion refused until the operator decides");
const z0 = tcp()[2];
expect((await send({ cmd: "recover", action: "resume" })).ok, "resume accepted");
let zmax = 0;
for (let i = 0; i < 1500 && r.mode !== "idle"; i++) { r.tick(0.02); zmax = Math.max(zmax, tcp()[2]); }
expect(zmax >= z0 + 39.9, `resume first lifts the gripper 40 mm (from ${z0.toFixed(0)} to ${zmax.toFixed(0)} mm)`);
expect(near(tcp(), [170, -60, 50], 1e-6), "program finishes at its last waypoint");

await send({ cmd: "sim_power_cut" });
await send({ cmd: "recover", action: "park" }); run(8);
expect(near(tcp(), K.forward(K.PARK.q, K.PARK.j6).tcp, 1e-6), "recover/park ends at PARK");

await send({ cmd: "shutdown" }); run(6);
expect(r.mode === "parked" && !r.outputs, "shutdown parks and turns the servos off");
expect(!(await send({ cmd: "ready" })).ok, "motion refused while servos are off");
expect((await send({ cmd: "power_on" })).ok && r.mode === "idle", "power_on restores control");

// ---- regressions: live sliders, detours, fault recovery (bug report: "after turning J1 nothing responds")
{
  const s = new SimRobot(); s.close();
  const go = (sec) => { for (let i = 0; i < sec * 50; i++) s.tick(0.02); };
  for (let a = 0; a <= 50; a += 5) { const q = K.PARK.q.slice(); q[0] = a; await s.send({ cmd: "stream", q, j6: 0 }); go(0.1); }
  go(2);
  expect(s.mode === "idle", "live J1 drag returns to idle by itself");
  expect((await s.send({ cmd: "ready" })).ok, "READY accepted after a live J1 drag");
  go(5);
  expect(near(K.forward(s.cmd.q, s.cmd.j6).tcp, K.READY.tcp, 1e-6), "... and the arm really gets there");
  await s.send({ cmd: "jog_cart", d: [0, 0, 20] }); go(2);
  expect(Math.abs(K.forward(s.cmd.q, s.cmd.j6).tcp[2] - 110) < 1e-6, "jog works after a live drag");

  const q = K.PARK.q.slice(); q[0] = 80;
  await s.send({ cmd: "park" }); go(8);
  await s.send({ cmd: "stream", q, j6: 0 }); go(0.2);
  const from = s.cmd.q.slice();
  await s.send({ cmd: "move_joints", q: K.PARK.q, j6: 0 });
  s.tick(0.02);
  expect(Math.max(...s.cmd.q.map((x, k) => Math.abs(x - from[k]))) < 1, "a move issued mid-drag starts from the real pose");
  go(5);

  const behind = K.PARK.q.slice(); behind[1] = -13;
  const rs = await s.send({ cmd: "stream", q: behind, j6: 0 });
  go(1);
  expect(!rs.ok && s.mode !== "fault", "a live target behind the base is refused without a fault");

  const t = K.PARK.q.slice(); t[0] = 50.5; await s.send({ cmd: "move_joints", q: t, j6: 0 }); go(3);
  const t2 = t.slice(); t2[1] = -13;
  let hit = false;
  const rd = await s.send({ cmd: "move_joints", q: t2, j6: 0 });
  for (let i = 0; i < 600; i++) { s.tick(0.02); if (K.collision(s.cmd.q)) hit = true; }
  expect(rd.ok && !hit && s.mode !== "fault" && near(s.cmd.q, t2, 1e-6), "a move blocked by the base detours over it and arrives");

  s.setFault("test fault");
  await s.send({ cmd: "stop" });
  expect(s.mode === "idle" && !s.fault && (await s.send({ cmd: "ready" })).ok, "Stop clears a fault and control resumes");

  await s.send({ cmd: "program_clear" });
  for (let i = 0; i < 3; i++) await s.send({ cmd: "program_add", dwell: i });
  await s.send({ cmd: "program_delete", index: 1 });
  expect(s.program.length === 2 && s.program[1].dwell === 2, "program_delete removes one step");
  expect(!(await s.send({ cmd: "program_delete", index: 9 })).ok, "program_delete rejects a bad index");
}

console.log(fail ? `RESULT: ${fail} FAILED` : "RESULT: ALL PASSED");
process.exit(fail ? 1 : 0);
