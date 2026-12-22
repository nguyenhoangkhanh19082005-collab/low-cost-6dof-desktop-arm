// node digital_twin/test/test_serial.mjs - USB link (Web Serial) against a fake ESP32 port.
import { SerialLink } from "../js/serial.js";

let fail = 0;
const expect = (ok, what) => { console.log(`${ok ? "ok  " : "FAIL"} ${what}`); if (!ok) fail++; };
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

// Fake port: replies to every command like the firmware, delivered in awkward chunks.
class FakePort {
  constructor() { this.signals = null; this.levels = []; this.written = []; }
  async open(opts) { this.baud = opts.baudRate; }
  // Chrome opens a port with both lines asserted; every change is a level the board sees
  async setSignals(s) {
    this.signals = { dataTerminalReady: true, requestToSend: true, ...this.signals, ...s };
    this.levels.push({ ...this.signals });
  }
  async close() { this.closedPort = true; }
  start() {
    const enc = new TextEncoder();
    this.readable = new ReadableStream({ start: (c) => { this.ctl = c; } });
    this.writable = new WritableStream({
      write: (chunk) => {
        for (const line of new TextDecoder().decode(chunk).split("\n").filter(Boolean)) {
          const cmd = JSON.parse(line);
          this.written.push(cmd);
          if (cmd.cmd === "serial_status") continue;
          const reply = JSON.stringify({ t: "reply", cmd: cmd.cmd, id: cmd.id, ok: cmd.cmd !== "bad", err: cmd.cmd === "bad" ? "unknown command" : undefined }) + "\n";
          const cut = Math.floor(reply.length / 2);           // split one reply over two reads, in order
          this.out = (this.out || Promise.resolve()).then(async () => {
            this.ctl.enqueue(enc.encode(reply.slice(0, cut)));
            await sleep(5);
            this.ctl.enqueue(enc.encode(reply.slice(cut)));
          });
        }
      },
    });
    return this;
  }
  push(text) { this.ctl.enqueue(new TextEncoder().encode(text)); }
  unplug() { this.ctl.error(new Error("device lost")); }
}

const port = new FakePort().start();
const link = new SerialLink(port);
const seen = [];
link.onMessage((m) => seen.push(m));
await sleep(20);
expect(port.baud === 115200, "opens at 115200 baud");
expect(port.signals && !port.signals.requestToSend && !port.signals.dataTerminalReady, "releases RTS and DTR (reset and BOOT)");
expect(port.levels.every((l) => !(l.requestToSend && !l.dataTerminalReady)), "never passes through the reset state");
expect(port.written[0]?.cmd === "serial_status" && port.written[0].on === true, "asks the robot for 20 Hz status lines");

port.push("ESP-ROM:esp32s3-20210327\r\nrst:0x1 (POWERON),boot:0x8\r\n");   // boot log noise
port.push('{"t":"status","mode":"idle","q":[0,2,-80,0,-28]');
port.push(',"j6":0}\n');
await sleep(10);
expect(seen.some((m) => m.t === "status" && m.mode === "idle"), "status line split over two reads is parsed; boot log ignored");

const [a, b] = await Promise.all([link.send({ cmd: "park" }), link.send({ cmd: "bad" })]);
expect(a.ok && a.cmd === "park" && !b.ok && b.err === "unknown command", "replies are matched to their commands");

port.push('{"t":"boot","mode":"recovery","boot":7}\n');
await sleep(10);
expect(port.written.filter((c) => c.cmd === "serial_status").length === 2, "re-enables status after the board restarts");

port.unplug();
await sleep(10);
expect(seen.some((m) => m.t === "link" && m.connected === false), "reports the cable being unplugged");
expect(!(await link.send({ cmd: "park" })).ok, "refuses commands while unplugged");

console.log(fail ? `RESULT: ${fail} FAILED` : "RESULT: ALL PASSED");
process.exit(fail ? 1 : 0);
