// WebSocket link to the ESP32 firmware. Same interface as SimRobot: send(cmd) -> Promise<reply>,
// onMessage(cb) for status lines.
export class RobotLink {
  constructor(url) {
    this.url = url;
    this.listeners = new Set();
    this.pending = new Map();
    this.nextId = 1;
    this.closed = false;
    this.connected = false;
    this.connect();
  }

  connect() {
    this.ws = new WebSocket(this.url);
    this.ws.onopen = () => { this.connected = true; this.emit({ t: "link", connected: true }); };
    this.ws.onclose = () => {
      this.connected = false;
      this.emit({ t: "link", connected: false });
      for (const [, p] of this.pending) p.resolve({ ok: false, err: "connection lost" });
      this.pending.clear();
      if (!this.closed) setTimeout(() => this.connect(), 1500);
    };
    this.ws.onmessage = (e) => {
      let m;
      try { m = JSON.parse(e.data); } catch { return; }
      if (m.t === "reply" && this.pending.has(m.id)) {
        this.pending.get(m.id).resolve(m);
        this.pending.delete(m.id);
      }
      this.emit(m);
    };
  }

  onMessage(cb) { this.listeners.add(cb); }
  emit(m) { for (const cb of this.listeners) cb(m); }

  send(cmd) {
    if (!this.connected) return Promise.resolve({ ok: false, err: "not connected to the robot" });
    const id = this.nextId++;
    return new Promise((resolve) => {
      this.pending.set(id, { resolve });
      this.ws.send(JSON.stringify({ ...cmd, id }));
      setTimeout(() => {
        if (this.pending.has(id)) { this.pending.delete(id); resolve({ ok: false, err: "no reply from the robot" }); }
      }, 3000);
    });
  }

  close() { this.closed = true; this.ws.close(); this.listeners.clear(); }
}
