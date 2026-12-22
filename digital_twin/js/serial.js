// USB link to the ESP32 through the Web Serial API (Chrome / Edge, page opened from localhost).
// Same interface as RobotLink and SimRobot: send(cmd) -> Promise<reply>, onMessage(cb), close().
export const serialSupported = () => "serial" in navigator && window.isSecureContext;

export class SerialLink {
  // port: a SerialPort the user has already granted (navigator.serial.requestPort / getPorts)
  constructor(port) {
    this.kind = "usb";
    this.port = port;
    this.listeners = new Set();
    this.pending = new Map();
    this.nextId = 1;
    this.connected = false;
    this.closed = false;
    this.open();
  }

  static async choose() {
    return navigator.serial.requestPort();   // must run inside a click handler
  }

  static async remembered() {
    const ports = await navigator.serial.getPorts();
    return ports[0] || null;
  }

  async open() {
    try {
      await this.port.open({ baudRate: 115200 });
      // Release both lines. On the "UART" socket DTR alone holds GPIO0 (BOOT, the stop button) low and
      // RTS alone holds the ESP32 in reset. RTS goes first so that the reset state is never passed.
      await this.port.setSignals({ requestToSend: false }).catch(() => {});
      await this.port.setSignals({ dataTerminalReady: false }).catch(() => {});
    } catch (e) {
      this.emit({ t: "link", connected: false, error: String(e.message || e) });
      return;
    }
    this.connected = true;
    this.writer = this.port.writable.getWriter();
    this.emit({ t: "link", connected: true });
    this.write({ cmd: "serial_status", on: true });
    this.readLoop();
  }

  async readLoop() {
    const decoder = new TextDecoder();
    let buffer = "";
    try {
      this.reader = this.port.readable.getReader();
      for (;;) {
        const { value, done } = await this.reader.read();
        if (done) break;
        buffer += decoder.decode(value, { stream: true });
        let nl;
        while ((nl = buffer.indexOf("\n")) >= 0) {
          const line = buffer.slice(0, nl).trim();
          buffer = buffer.slice(nl + 1);
          if (line.startsWith("{")) this.handleLine(line);
        }
        if (buffer.length > 8192) buffer = "";   // boot log noise without newlines
      }
    } catch {
      // cable unplugged or port closed
    } finally {
      this.disconnected();
    }
  }

  handleLine(line) {
    let m;
    try { m = JSON.parse(line); } catch { return; }
    if (m.t === "reply" && this.pending.has(m.id)) {
      this.pending.get(m.id)(m);
      this.pending.delete(m.id);
    }
    if (m.t === "boot") this.write({ cmd: "serial_status", on: true });   // the board restarted
    this.emit(m);
  }

  disconnected() {
    if (!this.connected) return;
    this.connected = false;
    for (const [, resolve] of this.pending) resolve({ ok: false, err: "connection lost" });
    this.pending.clear();
    this.emit({ t: "link", connected: false });
  }

  write(obj) {
    return this.writer.write(new TextEncoder().encode(JSON.stringify(obj) + "\n"));
  }

  onMessage(cb) { this.listeners.add(cb); }
  emit(m) { for (const cb of this.listeners) cb(m); }

  send(cmd) {
    if (!this.connected) return Promise.resolve({ ok: false, err: "not connected to the robot" });
    const id = this.nextId++;
    return new Promise((resolve) => {
      this.pending.set(id, resolve);
      this.write({ ...cmd, id }).catch(() => {});
      setTimeout(() => {
        if (this.pending.has(id)) { this.pending.delete(id); resolve({ ok: false, err: "no reply from the robot" }); }
      }, 3000);
    });
  }

  async close() {
    this.closed = true;
    this.listeners.clear();
    try {
      if (this.connected) await this.write({ cmd: "serial_status", on: false });
      await this.reader?.cancel();
      this.reader?.releaseLock();
      this.writer?.releaseLock();
      await this.port.close();
    } catch { /* already gone */ }
    this.connected = false;
  }
}
