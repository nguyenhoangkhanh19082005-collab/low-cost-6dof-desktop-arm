"""USB serial link to the robot6dof firmware (JSON, one object per line, 115200 baud).

Same protocol as the digital twin (firmware/PROTOCOL.md). A background thread reads every line:
replies are matched to their command by "id", status lines (20 Hz) keep `status` current.

    with RobotLink("COM5") as robot:
        robot.send({"cmd": "ready"})
        robot.wait_idle()
        print(robot.status["tcp"])

Only one program can open a COM port. While this runs, open the digital twin on the robot's
other Type-C socket or over Wi-Fi.
"""
from __future__ import annotations

import json
import threading
import time


class RobotError(RuntimeError):
    """The robot refused a command (reply "ok": false) or did not answer."""


class RobotLink:
    def __init__(self, port=None, baud=115200, serial_obj=None, timeout_s=3.0):
        """`serial_obj`: any object with write(bytes), readline() -> bytes and close(); used by tests."""
        if serial_obj is None:
            import serial  # pyserial
            # Release both lines: on the "UART" socket DTR alone holds GPIO0 (BOOT, the stop button)
            # low, which stops and then parks the arm, and RTS alone holds the ESP32 in reset.
            serial_obj = serial.Serial()
            serial_obj.port = port
            serial_obj.baudrate = baud
            serial_obj.timeout = 0.2
            serial_obj.rts = False
            serial_obj.dtr = False
            serial_obj.open()
        self.io = serial_obj
        self.timeout_s = timeout_s
        self.status = {}
        self.status_time = 0.0
        self._pending = {}
        self._next_id = 1
        self._lock = threading.Lock()
        self._status_event = threading.Event()
        self._running = True
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()
        self._write({"cmd": "serial_status", "on": True})

    # ---------------------------------------------------------------- I/O
    def _write(self, obj) -> None:
        self.io.write((json.dumps(obj, separators=(",", ":")) + "\n").encode())

    def _read_loop(self) -> None:
        while self._running:
            try:
                raw = self.io.readline()
            except Exception:
                break
            if not raw:
                continue
            line = raw.decode(errors="replace").strip()
            if not line.startswith("{"):
                continue   # boot log of the ESP32
            try:
                msg = json.loads(line)
            except json.JSONDecodeError:
                continue
            if msg.get("t") == "status":
                self.status = msg
                self.status_time = time.monotonic()
                self._status_event.set()
            elif msg.get("t") == "reply":
                with self._lock:
                    slot = self._pending.get(msg.get("id"))
                if slot is not None:
                    slot["reply"] = msg
                    slot["event"].set()
            elif msg.get("t") == "boot":
                self._write({"cmd": "serial_status", "on": True})   # the board restarted

    # ---------------------------------------------------------------- commands
    def send(self, cmd: dict, check=True) -> dict:
        """Send one command and wait for its reply. Raises RobotError when refused (check=True)."""
        with self._lock:
            cid = self._next_id
            self._next_id += 1
            slot = {"event": threading.Event(), "reply": None}
            self._pending[cid] = slot
        self._write({**cmd, "id": cid})
        got = slot["event"].wait(self.timeout_s)
        with self._lock:
            self._pending.pop(cid, None)
        if not got:
            raise RobotError(f"no reply to {cmd.get('cmd')}")
        reply = slot["reply"]
        if check and not reply.get("ok"):
            raise RobotError(f"{cmd.get('cmd')} refused: {reply.get('err')}")
        return reply

    def run(self, commands) -> None:
        """Queue a list of commands (the robot executes them in order)."""
        for c in commands:
            self.send(c)

    def wait_idle(self, timeout_s=60.0) -> dict:
        """Block until the robot has finished all queued motion. Raises RobotError on a fault,
        a power-loss recovery prompt or a timeout."""
        deadline = time.monotonic() + timeout_s
        start = time.monotonic()
        while time.monotonic() < deadline:
            self._status_event.clear()
            self._status_event.wait(0.5)
            s = self.status
            if self.status_time <= start:
                continue   # wait for a status line sent after the commands
            if s.get("mode") == "fault":
                raise RobotError(f"robot fault: {s.get('fault')}")
            if s.get("mode") in ("recovery", "parked"):
                raise RobotError(f"robot is in {s.get('mode')} mode")
            if s.get("mode") == "idle" and not s.get("queue"):
                return s
        raise RobotError("timeout waiting for the robot to finish")

    def tcp(self):
        """Current commanded tool centre point (x, y, z) in mm."""
        if not self.status:
            self._status_event.wait(self.timeout_s)
        return tuple(self.status["tcp"])

    def close(self) -> None:
        self._running = False
        try:
            self._write({"cmd": "serial_status", "on": False})
        except Exception:
            pass
        self.io.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
