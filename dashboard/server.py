#!/usr/bin/env python3
"""TileGuard ESP32-S3 bring-up dashboard.

Serves a small visual web UI on http://127.0.0.1:8765 and talks to the
ESP32-S3 bring-up firmware over /dev/ttyACM0 (115200 baud, raw).

Run: python3 dashboard/server.py
Env: TILEGUARD_SERIAL=/dev/ttyACM0  TILEGUARD_PORT=8765
"""
import glob
import json
import os
import re
import select
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

ROOT = os.path.dirname(os.path.abspath(__file__))
STATIC = os.path.join(ROOT, "static")
DEV = os.environ.get("TILEGUARD_SERIAL")  # None = auto-detect any /dev/ttyACM* or /dev/ttyUSB*
PORT = int(os.environ.get("TILEGUARD_PORT", "8765"))


class Hub:
    def __init__(self):
        self.lock = threading.RLock()
        self.io_lock = threading.Lock()
        self.fd = None
        self.connected = False
        self.device = None
        self.buf = b""
        self.seq = 0
        self.logs = deque(maxlen=500)
        self.state = {
            "i2c": [],
            "imu": {"present": False, "who": None, "pitch": None, "roll": None,
                    "ax": None, "ay": None, "az": None, "gx": None, "gy": None,
                    "gz": None, "updated": None},
            "servo": {"ids": [], "last": None, "updated": None},
            "led": {"r": 0, "g": 0, "b": 0, "ext": False},
            "motors": {w: {"dir": "stop", "duty": 0} for w in ("FL", "FR", "RL", "RR")},
            "auto": False,
            "last_cmd": None,
            "last_cmd_at": None,
        }
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._poller, daemon=True).start()

    # ---------------- serial link ----------------
    def _candidates(self):
        if DEV:
            return [DEV]
        cands = []
        for pat in ("/dev/ttyACM*", "/dev/ttyUSB*"):
            cands.extend(sorted(glob.glob(pat)))
        for p in sorted(glob.glob("/dev/serial/by-id/*")):
            cands.append(p)
        return cands

    def _open(self):
        for dev in self._candidates():
            try:
                subprocess.run(
                    ["stty", "-F", dev, "115200", "cs8", "-cstopb", "-parenb", "-echo", "raw"],
                    capture_output=True, timeout=2,
                )
                fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                with self.lock:
                    self.fd = fd
                    self.device = dev
                    self.connected = True
                    self.buf = b""
                print(f"[dashboard] serial connected: {dev}", flush=True)
                return True
            except Exception:
                continue
        with self.lock:
            self.fd = None
            self.device = None
            self.connected = False
        return False

    def _close(self):
        with self.lock:
            if self.fd is not None:
                try:
                    os.close(self.fd)
                except OSError:
                    pass
            self.fd = None
            self.connected = False
            self.device = None

    def _reader(self):
        while True:
            with self.lock:
                fd = self.fd
            if fd is None:
                self._open()
                time.sleep(1.0)
                continue
            try:
                r, _, _ = select.select([fd], [], [], 0.2)
            except Exception:
                self._close()
                time.sleep(0.4)
                continue
            if not r:
                continue
            try:
                data = os.read(fd, 4096)
            except BlockingIOError:
                continue
            except OSError:
                self._close()
                time.sleep(0.4)
                continue
            if not data:
                self._close()
                time.sleep(0.4)
                continue
            with self.lock:
                self.buf += data
                while b"\n" in self.buf:
                    line, self.buf = self.buf.split(b"\n", 1)
                    text = line.decode("utf-8", "replace").replace("\r", "").strip()
                    if text:
                        self._handle_line(text)

    def _log(self, text):
        self.seq += 1
        self.logs.append({"seq": self.seq, "t": time.strftime("%H:%M:%S"), "text": text})

    def _handle_line(self, text):
        self._log(text)
        st = self.state
        if text.startswith("I2C scan"):
            st["i2c"] = []
        if "found 0x" in text:
            m = re.search(r"found 0x([0-9A-Fa-f]+)", text)
            if m:
                addr = int(m.group(1), 16)
                if addr not in st["i2c"]:
                    st["i2c"].append(addr)
        if "no devices found" in text:
            st["i2c"] = []
        m = re.search(r"WHO_AM_I = 0x([0-9A-Fa-f]+)", text)
        if m:
            st["imu"]["who"] = int(m.group(1), 16)
        if "MPU6050 init ok" in text:
            st["imu"]["present"] = True
        if "MPU6050 init failed" in text or "not responding at 0x68" in text:
            st["imu"]["present"] = False
        m = re.search(
            r"accel\(g\)\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s+"
            r"gyro\(dps\)\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s+"
            r"pitch\s+([-\d.]+)\s+roll\s+([-\d.]+)", text
        )
        if m:
            v = [float(x) for x in m.groups()]
            st["imu"].update(ax=v[0], ay=v[1], az=v[2], gx=v[3], gy=v[4], gz=v[5],
                             pitch=v[6], roll=v[7], present=True, updated=time.time())
        if text.startswith("Scanning bus servo"):
            st["servo"]["ids"] = []
        m = re.search(r"servo found: ID (\d+)", text)
        if m:
            sid = int(m.group(1))
            if sid not in st["servo"]["ids"]:
                st["servo"]["ids"].append(sid)
        if "no servo replies" in text:
            st["servo"]["ids"] = []
        m = re.search(r"(position raw|load raw) = (\d+)", text)
        if m:
            st["servo"]["last"] = {"kind": m.group(1), "value": int(m.group(2))}
            st["servo"]["updated"] = time.time()
        if text.startswith("Motor auto-test:") and "done" not in text:
            st["auto"] = True
        if "Motor auto-test done" in text:
            st["auto"] = False
            for w in st["motors"]:
                st["motors"][w] = {"dir": "stop", "duty": 0}

    def send(self, cmd, wait=1.0):
        with self.io_lock:
            with self.lock:
                fd = self.fd
                if fd is None:
                    return {"ok": False, "error": "serial not connected", "lines": []}
                start = self.seq
                try:
                    os.write(fd, (cmd + "\n").encode())
                except OSError as e:
                    self._close()
                    return {"ok": False, "error": str(e), "lines": []}
                self.state["last_cmd"] = cmd
                self.state["last_cmd_at"] = time.time()
            end = time.time() + wait
            while time.time() < end:
                time.sleep(0.03)
            with self.lock:
                lines = [l["text"] for l in self.logs if l["seq"] > start]
            return {"ok": True, "lines": lines}

    def _poller(self):
        last_scan = 0.0
        while True:
            time.sleep(0.15)
            with self.lock:
                connected = self.connected
                present = self.state["imu"]["present"]
            if not connected:
                time.sleep(0.5)
                continue
            now = time.time()
            if present:
                self.send("sample", wait=0.42)
            elif now - last_scan > 6.0:
                last_scan = now
                self.send("scan", wait=1.1)

    def snapshot(self, since_seq=0):
        with self.lock:
            st = json.loads(json.dumps(self.state))
            st["connected"] = self.connected
            st["device"] = self.device or "searching…"
            st["now"] = time.time()
            st["logs"] = [l for l in self.logs if l["seq"] > since_seq][-200:]
            st["seq"] = self.seq
            return st


HUB = Hub()


class Handler(BaseHTTPRequestHandler):
    server_version = "TileGuardDash/1.0"

    def log_message(self, fmt, *args):
        pass

    def _json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _file(self, path, ctype):
        try:
            data = open(path, "rb").read()
        except OSError:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path == "/" or parsed.path == "/index.html":
            self._file(os.path.join(STATIC, "index.html"), "text/html; charset=utf-8")
            return
        if parsed.path == "/api/state":
            q = parsed.query
            since = 0
            m = re.search(r"since=(\d+)", q)
            if m:
                since = int(m.group(1))
            self._json(HUB.snapshot(since))
            return
        if parsed.path == "/favicon.ico":
            self.send_response(204)
            self.end_headers()
            return
        self.send_error(404)

    def do_POST(self):
        parsed = urlparse(self.path)
        try:
            length = int(self.headers.get("Content-Length", "0"))
            data = json.loads(self.rfile.read(length) or b"{}")
        except Exception:
            data = {}
        path = parsed.path
        st = HUB.state
        try:
            if path == "/api/scan":
                r = HUB.send("scan", wait=1.5)
                with HUB.lock:
                    has = 0x68 in st["i2c"]
                if has:
                    r2 = HUB.send("imu 1", wait=0.9)
                    r["lines"] += r2.get("lines", [])
                self._json(r)
            elif path == "/api/imu":
                self._json(HUB.send("imu 5", wait=1.4))
            elif path == "/api/sample":
                self._json(HUB.send("sample", wait=0.55))
            elif path == "/api/motor":
                wheel = str(data.get("wheel", "ALL")).upper()
                direction = str(data.get("dir", "stop")).lower()
                duty = int(data.get("duty", 150))
                duty = max(0, min(255, duty))
                if wheel not in ("FL", "FR", "RL", "RR", "ALL") or direction not in ("fwd", "rev", "stop"):
                    self._json({"ok": False, "error": "bad motor args"}, 400)
                    return
                if direction == "stop":
                    duty_eff = 0
                else:
                    duty_eff = duty
                r = HUB.send(f"m {wheel} {direction} {duty_eff}", wait=0.35)
                with HUB.lock:
                    targets = ("FL", "FR", "RL", "RR") if wheel == "ALL" else (wheel,)
                    for w in targets:
                        st["motors"][w] = {"dir": direction, "duty": duty_eff}
                self._json(r)
            elif path == "/api/mt":
                with HUB.lock:
                    st["auto"] = True
                    for w in st["motors"]:
                        st["motors"][w] = {"dir": "fwd", "duty": 150}
                HUB.send("mt", wait=0.25)
                self._json({"ok": True})
            elif path == "/api/led":
                r, g, b = int(data.get("r", 0)), int(data.get("g", 0)), int(data.get("b", 0))
                ext = bool(data.get("ext", False))
                r, g, b = (max(0, min(255, v)) for v in (r, g, b))
                cmd = ("ledext" if ext else "led") + f" {r} {g} {b}"
                res = HUB.send(cmd, wait=0.35)
                with HUB.lock:
                    st["led"] = {"r": r, "g": g, "b": b, "ext": ext}
                self._json(res)
            elif path == "/api/servo":
                action = str(data.get("action", "scan")).lower()
                sid = int(data.get("id", 1))
                if action == "scan":
                    res = HUB.send("ss", wait=1.6)
                elif action == "pos":
                    res = HUB.send(f"spos {sid}", wait=0.4)
                elif action == "load":
                    res = HUB.send(f"sload {sid}", wait=0.4)
                else:
                    res = {"ok": False, "error": "bad action"}
                self._json(res)
            elif path == "/api/cmd":
                cmd = str(data.get("cmd", "")).strip()[:120]
                if not cmd:
                    self._json({"ok": False, "error": "empty cmd"}, 400)
                    return
                self._json(HUB.send(cmd, wait=0.8))
            else:
                self.send_error(404)
        except Exception as e:
            self._json({"ok": False, "error": str(e)}, 500)


def main():
    srv = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    print(f"TileGuard dashboard: http://127.0.0.1:{PORT}  (serial auto-detect)", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
