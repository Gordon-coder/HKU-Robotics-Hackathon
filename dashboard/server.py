#!/usr/bin/env python3
"""TileGuard ESP32-S3 bring-up dashboard.

Serves a small visual web UI on http://127.0.0.1:8765 and talks to the
ESP32-S3 bring-up firmware over /dev/ttyACM0 (115200 baud, raw).

Run: python3 dashboard/server.py
Env: TILEGUARD_SERIAL=/dev/ttyACM0  TILEGUARD_PORT=8765
"""
import asyncio
import glob
import json
import os
import re
import select
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

# bleak is installed in the user site-packages which this venv disables by default
try:
    import bleak
except ImportError:
    for _p in (
        os.path.expanduser("~/.local/lib/python3.14/site-packages"),
        os.path.expanduser("~/.local/lib/python3.13/site-packages"),
        os.path.expanduser("~/.local/lib/python3.12/site-packages"),
    ):
        if os.path.isdir(_p) and _p not in sys.path:
            sys.path.append(_p)
    try:
        import bleak
    except ImportError:
        bleak = None

ROOT = os.path.dirname(os.path.abspath(__file__))
STATIC = os.path.join(ROOT, "static")
DEV = os.environ.get("TILEGUARD_SERIAL")  # None = auto-detect any /dev/ttyACM* or /dev/ttyUSB*
PORT = int(os.environ.get("TILEGUARD_PORT", "8765"))
# auto: serial if present, otherwise Bluetooth; serial: USB only; ble: Bluetooth only
TRANSPORT = os.environ.get("TILEGUARD_TRANSPORT", "auto").lower()
BLE_NAME = os.environ.get("TILEGUARD_BLE_NAME", "TileGuard")
NUS_RX = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
NUS_TX = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
# Mecanum mixing vectors: (vx forward, vy right, w clockwise)
DRIVE_VECTORS = {
    "stop": (0, 0, 0),
    "fwd": (1, 0, 0), "back": (-1, 0, 0),
    "left": (0, -1, 0), "right": (0, 1, 0),
    "fwd_left": (1, -1, 0), "fwd_right": (1, 1, 0),
    "back_left": (-1, -1, 0), "back_right": (-1, 1, 0),
    "spin_left": (0, 0, -1), "spin_right": (0, 0, 1),
}


class Hub:
    def __init__(self):
        self.lock = threading.RLock()
        self.io_lock = threading.Lock()
        self.fd = None
        self.serial_dev = None
        self.connected = False
        self.ble_connected = False
        self.ble_client = None
        self.ble_loop = None
        self.ble_error = None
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
            "drive": "stop",
            "last_cmd": None,
            "last_cmd_at": None,
        }
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._poller, daemon=True).start()
        if TRANSPORT in ("auto", "ble"):
            if bleak is None:
                print("[dashboard] bleak not installed — Bluetooth disabled", flush=True)
            else:
                threading.Thread(target=self._ble_thread, daemon=True).start()

    # ---------------- transport state ----------------
    def _refresh_conn(self):
        self.connected = (self.fd is not None and TRANSPORT != "ble") or self.ble_connected

    def _device_label(self):
        if self.fd is not None and TRANSPORT != "ble":
            return self.serial_dev or "serial"
        if self.ble_connected:
            return "BLE " + BLE_NAME
        return "searching…"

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
        if TRANSPORT == "ble":
            return False
        for dev in self._candidates():
            try:
                subprocess.run(
                    ["stty", "-F", dev, "115200", "cs8", "-cstopb", "-parenb", "-echo", "raw"],
                    capture_output=True, timeout=2,
                )
                fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                with self.lock:
                    self.fd = fd
                    self.serial_dev = dev
                    self.buf = b""
                    self._refresh_conn()
                print(f"[dashboard] serial connected: {dev}", flush=True)
                return True
            except Exception:
                continue
        with self.lock:
            self.fd = None
            self.serial_dev = None
            self._refresh_conn()
        return False

    def _close(self):
        with self.lock:
            if self.fd is not None:
                try:
                    os.close(self.fd)
                except OSError:
                    pass
            self.fd = None
            self.serial_dev = None
            self._refresh_conn()

    # ---------------- Bluetooth LE link ----------------
    @staticmethod
    def _clear_stale_ble():
        """BlueZ keeps a stale LE connection after a crashed/restarted server;
        drop it so the ESP32 leaves connected state and advertises again."""
        try:
            out = subprocess.run(["bluetoothctl", "devices", "Connected"],
                                 capture_output=True, text=True, timeout=3).stdout
            for line in out.splitlines():
                if BLE_NAME in line:
                    m = re.search(r"Device ([0-9A-F:]{17})", line)
                    if m:
                        subprocess.run(["bluetoothctl", "disconnect", m.group(1)],
                                       capture_output=True, text=True, timeout=5)
        except Exception:
            pass

    def _ble_thread(self):
        try:
            asyncio.run(self._ble_main())
        except Exception as e:
            print(f"[dashboard] BLE thread stopped: {e}", flush=True)

    async def _ble_main(self):
        self._clear_stale_ble()
        while True:
            if TRANSPORT != "ble":
                with self.lock:
                    serial_up = self.fd is not None
                if serial_up:
                    await asyncio.sleep(2.0)
                    continue
            try:
                dev = await bleak.BleakScanner.find_device_by_name(BLE_NAME, timeout=5.0)
                if dev is None:
                    await asyncio.sleep(1.0)
                    continue
                async with bleak.BleakClient(dev, timeout=10.0) as client:
                    await client.start_notify(NUS_TX, self._ble_notify)
                    with self.lock:
                        self.ble_connected = True
                        self.ble_client = client
                        self.ble_loop = asyncio.get_running_loop()
                        self.ble_error = None
                        self._refresh_conn()
                        self._log(f"BLE connected: {BLE_NAME}")
                    print(f"[dashboard] BLE connected: {BLE_NAME}", flush=True)
                    while client.is_connected:
                        await asyncio.sleep(0.4)
            except Exception as e:
                self.ble_error = str(e)
            finally:
                with self.lock:
                    was = self.ble_connected
                    self.ble_connected = False
                    self.ble_client = None
                    self.ble_loop = None
                    self._refresh_conn()
                    if was:
                        self._log("BLE disconnected")
                if was:
                    print("[dashboard] BLE disconnected", flush=True)
            self._clear_stale_ble()
            await asyncio.sleep(1.0)

    def _ble_notify(self, _sender, data):
        try:
            self._feed_bytes(bytes(data))
        except Exception:
            pass

    def _feed_bytes(self, data):
        with self.lock:
            self.buf += data
            while b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                text = line.decode("utf-8", "replace").replace("\r", "").strip()
                if text:
                    self._handle_line(text)

    def _reader(self):
        while True:
            if TRANSPORT == "ble":
                time.sleep(1.0)
                continue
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
            self._feed_bytes(data)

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
            ble_client = None
            ble_loop = None
            with self.lock:
                fd = self.fd if TRANSPORT != "ble" else None
                if fd is None:
                    if self.ble_connected and self.ble_client is not None and self.ble_loop is not None:
                        ble_client = self.ble_client
                        ble_loop = self.ble_loop
                    else:
                        return {"ok": False, "error": "serial/BLE not connected", "lines": []}
                start = self.seq
                if fd is not None:
                    try:
                        os.write(fd, (cmd + "\n").encode())
                    except OSError as e:
                        self._close()
                        return {"ok": False, "error": str(e), "lines": []}
                self.state["last_cmd"] = cmd
                self.state["last_cmd_at"] = time.time()
            if ble_client is not None:
                try:
                    fut = asyncio.run_coroutine_threadsafe(
                        ble_client.write_gatt_char(NUS_RX, (cmd + "\n").encode(), response=True),
                        ble_loop,
                    )
                    fut.result(timeout=1.5)
                except Exception as e:
                    return {"ok": False, "error": f"BLE write failed: {e}", "lines": []}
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
                with self.lock:
                    has_mpu = 0x68 in self.state["i2c"]
                if has_mpu:
                    # scan saw the MPU6050: init it so the poller starts sampling
                    self.send("imu 1", wait=0.9)

    def snapshot(self, since_seq=0):
        with self.lock:
            st = json.loads(json.dumps(self.state))
            st["connected"] = self.connected
            st["device"] = self._device_label()
            st["transport"] = ("ble" if (self.ble_connected and (TRANSPORT == "ble" or self.fd is None))
                               else ("serial" if self.fd is not None else None))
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
            elif path == "/api/drive":
                d = str(data.get("dir", "stop")).lower()
                if d not in DRIVE_VECTORS:
                    self._json({"ok": False, "error": "bad drive dir"}, 400)
                    return
                duty = max(0, min(255, int(data.get("duty", 150))))
                vx, vy, w = DRIVE_VECTORS[d]
                raw = (vx + vy + w, vx - vy - w, vx - vy + w, vx + vy - w)
                mx = max(1, max(abs(v) for v in raw))
                r = HUB.send(f"drive {d} {duty}", wait=0.35)
                with HUB.lock:
                    for i, wheel in enumerate(("FL", "FR", "RL", "RR")):
                        sp = int(raw[i] * duty / mx)
                        st["motors"][wheel] = {
                            "dir": "fwd" if sp > 0 else ("rev" if sp < 0 else "stop"),
                            "duty": abs(sp),
                        }
                    st["drive"] = d
                self._json(r)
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
    print(f"TileGuard dashboard: http://127.0.0.1:{PORT}  (transport={TRANSPORT})", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
