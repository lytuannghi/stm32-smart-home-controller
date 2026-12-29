#!/usr/bin/env python3
"""
Cau noi Bluetooth Classic SPP (JDY-31 cong COM Windows) <-> Web HTTP don gian
Chay tren laptop, mo tren laptop hoac iPhone Safari cung Wi-Fi.

Su dung:
    python bridge_server.py --list
    python bridge_server.py --port COM7
    python bridge_server.py --mock
"""
import argparse
import json
import os
import queue
import socket
import sys
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# Keep Vietnamese console output readable on Windows.
if hasattr(sys.stdout, 'reconfigure'):
    sys.stdout.reconfigure(encoding='utf-8', errors='replace')
    sys.stderr.reconfigure(encoding='utf-8', errors='replace')

try:
    import serial
    import serial.tools.list_ports
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False

VALID_CMDS = {
    "STATUS",
    "LIGHT", "LIGHT AUTO", "LIGHT ON", "LIGHT OFF",
    "FAN", "MODE", "FAN AUTO", "FAN ON", "FAN OFF",
    "DOOR", "DOOR AUTO", "DOOR OPEN", "DOOR CLOSE",
    "MUTE",
}
WEB_DIR = os.path.dirname(os.path.abspath(__file__))


def get_lan_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "127.0.0.1"


def next_mode(m):
    return "ON" if m == "AUTO" else ("OFF" if m == "ON" else "AUTO")


class Bridge:
    def __init__(self, port="COM7", baud=9600, mock=False, poll_sec=1.0):
        self.port = port
        self.baud = baud
        self.mock = mock
        self.poll_sec = poll_sec
        self.lock = threading.Lock()
        self.requests = queue.Queue(maxsize=1)
        self.last_rx = None
        self.running = True
        self.connected = mock
        self.last_update = datetime.now().strftime("%H:%M:%S") if mock else None
        self.last_error = ""
        self.alerts = []
        self.state = {
            "t": 28 if mock else None, "h": 65 if mock else None, "dht_err": 0,
            "ldr": 1500 if mock else 0, "ldr_err": 0,
            "mq2": 0, "mq2_pa3": 0, "mq2_ao": 0, "alarm": 0, "mute": 0,
            "light": 0, "light_m": "AUTO",
            "fan": 0, "fan_m": "AUTO",
            "door": "CLOSED", "door_m": "AUTO", "deg": 0,
            "msg": "MOCK" if mock else "Chưa kết nối STM32",
        }
        self.required_fields = frozenset(self.state)
        self._thread = None

    def start(self):
        if not self.mock:
            self._thread = threading.Thread(target=self._loop, daemon=True)
            self._thread.start()

    def stop(self):
        self.running = False

    def _push_alert(self, text):
        ts = datetime.now().strftime("%H:%M:%S")
        with self.lock:
            self.alerts.insert(0, f"[{ts}] {text}")
            del self.alerts[6:]

    def _on_line(self, line):
        line = line.strip()
        if not line:
            return
        if line.startswith("{") and line.endswith("}"):
            try:
                data = json.loads(line)
                if not isinstance(data, dict) or not self.required_fields <= data.keys():
                    return False
                with self.lock:
                    self.last_rx = time.monotonic()
                    self.connected = True
                    self.last_error = ""
                    prev = self.state.get("alarm", 0)
                    self.state = data
                    self.last_update = datetime.now().strftime("%H:%M:%S")
                    if data.get("alarm") == 1 and prev == 0:
                        self.alerts.insert(0, f"[{self.last_update}] {data.get('msg', 'MQ-2 phát hiện khí/khói')}")
                        del self.alerts[6:]
                return True
            except json.JSONDecodeError:
                pass
        elif line == "ALERT:CLEAR":
            self._push_alert("Đã hết cảnh báo MQ-2")

    def _online(self):
        return self.mock or (self.connected and self.last_rx is not None and
                             time.monotonic() - self.last_rx < self.poll_sec + 3)

    def _read_line(self, port):
        self.partial.extend(port.read_until(b"\n", size=1024))
        if len(self.partial) > 2048:
            raise OSError("Dữ liệu quá dài")
        if not self.partial.endswith(b"\n"):
            return None
        line = self.partial.decode("utf-8", errors="replace").strip()
        self.partial.clear()
        return line

    def _exchange(self, port, cmd):
        # Only the reader thread touches the COM port. Never replay a toggle.
        payload = (cmd + "\n").encode("ascii")
        if port.write(payload) != len(payload):
            raise OSError("Gửi thiếu dữ liệu")
        deadline = time.monotonic() + 2.5
        ack = cmd == "STATUS"
        error = None
        while self.running and time.monotonic() < deadline:
            line = self._read_line(port)
            if not line:
                continue
            if line.startswith("ACK:"):
                ack = True
            elif line.startswith("ERR:"):
                error = ("Đang cảnh báo MQ-2 nên lệnh này bị khóa."
                         if line == "ERR:ALARM_LOCKED" else line)
            elif self._on_line(line) and (ack or error):
                return (False, error) if error else (True, "OK")
        raise TimeoutError("STM32 chưa phản hồi")

    def _loop(self):
        if not HAS_SERIAL:
            with self.lock:
                self.last_error = "Chưa cài pyserial (pip install pyserial)"
            return
        while self.running:
            reply = None
            try:
                with serial.Serial(self.port, self.baud, timeout=0.2, write_timeout=1) as port:
                    self.partial = bytearray()
                    self._exchange(port, "STATUS")
                    next_poll = time.monotonic() + self.poll_sec
                    while self.running:
                        try:
                            cmd, expiry, reply = self.requests.get_nowait()
                        except queue.Empty:
                            if time.monotonic() < next_poll:
                                # Consume unsolicited button and alarm updates immediately.
                                line = self._read_line(port)
                                if line:
                                    self._on_line(line)
                                continue
                            cmd, reply = "STATUS", None
                        if reply is not None and time.monotonic() >= expiry:
                            reply.put((False, "Lệnh đã hết hạn."))
                            reply = None
                            continue
                        result = self._exchange(port, cmd)
                        next_poll = time.monotonic() + self.poll_sec
                        if reply is not None:
                            reply.put(result)
                            reply = None
            except (OSError, TimeoutError, serial.SerialException) as exc:
                print(f"{self.port}: {exc}", flush=True)
                with self.lock:
                    self.connected = False
                    self.last_error = f"{self.port} chưa nhận được dữ liệu. Đang kết nối lại…"
                    self.last_update = None
                    while not self.requests.empty():
                        self.requests.get_nowait()[2].put((False, "Chưa gửi được lệnh."))
                if reply is not None:
                    reply.put((False, "Mất kết nối. Chưa xác nhận được lệnh."))
                time.sleep(2)

    def send_cmd(self, cmd):
        c = " ".join(cmd.strip().upper().split())
        if c not in VALID_CMDS:
            return False, f"Lệnh không hợp lệ: {c}"
        if self.mock:
            self._mock_cmd(c)
            return True, "OK (mock)"
        reply = queue.Queue()
        with self.lock:
            if not self._online():
                return False, "Đang chờ STM32 kết nối lại."
            try:
                self.requests.put_nowait((c, time.monotonic() + 3, reply))
            except queue.Full:
                return False, "Đang xử lý lệnh trước."
        try:
            return reply.get(timeout=7)
        except queue.Empty:
            return False, "Chưa xác nhận được lệnh. Kiểm tra trạng thái trước khi bấm lại."

    def _mock_cmd(self, c):
        with self.lock:
            s = self.state
            if c == "LIGHT":
                s["light_m"] = next_mode(s["light_m"])
                if s["light_m"] != "AUTO":
                    s["light"] = 1 if s["light_m"] == "ON" else 0
            elif c in ("LIGHT AUTO", "LIGHT ON", "LIGHT OFF"):
                s["light_m"] = c.split()[1]
                if s["light_m"] != "AUTO":
                    s["light"] = 1 if s["light_m"] == "ON" else 0
            elif c in ("FAN", "MODE"):
                if s["alarm"]:
                    s["mute"] = 1
                else:
                    s["fan_m"] = next_mode(s["fan_m"])
                    if s["fan_m"] != "AUTO":
                        s["fan"] = 1 if s["fan_m"] == "ON" else 0
            elif c in ("FAN AUTO", "FAN ON", "FAN OFF"):
                s["fan_m"] = c.split()[1]
                if not s["alarm"] and s["fan_m"] != "AUTO":
                    s["fan"] = 1 if s["fan_m"] == "ON" else 0
            elif c == "DOOR":
                if not s["alarm"]:
                    if s["door_m"] == "AUTO":
                        s["door_m"] = "HOLD"; s["door"] = "OPEN"; s["deg"] = 90
                    else:
                        s["door_m"] = "AUTO"
            elif c == "DOOR OPEN":
                s["door_m"] = "HOLD OPEN"; s["door"] = "OPENING"; s["deg"] = 90
            elif c == "DOOR CLOSE":
                s["door_m"] = "HOLD CLOSED"; s["door"] = "CLOSING"; s["deg"] = 0
            elif c == "DOOR AUTO":
                s["door_m"] = "AUTO"
            elif c == "MUTE" and s["alarm"]:
                s["mute"] = 1
            self.last_update = datetime.now().strftime("%H:%M:%S")

    def snapshot(self):
        with self.lock:
            online = self._online()
            return {
                "state": dict(self.state) if online else {},
                "bt_connected": online,
                "port": self.port if not self.mock else "MOCK",
                "mock": self.mock,
                "last_update": self.last_update,
                "last_error": self.last_error,
                "alerts": list(self.alerts),
            }


def make_handler(bridge):
    index_path = os.path.join(WEB_DIR, "index.html")

    class Handler(BaseHTTPRequestHandler):
        def _json(self, code, data):
            raw = json.dumps(data, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                with open(index_path, "rb") as f:
                    body = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/api/status":
                self._json(200, bridge.snapshot())
            else:
                self._json(404, {"error": "Not found"})

        def do_POST(self):
            if self.path == "/api/cmd":
                n = int(self.headers.get("Content-Length", "0"))
                try:
                    cmd = str(json.loads(self.rfile.read(min(n, 512)).decode("utf-8")).get("cmd", ""))
                except Exception:
                    self._json(400, {"ok": False, "error": "Bad JSON"})
                    return
                ok, msg = bridge.send_cmd(cmd)
                snap = bridge.snapshot()
                snap["ok"] = ok
                snap["cmd_msg"] = msg
                self._json(200 if ok else 503, snap)
            else:
                self._json(404, {"error": "Not found"})

        def log_message(self, fmt, *args):
            return

    return Handler


def main():
    p = argparse.ArgumentParser(description="Asteroid Smart Home Final - BT SPP <-> Web")
    p.add_argument("--port", default="COM7", help="Cổng COM JDY-31 (VD: COM7)")
    p.add_argument("--baud", type=int, default=9600)
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--web-port", type=int, default=8081)
    p.add_argument("--mock", action="store_true")
    p.add_argument("--list", action="store_true")
    args = p.parse_args()

    if args.list:
        if not HAS_SERIAL:
            print("Chưa cài pyserial. Chạy: pip install pyserial")
            sys.exit(1)
        for port in serial.tools.list_ports.comports():
            print(f"  {port.device}: {port.description}")
        return

    br = Bridge(args.port, args.baud, args.mock)
    srv = ThreadingHTTPServer((args.host, args.web_port), make_handler(br))
    br.start()
    print(f"Asteroid Smart Home Final | {'MOCK' if args.mock else args.port + ' @ ' + str(args.baud)}")
    print(f"  Laptop : http://127.0.0.1:{args.web_port}")
    print(f"  iPhone : http://{get_lan_ip()}:{args.web_port}")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        br.stop()
        srv.server_close()


if __name__ == "__main__":
    main()
