"""
DeskGuard 本地 USB 串口 -> Web 可视化监控桥接服务
仅依赖 Python 标准库 + pyserial（使用 PlatformIO 自带 Python 即可直接运行，无需联网装包）。
用法：
  python server.py --port COM10 --http-port 8765
"""

import argparse
import json
import queue
import re
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

import serial
import serial.tools.list_ports

WEB_DIR = Path(__file__).resolve().parent

# 解析 stage1_sensor_tests 和 deskguard_main 串口日志的正则
RE_RAW = re.compile(
    r"\[RAW\]\s*CB01:\s*([-\d.]+)cm\((\d+)us\)\s*\|\s*GM01:\s*(\d+)/4095"
    r"(?:\s*\|\s*ZY01_P2P:\s*(\d+)\(avg=(\d+)\))?"
    r"(?:\s*\|\s*AHT20:\s*([-\d.]+)C\s*/\s*([-\d.]+)%RH)?"
    r"(?:.*?JS01\(0x[0-9A-Fa-f]+\):\s*(ONLINE|OFFLINE)(?:\s*xyz=\(([-\d.]+),([-\d.]+),([-\d.]+)\)\s*vib=([-\d.]+)g)?)?"
)
RE_MAIN = re.compile(
    r"\[(IDLE|STUDYING|AWAY_TIMER|OCCUPY_ALERT|FAULT_DEGRADED)\]\s*dist=([-\d.]+)cm\s*\|\s*vib=([-\d.]+)g"
    r"(?:\s*\|\s*xyz=\(([-\d.]+),([-\d.]+),([-\d.]+)\))?"
    r"\s*\|\s*light=(\d+)"
    r"(?:\s*\|\s*noise=(\d+))?"
    r"(?:\s*\|\s*temp=([-\d.]+)C\s*\|\s*hum=([-\d.]+)%)?"
    r"\s*\|\s*mode=(DEMO|REAL)"
    r"(?:\s*\|\s*remain=(\d+)s)?"
)


RE_US_NODE = re.compile(
    r"US:\s*([-\d.]+)\s*cm(?:\((\d+)us\))?"
)
RE_ZB_BRIDGE = re.compile(
    r"zb=(\d+)\((US:.*)\)(?:\s|$)"
)
RE_FAULTS = re.compile(r"faults=([A-Z0-9_,]+)")
RE_NSTAT = re.compile(r"nstat=(\d+)-(\d+)/(\d+)")


def detect_esp32_port(fallback: str = "COM9") -> str:
    """优先自动识别 ESP32-S3 原生 USB Serial/JTAG (303A:1001) 或常见串口芯片。"""
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if p.vid == 0x303A:
            return p.device
    for p in ports:
        desc = (p.description or "").upper()
        if any(k in desc for k in ("CP210", "CH340", "CH343", "USB SERIAL", "UART")):
            return p.device
    return fallback


def detect_zigbee_port(exclude_port: str = "") -> str:
    """优先自动识别 ZigBee CC2530 底板常用的 Prolific PL2303 串口（排除 ESP32 串口）。"""
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if p.device == exclude_port:
            continue
        desc = (p.description or "").upper()
        if p.vid == 0x067B or "PROLIFIC" in desc or "PL2303" in desc:
            return p.device
    return ""


class SerialHub:
    def __init__(self, port_name: str, baudrate: int = 115200):
        self.port_name = port_name
        self.baudrate = baudrate
        self.ser = None
        self.lock = threading.Lock()
        self.clients = []
        self.latest_state = {
            "connected": False,
            "port": port_name,
            "baudrate": baudrate,
            "fsm_state": "MONITOR",
            "mode": "DEMO",
            "dist_cm": -1.0,
            "dist_us": 0,
            "us_source": "ESP32",
            "us_connected": False,
            "us_port": "",
            "light_raw": 3500,
            "noise_p2p": 0,
            "noise_avg": 0,
            "temp_c": None,
            "hum_pct": None,
            "js_online": False,
            "ax": 0.0,
            "ay": 0.0,
            "az": -1.0,
            "vib_g": 0.0,
            "warn_light": False,
            "warn_posture": False,
            "remain_s": None,
            "faults": [],
            "last_line": "",
            "ts": time.time(),
        }
        self._last_zb_cnt = -1
        self._last_zb_change_ts = 0.0
        self._stop = False
        self._thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop = True
        with self.lock:
            if self.ser and self.ser.is_open:
                self.ser.close()

    def add_client(self) -> queue.Queue:
        q = queue.Queue(maxsize=50)
        with self.lock:
            self.clients.append(q)
        return q

    def remove_client(self, q: queue.Queue):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)

    def broadcast(self, event_type: str, payload: dict):
        msg = f"event: {event_type}\ndata: {json.dumps(payload, ensure_ascii=False)}\n\n"
        with self.lock:
            dead = []
            for q in self.clients:
                try:
                    q.put_nowait(msg)
                except queue.Full:
                    dead.append(q)
            for q in dead:
                self.clients.remove(q)

    def send_command(self, cmd: str) -> bool:
        with self.lock:
            if not (self.ser and self.ser.is_open):
                return False
            self.ser.write((cmd.strip() + "\n").encode("utf-8"))
            self.ser.flush()
        self.broadcast("log", {"line": f">>> [CMD] {cmd.strip()}", "ts": time.time()})
        return True

    def switch_port(self, new_port: str):
        with self.lock:
            self.port_name = new_port
            if self.ser and self.ser.is_open:
                self.ser.close()
                self.ser = None
            self.latest_state["port"] = new_port
            self.latest_state["connected"] = False
        self.broadcast("state", self.latest_state)

    def _parse_line(self, line: str):
        self.latest_state["last_line"] = line
        self.latest_state["ts"] = time.time()

        m = RE_RAW.search(line)
        if m:
            if not self.latest_state.get("us_connected"):
                self.latest_state["dist_cm"] = float(m.group(1))
                self.latest_state["dist_us"] = int(m.group(2))
                self.latest_state["us_source"] = "ESP32"
            self.latest_state["light_raw"] = int(m.group(3))
            if m.group(4) is not None:
                self.latest_state["noise_p2p"] = int(m.group(4))
                self.latest_state["noise_avg"] = int(m.group(5))
            if m.group(6) is not None:
                self.latest_state["temp_c"] = float(m.group(6))
                self.latest_state["hum_pct"] = float(m.group(7))
            if m.group(8) is not None:
                self.latest_state["js_online"] = (m.group(8) == "ONLINE")
                if m.group(9) is not None:
                    self.latest_state["ax"] = float(m.group(9))
                    self.latest_state["ay"] = float(m.group(10))
                    self.latest_state["az"] = float(m.group(11))
                    self.latest_state["vib_g"] = float(m.group(12))
            self.broadcast("state", self.latest_state)
            return

        m2 = RE_MAIN.search(line)
        if m2:
            self.latest_state["fsm_state"] = m2.group(1)
            if not self.latest_state.get("us_connected"):
                self.latest_state["dist_cm"] = float(m2.group(2))
                self.latest_state["us_source"] = "ESP32"
            self.latest_state["vib_g"] = float(m2.group(3))
            if m2.group(4) is not None:
                self.latest_state["ax"] = float(m2.group(4))
                self.latest_state["ay"] = float(m2.group(5))
                self.latest_state["az"] = float(m2.group(6))
                self.latest_state["js_online"] = (m2.group(1) != "FAULT_DEGRADED")
            self.latest_state["light_raw"] = int(m2.group(7))
            if m2.group(8) is not None:
                self.latest_state["noise_p2p"] = int(m2.group(8))
            if m2.group(9) is not None:
                tv = float(m2.group(9))
                hv = float(m2.group(10))
                self.latest_state["temp_c"] = tv if tv > -100.0 else None
                self.latest_state["hum_pct"] = hv if hv >= 0.0 else None
            self.latest_state["mode"] = m2.group(11)
            self.latest_state["remain_s"] = int(m2.group(12)) if m2.group(12) is not None else None
            self.latest_state["warn_light"] = bool(re.search(r"\bWARN_LIGHT\b", line))
            self.latest_state["warn_posture"] = bool(re.search(r"\bWARN_POSTURE\b", line))
            mns = RE_NSTAT.search(line)
            if mns:
                self.latest_state["noise_avg"] = int(mns.group(3))
            mf = RE_FAULTS.search(line)
            if mf:
                fstr = mf.group(1)
                self.latest_state["faults"] = [] if fstr == "NONE" else [x for x in fstr.split(",") if x]
            else:
                self.latest_state["faults"] = []
            mzb = RE_ZB_BRIDGE.search(line)
            if mzb:
                zb_cnt = int(mzb.group(1))
                zb_msg = mzb.group(2)
                now_ts = time.time()
                if zb_cnt != self._last_zb_cnt:
                    self._last_zb_cnt = zb_cnt
                    self._last_zb_change_ts = now_ts
                is_live = (zb_cnt > 0) and ((now_ts - self._last_zb_change_ts) <= 3.5)
                self.latest_state["us_connected"] = is_live
                self.latest_state["us_port"] = "GPIO18" if is_live else ""
                self.latest_state["us_source"] = "ZigBee(GPIO18)" if is_live else "ZigBee(离线)"
                if is_live:
                    mu = RE_US_NODE.search(zb_msg)
                    if mu:
                        self.latest_state["dist_cm"] = float(mu.group(1))
                        if mu.group(2) is not None:
                            self.latest_state["dist_us"] = int(mu.group(2))
            self.broadcast("state", self.latest_state)
            return

        if "[MODE]" in line:
            if "DEMO" in line:
                self.latest_state["mode"] = "DEMO"
            elif "REAL" in line:
                self.latest_state["mode"] = "REAL"
            self.broadcast("state", self.latest_state)

    def _loop(self):
        while not self._stop:
            if self.ser is None or not self.ser.is_open:
                try:
                    s = serial.Serial()
                    s.port = self.port_name
                    s.baudrate = self.baudrate
                    s.timeout = 0.25
                    s.open()
                    # 在打开后拉高 DTR 唤醒 ESP32-S3 原生 USB CDC 输出
                    s.rts = False
                    s.dtr = False
                    time.sleep(0.05)
                    s.dtr = True
                    with self.lock:
                        self.ser = s
                        self.latest_state["connected"] = True
                    self.broadcast("state", self.latest_state)
                    self.broadcast("log", {"line": f"[SYS] 已连接串口 {self.port_name} @ {self.baudrate}", "ts": time.time()})
                except Exception:
                    with self.lock:
                        self.latest_state["connected"] = False
                    time.sleep(1.5)
                    continue

            try:
                raw = self.ser.readline()
                if raw:
                    line = raw.decode("utf-8", errors="replace").strip()
                    if line:
                        self._parse_line(line)
                        self.broadcast("log", {"line": line, "ts": time.time()})
            except Exception as exc:
                with self.lock:
                    if self.ser:
                        try:
                            self.ser.close()
                        except Exception:
                            pass
                        self.ser = None
                    self.latest_state["connected"] = False
                self.broadcast("state", self.latest_state)
                self.broadcast("log", {"line": f"[SYS] 串口断开 ({exc})，1.5s 后重连...", "ts": time.time()})
                time.sleep(1.5)


class UltrasonicNodeHub:
    """独立 ZigBee CC2530 超声波节点串口桥接：解析 US:xx.xcm(yyyyus) 并实时融合进主状态。"""

    def __init__(self, main_hub: SerialHub, port_name: str = "auto", baudrate: int = 115200):
        self.main_hub = main_hub
        self.port_arg = port_name
        self.baudrate = baudrate
        self.ser = None
        self._stop = False
        self._thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop = True
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass

    def _loop(self):
        while not self._stop:
            target = detect_zigbee_port(self.main_hub.port_name) if self.port_arg.lower() == "auto" else self.port_arg
            if not target:
                if self.main_hub.latest_state["us_connected"]:
                    self.main_hub.latest_state["us_connected"] = False
                    self.main_hub.latest_state["us_source"] = "ESP32"
                    self.main_hub.broadcast("state", self.main_hub.latest_state)
                time.sleep(2.0)
                continue

            if self.ser is None or not self.ser.is_open:
                try:
                    self.ser = serial.Serial(target, self.baudrate, timeout=0.35)
                    self.main_hub.latest_state["us_connected"] = True
                    self.main_hub.latest_state["us_port"] = target
                    self.main_hub.latest_state["us_source"] = f"ZigBee({target})"
                    self.main_hub.broadcast("state", self.main_hub.latest_state)
                    self.main_hub.broadcast("log", {"line": f"[US-NODE] 已连接 ZigBee 超声波节点 {target} @ {self.baudrate}", "ts": time.time()})
                except Exception:
                    self.main_hub.latest_state["us_connected"] = False
                    time.sleep(2.0)
                    continue

            try:
                raw = self.ser.readline()
                if raw:
                    line = raw.decode("utf-8", errors="replace").strip()
                    if line:
                        m = RE_US_NODE.search(line)
                        if m:
                            self.main_hub.latest_state["dist_cm"] = float(m.group(1))
                            self.main_hub.latest_state["dist_us"] = int(m.group(2)) if m.group(2) else 0
                            self.main_hub.latest_state["us_source"] = f"ZigBee({target})"
                            self.main_hub.latest_state["us_connected"] = True
                            self.main_hub.latest_state["ts"] = time.time()
                            self.main_hub.broadcast("state", self.main_hub.latest_state)
                        self.main_hub.broadcast("log", {"line": f"[ZB] {line}", "ts": time.time()})
            except Exception as exc:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
                self.main_hub.latest_state["us_connected"] = False
                self.main_hub.latest_state["us_source"] = "ESP32"
                self.main_hub.broadcast("state", self.main_hub.latest_state)
                self.main_hub.broadcast("log", {"line": f"[US-NODE] 断开 ({exc})，重试中...", "ts": time.time()})
                time.sleep(2.0)


HUB: SerialHub = None
US_HUB: UltrasonicNodeHub = None


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return  # Keep console clean

    def _send_json(self, data: dict, status=HTTPStatus.OK):
        body = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path in ("/", "/index.html"):
            html = (WEB_DIR / "index.html").read_bytes()
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(html)))
            self.end_headers()
            self.wfile.write(html)
            return

        if parsed.path == "/api/state":
            self._send_json(HUB.latest_state)
            return

        if parsed.path == "/api/ports":
            ports = [{"device": p.device, "desc": p.description} for p in serial.tools.list_ports.comports()]
            self._send_json({"ports": ports, "current": HUB.port_name})
            return

        if parsed.path == "/api/stream":
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()

            q = HUB.add_client()
            try:
                init_msg = f"event: state\ndata: {json.dumps(HUB.latest_state, ensure_ascii=False)}\n\n"
                self.wfile.write(init_msg.encode("utf-8"))
                self.wfile.flush()
                while True:
                    try:
                        msg = q.get(timeout=10.0)
                        self.wfile.write(msg.encode("utf-8"))
                        self.wfile.flush()
                    except queue.Empty:
                        self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
            except Exception:
                pass
            finally:
                HUB.remove_client(q)
            return

        self.send_error(HTTPStatus.NOT_FOUND)

    def do_POST(self):
        parsed = urlparse(self.path)
        length = int(self.headers.get("Content-Length", "0"))
        raw = self.rfile.read(length) if length > 0 else b"{}"
        try:
            payload = json.loads(raw.decode("utf-8"))
        except Exception:
            payload = {}

        if parsed.path == "/api/cmd":
            cmd = str(payload.get("cmd", "")).strip()
            if not cmd:
                self._send_json({"ok": False, "error": "empty cmd"}, HTTPStatus.BAD_REQUEST)
                return
            ok = HUB.send_command(cmd)
            self._send_json({"ok": ok})
            return

        if parsed.path == "/api/port":
            port = str(payload.get("port", "")).strip()
            if port:
                HUB.switch_port(port)
                self._send_json({"ok": True, "port": port})
                return
            self._send_json({"ok": False, "error": "empty port"}, HTTPStatus.BAD_REQUEST)
            return

        self.send_error(HTTPStatus.NOT_FOUND)


def main():
    global HUB, US_HUB
    parser = argparse.ArgumentParser(description="DeskGuard Local Dual-Serial-to-Web Bridge")
    parser.add_argument("--port", default="auto", help="ESP32-S3 COM port (default: auto detect)")
    parser.add_argument("--us-port", default="auto", help="ZigBee CC2530 ultrasonic COM port (default: auto detect PL2303)")
    parser.add_argument("--baud", type=int, default=115200, help="Baudrate (default: 115200)")
    parser.add_argument("--http-port", type=int, default=8765, help="Web UI port (default: 8765)")
    args = parser.parse_args()

    target_port = detect_esp32_port("COM9") if args.port.lower() == "auto" else args.port
    HUB = SerialHub(target_port, args.baud)
    HUB.start()
    US_HUB = UltrasonicNodeHub(HUB, args.us_port, args.baud)
    US_HUB.start()

    server = ThreadingHTTPServer(("127.0.0.1", args.http_port), Handler)
    print(f"[DeskGuard Web] 监控界面已启动: http://127.0.0.1:{args.http_port}")
    print(f"[DeskGuard Web] 主控 ESP32-S3: {target_port} @ {args.baud} | 副控 ZigBee CS01: {args.us_port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        US_HUB.stop()
        HUB.stop()
        server.server_close()


if __name__ == "__main__":
    main()
