"""CAN (ESP32-WROOM) + IMU (ESP32-S3 赤い IMU 基板 / XIAO 簡易版互換) + Bluetooth DS4 2D 操縦者視点ビジュアライザ

Windows 側 Python で実行する軽量ツール（追加依存は pyserial のみ）。
- ESP32-WROOM (--can-port) から CAN 受信値 (FL/FR/RL/RR) を読み、順運動学で機体速度を計算。
- ESP32-S3 赤い IMU 基板 (--imu-port) から CSV (timestamp_ms,yaw_deg,...) を読み、
  UDP (5006) で WSL2 の udp_imu_node (/imu/yaw) へ転送（黒い XIAO 簡易版も同じ CSV 形式で互換）。
- ブラウザの Bluetooth DS4 入力を UDP (5005) で WSL2 の udp_joy_node (/joy) へ転送。
- 実 IMU が無いときも「仮想 IMU（旋回積分 / 手動スライダー）」で操縦者視点を検証可能。
"""

from __future__ import annotations

import argparse
import collections
import http.server
import json
import math
import os
import re
import socket
import socketserver
import struct
import subprocess
import sys
import threading
import time
from typing import Optional

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None


SQRT2 = math.sqrt(2.0)

RE_LABELED = re.compile(
    r"FL\s*[:=]\s*([-+]?\d+(?:\.\d+)?).*?"
    r"FR\s*[:=]\s*([-+]?\d+(?:\.\d+)?).*?"
    r"RL\s*[:=]\s*([-+]?\d+(?:\.\d+)?).*?"
    r"RR\s*[:=]\s*([-+]?\d+(?:\.\d+)?)",
    re.IGNORECASE,
)
RE_8_HEX = re.compile(
    r"(?:^|[\s=\[\]:])"
    r"([0-9A-Fa-f]{2})\s+([0-9A-Fa-f]{2})\s+"
    r"([0-9A-Fa-f]{2})\s+([0-9A-Fa-f]{2})\s+"
    r"([0-9A-Fa-f]{2})\s+([0-9A-Fa-f]{2})\s+"
    r"([0-9A-Fa-f]{2})\s+([0-9A-Fa-f]{2})(?:$|[\s\]])"
)
RE_4_NUMS = re.compile(
    r"^\s*([-+]?\d+(?:\.\d+)?)\s*[,\s]\s*"
    r"([-+]?\d+(?:\.\d+)?)\s*[,\s]\s*"
    r"([-+]?\d+(?:\.\d+)?)\s*[,\s]\s*"
    r"([-+]?\d+(?:\.\d+)?)\s*$"
)


def parse_can_line(
    line: str,
    cmd_scale: float = 100.0,
    unit_mode: str = "auto",
) -> Optional[tuple[list[float], list[int], str]]:
    text = line.strip()
    if not text:
        return None

    m = RE_LABELED.search(text)
    if m:
        tokens = list(m.groups())
        has_dot = any("." in t for t in tokens)
        if unit_mode == "rad_s" or (unit_mode == "auto" and has_dot):
            omegas = [float(t) for t in tokens]
            raws = [int(round(w * cmd_scale)) for w in omegas]
            return omegas, raws, "labeled_rad_s"
        raws = [int(round(float(t))) for t in tokens]
        omegas = [r / cmd_scale for r in raws]
        return omegas, raws, "labeled_int16"

    m_hex = RE_8_HEX.search(text)
    if m_hex:
        b = bytes(int(h, 16) for h in m_hex.groups())
        raws = list(struct.unpack("<4h", b))
        omegas = [r / cmd_scale for r in raws]
        return omegas, raws, "hex_8bytes"

    m_csv = RE_4_NUMS.match(text)
    if m_csv:
        tokens = list(m_csv.groups())
        has_dot = any("." in t for t in tokens)
        if unit_mode == "rad_s" or (unit_mode == "auto" and has_dot):
            omegas = [float(t) for t in tokens]
            raws = [int(round(w * cmd_scale)) for w in omegas]
            return omegas, raws, "csv_rad_s"
        raws = [int(round(float(t))) for t in tokens]
        omegas = [r / cmd_scale for r in raws]
        return omegas, raws, "csv_int16"

    return None


def parse_imu_csv_line(line: str) -> Optional[tuple[float, float, int]]:
    """261202_imu_test の CSV 行 (timestamp_ms,yaw_deg,yaw_unwrapped_deg,pitch_deg,roll_deg,status) を読む。

    戻り値: (yaw_deg, yaw_unwrapped_deg, status) または None
    """
    text = line.strip()
    if not text or text.startswith("#") or text.lower().startswith("timestamp"):
        return None
    parts = [p.strip() for p in text.split(",")]
    if len(parts) < 6:
        return None
    try:
        yaw_deg = float(parts[1])
        yaw_unwrapped_deg = float(parts[2])
        status = int(float(parts[5]))
        if math.isnan(yaw_deg) or math.isinf(yaw_deg):
            return None
        return yaw_deg, yaw_unwrapped_deg, status
    except ValueError:
        return None


def wrap_rad(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def forward_kinematics_x_omni(
    omegas: list[float],
    wheel_radius: float,
    wheel_base_l: float,
) -> tuple[float, float, float, float]:
    w_fl, w_fr, w_rl, w_rr = omegas
    k = wheel_radius / (2.0 * SQRT2)
    vx = k * (-w_fl + w_fr - w_rl + w_rr)
    vy = k * (w_fl + w_fr - w_rl - w_rr)
    wz = (wheel_radius / (4.0 * wheel_base_l)) * (w_fl + w_fr + w_rl + w_rr)
    slip = (wheel_radius / 4.0) * (w_fl - w_fr - w_rl + w_rr)
    return vx, vy, wz, slip


def inverse_kinematics_x_omni(
    vx: float,
    vy: float,
    wz: float,
    wheel_radius: float,
    wheel_base_l: float,
) -> list[float]:
    angles = (45.0, -45.0, 135.0, -135.0)
    out = []
    for deg in angles:
        th = math.radians(deg)
        out.append((-math.sin(th) * vx + math.cos(th) * vy + wheel_base_l * wz) / wheel_radius)
    return out


def detect_wsl_ip(distro: str = "Ubuntu-22.04") -> Optional[str]:
    try:
        res = subprocess.run(
            ["wsl", "-d", distro, "hostname", "-I"],
            capture_output=True,
            text=True,
            timeout=2.0,
            check=False,
        )
        if res.returncode == 0:
            parts = res.stdout.strip().split()
            if parts:
                return parts[0]
    except Exception:
        pass
    return None


def detect_ports() -> tuple[Optional[str], Optional[str]]:
    """CH340 (CAN用 ESP32-WROOM) と USB-CDC/JTAG (IMU用 ESP32-S3 / XIAO) を自動判別する。"""
    if serial is None:
        return None, None
    ports = list(serial.tools.list_ports.comports())
    can_port = None
    imu_port = None
    for p in ports:
        desc = f"{p.description} {p.manufacturer or ''}".lower()
        if "bluetooth" in desc:
            continue
        if "ch340" in desc or "cp210" in desc:
            if can_port is None:
                can_port = p.device
        elif "usb シリアル" in desc or "usb serial" in desc or "jtag" in desc or "xiao" in desc or "espressif" in desc:
            if imu_port is None:
                imu_port = p.device
    return can_port, imu_port


class VisualizerState:
    def __init__(
        self,
        wheel_radius: float,
        wheel_base_l: float,
        cmd_scale: float,
        can_source: str,
        imu_source: str,
        use_real_imu: bool,
    ):
        self.lock = threading.Lock()
        self.wheel_radius = wheel_radius
        self.wheel_base_l = wheel_base_l
        self.cmd_scale = cmd_scale
        self.can_source = can_source
        self.imu_source = imu_source
        self.use_real_imu = use_real_imu

        self.field_centric = True
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0  # 2D 描画・座標変換に使う現在の機体 Yaw [rad]
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.slip = 0.0
        self.omegas = [0.0, 0.0, 0.0, 0.0]
        self.raws = [0, 0, 0, 0]

        # CAN 統計
        self.last_can_time: Optional[float] = None
        self.can_timestamps: collections.deque[float] = collections.deque(maxlen=60)
        self.can_dt_ms = 0.0
        self.can_rx_count = 0
        self.can_parse_fail = 0
        self.recent_can_lines: collections.deque[str] = collections.deque(maxlen=2)

        # IMU 状態
        self.imu_yaw_rad = 0.0
        self.imu_status = 0
        self.imu_sign = 1.0
        self.last_imu_time: Optional[float] = None
        self.imu_timestamps: collections.deque[float] = collections.deque(maxlen=60)
        self.imu_rx_count = 0
        self.recent_imu_lines: collections.deque[str] = collections.deque(maxlen=2)
        self.imu_zero_requested = False

        # 仮想 IMU 用
        self.virtual_yaw_manual_rad: Optional[float] = None

        self.trail: collections.deque[list[float]] = collections.deque(maxlen=400)
        self.trail.append([0.0, 0.0])

        self.last_joy = {"axes": [0.0] * 6, "buttons": [0] * 13, "ts": 0.0}

    def reset_pose(self):
        with self.lock:
            self.x = 0.0
            self.y = 0.0
            if not self.use_real_imu:
                self.yaw = 0.0
                self.imu_yaw_rad = 0.0
                self.virtual_yaw_manual_rad = None
            self.trail.clear()
            self.trail.append([0.0, 0.0])

    def request_imu_zero(self):
        with self.lock:
            if self.use_real_imu:
                self.imu_zero_requested = True
            else:
                self.yaw = 0.0
                self.imu_yaw_rad = 0.0
                self.virtual_yaw_manual_rad = 0.0

    def set_field_centric(self, enabled: bool):
        with self.lock:
            self.field_centric = enabled

    def set_imu_sign(self, sign: float):
        with self.lock:
            self.imu_sign = -1.0 if sign < 0 else 1.0

    def set_virtual_yaw_deg(self, deg: Optional[float]):
        with self.lock:
            if deg is None:
                self.virtual_yaw_manual_rad = None
            else:
                rad = wrap_rad(math.radians(deg))
                self.virtual_yaw_manual_rad = rad
                if not self.use_real_imu:
                    self.yaw = rad
                    self.imu_yaw_rad = rad

    def update_params(self, wheel_radius: float, wheel_base_l: float, cmd_scale: float):
        with self.lock:
            if wheel_radius > 0:
                self.wheel_radius = wheel_radius
            if wheel_base_l > 0:
                self.wheel_base_l = wheel_base_l
            if cmd_scale > 0:
                self.cmd_scale = cmd_scale

    def record_can_line(self, line: str):
        with self.lock:
            self.recent_can_lines.append(line.strip())

    def record_imu_line(self, line: str):
        with self.lock:
            self.recent_imu_lines.append(line.strip())

    def apply_imu_sample(self, yaw_deg: float, status: int, now: float):
        with self.lock:
            yaw_rad = wrap_rad(math.radians(yaw_deg) * self.imu_sign)
            self.imu_yaw_rad = yaw_rad
            self.imu_status = status
            self.last_imu_time = now
            self.imu_timestamps.append(now)
            self.imu_rx_count += 1
            if self.use_real_imu:
                self.yaw = yaw_rad

    def apply_can_sample(self, omegas: list[float], raws: list[int], now: float):
        with self.lock:
            dt = 0.0
            if self.last_can_time is not None:
                dt = now - self.last_can_time
                self.can_dt_ms = dt * 1000.0
            self.last_can_time = now
            self.can_timestamps.append(now)
            self.can_rx_count += 1
            self.omegas = omegas
            self.raws = raws

            vx, vy, wz, slip = forward_kinematics_x_omni(omegas, self.wheel_radius, self.wheel_base_l)
            self.vx, self.vy, self.wz, self.slip = vx, vy, wz, slip

            if 0.0 < dt <= 0.1:
                # 実 IMU 接続時は実 IMU の Yaw をそのまま機体姿勢に採用し、
                # 仮想 IMU 時は手動スライダー未固定なら wz を積分する
                if not self.use_real_imu:
                    if self.virtual_yaw_manual_rad is not None and abs(wz) < 0.02:
                        self.yaw = self.virtual_yaw_manual_rad
                    else:
                        self.yaw = wrap_rad(self.yaw + wz * dt)
                        self.virtual_yaw_manual_rad = None
                    self.imu_yaw_rad = self.yaw

                cos_y = math.cos(self.yaw)
                sin_y = math.sin(self.yaw)
                self.x += (vx * cos_y - vy * sin_y) * dt
                self.y += (vx * sin_y + vy * cos_y) * dt

                if not self.trail or math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) > 0.015:
                    self.trail.append([round(self.x, 4), round(self.y, 4)])

    def get_imu_udp_payload(self) -> dict:
        with self.lock:
            return {
                "yaw_rad": self.imu_yaw_rad,
                "field_centric": self.field_centric,
            }

    def snapshot(self) -> dict:
        now = time.monotonic()
        with self.lock:
            can_hz = 0.0
            if len(self.can_timestamps) >= 2:
                span = self.can_timestamps[-1] - self.can_timestamps[0]
                if span > 0:
                    can_hz = (len(self.can_timestamps) - 1) / span
            can_age_ms = (now - self.last_can_time) * 1000.0 if self.last_can_time is not None else -1.0

            imu_hz = 0.0
            if len(self.imu_timestamps) >= 2:
                span = self.imu_timestamps[-1] - self.imu_timestamps[0]
                if span > 0:
                    imu_hz = (len(self.imu_timestamps) - 1) / span
            imu_age_ms = (now - self.last_imu_time) * 1000.0 if self.last_imu_time is not None else -1.0

            rpms = [w * 60.0 / (2.0 * math.pi) for w in self.omegas]
            return {
                "can_source": self.can_source,
                "imu_source": self.imu_source,
                "use_real_imu": self.use_real_imu,
                "field_centric": self.field_centric,
                "imu_sign": self.imu_sign,
                "pose": {
                    "x": round(self.x, 4),
                    "y": round(self.y, 4),
                    "yaw_rad": round(self.yaw, 4),
                    "yaw_deg": round(math.degrees(self.yaw), 1),
                },
                "vel": {
                    "vx": round(self.vx, 4),
                    "vy": round(self.vy, 4),
                    "wz": round(self.wz, 4),
                    "slip": round(self.slip, 4),
                },
                "wheels": {
                    "raw": self.raws,
                    "rad_s": [round(w, 3) for w in self.omegas],
                    "rpm": [round(r, 1) for r in rpms],
                },
                "can_health": {
                    "hz": round(can_hz, 1),
                    "dt_ms": round(self.can_dt_ms, 1),
                    "age_ms": round(can_age_ms, 0),
                    "rx_count": self.can_rx_count,
                    "parse_fail": self.can_parse_fail,
                },
                "imu_health": {
                    "hz": round(imu_hz, 1),
                    "age_ms": round(imu_age_ms, 0),
                    "status": self.imu_status,
                    "yaw_deg": round(math.degrees(self.imu_yaw_rad), 1),
                    "rx_count": self.imu_rx_count,
                },
                "params": {
                    "wheel_radius": self.wheel_radius,
                    "wheel_base_l": self.wheel_base_l,
                    "cmd_scale": self.cmd_scale,
                },
                "recent_can_lines": list(self.recent_can_lines),
                "recent_imu_lines": list(self.recent_imu_lines),
                "trail": list(self.trail),
            }


def open_serial_no_reset(port: str, baud: int):
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = 0.2
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def can_serial_loop(
    state: VisualizerState,
    port: str,
    baud: int,
    unit_mode: str,
    stop_event: threading.Event,
):
    if serial is None:
        state.record_can_line("[ERROR] pyserial が未インストールです")
        return
    while not stop_event.is_set():
        try:
            ser = open_serial_no_reset(port, baud)
            with ser:
                state.record_can_line(f"[INFO] CAN {port} ({baud} baud) 接続完了")
                while not stop_event.is_set():
                    raw_bytes = ser.readline()
                    if not raw_bytes:
                        continue
                    line = raw_bytes.decode("utf-8", errors="replace").strip()
                    if not line:
                        continue
                    state.record_can_line(line)
                    parsed = parse_can_line(line, state.cmd_scale, unit_mode)
                    if parsed is not None:
                        omegas, raws, _ = parsed
                        state.apply_can_sample(omegas, raws, time.monotonic())
                    else:
                        with state.lock:
                            state.can_parse_fail += 1
        except Exception as exc:
            state.record_can_line(f"[WAIT] CAN {port} 待機中: {exc}")
            time.sleep(1.5)


def imu_serial_loop(
    state: VisualizerState,
    port: str,
    baud: int,
    stop_event: threading.Event,
):
    if serial is None:
        state.record_imu_line("[ERROR] pyserial が未インストールです")
        return
    while not stop_event.is_set():
        try:
            # XIAO ESP32C3 の USB-CDC は DTR=True のほうが安定する場合があるが、
            # まずは通常オープンで読みつつ、zero リクエスト時に 'z\n' を送る
            with serial.Serial(port, baud, timeout=0.2) as ser:
                state.record_imu_line(f"[INFO] IMU {port} ({baud} baud) 接続完了")
                while not stop_event.is_set():
                    with state.lock:
                        need_zero = state.imu_zero_requested
                        state.imu_zero_requested = False
                    if need_zero:
                        ser.write(b"z\n")
                        ser.flush()

                    raw_bytes = ser.readline()
                    if not raw_bytes:
                        continue
                    line = raw_bytes.decode("utf-8", errors="replace").strip()
                    if not line:
                        continue
                    state.record_imu_line(line)
                    parsed = parse_imu_csv_line(line)
                    if parsed is not None:
                        yaw_deg, _, status = parsed
                        state.apply_imu_sample(yaw_deg, status, time.monotonic())
        except Exception as exc:
            state.record_imu_line(f"[WAIT] IMU {port} 待機中: {exc}")
            time.sleep(1.5)


def imu_udp_sender_loop(
    state: VisualizerState,
    udp_sock: socket.socket,
    udp_targets: list[tuple[str, int]],
    stop_event: threading.Event,
):
    """50Hz で現在の IMU Yaw と操縦モードを WSL2 の udp_imu_node へ送信する。"""
    while not stop_event.is_set():
        payload = json.dumps(state.get_imu_udp_payload()).encode("utf-8")
        for target in udp_targets:
            try:
                udp_sock.sendto(payload, target)
            except OSError:
                pass
        time.sleep(0.02)


def demo_can_loop(state: VisualizerState, stop_event: threading.Event):
    """ESP32 なしで 2D 操縦者視点を試すローカルデモ（50Hz）。"""
    while not stop_event.is_set():
        now = time.monotonic()
        with state.lock:
            joy_age = now - state.last_joy["ts"]
            axes = list(state.last_joy["axes"])
            buttons = list(state.last_joy["buttons"])
            r = state.wheel_radius
            l_val = state.wheel_base_l
            scale = state.cmd_scale
            yaw = state.imu_yaw_rad
            fc = state.field_centric

        vx_in = vy_in = wz_in = 0.0
        if joy_age < 0.5 and len(axes) >= 4:
            slow = 0.3 if (len(buttons) > 5 and buttons[5]) else 1.0
            vx_in = axes[1] * 0.5 * slow
            vy_in = axes[0] * 0.5 * slow
            wz_in = axes[3] * 1.5 * slow

        if fc:
            c, s = math.cos(yaw), math.sin(yaw)
            vx_b = vx_in * c + vy_in * s
            vy_b = -vx_in * s + vy_in * c
        else:
            vx_b, vy_b = vx_in, vy_in

        omegas = inverse_kinematics_x_omni(vx_b, vy_b, wz_in, r, l_val)
        raws = [int(round(w * scale)) for w in omegas]
        state.record_can_line(f"ID=0x100 DLC=8 FL={raws[0]} FR={raws[1]} RL={raws[2]} RR={raws[3]} (DEMO)")
        state.apply_can_sample([x / scale for x in raws], raws, now)
        time.sleep(0.02)


class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def make_handler(
    state: VisualizerState,
    web_dir: str,
    udp_sock: socket.socket,
    joy_targets: list[tuple[str, int]],
):
    class Handler(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=web_dir, **kwargs)

        def log_message(self, format, *args):
            pass

        def do_GET(self):
            if self.path == "/api/state":
                body = json.dumps(state.snapshot(), ensure_ascii=False).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
                return
            if self.path == "/":
                self.path = "/index.html"
            return super().do_GET()

        def do_POST(self):
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(raw.decode("utf-8"))
            except json.JSONDecodeError:
                self.send_response(400)
                self.end_headers()
                return

            if self.path == "/api/reset":
                state.reset_pose()
            elif self.path == "/api/imu_zero":
                state.request_imu_zero()
            elif self.path == "/api/mode":
                if "field_centric" in data:
                    state.set_field_centric(bool(data["field_centric"]))
                if "imu_sign" in data:
                    state.set_imu_sign(float(data["imu_sign"]))
            elif self.path == "/api/virtual_yaw":
                val = data.get("yaw_deg", None)
                state.set_virtual_yaw_deg(None if val is None else float(val))
            elif self.path == "/api/params":
                state.update_params(
                    float(data.get("wheel_radius", state.wheel_radius)),
                    float(data.get("wheel_base_l", state.wheel_base_l)),
                    float(data.get("cmd_scale", state.cmd_scale)),
                )
            elif self.path == "/api/joy":
                axes = data.get("axes", [])
                buttons = data.get("buttons", [])
                with state.lock:
                    state.last_joy = {"axes": axes, "buttons": buttons, "ts": time.monotonic()}
                payload = json.dumps({"axes": axes, "buttons": buttons}).encode("utf-8")
                for target in joy_targets:
                    try:
                        udp_sock.sendto(payload, target)
                    except OSError:
                        pass
            else:
                self.send_response(404)
                self.end_headers()
                return

            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(b'{"ok":true}')

    return Handler


def main():
    parser = argparse.ArgumentParser(description="CAN + IMU 操縦者視点 2D ビジュアライザ")
    parser.add_argument("--can-port", default="auto", help="CAN 受信 ESP32-WROOM の COM ポート (例: COM5 / auto / demo)")
    parser.add_argument("--imu-port", default="auto", help="IMU 用 ESP32-S3 (赤い基板) の COM ポート (例: COM7 / auto / virtual)")
    parser.add_argument("--baud", type=int, default=115200, help="シリアルボーレート (既定: 115200)")
    parser.add_argument("--unit", choices=["auto", "raw100", "rad_s"], default="auto", help="CAN 出力の単位解釈")
    parser.add_argument("--list-ports", action="store_true", help="利用可能な COM ポート一覧を表示して終了")
    parser.add_argument("--http-port", type=int, default=8765, help="ブラウザ表示用 HTTP ポート (既定: 8765)")
    parser.add_argument("--udp-host", default="auto", help="WSL2 送信先 IP (既定: auto)")
    parser.add_argument("--joy-port", type=int, default=5005, help="WSL2 udp_joy_node ポート (既定: 5005)")
    parser.add_argument("--imu-udp-port", type=int, default=5006, help="WSL2 udp_imu_node ポート (既定: 5006)")
    parser.add_argument("--wheel-radius", type=float, default=0.0625, help="車輪半径 r [m] (既定: 0.0625)")
    parser.add_argument("--wheel-base-l", type=float, default=0.258, help="中心〜車輪距離 L [m] (既定: 0.258)")
    parser.add_argument("--cmd-scale", type=float, default=100.0, help="CAN スケール (既定: 100)")
    args = parser.parse_args()

    if args.list_ports:
        if serial is None:
            print("pyserial が入っていません。")
            sys.exit(1)
        for p in serial.tools.list_ports.comports():
            print(f"{p.device}\t{p.description}")
        return

    auto_can, auto_imu = detect_ports()

    can_port = auto_can if args.can_port == "auto" else args.can_port
    if can_port is None:
        can_port = "demo"

    imu_port = auto_imu if args.imu_port == "auto" else args.imu_port
    if imu_port is None or imu_port == "virtual":
        use_real_imu = False
        imu_source = "VIRTUAL IMU (旋回積分/スライダー)"
    else:
        use_real_imu = True
        imu_source = f"{imu_port} @ {args.baud}"

    can_source = "DEMO (50Hz)" if can_port == "demo" else f"{can_port} @ {args.baud}"

    hosts = []
    if args.udp_host == "auto":
        hosts.append("127.0.0.1")
        wsl_ip = detect_wsl_ip()
        if wsl_ip and wsl_ip != "127.0.0.1":
            hosts.append(wsl_ip)
    else:
        hosts.append(args.udp_host)

    joy_targets = [(h, args.joy_port) for h in hosts]
    imu_targets = [(h, args.imu_udp_port) for h in hosts]

    state = VisualizerState(
        args.wheel_radius, args.wheel_base_l, args.cmd_scale,
        can_source, imu_source, use_real_imu,
    )
    stop_event = threading.Event()
    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    if can_port == "demo":
        threading.Thread(target=demo_can_loop, args=(state, stop_event), daemon=True).start()
    else:
        threading.Thread(
            target=can_serial_loop,
            args=(state, can_port, args.baud, args.unit, stop_event),
            daemon=True,
        ).start()

    if use_real_imu:
        threading.Thread(
            target=imu_serial_loop,
            args=(state, imu_port, args.baud, stop_event),
            daemon=True,
        ).start()

    threading.Thread(
        target=imu_udp_sender_loop,
        args=(state, udp_sock, imu_targets, stop_event),
        daemon=True,
    ).start()

    web_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")
    handler_cls = make_handler(state, web_dir, udp_sock, joy_targets)
    server = ThreadedHTTPServer(("127.0.0.1", args.http_port), handler_cls)

    print("=" * 64)
    print(f"CAN + IMU 2D ビジュアライザ起動中: http://localhost:{args.http_port}")
    print(f"CAN 入力 : {can_source}")
    print(f"IMU 入力 : {imu_source}")
    print(f"WSL UDP  : Joy={joy_targets}, IMU={imu_targets}")
    print("終了するには Ctrl+C を押してください。")
    print("=" * 64)

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n停止しています...")
    finally:
        stop_event.set()
        server.shutdown()
        udp_sock.close()


if __name__ == "__main__":
    main()
