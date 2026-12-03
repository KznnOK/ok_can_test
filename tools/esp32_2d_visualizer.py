"""ESP32 シリアル受信値 → 2D 姿勢・移動ビジュアライザ ＆ Bluetooth DS4 UDP ブリッジ

Windows 側 Python で実行する軽量ツール（追加依存は pyserial のみ）。
- ESP32 が CAN 受信してシリアル出力した 4 輪指令値を読み取り、順運動学で
  機体速度 (vx, vy, wz) と 2D 位置・姿勢をリアルタイム計算してブラウザに配信する。
- ブラウザの Web Gamepad API で読み取った Bluetooth PS4 (DualShock 4) 入力を
  WSL2 の ROS 2 (udp_joy_node) へ UDP 転送する。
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

# パース用正規表現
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


def parse_esp32_line(
    line: str,
    cmd_scale: float = 100.0,
    unit_mode: str = "auto",
) -> Optional[tuple[list[float], list[int], str]]:
    """ESP32 のシリアル出力 1 行から 4 輪角速度 [FL, FR, RL, RR] (rad/s) を抽出する。

    戻り値: (omega_rad_s[4], raw_int16[4], matched_format) または None
    """
    text = line.strip()
    if not text:
        return None

    # 1) FL=... FR=... RL=... RR=... 形式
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

    # 2) 生の 8 バイト HEX（リトルエンディアン int16 x 4）
    m_hex = RE_8_HEX.search(text)
    if m_hex:
        b = bytes(int(h, 16) for h in m_hex.groups())
        raws = list(struct.unpack("<4h", b))
        omegas = [r / cmd_scale for r in raws]
        return omegas, raws, "hex_8bytes"

    # 3) カンマ/空白区切りの 4 数値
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


def forward_kinematics_x_omni(
    omegas: list[float],
    wheel_radius: float,
    wheel_base_l: float,
) -> tuple[float, float, float, float]:
    """4 輪オムニ（×配置: 45, -45, 135, -135 deg）の順運動学。

    戻り値: (vx [m/s], vy [m/s], wz [rad/s], slip_residual [m/s])
    """
    w_fl, w_fr, w_rl, w_rr = omegas
    k = wheel_radius / (2.0 * SQRT2)
    vx = k * (-w_fl + w_fr - w_rl + w_rr)
    vy = k * (w_fl + w_fr - w_rl - w_rr)
    wz = (wheel_radius / (4.0 * wheel_base_l)) * (w_fl + w_fr + w_rl + w_rr)
    # 幾何学的拘束の残差（正常なら 0 に近い）
    slip = (wheel_radius / 4.0) * (w_fl - w_fr - w_rl + w_rr)
    return vx, vy, wz, slip


def inverse_kinematics_x_omni(
    vx: float,
    vy: float,
    wz: float,
    wheel_radius: float,
    wheel_base_l: float,
) -> list[float]:
    """デモモード用の逆運動学（[FL, FR, RL, RR] rad/s）。"""
    angles = (45.0, -45.0, 135.0, -135.0)
    out = []
    for deg in angles:
        th = math.radians(deg)
        out.append((-math.sin(th) * vx + math.cos(th) * vy + wheel_base_l * wz) / wheel_radius)
    return out


def detect_wsl_ip(distro: str = "Ubuntu-22.04") -> Optional[str]:
    """WSL2 の IP アドレスを自動取得する（NAT モード対策）。"""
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


def auto_detect_serial_port() -> Optional[str]:
    """CH340 / CP210x / ESP32 らしき COM ポートを自動検出する。"""
    if serial is None:
        return None
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        return None
    keywords = ("CH340", "CP210", "USB-SERIAL", "Silicon Labs", "Espressif", "UART")
    for p in ports:
        desc = f"{p.description} {p.manufacturer or ''}"
        if any(k.lower() in desc.lower() for k in keywords):
            return p.device
    return ports[0].device


class VisualizerState:
    """シリアル受信データと 2D 姿勢・統計をスレッドセーフに保持する。"""

    def __init__(self, wheel_radius: float, wheel_base_l: float, cmd_scale: float, mode: str, source_label: str):
        self.lock = threading.Lock()
        self.wheel_radius = wheel_radius
        self.wheel_base_l = wheel_base_l
        self.cmd_scale = cmd_scale
        self.mode = mode
        self.source_label = source_label

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.slip = 0.0
        self.omegas = [0.0, 0.0, 0.0, 0.0]
        self.raws = [0, 0, 0, 0]
        self.matched_format = "-"

        self.last_rx_time: Optional[float] = None
        self.rx_timestamps: collections.deque[float] = collections.deque(maxlen=60)
        self.last_dt_ms = 0.0
        self.rx_count = 0
        self.parse_fail_count = 0
        self.recent_lines: collections.deque[str] = collections.deque(maxlen=2)
        self.trail: collections.deque[list[float]] = collections.deque(maxlen=400)
        self.trail.append([0.0, 0.0])

        # ブラウザからの直近 Joy 状態（デモモード兼用）
        self.last_joy = {"axes": [0.0] * 6, "buttons": [0] * 13, "ts": 0.0}
        self.joy_udp_sent = 0

    def reset_pose(self):
        with self.lock:
            self.x = 0.0
            self.y = 0.0
            self.yaw = 0.0
            self.trail.clear()
            self.trail.append([0.0, 0.0])

    def update_params(self, wheel_radius: float, wheel_base_l: float, cmd_scale: float):
        with self.lock:
            if wheel_radius > 0:
                self.wheel_radius = wheel_radius
            if wheel_base_l > 0:
                self.wheel_base_l = wheel_base_l
            if cmd_scale > 0:
                self.cmd_scale = cmd_scale

    def record_raw_line(self, line: str):
        with self.lock:
            self.recent_lines.append(line.strip())

    def apply_wheel_sample(self, omegas: list[float], raws: list[int], fmt: str, now: float):
        with self.lock:
            dt = 0.0
            if self.last_rx_time is not None:
                dt = now - self.last_rx_time
                self.last_dt_ms = dt * 1000.0
            self.last_rx_time = now
            self.rx_timestamps.append(now)
            self.rx_count += 1
            self.omegas = omegas
            self.raws = raws
            self.matched_format = fmt

            vx, vy, wz, slip = forward_kinematics_x_omni(omegas, self.wheel_radius, self.wheel_base_l)
            self.vx, self.vy, self.wz, self.slip = vx, vy, wz, slip

            # 時間積分（飛びすぎ防止で dt 上限 0.1s）
            if 0.0 < dt <= 0.1:
                cos_y = math.cos(self.yaw)
                sin_y = math.sin(self.yaw)
                self.x += (vx * cos_y - vy * sin_y) * dt
                self.y += (vx * sin_y + vy * cos_y) * dt
                self.yaw += wz * dt
                # -pi .. pi に正規化
                self.yaw = (self.yaw + math.pi) % (2.0 * math.pi) - math.pi

                if not self.trail or math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) > 0.015:
                    self.trail.append([round(self.x, 4), round(self.y, 4)])

    def snapshot(self) -> dict:
        now = time.monotonic()
        with self.lock:
            hz = 0.0
            if len(self.rx_timestamps) >= 2:
                span = self.rx_timestamps[-1] - self.rx_timestamps[0]
                if span > 0:
                    hz = (len(self.rx_timestamps) - 1) / span
            age_ms = (now - self.last_rx_time) * 1000.0 if self.last_rx_time is not None else -1.0
            rpms = [w * 60.0 / (2.0 * math.pi) for w in self.omegas]
            return {
                "mode": self.mode,
                "source": self.source_label,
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
                "health": {
                    "hz": round(hz, 1),
                    "dt_ms": round(self.last_dt_ms, 1),
                    "age_ms": round(age_ms, 0),
                    "rx_count": self.rx_count,
                    "parse_fail": self.parse_fail_count,
                    "format": self.matched_format,
                    "joy_udp_sent": self.joy_udp_sent,
                },
                "params": {
                    "wheel_radius": self.wheel_radius,
                    "wheel_base_l": self.wheel_base_l,
                    "cmd_scale": self.cmd_scale,
                },
                "recent_lines": list(self.recent_lines),
                "trail": list(self.trail),
            }


def serial_reader_loop(
    state: VisualizerState,
    port: str,
    baud: int,
    unit_mode: str,
    stop_event: threading.Event,
):
    """ESP32 シリアルポートを読み続けるバックグラウンドスレッド。"""
    if serial is None:
        state.record_raw_line("[ERROR] pyserial が未インストールです (pip install pyserial)")
        return

    while not stop_event.is_set():
        try:
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = baud
            ser.timeout = 0.2
            ser.dtr = False
            ser.rts = False
            ser.open()
            with ser:
                state.record_raw_line(f"[INFO] {port} ({baud} baud) に接続しました")
                while not stop_event.is_set():
                    raw_bytes = ser.readline()
                    if not raw_bytes:
                        continue
                    line = raw_bytes.decode("utf-8", errors="replace").strip()
                    if not line:
                        continue
                    state.record_raw_line(line)
                    parsed = parse_esp32_line(line, state.cmd_scale, unit_mode)
                    if parsed is not None:
                        omegas, raws, fmt = parsed
                        state.apply_wheel_sample(omegas, raws, fmt, time.monotonic())
                    else:
                        with state.lock:
                            state.parse_fail_count += 1
        except Exception as exc:
            state.record_raw_line(f"[WAIT] {port} 接続待機中: {exc}")
            time.sleep(1.5)


def demo_loop(state: VisualizerState, stop_event: threading.Event):
    """ESP32 なしでも動作確認できる 50Hz デモループ（コントローラー入力にも対応）。"""
    t0 = time.monotonic()
    while not stop_event.is_set():
        now = time.monotonic()
        with state.lock:
            joy_age = now - state.last_joy["ts"]
            joy_axes = list(state.last_joy["axes"])
            joy_buttons = list(state.last_joy["buttons"])
            r = state.wheel_radius
            l_val = state.wheel_base_l
            scale = state.cmd_scale

        if joy_age < 0.5 and len(joy_axes) >= 4:
            slow = 0.3 if (len(joy_buttons) > 5 and joy_buttons[5]) else 1.0
            vx = joy_axes[1] * 0.5 * slow
            vy = joy_axes[0] * 0.5 * slow
            wz = joy_axes[3] * 1.5 * slow
            src = "DEMO(DS4)"
        else:
            # 12 秒周期のデモ軌道（前進 -> 左移動 -> 左旋回 -> 停止）
            phase = (now - t0) % 12.0
            if phase < 3.0:
                vx, vy, wz = 0.5, 0.0, 0.0
            elif phase < 6.0:
                vx, vy, wz = 0.0, 0.5, 0.0
            elif phase < 9.0:
                vx, vy, wz = 0.0, 0.0, 1.5
            else:
                vx, vy, wz = 0.0, 0.0, 0.0
            src = "DEMO(AUTO)"

        omegas = inverse_kinematics_x_omni(vx, vy, wz, r, l_val)
        raws = [int(round(w * scale)) for w in omegas]
        fake_line = f"ID=0x100 DLC=8 FL={raws[0]} FR={raws[1]} RL={raws[2]} RR={raws[3]} ({src})"
        state.record_raw_line(fake_line)
        state.apply_wheel_sample([x / scale for x in raws], raws, "demo_int16", now)
        time.sleep(0.02)


class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def make_handler(
    state: VisualizerState,
    web_dir: str,
    udp_sock: socket.socket,
    udp_targets: list[tuple[str, int]],
):
    class Handler(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=web_dir, **kwargs)

        def log_message(self, format, *args):
            # 標準出力がログで埋まらないよう抑制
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
                    state.joy_udp_sent += 1
                payload = json.dumps({"axes": axes, "buttons": buttons}).encode("utf-8")
                for target in udp_targets:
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
    parser = argparse.ArgumentParser(description="ESP32 CAN 受信値 2D ビジュアライザ + Bluetooth DS4 UDP ブリッジ")
    parser.add_argument("--port", default="auto", help="ESP32 の COM ポート (例: COM6 / auto)")
    parser.add_argument("--baud", type=int, default=115200, help="シリアルボーレート (既定: 115200)")
    parser.add_argument("--unit", choices=["auto", "raw100", "rad_s"], default="auto", help="ESP32 出力の単位解釈")
    parser.add_argument("--demo", action="store_true", help="ESP32 なしでデモ軌道 / ブラウザ DS4 を動かす")
    parser.add_argument("--list-ports", action="store_true", help="利用可能な COM ポート一覧を表示して終了")
    parser.add_argument("--http-port", type=int, default=8765, help="ブラウザ表示用 HTTP ポート (既定: 8765)")
    parser.add_argument("--udp-host", default="auto", help="WSL2 udp_joy_node 送信先 IP (既定: auto = localhost + WSL IP)")
    parser.add_argument("--udp-port", type=int, default=5005, help="WSL2 udp_joy_node 送信先ポート (既定: 5005)")
    parser.add_argument("--wheel-radius", type=float, default=0.05, help="車輪半径 r [m] (既定: 0.05)")
    parser.add_argument("--wheel-base-l", type=float, default=0.25, help="中心〜車輪距離 L [m] (既定: 0.25)")
    parser.add_argument("--cmd-scale", type=float, default=100.0, help="CAN スケール (既定: 100)")
    args = parser.parse_args()

    if args.list_ports:
        if serial is None:
            print("pyserial が入っていません。")
            sys.exit(1)
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            print("COM ポートが見つかりませんでした。")
        for p in ports:
            print(f"{p.device}\t{p.description}")
        return

    udp_targets: list[tuple[str, int]] = []
    if args.udp_host == "auto":
        udp_targets.append(("127.0.0.1", args.udp_port))
        wsl_ip = detect_wsl_ip()
        if wsl_ip and wsl_ip != "127.0.0.1":
            udp_targets.append((wsl_ip, args.udp_port))
    else:
        udp_targets.append((args.udp_host, args.udp_port))

    if args.demo:
        mode = "demo"
        source_label = "DEMO (50Hz)"
        selected_port = None
    else:
        selected_port = auto_detect_serial_port() if args.port == "auto" else args.port
        if not selected_port:
            print("COM ポートが見つかりませんでした。ESP32 を接続するか --demo を付けて起動してください。")
            sys.exit(1)
        mode = "serial"
        source_label = f"{selected_port} @ {args.baud}"

    state = VisualizerState(args.wheel_radius, args.wheel_base_l, args.cmd_scale, mode, source_label)
    stop_event = threading.Event()

    if args.demo:
        worker = threading.Thread(target=demo_loop, args=(state, stop_event), daemon=True)
    else:
        worker = threading.Thread(
            target=serial_reader_loop,
            args=(state, selected_port, args.baud, args.unit, stop_event),
            daemon=True,
        )
    worker.start()

    web_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")
    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    handler_cls = make_handler(state, web_dir, udp_sock, udp_targets)
    server = ThreadedHTTPServer(("127.0.0.1", args.http_port), handler_cls)

    print("=" * 60)
    print(f"2D ビジュアライザ起動中: http://localhost:{args.http_port}")
    print(f"入力ソース : {source_label}")
    print(f"DS4 UDP 転送先: {', '.join(f'{h}:{p}' for h, p in udp_targets)}")
    print("終了するには Ctrl+C を押してください。")
    print("=" * 60)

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
