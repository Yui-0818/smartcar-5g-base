# -*- coding: utf-8 -*-
"""双重 Deadman 遥控代理、TCP 5006 MJPEG 接收器、占位图生成与 QR 识别辅助。

严格兼容：
- remote_control/car_server.py (主相机遥控 + V4L2 曝光增益)
- core/src/hal/gimbal_streamer.cpp (云台图传，要求 seq/client_ms 为纯 int)
"""

from __future__ import annotations

import json
import queue
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

import cv2
import numpy as np

from . import find_repo_root
from .tunnel_client import TunnelClient, TunnelError, TunnelRcWebSocket, _abort_connection

MAGIC = "rc2026"
VERSION = 1
DEFAULT_TOKEN = "change-me-token"
BROWSER_DEADMAN_TIMEOUT_S = 0.150  # 150ms 浏览器心跳超时
SEND_HZ = 50.0
TUNNEL_SEND_HZ = 25.0
VIDEO_MAX_FRAME_BYTES = 4 * 1024 * 1024


def _clamp(val: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, int(val)))


def make_placeholder_jpeg(title: str = "5G SmartCar", subtitle: str = "Stream Idle") -> bytes:
    """生成 640x480 深色占位 JPEG，防止浏览器 <img> 裂图。"""
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    img[:, :] = (24, 30, 38)
    cv2.rectangle(img, (16, 16), (623, 463), (52, 68, 84), 2)
    cv2.putText(img, title, (40, 215), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (220, 232, 245), 2, cv2.LINE_AA)
    cv2.putText(img, subtitle, (40, 260), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (145, 170, 195), 1, cv2.LINE_AA)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
    return buf.tobytes() if ok else b""


class RcProxy:
    """管理 UDP 5005 发送/遥测、TCP 5006 MJPEG 接收、/dev/shm 预览注入与 150ms Deadman。"""

    def __init__(
        self,
        repo_root: Optional[Path] = None,
        on_log: Optional[Callable[[str, str], None]] = None,
    ) -> None:
        self.repo_root = (repo_root or find_repo_root()).resolve()
        self._on_log = on_log
        self._lock = threading.RLock()

        # 运行模式: "none" | "remote_xwf" | "gimbal_h65" | "shm_preview"
        self.source: str = "none"
        self.host: str = "127.0.0.1"
        self.udp_port: int = 5005
        self.tcp_port: int = 5006
        self.token: str = DEFAULT_TOKEN
        self.suspended: bool = False

        # 控制状态
        self._keys = {"up": False, "down": False, "left": False, "right": False}
        self._last_browser_input_mono: float = 0.0
        self._browser_deadman_tripped: bool = False
        self._seq: int = 0

        # XWF 曝光增益状态
        self.exposure: int = 300
        self.gain: int = 63
        self.exposure_min: int = 1
        self.exposure_max: int = 5000
        self.gain_min: int = 0
        self.gain_max: int = 63
        self.exposure_auto: bool = False
        self.exposure_probe: bool = False
        self._camera_available: bool = False
        self._camera_send: bool = False
        self._camera_touched_at: float = 0.0
        self._probe_until: float = 0.0

        # 遥测与视频状态
        self.motor_pwm: int = 10000
        self.steering_pwm: int = 71
        self.car_deadman: bool = False
        self.age_ms: int = -1
        self.rtt_ms: Optional[float] = None
        self.last_rx_mono: Optional[float] = None
        self.pan_pwm: int = 72
        self.tilt_pwm: int = 95

        self.video_connected: bool = False
        self.video_fps: float = 0.0
        self.video_width: int = 640
        self.video_height: int = 480
        self._latest_jpeg: Optional[bytes] = None
        self._latest_jpeg_at: float = 0.0
        self._frame_seq: int = 0
        self._frame_cond = threading.Condition()

        # PC 端非阻塞示教录制状态
        self.recorded_frames: int = 0
        self._rec_active: bool = False
        self._rec_queue: Optional[queue.Queue] = None
        self._rec_thread: Optional[threading.Thread] = None
        self._rec_start_mono: float = 0.0

        # 线程控制
        self._stop_event = threading.Event()
        self._rc_wake = threading.Event()
        self._udp_thread: Optional[threading.Thread] = None
        self._tcp_thread: Optional[threading.Thread] = None
        self._udp_sock: Optional[socket.socket] = None
        self._tcp_sock: Optional[socket.socket] = None
        self._tunnel_client: Optional[TunnelClient] = None
        self._tunnel_fps: int = 15
        self._tunnel_video_conn: Optional[Any] = None
        self._rc_ws: Optional[TunnelRcWebSocket] = None
        self._ws_wire_rtt_at: float = 0.0
        self.rc_transport: str = "none"  # "none" | "udp" | "ws" | "http"
        self._pc_client_proc: Optional[subprocess.Popen] = None
        self._should_resume_cb: Optional[Callable[[], bool]] = None

    def _log(self, msg: str, level: str = "info") -> None:
        if self._on_log:
            self._on_log(msg, level)

    def start_stream(
        self,
        source: str,
        host: str = "127.0.0.1",
        udp_port: int = 5005,
        tcp_port: int = 5006,
        token: str = DEFAULT_TOKEN,
        enable_video_tcp: bool = True,
        record_dir: Optional[str | Path] = None,
        tunnel_client: Optional[TunnelClient] = None,
        tunnel_fps: int = 15,
    ) -> None:
        """切换流模式 ("remote_xwf" | "gimbal_h65" | "shm_preview" | "none")。"""
        self.stop_stream()
        with self._lock:
            self.source = source
            self.host = host
            self.udp_port = int(udp_port)
            self.tcp_port = int(tcp_port)
            self.token = token
            self._tunnel_client = tunnel_client
            self._tunnel_fps = max(1, min(30, int(tunnel_fps)))
            self.suspended = False
            self._keys = {"up": False, "down": False, "left": False, "right": False}
            self._last_browser_input_mono = time.monotonic()
            self._browser_deadman_tripped = False
            self._camera_available = False
            self._camera_send = False
            self._probe_until = 0.0
            self.video_connected = False
            self.video_fps = 0.0
            self.last_rx_mono = None
            self.rtt_ms = None
            self.age_ms = -1
            self._latest_jpeg = None
            self.recorded_frames = 0
            self._ws_wire_rtt_at = 0.0
            self.rc_transport = "none"
            self._stop_event.clear()
            self._rc_wake.clear()

            if record_dir:
                self._start_recorder(Path(record_dir))

            if source in ("remote_xwf", "gimbal_h65"):
                if tunnel_client is not None:
                    self._udp_thread = threading.Thread(target=self._tunnel_rc_loop, name="rc-tunnel-udp", daemon=True)
                    self._udp_thread.start()
                    if enable_video_tcp:
                        self._tcp_thread = threading.Thread(target=self._tunnel_video_loop, name="rc-tunnel-video", daemon=True)
                        self._tcp_thread.start()
                else:
                    self.rc_transport = "udp"
                    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    sock.bind(("", 0))
                    sock.setblocking(False)
                    self._udp_sock = sock
                    self._udp_thread = threading.Thread(target=self._udp_loop, name="rc-udp", daemon=True)
                    self._udp_thread.start()
                    if enable_video_tcp:
                        self._tcp_thread = threading.Thread(target=self._tcp_loop, name="rc-tcp", daemon=True)
                        self._tcp_thread.start()

    def _start_recorder(self, rec_root: Path) -> None:
        """启动非阻塞 PC 端 JPEG + telemetry.csv 写盘线程。"""
        frames_dir = rec_root / "frames"
        frames_dir.mkdir(parents=True, exist_ok=True)
        csv_path = rec_root / "telemetry.csv"
        csv_fh = csv_path.open("w", encoding="utf-8", newline="")
        csv_fh.write("t_s,frame_idx,up,down,left,right,motor_pwm,steering_pwm,deadman,rtt_ms\n")
        csv_fh.flush()
        rec_q: queue.Queue = queue.Queue(maxsize=64)
        self._rec_queue = rec_q
        self._rec_start_mono = time.monotonic()
        self._rec_active = True
        self._rec_thread = threading.Thread(
            target=self._rec_writer_loop,
            args=(rec_q, frames_dir, csv_fh),
            name="rc-recorder",
            daemon=False,
        )
        self._rec_thread.start()

    def _rec_writer_loop(self, rec_q: queue.Queue, frames_dir: Path, csv_fh: Any) -> None:
        written = 0
        try:
            while True:
                item = rec_q.get()
                try:
                    if item is None:
                        break
                    jpeg_bytes, t_s, up, down, left, right, motor, steer, deadman, rtt_str = item
                    out_path = frames_dir / f"{written:06d}.jpg"
                    with open(out_path, "wb") as jf:
                        jf.write(jpeg_bytes)
                    csv_fh.write(
                        f"{t_s:.4f},{written},{up},{down},{left},{right},{motor},{steer},{deadman},{rtt_str}\n"
                    )
                    written += 1
                    with self._lock:
                        self.recorded_frames = written
                    if written % 15 == 0:
                        csv_fh.flush()
                except OSError as exc:
                    self._log(f"PC 录制写入失败: {exc}", "error")
                finally:
                    rec_q.task_done()
        finally:
            try:
                csv_fh.flush()
                csv_fh.close()
            except OSError:
                pass

    def _stop_recorder(self) -> None:
        with self._lock:
            self._rec_active = False
            rec_q = self._rec_queue
            rec_t = self._rec_thread
            self._rec_queue = None
            self._rec_thread = None
        if rec_q is not None:
            while True:
                try:
                    rec_q.put_nowait(None)
                    break
                except queue.Full:
                    try:
                        rec_q.get_nowait()
                        rec_q.task_done()
                    except queue.Empty:
                        break
        if rec_t is not None and rec_t.is_alive():
            rec_t.join(timeout=5.0)

    def stop_stream(self, keep_pc_client: bool = False) -> None:
        self._stop_event.set()
        self._rc_wake.set()
        self._close_tcp_socket()
        self._close_tunnel_video_conn()
        with self._lock:
            t_udp = self._udp_thread
            t_tcp = self._tcp_thread
            prev_tunnel = self._tunnel_client
            prev_ws = self._rc_ws
            prev_source = self.source
            prev_udp_port = self.udp_port
            self._udp_thread = None
            self._tcp_thread = None
            self._rc_ws = None
            pc_proc = None if keep_pc_client else self._pc_client_proc
            if not keep_pc_client:
                self._pc_client_proc = None
                self.suspended = False
        if prev_ws is not None:
            prev_ws.close()
        if prev_tunnel is not None:
            prev_tunnel.close_rc_connection()
        if pc_proc is not None and pc_proc.poll() is None:
            try:
                pc_proc.terminate()
            except OSError:
                pass
        if t_udp and t_udp.is_alive():
            t_udp.join(timeout=0.6)
        if t_tcp and t_tcp.is_alive():
            t_tcp.join(timeout=0.6)
        self._stop_recorder()
        with self._lock:
            if self._udp_sock is not None:
                try:
                    self._udp_sock.close()
                except OSError:
                    pass
                self._udp_sock = None
            self._tunnel_client = None
            self.rc_transport = "none"
            self.source = "none"
            self.video_connected = False
            self.video_fps = 0.0
            self._keys = {"up": False, "down": False, "left": False, "right": False}
        if prev_tunnel is not None and prev_source in ("remote_xwf", "gimbal_h65"):
            # 异步通知网关关闭缓存 UDP socket，不阻塞 stop_stream / estop
            threading.Thread(
                target=prev_tunnel.rc_close,
                args=(prev_udp_port, 1.0),
                name="rc-tunnel-close",
                daemon=True,
            ).start()

    def suspend(self) -> None:
        """弹出原版 pc_client.py 前释放 UDP 5005 / TCP 5006。"""
        with self._lock:
            prev_source = self.source
            self.suspended = True
        if prev_source != "none":
            self.send_neutral_burst(3)
        self.stop_stream(keep_pc_client=True)
        with self._lock:
            self.suspended = True

    def _close_tcp_socket(self) -> None:
        with self._lock:
            sock = self._tcp_sock
            self._tcp_sock = None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass

    def _close_tunnel_video_conn(self) -> None:
        with self._lock:
            conn = self._tunnel_video_conn
            self._tunnel_video_conn = None
        _abort_connection(conn)

    def _build_packet_dict(self, now: float, force_neutral: bool = False) -> Dict[str, Any]:
        """构建严格兼容 car_server.py 和 C++ GimbalStreamer 的 JSON 控制字典。"""
        with self._lock:
            seq = int(self._seq)
            self._seq += 1
            up = False if force_neutral else bool(self._keys["up"])
            down = False if force_neutral else bool(self._keys["down"])
            left = False if force_neutral else bool(self._keys["left"])
            right = False if force_neutral else bool(self._keys["right"])
            pkt: Dict[str, Any] = {
                "magic": MAGIC,
                "version": VERSION,
                "seq": seq,
                "client_ms": int(now * 1000.0),
                "up": up,
                "down": down,
                "left": left,
                "right": right,
            }
            if self.token:
                pkt["token"] = self.token
            if self.source == "remote_xwf" and self._camera_send:
                pkt["exposure"] = int(self.exposure)
                pkt["gain"] = int(self.gain)
            if self.source == "remote_xwf" and now < self._probe_until:
                pkt["auto_exposure_probe"] = True
        return pkt

    def _build_packet(self, now: float, force_neutral: bool = False) -> bytes:
        """构建严格兼容 car_server.py 和 C++ GimbalStreamer 的 JSON 控制包。"""
        return json.dumps(self._build_packet_dict(now, force_neutral=force_neutral), separators=(",", ":")).encode("utf-8")

    def is_stopped_for_switch(self) -> Tuple[bool, str]:
        """模式切换前校验是否已停车（无油门按键且电机回到中性 10000）。"""
        with self._lock:
            if self._keys.get("up") or self._keys.get("down"):
                return False, "请先松开前进/后退键停车后再切换模式"
            if self.source == "remote_xwf" and self.last_rx_mono is not None:
                if abs(int(self.motor_pwm) - 10000) > 20:
                    return False, f"电机尚未回到中性 (PWM={self.motor_pwm})，请停车后再切换"
        return True, ""

    def send_neutral_burst(self, count: int = 3) -> None:
        """立即清零按键并连发 count 个中性停车包（急停与 Deadman 共用）。"""
        with self._lock:
            self._keys = {"up": False, "down": False, "left": False, "right": False}
            sock = self._udp_sock
            tunnel = self._tunnel_client
            ws = self._rc_ws
            host = self.host
            port = self.udp_port
        if ws is not None and not ws.closed:
            # 优先走全双工 WS 立即发送中性帧（<1ms 非阻塞）；发送失败再降级 HTTP
            sent_ws = False
            attempts = min(max(1, int(count)), 2)
            for _ in range(attempts):
                pkt = self._build_packet_dict(time.monotonic(), force_neutral=True)
                try:
                    ws.send_json(pkt)
                    sent_ws = True
                except Exception:
                    sent_ws = False
                    break
            if sent_ws:
                return
        if tunnel is not None:
            # 隧道模式下走独立短超时通道，绝不被 keep-alive 锁阻塞；TCP 保证到达，最多发 2 次
            attempts = min(max(1, int(count)), 2)
            for _ in range(attempts):
                now = time.monotonic()
                pkt = self._build_packet_dict(now, force_neutral=True)
                try:
                    resp = tunnel.rc_send(port, pkt, timeout_s=0.9, use_persistent=False)
                except Exception:
                    break
                tel = resp.get("telemetry") if isinstance(resp, dict) else None
                rx_age = resp.get("rx_age_ms", 0) if isinstance(resp, dict) else 0
                if isinstance(tel, dict):
                    self._ingest_telemetry_dict(tel, time.monotonic(), rx_age_ms=rx_age)
            return
        if sock is None:
            # 即使未常驻，也用临时 UDP socket 尝试发送中性包到目标车端
            try:
                tmp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                now = time.monotonic()
                for _ in range(count):
                    tmp.sendto(self._build_packet(now, force_neutral=True), (host, port))
                tmp.close()
            except OSError:
                pass
            return
        now = time.monotonic()
        for _ in range(count):
            try:
                sock.sendto(self._build_packet(now, force_neutral=True), (host, port))
            except OSError:
                pass

    def handle_rc_input(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        """接收浏览器 50ms 心跳，更新按键与曝光微调并喂 150ms Deadman 狗。"""
        now = time.monotonic()
        keys_obj = payload.get("keys") if isinstance(payload.get("keys"), dict) else payload
        neutral = bool(payload.get("neutral", False))
        should_wake = False
        with self._lock:
            prev_keys = (self._keys["up"], self._keys["down"], self._keys["left"], self._keys["right"])
            was_tripped = self._browser_deadman_tripped
            self._last_browser_input_mono = now
            self._browser_deadman_tripped = False
            if neutral:
                self._keys = {"up": False, "down": False, "left": False, "right": False}
            else:
                self._keys["up"] = bool(keys_obj.get("up", payload.get("up", False)))
                self._keys["down"] = bool(keys_obj.get("down", payload.get("down", False)))
                self._keys["left"] = bool(keys_obj.get("left", payload.get("left", False)))
                self._keys["right"] = bool(keys_obj.get("right", payload.get("right", False)))
            new_keys = (self._keys["up"], self._keys["down"], self._keys["left"], self._keys["right"])
            if new_keys != prev_keys or was_tripped:
                should_wake = True

            if self.source == "remote_xwf":
                exp_d = int(payload.get("exposure_delta", 0) or 0)
                gain_d = int(payload.get("gain_delta", 0) or 0)
                if exp_d != 0:
                    self.exposure = _clamp(self.exposure + exp_d, self.exposure_min, self.exposure_max)
                    self._camera_send = True
                    self._camera_touched_at = now
                    should_wake = True
                if gain_d != 0:
                    self.gain = _clamp(self.gain + gain_d, self.gain_min, self.gain_max)
                    self._camera_send = True
                    self._camera_touched_at = now
                    should_wake = True
                if bool(payload.get("auto_exposure_probe", False)):
                    self._probe_until = now + 0.5
                    should_wake = True

        if should_wake:
            self._rc_wake.set()
        return {"source": self.source, "exposure": self.exposure, "gain": self.gain}

    def _udp_loop(self) -> None:
        period = 1.0 / SEND_HZ
        next_tx = time.monotonic()
        while not self._stop_event.is_set():
            now = time.monotonic()
            self._poll_telemetry(now)

            with self._lock:
                elapsed_browser = now - self._last_browser_input_mono
                tripped = self._browser_deadman_tripped
                sock = self._udp_sock
                host = self.host
                port = self.udp_port

            if elapsed_browser > BROWSER_DEADMAN_TIMEOUT_S:
                if not tripped:
                    with self._lock:
                        self._browser_deadman_tripped = True
                    self.send_neutral_burst(3)
                # 超时后不再刷业务按键，等待浏览器重新发送心跳
                time.sleep(0.02)
                continue

            if now >= next_tx and sock is not None:
                try:
                    sock.sendto(self._build_packet(now), (host, port))
                except OSError:
                    pass
                next_tx = now + period
            time.sleep(0.005)

    def _ingest_telemetry_dict(
        self,
        pkt: Dict[str, Any],
        now: float,
        rx_age_ms: int = 0,
        update_rtt: bool = True,
    ) -> None:
        if not isinstance(pkt, dict) or pkt.get("magic") != MAGIC or pkt.get("version") != VERSION or pkt.get("ok") is not True:
            return
        if self.token and pkt.get("token") != self.token:
            return
        motor = pkt.get("motor")
        steering = pkt.get("steering")
        client_ms = pkt.get("client_ms")
        deadman = pkt.get("deadman")
        if not (isinstance(motor, int) and isinstance(steering, int) and isinstance(client_ms, int) and isinstance(deadman, bool)):
            return
        age = pkt.get("age_ms", 0)
        if not isinstance(age, int) or age < 0 or age > 10000:
            age = 0
        gw_rx_age = int(rx_age_ms) if isinstance(rx_age_ms, (int, float)) and rx_age_ms > 0 else 0
        now_ms = int(now * 1000.0)
        rtt = now_ms - client_ms - age
        with self._lock:
            if update_rtt and 0 <= rtt <= 10000:
                self.rtt_ms = float(rtt) if self.rtt_ms is None else (self.rtt_ms * 0.7 + rtt * 0.3)
            self.motor_pwm = motor
            self.steering_pwm = steering
            self.car_deadman = deadman
            self.age_ms = age
            # 若网关返回缓存遥测，按 rx_age_ms 回推真实接收时刻，避免车端掉线后误报在线
            self.last_rx_mono = now - (gw_rx_age / 1000.0)
            if "exposure" in pkt and isinstance(pkt["exposure"], int) and not isinstance(pkt["exposure"], bool):
                self._camera_available = True
                self.exposure_min = int(pkt.get("exposure_min", 1))
                self.exposure_max = int(pkt.get("exposure_max", 5000))
                self.gain_min = int(pkt.get("gain_min", 0))
                self.gain_max = int(pkt.get("gain_max", 63))
                self.exposure_auto = bool(pkt.get("exposure_auto", False))
                self.exposure_probe = bool(pkt.get("exposure_probe", False))
                if not self.exposure_probe and (now - self._camera_touched_at) > 0.5:
                    self.exposure = _clamp(pkt["exposure"], self.exposure_min, self.exposure_max)
                    if isinstance(pkt.get("gain"), int):
                        self.gain = _clamp(pkt["gain"], self.gain_min, self.gain_max)

    def _poll_telemetry(self, now: float) -> None:
        with self._lock:
            sock = self._udp_sock
        if sock is None:
            return
        for _ in range(64):
            try:
                data, _ = sock.recvfrom(4096)
            except (BlockingIOError, OSError):
                return
            try:
                pkt = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, ValueError):
                continue
            self._ingest_telemetry_dict(pkt, now, rx_age_ms=0)

    def _run_tunnel_rc_ws(self, ws: TunnelRcWebSocket) -> None:
        """全双工 WebSocket RC 会话：25Hz 异步发送 + 按键边沿即刻唤醒 + 独立线程推送遥测与真实线缆 RTT。"""
        ws_dead = threading.Event()
        with self._lock:
            self._rc_ws = ws
            self.rc_transport = "ws"

        def rx_loop() -> None:
            try:
                while not self._stop_event.is_set() and not ws.closed:
                    try:
                        msg = ws.recv_json(timeout_s=2.0)
                    except socket.timeout:
                        continue
                    if msg is None:
                        break
                    now_rx = time.monotonic()
                    if "_gw_pong_ms" in msg:
                        try:
                            sent_ms = int(msg["_gw_pong_ms"])
                            wire_rtt = int(now_rx * 1000.0) - sent_ms
                            if 0 <= wire_rtt <= 10000:
                                with self._lock:
                                    self.rtt_ms = float(wire_rtt) if self.rtt_ms is None else (self.rtt_ms * 0.7 + wire_rtt * 0.3)
                                    self._ws_wire_rtt_at = now_rx
                        except (TypeError, ValueError):
                            pass
                    tel = msg.get("telemetry")
                    if isinstance(tel, dict):
                        with self._lock:
                            have_wire_rtt = (now_rx - self._ws_wire_rtt_at) <= 2.5
                        self._ingest_telemetry_dict(tel, now_rx, rx_age_ms=0, update_rtt=not have_wire_rtt)
            except Exception:
                pass
            finally:
                ws_dead.set()
                ws.close()
                self._rc_wake.set()

        rx_t = threading.Thread(target=rx_loop, name="rc-tunnel-ws-rx", daemon=True)
        rx_t.start()

        period = 1.0 / TUNNEL_SEND_HZ
        next_tx = time.monotonic()
        last_ping_at = 0.0
        try:
            while not self._stop_event.is_set() and not ws_dead.is_set() and not ws.closed:
                now = time.monotonic()
                with self._lock:
                    elapsed_browser = now - self._last_browser_input_mono
                    tripped = self._browser_deadman_tripped

                if elapsed_browser > BROWSER_DEADMAN_TIMEOUT_S:
                    if not tripped:
                        with self._lock:
                            self._browser_deadman_tripped = True
                        try:
                            ws.send_json(self._build_packet_dict(now, force_neutral=True))
                        except Exception:
                            break
                    self._rc_wake.wait(timeout=0.02)
                    self._rc_wake.clear()
                    continue

                woken = self._rc_wake.is_set()
                if woken or now >= next_tx:
                    self._rc_wake.clear()
                    pkt = self._build_packet_dict(now)
                    try:
                        ws.send_json(pkt)
                        if (now - last_ping_at) >= 0.5:
                            ws.send_json({"_gw_ping_ms": int(now * 1000.0)})
                            last_ping_at = now
                    except Exception:
                        break
                    next_tx = now + period
                else:
                    wait_s = min(0.02, max(0.002, next_tx - now))
                    self._rc_wake.wait(timeout=wait_s)
        finally:
            ws.close()
            with self._lock:
                if self._rc_ws is ws:
                    self._rc_ws = None
            rx_t.join(timeout=0.5)

    def _run_tunnel_rc_http_step(self, tunnel: TunnelClient, port: int, period: float, next_tx: float) -> float:
        """HTTP keep-alive POST /api/gw/rc 降级单步（修复排期：以发包起点对齐周期 + 支持边沿唤醒）。"""
        now = time.monotonic()
        woken = self._rc_wake.is_set()
        if woken or now >= next_tx:
            self._rc_wake.clear()
            send_start = time.monotonic()
            pkt = self._build_packet_dict(send_start)
            try:
                resp = tunnel.rc_send(port, pkt, timeout_s=1.5, use_persistent=True)
                tel = resp.get("telemetry") if isinstance(resp, dict) else None
                rx_age = resp.get("rx_age_ms", 0) if isinstance(resp, dict) else 0
                if isinstance(tel, dict):
                    self._ingest_telemetry_dict(tel, time.monotonic(), rx_age_ms=rx_age)
            except Exception:
                self._stop_event.wait(0.1)
            return send_start + period
        wait_s = min(0.02, max(0.002, next_tx - now))
        self._rc_wake.wait(timeout=wait_s)
        return next_tx

    def _tunnel_rc_loop(self) -> None:
        """5G 隧道模式遥控循环：优先 RFC 6455 全双工 WS，不支持时自动无缝降级 HTTP keep-alive POST。"""
        period = 1.0 / TUNNEL_SEND_HZ
        next_tx = time.monotonic()
        ws_disabled = False

        while not self._stop_event.is_set():
            with self._lock:
                tunnel = self._tunnel_client
                port = self.udp_port
            if tunnel is None:
                break

            if not ws_disabled:
                try:
                    ws = tunnel.open_rc_ws(udp_port=port, timeout_s=4.0)
                except TunnelError as exc:
                    # 明确不支持 Upgrade (404/400/405/426/200/501) -> 本会话直接降级 HTTP POST
                    if exc.status_code in (200, 400, 404, 405, 426, 501):
                        ws_disabled = True
                        with self._lock:
                            self.rc_transport = "http"
                    else:
                        if self._stop_event.wait(0.3):
                            break
                        continue
                except Exception:
                    if self._stop_event.wait(0.3):
                        break
                    continue
                else:
                    self._run_tunnel_rc_ws(ws)
                    if self._stop_event.is_set():
                        break
                    if self._stop_event.wait(0.25):
                        break
                    continue

            # HTTP keep-alive 降级模式
            now = time.monotonic()
            with self._lock:
                elapsed_browser = now - self._last_browser_input_mono
                tripped = self._browser_deadman_tripped
                self.rc_transport = "http"

            if elapsed_browser > BROWSER_DEADMAN_TIMEOUT_S:
                if not tripped:
                    with self._lock:
                        self._browser_deadman_tripped = True
                    self.send_neutral_burst(2)
                self._rc_wake.wait(timeout=0.02)
                self._rc_wake.clear()
                continue

            next_tx = self._run_tunnel_rc_http_step(tunnel, port, period, next_tx)

    def _tunnel_video_loop(self) -> None:
        """5G 隧道模式 MJPEG 图传循环（/api/gw/video），断线自动重连以支持 XWF->H65 接力。"""
        while not self._stop_event.is_set():
            with self._lock:
                tunnel = self._tunnel_client
                port = self.tcp_port
                fps_cap = self._tunnel_fps
                tok = self.token
            if tunnel is None:
                break

            def _track_conn(c: Any) -> None:
                with self._lock:
                    self._tunnel_video_conn = c

            fps_at = time.monotonic()
            count = 0
            try:
                for payload in tunnel.iter_video_frames(
                    tcp_port=port,
                    fps=fps_cap,
                    video_token=tok,
                    stop_event=self._stop_event,
                    on_conn=_track_conn,
                    read_timeout_s=10.0,
                ):
                    if self._stop_event.is_set():
                        break
                    self.push_external_jpeg(payload, connected=True)
                    now = time.monotonic()
                    count += 1
                    if now - fps_at >= 1.0:
                        with self._lock:
                            self.video_fps = round(count / (now - fps_at), 1)
                        fps_at = now
                        count = 0
            except Exception:
                pass
            finally:
                self._close_tunnel_video_conn()
                with self._lock:
                    self.video_connected = False
                    self.video_fps = 0.0
            if self._stop_event.wait(0.8):
                break

    def _tcp_loop(self) -> None:
        while not self._stop_event.is_set():
            sock: Optional[socket.socket] = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                with self._lock:
                    self._tcp_sock = sock
                    host = self.host
                    port = self.tcp_port
                    tok = self.token
                sock.settimeout(2.0)
                sock.connect((host, port))
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.settimeout(3.0)
                sock.sendall(tok.encode("utf-8") + b"\n")
                self._recv_frames(sock)
            except OSError:
                pass
            finally:
                self._close_tcp_socket()
                with self._lock:
                    self.video_connected = False
                    self.video_fps = 0.0
            if self._stop_event.wait(1.0):
                break

    @staticmethod
    def _recv_exact(sock: socket.socket, n: int) -> bytes:
        chunks = []
        got = 0
        while got < n:
            chunk = sock.recv(n - got)
            if not chunk:
                raise OSError("TCP video closed")
            chunks.append(chunk)
            got += len(chunk)
        return b"".join(chunks)

    def _recv_frames(self, sock: socket.socket) -> None:
        fps_at = time.monotonic()
        count = 0
        while not self._stop_event.is_set():
            header = self._recv_exact(sock, 4)
            size = struct.unpack(">I", header)[0]
            if size < 1 or size > VIDEO_MAX_FRAME_BYTES:
                raise OSError(f"frame size out of bounds: {size}")
            payload = self._recv_exact(sock, size)
            self.push_external_jpeg(payload, connected=True)
            now = time.monotonic()
            count += 1
            if now - fps_at >= 1.0:
                with self._lock:
                    self.video_fps = round(count / (now - fps_at), 1)
                fps_at = now
                count = 0

    def push_external_jpeg(self, jpeg_bytes: bytes, connected: bool = True) -> None:
        """供 TCP 5006 或 /dev/shm 预览线程注入最新一帧原始 JPEG。"""
        with self._frame_cond:
            self._latest_jpeg = jpeg_bytes
            self._latest_jpeg_at = time.monotonic()
            self.video_connected = connected
            self._frame_seq += 1
            self._frame_cond.notify_all()
        rec_q = None
        rec_item = None
        with self._lock:
            if self._rec_active and self._rec_queue is not None and jpeg_bytes:
                now = time.monotonic()
                t_s = max(0.0, now - self._rec_start_mono)
                rec_q = self._rec_queue
                rec_item = (
                    jpeg_bytes,
                    t_s,
                    int(bool(self._keys["up"])),
                    int(bool(self._keys["down"])),
                    int(bool(self._keys["left"])),
                    int(bool(self._keys["right"])),
                    int(self.motor_pwm),
                    int(self.steering_pwm),
                    int(bool(self.car_deadman or self._browser_deadman_tripped)),
                    "" if self.rtt_ms is None else f"{self.rtt_ms:.1f}",
                )
        if rec_q is not None and rec_item is not None:
            try:
                rec_q.put_nowait(rec_item)
            except queue.Full:
                pass

    def get_latest_jpeg(self, status_hint: str = "Stream Idle") -> bytes:
        with self._lock:
            now = time.monotonic()
            if self._latest_jpeg is not None and (now - self._latest_jpeg_at) <= 2.0:
                return self._latest_jpeg
            src = self.source
        return make_placeholder_jpeg("5G SmartCar", f"{src} | {status_hint}")

    def wait_next_jpeg(self, last_seq: int, timeout_s: float = 0.5, status_hint: str = "Waiting...") -> Tuple[int, bytes]:
        with self._frame_cond:
            if self._frame_seq == last_seq:
                self._frame_cond.wait(timeout=timeout_s)
            seq = self._frame_seq
            data = self._latest_jpeg
            at = self._latest_jpeg_at
            src = self.source
        if data is not None and (time.monotonic() - at) <= 2.0:
            return seq, data
        return seq, make_placeholder_jpeg("5G SmartCar", f"{src} | {status_hint}")

    def update_gimbal_angles(self, pan: int, tilt: int) -> None:
        with self._lock:
            self.pan_pwm = int(pan)
            self.tilt_pwm = int(tilt)

    def get_stream_state(self) -> Dict[str, Any]:
        with self._lock:
            now = time.monotonic()
            stale = self._latest_jpeg is None or (now - self._latest_jpeg_at) > 1.5
            return {
                "source": self.source,
                "rc_transport": self.rc_transport,
                "connected": bool(self.video_connected and not stale),
                "control_connected": self.last_rx_mono is not None and now - self.last_rx_mono <= 1.0,
                "fps": self.video_fps,
                "width": self.video_width,
                "height": self.video_height,
                "age_ms": self.age_ms,
                "rtt_ms": round(self.rtt_ms, 1) if self.rtt_ms is not None else None,
                "motor_pwm": self.motor_pwm,
                "steering_pwm": self.steering_pwm,
                "deadman": self.car_deadman or self._browser_deadman_tripped,
                "exposure": self.exposure,
                "gain": self.gain,
                "exposure_auto": self.exposure_auto,
                "exposure_probe": self.exposure_probe,
                "pan_pwm": self.pan_pwm,
                "tilt_pwm": self.tilt_pwm,
                "recorded_frames": self.recorded_frames,
            }

    def pop_pc_client(self, car_ip: str, port: int = 5005, video_port: int = 5006, token: str = DEFAULT_TOKEN) -> Tuple[bool, str]:
        """释放 WebUI 的 5005/5006 占用并弹出原版 Tkinter pc_client.py。"""
        self.suspend()
        client_py = self.repo_root / "remote_control" / "pc_client.py"
        if not client_py.is_file():
            return False, f"未找到 {client_py}"
        cmd = [
            sys.executable,
            str(client_py),
            "--host", car_ip,
            "--port", str(port),
            "--video-port", str(video_port),
            "--token", token,
        ]
        try:
            proc = subprocess.Popen(cmd, cwd=str(self.repo_root))
            with self._lock:
                self._pc_client_proc = proc

            def _watch_exit() -> None:
                try:
                    proc.wait()
                finally:
                    with self._lock:
                        still_mine = self._pc_client_proc is proc
                        should_resume = still_mine and self.suspended
                        if still_mine:
                            self._pc_client_proc = None
                            self.suspended = False
                    if should_resume and self._should_resume_cb and self._should_resume_cb():
                        self.start_stream("remote_xwf", host=car_ip, udp_port=port, tcp_port=video_port, token=token)
                        self._log("原版 pc_client.py 已关闭，自动恢复 WebUI 图传与遥控", "info")

            threading.Thread(target=_watch_exit, name="pc-client-watch", daemon=True).start()
            self._log(f"已弹出原版 pc_client.py (pid={proc.pid}, host={car_ip})", "info")
            return True, f"已启动原版窗口 (pid={proc.pid})"
        except OSError as exc:
            return False, f"启动 pc_client.py 失败: {exc}"

    def qr_scan(self, image_path: Optional[str] = None) -> Tuple[bool, str, List[Dict[str, str]]]:
        """使用 OpenCV QRCodeDetector 识别当前画面中的二维码。"""
        tmp_path: Optional[Path] = None
        target: Optional[Path] = None
        if image_path:
            p = Path(image_path)
            if not p.is_absolute():
                p = (self.repo_root / p).resolve()
            if p.is_file():
                target = p
            else:
                return False, "指定的二维码图片不存在", []
        if target is None:
            with self._lock:
                fresh = self.video_connected and time.monotonic() - self._latest_jpeg_at <= 1.5
                jpg = self._latest_jpeg if fresh else None
            if not jpg:
                return False, "当前无可用视频帧可识别二维码", []
            tmp_dir = self.repo_root / "webui" / ".tmp"
            tmp_dir.mkdir(parents=True, exist_ok=True)
            tmp_path = tmp_dir / f"qr_snap_{int(time.time() * 1000)}.jpg"
            tmp_path.write_bytes(jpg)
            target = tmp_path

        codes: List[Dict[str, str]] = []
        try:
            qr_script = self.repo_root / "core" / "py" / "qr_scan.py"
            if qr_script.is_file():
                try:
                    proc = subprocess.run(
                        [sys.executable, str(qr_script), str(target)],
                        capture_output=True, encoding="utf-8", errors="replace", timeout=5,
                    )
                except (OSError, subprocess.SubprocessError):
                    proc = None
                if proc is not None and proc.returncode == 0 and proc.stdout.strip():
                    for line in proc.stdout.strip().splitlines():
                        if ":" in line:
                            ctype, ctext = line.split(":", 1)
                            codes.append({"type": ctype.strip(), "text": ctext.strip()})
                        else:
                            codes.append({"type": "QRCODE", "text": line.strip()})
                    return True, "", codes

            img = cv2.imdecode(np.fromfile(str(target), dtype=np.uint8), cv2.IMREAD_COLOR)
            if img is not None:
                det = cv2.QRCodeDetector()
                ok_m, decoded_info, _, _ = det.detectAndDecodeMulti(img)
                if ok_m and decoded_info:
                    for txt in decoded_info:
                        if txt:
                            codes.append({"type": "QRCODE", "text": txt})
                if not codes:
                    txt, _, _ = det.detectAndDecode(img)
                    if txt:
                        codes.append({"type": "QRCODE", "text": txt})
            if not codes:
                return True, "未检测到二维码", []
            return True, "", codes
        finally:
            if tmp_path is not None and tmp_path.exists():
                try:
                    tmp_path.unlink()
                except OSError:
                    pass
