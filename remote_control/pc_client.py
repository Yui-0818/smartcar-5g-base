#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""电脑端遥控客户端：方向键 -> UDP 按键状态 -> 车端，30 Hz 发送、10 Hz 收遥测。

可选 TCP 图传：车端先收一行 token，再持续发“4 字节大端长度 + JPEG”，本端用 Pillow 解码，
只显示最新一帧。Pillow 只在启用图传时需要，装在 conda `5Gcar` 环境；
加 `--no-video` 时只用标准库仍可运行。Windows 用 `5Gcar` 环境的 Python 运行本文件。
"""

import argparse
import io
import json
import socket
import struct
import sys
import threading
import time
import tkinter as tk

try:
    from PIL import Image, ImageTk
except ImportError:  # 未装 Pillow：--no-video 时仍可用
    Image = None
    ImageTk = None

MAGIC = "rc2026"
VERSION = 1
SEND_HZ = 30.0
LINK_TIMEOUT_S = 0.6

VIDEO_W = 640
VIDEO_H = 480
VIDEO_CONNECT_TIMEOUT_S = 2.0
VIDEO_READ_TIMEOUT_S = 3.0
VIDEO_RETRY_S = 1.0
VIDEO_MAX_FRAME_BYTES = 4 * 1024 * 1024
VIDEO_STALE_S = 0.5
VIDEO_REFRESH_MS = 10

KEYMAP = {"Up": "up", "Down": "down", "Left": "left", "Right": "right"}
DEFAULT_TOKEN = "change-me-token"

# 键盘手动曝光/增益：exposure 是 V4L2 exposure_time_absolute 原始值，单位 100 µs（300 = 30.0 ms）
NUMERIC_KEYS = {"1": ("exposure", 1), "2": ("exposure", -1), "4": ("gain", 1), "5": ("gain", -1)}
AUTO_EXPOSURE_KEY = "3"
EXPOSURE_REPEAT_HZ = 20.0
EXPOSURE_FAST_AFTER_S = 1.5
EXPOSURE_FAST_STEP = 5
GAIN_REPEAT_HZ = 10.0
NUM_REPEAT_DELAY_S = 0.35
NUM_HOLD_MAX_S = 10.0  # 防止 KeyRelease 丢失导致无限重复
AUTO_PROBE_S = 0.5
CAMERA_SYNC_GRACE_S = 0.3
DEFAULT_EXPOSURE = 300
DEFAULT_GAIN = 63
DEFAULT_EXPOSURE_RANGE = (1, 5000)
DEFAULT_GAIN_RANGE = (0, 63)


def _clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def _int_field(packet, name):
    """严格取 int 字段：bool 不算 int；缺失/非法返回 None（调用方只忽略该字段）。"""
    value = packet.get(name)
    if isinstance(value, bool) or not isinstance(value, int):
        return None
    return value

BG = "#10161d"
PANEL = "#1a232d"
FG = "#e8eef4"
MUTED = "#9fb0c0"
GREEN = "#1e6b34"
RED = "#8f2318"
ORANGE = "#a64b00"
DISABLED = "#2b3541"
VIDEO_BG = "#000000"


class VideoReceiver(object):
    """TCP 图传接收线程：后台解码 JPEG，只保留最新一帧（覆盖旧帧，不排队）。

    线程与 Tk 主线程之间只通过普通属性传递最新状态（frame_id / frame / connected / fps），
    Tk 控件一律在主线程更新。
    """

    def __init__(self, host, port, token):
        self.host = host
        self.port = port
        self.token = token
        self.connected = False
        self.frame = None
        self.frame_id = 0
        self.fps = 0.0
        self.width = 0
        self.height = 0
        self.last_frame_at = 0.0
        self.stopping = False
        self.sock = None
        self.thread = None
        self._wake = threading.Event()

    def start(self):
        if self.thread is not None:
            return
        self.thread = threading.Thread(target=self._run, name="video-receiver")
        self.thread.daemon = True
        self.thread.start()

    def stop(self):
        self.stopping = True
        self._wake.set()
        self._close_socket()
        thread = self.thread
        if thread is not None and thread.ident is not None:
            thread.join(timeout=0.5)
        self.connected = False
        self.fps = 0.0
        self.frame = None

    # ---------- 线程内部 ----------
    def _close_socket(self):
        sock = self.sock
        self.sock = None
        if sock is None:
            return
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            sock.close()
        except OSError:
            pass

    def _run(self):
        while not self.stopping:
            sock = self._connect()
            if sock is None:
                self._wake.wait(VIDEO_RETRY_S)
                self._wake.clear()
                continue
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.settimeout(VIDEO_READ_TIMEOUT_S)
                sock.sendall(self.token.encode("utf-8") + b"\n")
                self._recv_frames(sock)
            except OSError:
                pass  # 连接被拒/读超时/对端关闭：统一走下面的重连
            finally:
                self._close_socket()
                self.connected = False
                self.fps = 0.0
                self.frame = None
            if self.stopping:
                break
            self._wake.wait(VIDEO_RETRY_S)
            self._wake.clear()

    def _connect(self):
        """先登记 socket 再 connect，使 stop() 能关掉连接中的 socket 中断等待。"""
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        except OSError:
            return None
        self.sock = sock
        try:
            sock.settimeout(VIDEO_CONNECT_TIMEOUT_S)
            sock.connect((self.host, self.port))
        except OSError:
            self._close_socket()
            return None
        return sock

    def _recv_frames(self, sock):
        fps_at = time.monotonic()
        count = 0
        while not self.stopping:
            header = self._recv_exact(sock, 4)
            size = struct.unpack(">I", header)[0]
            if size < 1 or size > VIDEO_MAX_FRAME_BYTES:
                raise OSError("帧长度越界 %d" % size)
            payload = self._recv_exact(sock, size)
            now = time.monotonic()
            try:
                image = Image.open(io.BytesIO(payload))
                if image.size != (VIDEO_W, VIDEO_H):
                    continue  # 只接受约定分辨率，避免异常长宽在后台解出巨量像素
                if image.mode != "RGB":
                    image = image.convert("RGB")
            except Exception:  # Pillow 解码失败：丢这一帧，流仍按长度对齐
                continue
            self.frame = image
            self.width, self.height = image.size
            self.frame_id += 1
            self.last_frame_at = now
            self.connected = True
            count += 1
            if now - fps_at >= 1.0:
                self.fps = count / (now - fps_at)
                fps_at = now
                count = 0

    @staticmethod
    def _recv_exact(sock, n):
        chunks = []
        got = 0
        while got < n:
            chunk = sock.recv(n - got)
            if not chunk:
                raise OSError("连接已关闭")
            chunks.append(chunk)
            got += len(chunk)
        return b"".join(chunks)


class RemoteClient(object):
    def __init__(self, host, port, token, video_port=5006, video_enabled=True):
        self.host = host
        self.port = port
        self.token = token
        self.video_port = video_port
        self.video_enabled = bool(video_enabled)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", 0))
        self.sock.setblocking(False)
        self.seq = 0
        self.pressed = set()
        # 键盘手动曝光/增益（本地值；用户调整后才进包，粘性）
        self.exposure = DEFAULT_EXPOSURE
        self.gain = DEFAULT_GAIN
        self.exposure_min, self.exposure_max = DEFAULT_EXPOSURE_RANGE
        self.gain_min, self.gain_max = DEFAULT_GAIN_RANGE
        self.camera_available = False  # 遥测带合法 exposure 字段才允许调整
        self.camera_send = False  # 第一次调整后每个包都带 exposure/gain
        self.camera_touched_at = 0.0
        self.camera_probe = False  # 车端正在自动曝光拟合
        self.exposure_auto = False
        self.probe_until = 0.0  # 自动曝光探测窗口结束时刻（monotonic）
        self.num_held = {}  # 数字键按住状态：keysym -> {field, direction, pressed_at, next_at}
        self.last_tx = 0.0
        self.last_rx = None
        self.rtt_ms = None
        self.telemetry = None
        self.closed = False
        self.tick_after = None
        self.video_after = None

        self.video = None
        if self.video_enabled and Image is not None:
            self.video = VideoReceiver(host, video_port, token)
        self.video_photo = None
        self.video_image_item = None
        self.video_text_item = None
        self.video_shown_id = -1
        self.video_status_shown = None

        self.root = tk.Tk()
        self.root.title("XT-NetRC 5G 遥控 - 电脑端")
        self.root.configure(bg=BG)
        self.root.geometry("1020x620")
        self.root.resizable(False, False)
        self.root.attributes("-topmost", True)
        self._build_ui()
        self.root.bind("<KeyPress>", self.on_key_press)
        self.root.bind("<KeyRelease>", self.on_key_release)
        self.root.bind("<FocusOut>", self.on_focus_out)
        self.root.bind("<Escape>", self.on_escape)
        self.root.protocol("WM_DELETE_WINDOW", self.quit_app)
        self.root.lift()
        self.root.focus_force()
        self.root.after(200, self.root.focus_force)
        if self.video is not None:
            self.video.start()
            self._set_placeholder("视频未连接（重连中）")
            self._set_video_status("视频：未连接（重连中）", RED, "white")
        else:
            self._set_placeholder("视频已禁用（--no-video）")
            self._set_video_status("视频：已禁用（--no-video）", DISABLED, MUTED)
        self.tick_after = self.root.after(10, self.tick)
        self.video_after = self.root.after(VIDEO_REFRESH_MS, self.video_tick)

    # ---------- 界面 ----------
    def _build_ui(self):
        self.link_label = tk.Label(
            self.root, text="链路：未连接", font=("Microsoft YaHei UI", 18, "bold"),
            bg=RED, fg="white", anchor="w", padx=14, pady=10,
        )
        self.link_label.pack(fill="x")

        if self.video_enabled:
            video_text = "图传 TCP %s:%d" % (self.host, self.video_port)
        else:
            video_text = "图传 已禁用"
        target = "目标 %s:%d  |  %s  |  发送 %.0f Hz  |  遥测 10 Hz  |  token %s" % (
            self.host,
            self.port,
            video_text,
            SEND_HZ,
            "已设置" if self.token else "未设置（车端若设置了 token，将不响应控制）",
        )
        tk.Label(self.root, text=target, font=("Microsoft YaHei UI", 10), bg=BG, fg=MUTED, anchor="w").pack(
            fill="x", padx=14, pady=(6, 4)
        )

        body = tk.Frame(self.root, bg=BG)
        body.pack(fill="both", expand=True, padx=14, pady=6)

        video_col = tk.Frame(body, bg=BG)
        video_col.pack(side="left", anchor="n")
        self.video_canvas = tk.Canvas(
            video_col, width=VIDEO_W, height=VIDEO_H, bg=VIDEO_BG,
            highlightthickness=0, bd=0, takefocus=0,
        )
        self.video_canvas.pack()
        self.video_canvas.bind("<Button-1>", self.on_video_click)
        self.video_status = tk.Label(
            video_col, text="--", font=("Microsoft YaHei UI", 10, "bold"),
            anchor="w", padx=8, pady=4,
        )
        self.video_status.pack(fill="x", pady=(6, 0))

        side = tk.Frame(body, bg=BG)
        side.pack(side="left", fill="both", expand=True, padx=(12, 0))

        grid = tk.Frame(side, bg=PANEL)
        grid.pack(fill="x")
        self.keys_value = self._add_row(grid, 0, "当前按键")
        self.command_value = self._add_row(grid, 1, "当前命令")
        self.motor_value = self._add_row(grid, 2, "车端电机 PWM")
        self.steer_value = self._add_row(grid, 3, "车端转向 PWM")
        self.rtt_value = self._add_row(grid, 4, "应用层 RTT")
        self.exposure_value = self._add_row(grid, 5, "曝光")
        self.gain_value = self._add_row(grid, 6, "增益")
        initial = "--（等待遥测）" if self.video_enabled else "--（图传禁用）"
        self.exposure_value.configure(text=initial)
        self.gain_value.configure(text=initial)

        self.deadman_label = tk.Label(
            side, text="断连保护：等待车端遥测", font=("Microsoft YaHei UI", 12, "bold"),
            bg=PANEL, fg=FG, anchor="w", justify="left", wraplength=310, padx=14, pady=8,
        )
        self.deadman_label.pack(fill="x", pady=6)

        help_frame = tk.Frame(side, bg=BG)
        help_frame.pack(fill="both", expand=True, pady=(4, 0))
        help_text = (
            "方向键：上=前进  下=后退  左=左转  右=右转\n"
            "1/2 曝光 ±  3 自动曝光  4/5 增益 ±\n"
            "上+下=停车；左+右=回中；松开方向键同样回中/回油门\n"
            "Esc 或关闭窗口：先发 3 个停车包再退出\n"
            "窗口失焦：立即清空按键并发送停车包（不退出）\n"
            "服务端 300 ms 收不到有效包会自动回 10000/71\n"
            "无图传画面时禁止行驶：画面断开立即停车\n"
            "首次实车务必架空车轮，手边保留物理断电"
        )
        tk.Label(
            help_frame, text=help_text, font=("Microsoft YaHei UI", 10), bg=BG, fg=MUTED,
            justify="left", anchor="nw", wraplength=310,
        ).pack(fill="both", expand=True)

    def _add_row(self, parent, row, name):
        tk.Label(
            parent, text=name, font=("Microsoft YaHei UI", 10), bg=PANEL, fg=MUTED,
            anchor="w",
        ).grid(row=row, column=0, sticky="w", padx=(12, 6), pady=4)
        value = tk.Label(
            parent, text="--", font=("Microsoft YaHei UI", 12, "bold"), bg=PANEL, fg=FG,
            anchor="w", justify="left",
        )
        value.grid(row=row, column=1, sticky="w", padx=(0, 12), pady=4)
        return value

    # ---------- 视频显示（只在 Tk 主线程调用） ----------
    def _set_video_status(self, text, bg, fg):
        current = (text, bg, fg)
        if current == self.video_status_shown:
            return
        self.video_status_shown = current
        self.video_status.configure(text=text, bg=bg, fg=fg)

    def _set_placeholder(self, text):
        """清掉旧画面并显示占位文字，绝不把旧帧当实时画面。"""
        if self.video_image_item is not None:
            self.video_canvas.delete(self.video_image_item)
            self.video_image_item = None
            self.video_photo = None
            self.video_shown_id = -1
        if self.video_text_item is None:
            self.video_text_item = self.video_canvas.create_text(
                VIDEO_W // 2, VIDEO_H // 2, text=text, fill=MUTED,
                font=("Microsoft YaHei UI", 14, "bold"),
                width=VIDEO_W - 120, justify="center",
            )
        else:
            self.video_canvas.itemconfigure(self.video_text_item, text=text)

    def update_video(self, now):
        receiver = self.video
        if receiver is None:
            return
        # 先取 id 再取帧：后台若在两者之间换帧，下一次最多重复显示一帧，不会跳过新帧
        frame_id = receiver.frame_id
        image = receiver.frame
        live = (
            receiver.connected
            and image is not None
            and now - receiver.last_frame_at <= VIDEO_STALE_S
        )
        if not live:
            if self.video_image_item is not None or self.video_text_item is None:
                self._set_placeholder("视频未连接（重连中）")
            self._set_video_status("视频：未连接（重连中）", RED, "white")
            return

        if frame_id != self.video_shown_id:
            if image is None:  # 取帧瞬间后台刚断开
                return
            new_photo = False
            try:
                if self.video_photo is None:
                    photo = ImageTk.PhotoImage(image, master=self.root)
                    new_photo = True
                else:
                    # 原地 paste，避免每帧新建 Tk 图片对象（Tk 主线程最大开销之一）
                    photo = self.video_photo
                    photo.paste(image)
            except Exception:
                try:
                    photo = ImageTk.PhotoImage(image, master=self.root)
                    new_photo = True
                except (RuntimeError, tk.TclError):
                    return
            if self.video_text_item is not None:
                self.video_canvas.delete(self.video_text_item)
                self.video_text_item = None
            if self.video_image_item is None:
                self.video_image_item = self.video_canvas.create_image(
                    VIDEO_W // 2, VIDEO_H // 2, image=photo, anchor="center"
                )
            elif new_photo:
                self.video_canvas.itemconfigure(self.video_image_item, image=photo)
            self.video_photo = photo  # 保持引用，供 Tk 使用
            self.video_shown_id = frame_id

        self._set_video_status(
            "视频：已连接 %dx%d %.1f fps" % (receiver.width, receiver.height, receiver.fps),
            GREEN,
            "white",
        )

    # ---------- 网络 ----------
    def send_packet(self, now=None):
        if now is None:
            now = time.monotonic()
        client_ms = int(now * 1000.0)
        packet = {
            "magic": MAGIC,
            "version": VERSION,
            "seq": self.seq,
            "client_ms": client_ms,
            "up": "up" in self.pressed,
            "down": "down" in self.pressed,
            "left": "left" in self.pressed,
            "right": "right" in self.pressed,
        }
        if self.token:
            packet["token"] = self.token
        if self.camera_send:
            # 用户调整过之后粘性携带；未调整过不发，减少包体/避免覆盖车端
            packet["exposure"] = int(self.exposure)
            packet["gain"] = int(self.gain)
        if now < self.probe_until:
            packet["auto_exposure_probe"] = True  # 只在按 3 后的窗口内出现，不发明 false
        try:
            self.sock.sendto(
                json.dumps(packet, separators=(",", ":")).encode("utf-8"), (self.host, self.port)
            )
            self.seq += 1
        except OSError:
            pass

    def send_stop_burst(self):
        self.pressed.clear()
        for _ in range(3):
            self.send_packet()

    def poll_telemetry(self, now):
        for _ in range(64):
            try:
                data, _addr = self.sock.recvfrom(4096)
            except BlockingIOError:
                return
            except OSError:
                return
            try:
                packet = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, ValueError):
                continue
            if not isinstance(packet, dict):
                continue
            version = packet.get("version")
            if packet.get("magic") != MAGIC or isinstance(version, bool) or version != VERSION:
                continue
            if packet.get("ok") is not True:
                continue
            motor = packet.get("motor")
            steering = packet.get("steering")
            client_ms = packet.get("client_ms")
            deadman = packet.get("deadman")
            if isinstance(motor, bool) or not isinstance(motor, int):
                continue
            if isinstance(steering, bool) or not isinstance(steering, int):
                continue
            if isinstance(client_ms, bool) or not isinstance(client_ms, int):
                continue
            if not isinstance(deadman, bool):
                continue
            if self.token and packet.get("token") != self.token:
                continue
            now_ms = int(now * 1000.0)
            age_ms = _int_field(packet, "age_ms")
            if age_ms is None or age_ms < 0 or age_ms > 10000:
                age_ms = 0
            rtt = now_ms - client_ms - age_ms
            if 0 <= rtt <= 10000:
                if self.rtt_ms is None:
                    self.rtt_ms = float(rtt)
                else:
                    self.rtt_ms = self.rtt_ms * 0.7 + rtt * 0.3
            self._update_camera_telemetry(packet, now)
            self.telemetry = packet
            self.last_rx = now

    def _update_camera_telemetry(self, packet, now):
        exposure = _int_field(packet, "exposure")
        gain = _int_field(packet, "gain")
        exp_min = _int_field(packet, "exposure_min")
        exp_max = _int_field(packet, "exposure_max")
        gain_min = _int_field(packet, "gain_min")
        gain_max = _int_field(packet, "gain_max")
        auto = packet.get("exposure_auto")
        probe = packet.get("exposure_probe")
        if (
            exposure is None
            or gain is None
            or exp_min is None
            or exp_max is None
            or gain_min is None
            or gain_max is None
            or not isinstance(auto, bool)
            or not isinstance(probe, bool)
            or exp_min > exp_max
            or gain_min > gain_max
        ):
            self.camera_available = False
            self.camera_probe = False
            return
        self.camera_available = True
        self.exposure_auto = auto
        self.exposure_min, self.exposure_max = exp_min, exp_max
        self.gain_min, self.gain_max = gain_min, gain_max
        if probe and not self.camera_probe:
            self.num_held.clear()  # 拟合期间不接受按键调整，结束后也不自动补发
        self.camera_probe = probe
        if self.camera_probe:
            return
        # 5G RTT 大时，松开按键后的遥测可能还是旧值；宽限至少覆盖一个往返 + 遥测周期
        grace = max(CAMERA_SYNC_GRACE_S, 2.0 * (self.rtt_ms or 0.0) / 1000.0 + 0.2)
        if self.num_held or now - self.camera_touched_at <= grace:
            return
        # 用户没在调、也不在拟合：以车端实际值为准（含拟合结果/驱动回读量化）
        self.exposure = int(_clamp(exposure, exp_min, exp_max))
        self.gain = int(_clamp(gain, gain_min, gain_max))

    # ---------- 事件 ----------
    def _camera_ready(self):
        return self.video_enabled and self.camera_available and not self.camera_probe

    def _adjust_camera(self, field, direction, step, now=None):
        if now is None:
            now = time.monotonic()
        if field == "exposure":
            self.exposure = int(
                _clamp(self.exposure + direction * step, self.exposure_min, self.exposure_max)
            )
        else:
            self.gain = int(_clamp(self.gain + direction * step, self.gain_min, self.gain_max))
        self.camera_send = True
        self.camera_touched_at = now

    def _repeat_numeric(self, now):
        for keysym, state in list(self.num_held.items()):
            if now - state["pressed_at"] > NUM_HOLD_MAX_S:
                del self.num_held[keysym]  # KeyRelease 丢失时兜底（含数字键 3）
                continue
            field = state["field"]
            if field is None:
                continue
            if now < state["next_at"]:
                continue
            if not self._camera_ready():
                state["next_at"] = now + 0.1
                continue
            step = 1
            if field == "exposure" and now - state["pressed_at"] >= EXPOSURE_FAST_AFTER_S:
                step = EXPOSURE_FAST_STEP
            self._adjust_camera(field, state["direction"], step, now)
            hz = EXPOSURE_REPEAT_HZ if field == "exposure" else GAIN_REPEAT_HZ
            state["next_at"] = now + 1.0 / hz

    def on_key_press(self, event):
        keysym = event.keysym
        if keysym == AUTO_EXPOSURE_KEY:
            if keysym in self.num_held:
                return "break"
            self.num_held.clear()
            self.num_held[keysym] = {
                "field": None,
                "direction": 0,
                "pressed_at": time.monotonic(),
                "next_at": 0.0,
            }
            if self._camera_ready():
                self.probe_until = time.monotonic() + AUTO_PROBE_S
            return "break"
        if keysym in NUMERIC_KEYS:
            if keysym in self.num_held:
                return "break"  # 忽略系统自动重复，按住由 _repeat_numeric 控制
            # 同一时刻只允许一个数字调节键，避免某个 KeyRelease 丢失后串扰
            self.num_held.clear()
            field, direction = NUMERIC_KEYS[keysym]
            now = time.monotonic()
            self.num_held[keysym] = {
                "field": field,
                "direction": direction,
                "pressed_at": now,
                "next_at": now + NUM_REPEAT_DELAY_S,
            }
            if self._camera_ready():
                self._adjust_camera(field, direction, 1, now)
            return "break"

        name = KEYMAP.get(keysym)
        if name is None:
            return None
        if name in self.pressed:
            return "break"  # 忽略系统自动重复
        self.pressed.add(name)
        return "break"

    def on_key_release(self, event):
        keysym = event.keysym
        if keysym in self.num_held:
            del self.num_held[keysym]
            return "break"
        name = KEYMAP.get(keysym)
        if name is None:
            return None
        self.pressed.discard(name)
        return "break"

    def on_focus_out(self, _event):
        if self.closed:
            return
        self.pressed.clear()
        self.num_held.clear()
        self.probe_until = 0.0
        self.send_packet()
        self.update_ui(time.monotonic())

    def on_video_click(self, _event):
        # 点画面不抢键盘焦点：焦点还给窗口，方向键继续可用
        self.root.focus_force()
        return "break"

    def on_escape(self, _event):
        self.quit_app()

    def quit_app(self):
        if self.closed:
            return
        self.closed = True
        for attr in ("tick_after", "video_after"):
            after_id = getattr(self, attr)
            if after_id is not None:
                try:
                    self.root.after_cancel(after_id)
                except tk.TclError:
                    pass
                setattr(self, attr, None)
        self.send_stop_burst()
        if self.video is not None:
            self.video.stop()
        try:
            self.sock.close()
        except OSError:
            pass
        self.root.destroy()

    # ---------- 主循环 ----------
    def tick(self):
        if self.closed:
            return
        try:
            now = time.monotonic()
            self.poll_telemetry(now)
            self._repeat_numeric(now)
            if now - self.last_tx >= 1.0 / SEND_HZ:
                self.send_packet(now)
                self.last_tx = now
            self.update_ui(now)
        finally:
            # UI 异常不能让发送/遥测循环停摆
            if not self.closed:
                self.tick_after = self.root.after(10, self.tick)

    def video_tick(self):
        """图传显示独立于按键/遥测 tick，避免渲染拖慢 UDP 发送。"""
        if self.closed:
            return
        try:
            self.update_video(time.monotonic())
        finally:
            if not self.closed:
                self.video_after = self.root.after(VIDEO_REFRESH_MS, self.video_tick)

    def update_ui(self, now):
        up = "up" in self.pressed
        down = "down" in self.pressed
        left = "left" in self.pressed
        right = "right" in self.pressed
        self.keys_value.configure(
            text="上 %s   下 %s\n左 %s   右 %s"
            % ("按下" if up else "松开", "按下" if down else "松开", "按下" if left else "松开", "按下" if right else "松开")
        )
        self.command_value.configure(text=self._command_text())

        connected = self.last_rx is not None and now - self.last_rx <= LINK_TIMEOUT_S
        if connected:
            rtt = "%d ms" % round(self.rtt_ms) if self.rtt_ms is not None else "--"
            self.link_label.configure(text="链路：已连接    RTT %s" % rtt, bg=GREEN)
        else:
            if self.last_rx is None:
                detail = "未收到遥测"
            else:
                detail = "最后遥测 %.1f s 前" % (now - self.last_rx)
            self.link_label.configure(text="链路：未连接（%s）" % detail, bg=RED)

        telemetry = self.telemetry
        if telemetry is not None:
            suffix = "" if connected else "（最后值）"
            self.motor_value.configure(text="%d%s" % (telemetry["motor"], suffix))
            self.steer_value.configure(text="%d%s" % (telemetry["steering"], suffix))
            self.rtt_value.configure(
                text=("%d ms" % round(self.rtt_ms)) if connected and self.rtt_ms is not None else "--"
            )
        else:
            self.motor_value.configure(text="--")
            self.steer_value.configure(text="--")
            self.rtt_value.configure(text="--")

        if not self.video_enabled:
            self.exposure_value.configure(text="--（图传禁用）")
            self.gain_value.configure(text="--（图传禁用）")
        elif not self.camera_available:
            self.exposure_value.configure(text="--（等待遥测）")
            self.gain_value.configure(text="--（等待遥测）")
        elif self.camera_probe:
            self.exposure_value.configure(text="自动曝光中...")
            self.gain_value.configure(text="%d（4/5 调）" % self.gain)
        else:
            auto = "（自动）" if self.exposure_auto else ""
            self.exposure_value.configure(
                text="%d（%.1f ms，1/2 调）%s" % (self.exposure, self.exposure / 10.0, auto)
            )
            self.gain_value.configure(text="%d（4/5 调）" % self.gain)

        if not connected:
            self.deadman_label.configure(
                text="车端状态未知：链路中断，按 300 ms 断连保护车端应已停车", bg=ORANGE, fg="white"
            )
        elif telemetry is not None and telemetry.get("deadman", False):
            self.deadman_label.configure(
                text="车端 DEADMAN：300 ms 未收到有效包，已回 motor=10000 / steering=71",
                bg=RED,
                fg="white",
            )
        else:
            self.deadman_label.configure(text="断连保护：正常", bg=PANEL, fg=FG)

    def _command_text(self):
        up = "up" in self.pressed
        down = "down" in self.pressed
        left = "left" in self.pressed
        right = "right" in self.pressed
        if up and not down:
            motor = "前进"
        elif down and not up:
            motor = "后退"
        else:
            motor = "停车"
        if left and not right:
            steer = "左转"
        elif right and not left:
            steer = "右转"
        else:
            steer = "回中"
        return motor + " / " + steer

    def run(self):
        self.root.mainloop()


def build_arg_parser():
    parser = argparse.ArgumentParser(description="XT-NetRC 5G 遥控电脑端（方向键 -> UDP 按键状态）")
    parser.add_argument("--host", default="127.0.0.1", help="车端 IP（默认 127.0.0.1，防止误控真车）")
    parser.add_argument("--port", type=int, default=5005, help="车端 UDP 端口（默认 5005）")
    parser.add_argument("--video-port", type=int, default=5006, help="车端图传 TCP 端口（默认 5006）")
    parser.add_argument("--no-video", action="store_true", help="不连接图传，只发按键（不需要 Pillow）")
    parser.add_argument(
        "--token",
        default=DEFAULT_TOKEN,
        help="防串扰令牌，默认 %s（与车端 config.json 一致）；不是加密，两端必须相同" % DEFAULT_TOKEN,
    )
    return parser


def main(argv=None):
    args = build_arg_parser().parse_args(argv)
    if args.port < 1 or args.port > 65535:
        print("端口必须在 1~65535", flush=True)
        return 2
    if args.video_port < 1 or args.video_port > 65535:
        print("图传端口必须在 1~65535", flush=True)
        return 2
    if args.video_port == args.port:
        print("图传端口不能等于控制端口（%d）" % args.port, flush=True)
        return 2
    if not args.no_video and Image is None:
        print(
            "缺少 Pillow：请用 conda 5Gcar 环境运行；"
            "如缺失，执行 conda run -n 5Gcar python -m pip install pillow",
            flush=True,
        )
        return 2
    print(
        "电脑端遥控启动：目标 %s:%d，token %s"
        % (args.host, args.port, "已设置" if args.token else "未设置（车端真机模式要求非空 token）"),
        flush=True,
    )
    if args.no_video:
        print("图传：已禁用（--no-video）", flush=True)
    else:
        print("图传：目标 %s:%d（TCP，Pillow 解码）" % (args.host, args.video_port), flush=True)
    client = RemoteClient(args.host, args.port, args.token, args.video_port, not args.no_video)
    client.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
