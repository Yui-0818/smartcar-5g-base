#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""车端遥控服务端：接收电脑端的按键状态，在车端做斜坡与限位，回传遥测 + 摄像头图传。

与自主程序完全独立：本文件不读取、不检查、不修改 core 自主程序，也不与其同时运行。
--dry-run 不 import pigpio，可在 Windows 上验证协议和斜坡；真机模式通过 pigpio
连接 pigpiod 驱动 GPIO 12（转向）和 GPIO 13（电调）。

图传用循迹同一颗 XWF USB 相机（640x480 / ~30 fps / MJPG / 手动曝光 / 自动白平衡），
只做 JPEG 编码不做任何图像处理，走独立 TCP 端口（默认 5006）。采集、发送和自动曝光
拟合各一个 daemon 线程，只保留最新一帧，不排队积压；控制循环只在曝光值变化时写
V4L2（缓存 fd），不参与采集/编码/发送。
退出时先写中性，再释放摄像头并恢复本次图传设置前的 V4L2 曝光/增益/白平衡值
（在 OpenCV 打开设备后读取；循迹启动会自行写曝光/增益）。
cv2 在打开摄像头时才懒加载，--dry-run 默认不启用视频因此不依赖 cv2。

退出（正常结束 / Ctrl+C / SIGTERM / SIGHUP / SIGQUIT）都会写中性 10000/71 并关闭
pigpio。车端推荐用 run_remote.sh 启动，它保证退出后 pigpiod 也已停止。
"""

import argparse
import json
import math
import os
import queue
import signal
import socket
import struct
import sys
import threading
import time
from pathlib import Path

MAGIC = "rc2026"
VERSION = 1
PACKET_SIZE = 4096
TELEMETRY_INTERVAL_S = 0.1

# V4L2 控制项：曝光值单位 100 µs（exposure_time_absolute=300 即 30 ms）。
# 本相机只支持 auto_exposure=3（光圈优先/自动曝光），不支持 0；自动模式回读不到
# 实际曝光值，所以图传默认手动曝光，由客户端 1/2 调、3 做一次亮度拟合。
V4L2_CID_EXPOSURE_AUTO = 0x009A0901  # 1 = 手动，3 = 光圈优先（自动）
V4L2_CID_EXPOSURE_ABSOLUTE = 0x009A0902  # 单位 100 µs
V4L2_CID_EXPOSURE_AUTO_PRIORITY = 0x009A0903  # 0 = 固定帧率，1 = 允许动态降帧
V4L2_CID_AUTO_WHITE_BALANCE = 0x0098090C  # 1 = 开
V4L2_CID_GAIN = 0x00980913  # 0..63
VIDIOC_G_CTRL = 0xC008561B
VIDIOC_S_CTRL = 0xC008561C
V4L2_CTRL_STRUCT = "Ii"  # struct v4l2_control { __u32 id; __s32 value; }
V4L2_CTRL_NAMES = {
    V4L2_CID_EXPOSURE_AUTO: "曝光模式",
    V4L2_CID_EXPOSURE_ABSOLUTE: "曝光时间",
    V4L2_CID_EXPOSURE_AUTO_PRIORITY: "曝光优先帧率",
    V4L2_CID_AUTO_WHITE_BALANCE: "自动白平衡",
    V4L2_CID_GAIN: "增益",
}


class AsyncLogger(object):
    """有界队列 + 独立写线程：控制循环/图传线程的日志绝不阻塞在 stdout/SSH pty 上。

    队列满时丢弃日志，绝不让日志反压影响 50 Hz 控制或 deadman。
    """

    def __init__(self, maxsize=200):
        self.queue = queue.Queue(maxsize=maxsize)
        self.thread = threading.Thread(target=self._run, name="rc-log", daemon=True)
        self.thread.start()

    def log(self, message):
        try:
            self.queue.put_nowait(message)
        except queue.Full:
            pass

    def _run(self):
        while True:
            message = self.queue.get()
            try:
                print(message, flush=True)
            except Exception:
                pass


LOGGER = AsyncLogger()


class ConfigError(Exception):
    pass


class ActuatorError(Exception):
    pass


class VideoError(Exception):
    pass


def _field(obj, name, path):
    if not isinstance(obj, dict):
        raise ConfigError("%s 必须是 JSON 对象" % path)
    if name not in obj:
        raise ConfigError("缺少配置字段: %s" % path)
    return obj[name]


def _int_field(obj, name, path, low, high):
    value = _field(obj, name, path)
    if isinstance(value, bool) or not isinstance(value, int):
        raise ConfigError("%s 必须是整数" % path)
    if value < low or value > high:
        raise ConfigError("%s 必须在 %d~%d，当前 %d" % (path, low, high, value))
    return value


def _float_field(obj, name, path, low, high, low_exclusive=False):
    value = _field(obj, name, path)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError("%s 必须是数字" % path)
    value = float(value)
    if not math.isfinite(value):
        raise ConfigError("%s 必须是有限数值" % path)
    if low_exclusive:
        if not (low < value <= high):
            raise ConfigError("%s 必须在 %g~%g 之间且大于 %g，当前 %g" % (path, low, high, low, value))
    elif value < low or value > high:
        raise ConfigError("%s 必须在 %g~%g，当前 %g" % (path, low, high, value))
    return value


def _bool_field(obj, name, path):
    value = _field(obj, name, path)
    if not isinstance(value, bool):
        raise ConfigError("%s 必须是布尔值 true/false" % path)
    return value


class Config(object):
    """加载后的配置。构造时完成全部校验，非法值直接报错。"""

    def __init__(self, raw):
        if not isinstance(raw, dict):
            raise ConfigError("配置文件顶层必须是 JSON 对象")
        gpio = _field(raw, "gpio", "gpio")
        steer = _field(raw, "steering", "steering")
        motor = _field(raw, "motor", "motor")
        control = _field(raw, "control", "control")
        network = _field(raw, "network", "network")

        self.steering_gpio = _int_field(gpio, "steering", "gpio.steering", 0, 27)
        self.motor_gpio = _int_field(gpio, "motor", "gpio.motor", 0, 27)
        if self.steering_gpio != 12 or self.motor_gpio != 13:
            raise ConfigError("gpio 必须为 steering=12、motor=13（本车硬件定义）")

        self.steer_frequency_hz = _int_field(steer, "frequency_hz", "steering.frequency_hz", 1, 1000)
        self.steer_range = _int_field(steer, "range", "steering.range", 2, 65535)
        self.steer_min = _int_field(steer, "min_pwm", "steering.min_pwm", 0, self.steer_range)
        self.steer_center = _int_field(steer, "center_pwm", "steering.center_pwm", 0, self.steer_range)
        self.steer_max = _int_field(steer, "max_pwm", "steering.max_pwm", 0, self.steer_range)
        if self.steer_frequency_hz != 50 or self.steer_range != 1000:
            raise ConfigError("steering 必须为 50 Hz / range 1000（本车硬件定义）")
        if not (self.steer_min < self.steer_center < self.steer_max):
            raise ConfigError("steering 必须满足 min_pwm < center_pwm < max_pwm")
        if self.steer_min < 60 or self.steer_max > 85:
            raise ConfigError("steering PWM 必须在硬件包络 60~85 内（只能收紧，不能放宽）")

        self.motor_frequency_hz = _int_field(motor, "frequency_hz", "motor.frequency_hz", 1, 1000)
        self.motor_range = _int_field(motor, "range", "motor.range", 2, 65535)
        self.motor_neutral = _int_field(motor, "neutral_pwm", "motor.neutral_pwm", 0, self.motor_range)
        self.motor_forward_start = _int_field(motor, "forward_start_pwm", "motor.forward_start_pwm", 0, self.motor_range)
        self.motor_forward_max = _int_field(motor, "forward_max_pwm", "motor.forward_max_pwm", 0, self.motor_range)
        self.motor_reverse_start = _int_field(motor, "reverse_start_pwm", "motor.reverse_start_pwm", 0, self.motor_range)
        self.motor_reverse_limit = _int_field(motor, "reverse_limit_pwm", "motor.reverse_limit_pwm", 0, self.motor_range)
        if self.motor_frequency_hz != 200 or self.motor_range != 40000:
            raise ConfigError("motor 必须为 200 Hz / range 40000（本车硬件定义）")
        if not (self.motor_reverse_limit < self.motor_reverse_start < self.motor_neutral):
            raise ConfigError("motor 必须满足 reverse_limit_pwm < reverse_start_pwm < neutral_pwm")
        if not (self.motor_neutral < self.motor_forward_start <= self.motor_forward_max):
            raise ConfigError("motor 必须满足 neutral_pwm < forward_start_pwm <= forward_max_pwm")
        if self.motor_reverse_limit < 7800 or self.motor_forward_max > 12800:
            raise ConfigError("motor PWM 必须在硬件包络 7800~12800 内（只能收紧，不能放宽）")

        self.max_steer_deg = _float_field(control, "max_steer_deg", "control.max_steer_deg", 1.0, 90.0)
        self.steer_rate_deg_s = _float_field(control, "steer_rate_deg_s", "control.steer_rate_deg_s", 0.0, 1000.0, low_exclusive=True)
        self.steer_center_rate_deg_s = _float_field(control, "steer_center_rate_deg_s", "control.steer_center_rate_deg_s", 0.0, 1000.0, low_exclusive=True)
        self.motor_up_rate = _float_field(control, "motor_up_rate", "control.motor_up_rate", 0.0, 100000.0, low_exclusive=True)
        self.motor_down_rate = _float_field(control, "motor_down_rate", "control.motor_down_rate", 0.0, 100000.0, low_exclusive=True)
        self.motor_return_rate = _float_field(control, "motor_return_rate", "control.motor_return_rate", 0.0, 1000000.0, low_exclusive=True)
        self.loop_hz = _int_field(control, "loop_hz", "control.loop_hz", 10, 200)
        self.deadman_ms = _int_field(control, "deadman_ms", "control.deadman_ms", 50, 2000)

        self.bind = _field(network, "bind", "network.bind")
        if not isinstance(self.bind, str) or not self.bind:
            raise ConfigError("network.bind 必须是非空字符串")
        self.port = _int_field(network, "port", "network.port", 1, 65535)
        self.token = _field(network, "token", "network.token")
        if not isinstance(self.token, str):
            raise ConfigError("network.token 必须是字符串")

        video = _field(raw, "video", "video")
        self.video_enabled = _bool_field(video, "enabled", "video.enabled")
        self.video_device = _field(video, "device", "video.device")
        if not isinstance(self.video_device, str) or not self.video_device.strip():
            raise ConfigError("video.device 必须是非空字符串（V4L2 by-id 设备路径）")
        self.video_width = _int_field(video, "width", "video.width", 160, 3840)
        self.video_height = _int_field(video, "height", "video.height", 160, 3840)
        self.video_fps = _int_field(video, "fps", "video.fps", 1, 120)
        self.video_jpeg_quality = _int_field(video, "jpeg_quality", "video.jpeg_quality", 1, 95)
        self.video_bind = _field(video, "bind", "video.bind")
        if not isinstance(self.video_bind, str) or not self.video_bind:
            raise ConfigError("video.bind 必须是非空字符串")
        self.video_port = _int_field(video, "port", "video.port", 1, 65535)
        if self.video_port == self.port:
            raise ConfigError(
                "video.port 不能等于 network.port（%d 已被 UDP 控制占用）" % self.port
            )
        self.video_auto_exposure = _bool_field(video, "auto_exposure", "video.auto_exposure")
        self.video_auto_white_balance = _bool_field(
            video, "auto_white_balance", "video.auto_white_balance"
        )
        self.video_exposure_min = _int_field(
            video, "exposure_min", "video.exposure_min", 1, 5000
        )
        self.video_exposure_max = _int_field(
            video, "exposure_max", "video.exposure_max", 1, 5000
        )
        self.video_gain_min = _int_field(video, "gain_min", "video.gain_min", 0, 63)
        self.video_gain_max = _int_field(video, "gain_max", "video.gain_max", 0, 63)
        if self.video_exposure_min > self.video_exposure_max:
            raise ConfigError("video 必须满足 exposure_min <= exposure_max")
        if self.video_gain_min > self.video_gain_max:
            raise ConfigError("video 必须满足 gain_min <= gain_max")
        self.video_exposure = _int_field(
            video, "exposure", "video.exposure", self.video_exposure_min, self.video_exposure_max
        )
        self.video_gain = _int_field(
            video, "gain", "video.gain", self.video_gain_min, self.video_gain_max
        )


def load_config(path):
    try:
        with open(path, "r", encoding="utf-8") as handle:
            raw = json.load(handle)
    except OSError as exc:
        raise ConfigError("无法读取配置文件 %s: %s" % (path, exc))
    except ValueError as exc:
        raise ConfigError("配置文件不是合法 JSON: %s" % (exc))
    return Config(raw)


def apply_overrides(cfg, args):
    if args.bind is not None:
        if not args.bind:
            raise ConfigError("--bind 不能为空")
        cfg.bind = args.bind
        cfg.video_bind = args.bind  # 收紧控制口时不要漏掉图传
    if args.video_bind is not None:
        if not args.video_bind:
            raise ConfigError("--video-bind 不能为空")
        cfg.video_bind = args.video_bind
    if args.port is not None:
        if args.port < 1 or args.port > 65535:
            raise ConfigError("--port 必须在 1~65535")
        cfg.port = args.port
    if args.token is not None:
        cfg.token = args.token
    if args.video_port is not None:
        if args.video_port < 1 or args.video_port > 65535:
            raise ConfigError("--video-port 必须在 1~65535")
        cfg.video_port = args.video_port
    if args.video_device is not None:
        if not args.video_device.strip():
            raise ConfigError("--video-device 不能为空")
        cfg.video_device = args.video_device
    if cfg.video_port == cfg.port:
        raise ConfigError("video.port 不能等于控制端口 %d（UDP 控制已占用）" % cfg.port)


def resolve_video_enabled(cfg, args):
    """CLI 显式 --video/--no-video 优先；否则 dry-run 默认关闭、真机默认按配置。"""
    if args.video is not None:
        return args.video
    if args.dry_run:
        return False
    return cfg.video_enabled


def local_ipv4_addresses():
    addresses = []
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect(("8.8.8.8", 80))
        addresses.append(probe.getsockname()[0])
    except OSError:
        pass
    finally:
        probe.close()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip not in addresses:
                addresses.append(ip)
    except OSError:
        pass
    return addresses or ["(未找到 IPv4)"]


class DryRunActuator(object):
    """不访问任何硬件，写入直接丢弃。"""

    def write(self, motor_pwm, steering_pwm):
        pass

    def close(self):
        pass


class PigpioActuator(object):
    def __init__(self, cfg, verbose=False):
        try:
            import pigpio  # 真机依赖，dry-run 不导入
        except ImportError:
            raise ActuatorError(
                "无法 import pigpio：真机模式需要先安装 python3-pigpio 并启动 pigpiod；"
                "Windows 上请使用 --dry-run"
            )
        self.pigpio = pigpio
        self.cfg = cfg
        self.pi = pigpio.pi()
        if not self.pi.connected:
            raise ActuatorError("无法连接 pigpiod：请先启动 pigpiod（run_remote.sh 会自动启动）")
        self.closed = False
        try:
            steer_freq, steer_real_range = self._configure(
                cfg.steering_gpio, cfg.steer_frequency_hz, cfg.steer_range
            )
            motor_freq, motor_real_range = self._configure(
                cfg.motor_gpio, cfg.motor_frequency_hz, cfg.motor_range
            )
            self.write(cfg.motor_neutral, cfg.steer_center)
        except Exception:
            try:
                self.pi.stop()
            except Exception:
                pass
            raise
        if verbose:
            # real range 是该频率下的硬件分辨率（50 Hz 约 4000、200 Hz 约 1000），
            # 与配置 range 不同是正常的；配置是否生效由 get_PWM_range 校验。
            print(
                "pigpio 实际配置: 转向 GPIO%d %d Hz, range 配置 %d / real range %d；"
                "电调 GPIO%d %d Hz, range 配置 %d / real range %d"
                % (
                    cfg.steering_gpio,
                    steer_freq,
                    cfg.steer_range,
                    steer_real_range,
                    cfg.motor_gpio,
                    motor_freq,
                    cfg.motor_range,
                    motor_real_range,
                ),
                flush=True,
            )

    def _configure(self, gpio, frequency_hz, pwm_range):
        mode_rc = self.pi.set_mode(gpio, self.pigpio.OUTPUT)
        if mode_rc < 0:
            raise ActuatorError(
                "设置 GPIO%d 为 OUTPUT 失败（pigpio 返回 %s）；GPIO 不会输出 PWM，已按启动失败退出"
                % (gpio, mode_rc)
            )
        actual_freq = self.pi.set_PWM_frequency(gpio, frequency_hz)
        if actual_freq != frequency_hz:
            raise ActuatorError(
                "设置 GPIO%d PWM 频率 %d Hz 失败（pigpio 实际返回 %s Hz）。"
                "频率必须精确等于请求值，请停下排查" % (gpio, frequency_hz, actual_freq)
            )
        # set_PWM_range 返回的是 real range（该频率下的硬件分辨率），不是配置值；
        # 返回 <0 才是设置失败。
        real_range = self.pi.set_PWM_range(gpio, pwm_range)
        if real_range < 0:
            raise ActuatorError(
                "设置 GPIO%d PWM range %d 失败（pigpio 返回 %s）" % (gpio, pwm_range, real_range)
            )
        # 配置是否真正生效要用 get_PWM_range 查询：它应等于请求的 range
        configured_range = self.pi.get_PWM_range(gpio)
        if configured_range != pwm_range:
            raise ActuatorError(
                "GPIO%d PWM range 配置未生效：请求 %d，get_PWM_range 返回 %s"
                % (gpio, pwm_range, configured_range)
            )
        return actual_freq, real_range

    def write(self, motor_pwm, steering_pwm):
        rc_motor = self.pi.set_PWM_dutycycle(self.cfg.motor_gpio, motor_pwm)
        rc_steer = self.pi.set_PWM_dutycycle(self.cfg.steering_gpio, steering_pwm)
        if rc_motor < 0 or rc_steer < 0:
            raise ActuatorError("写 PWM 失败: motor rc=%s steering rc=%s" % (rc_motor, rc_steer))

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            self.write(self.cfg.motor_neutral, self.cfg.steer_center)
            time.sleep(0.1)  # 让电调/舵机至少收到几个中性脉冲再断开 pigpio
        finally:
            try:
                self.pi.stop()
            except Exception:
                pass


class V4L2AutoControls(object):
    """V4L2 手动曝光/增益 + 自动白平衡，支持运行时调节，退出时恢复。

    曝光值单位 100 µs（300 = 30 ms）。自动曝光模式保留给 auto_exposure=true，
    但本相机在自动模式回读不到实际曝光值，默认使用手动模式。
    设置前先读值并保存（只保存第一次，重开摄像头时不覆盖），退出时尽力恢复，
    避免给循迹程序留下本次的手动曝光/增益。设置失败/驱动不支持只打印警告，不阻止图传。
    非 Linux 平台不碰 ioctl（Windows 上没有 V4L2）。
    """

    def __init__(
        self,
        device,
        auto_exposure,
        auto_white_balance,
        exposure,
        gain,
        exposure_min,
        exposure_max,
        gain_min,
        gain_max,
        log,
    ):
        self.device = device
        self.auto_exposure = bool(auto_exposure)
        self.auto_white_balance = bool(auto_white_balance)
        self.manual_exposure = int(exposure)
        self.manual_gain = int(gain)
        self.exposure_min = int(exposure_min)
        self.exposure_max = int(exposure_max)
        self.gain_min = int(gain_min)
        self.gain_max = int(gain_max)
        self.log = log
        self.saved = {}  # cid -> 本次设置前读到的值
        self.logged_once = False
        self.disabled = False  # restore 开始后禁止并发的写入
        self.lock = threading.Lock()
        self.fd = None  # 运行时调节复用同一个 V4L2 fd，避免按住按键时反复 open
        self.fcntl = None
        self.warn_at = {}  # cid -> 最近一次警告时间，避免失效 fd 刷屏

    def _targets(self):
        targets = []
        if self.auto_exposure:
            # 本相机只支持 3（光圈优先/自动曝光），写 0 会被设备拒绝
            targets.append((V4L2_CID_EXPOSURE_AUTO, 3))
            targets.append((V4L2_CID_EXPOSURE_AUTO_PRIORITY, 0))
        else:
            targets.append((V4L2_CID_EXPOSURE_AUTO, 1))
            targets.append((V4L2_CID_EXPOSURE_ABSOLUTE, self.manual_exposure))
            targets.append((V4L2_CID_GAIN, self.manual_gain))
        if self.auto_white_balance:
            targets.append((V4L2_CID_AUTO_WHITE_BALANCE, 1))
        return targets

    @staticmethod
    def _get_ctrl(fd, fcntl, cid):
        try:
            buf = fcntl.ioctl(fd, VIDIOC_G_CTRL, struct.pack(V4L2_CTRL_STRUCT, cid, 0))
        except (OSError, IOError, TypeError):
            return None
        try:
            _, value = struct.unpack(V4L2_CTRL_STRUCT, buf)
        except struct.error:
            return None
        return int(value)

    @staticmethod
    def _set_ctrl(fd, fcntl, cid, value):
        try:
            fcntl.ioctl(fd, VIDIOC_S_CTRL, struct.pack(V4L2_CTRL_STRUCT, cid, int(value)))
        except (OSError, IOError):
            return False
        return True

    def _ensure_device(self):
        if self.fd is not None:
            return self.fd, self.fcntl
        try:
            import fcntl
        except ImportError:
            self.log("[VIDEO] 警告: 当前 Python 缺少 fcntl，跳过 V4L2 曝光/白平衡")
            return None, None
        try:
            self.fd = os.open(self.device, os.O_RDWR | os.O_NONBLOCK)
            self.fcntl = fcntl
        except OSError as exc:
            self.log("[VIDEO] 警告: 无法打开 %s 写 V4L2 控制: %s" % (self.device, exc))
            self.fd = None
            self.fcntl = None
            return None, None
        return self.fd, self.fcntl

    def _close_device(self):
        fd = self.fd
        self.fd = None
        self.fcntl = None
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass

    def invalidate(self):
        """相机释放/重开前作废旧 fd；USB 重枚举后旧 fd 会一直 ENODEV。"""
        with self.lock:
            self._close_device()

    def _warn(self, cid, message, quiet):
        if quiet:
            return
        now = time.monotonic()
        if now - self.warn_at.get(cid, -100.0) < 5.0:
            return
        self.warn_at[cid] = now
        self.log(message)

    def _write_targets(self, fd, fcntl, targets, quiet):
        supported = 0
        wrote = 0
        for cid, value in targets:
            if self.disabled:
                return False
            name = V4L2_CTRL_NAMES.get(cid, "cid=0x%08X" % cid)
            old = self._get_ctrl(fd, fcntl, cid)
            if old is None:
                self._warn(
                    cid,
                    "[VIDEO] 警告: 摄像头不支持 %s（0x%08X），跳过" % (name, cid),
                    quiet,
                )
                continue
            supported += 1
            if cid not in self.saved:
                self.saved[cid] = old
            if self._set_ctrl(fd, fcntl, cid, value):
                wrote += 1
                if not quiet:
                    self.log(
                        "[VIDEO] V4L2 %s 设为 %d（设置前值 %d，退出时恢复）"
                        % (name, value, self.saved[cid])
                    )
            else:
                self._warn(
                    cid,
                    "[VIDEO] 警告: 设置 %s=%d 失败（驱动可能不支持）" % (name, value),
                    quiet,
                )
        # 所有控制项都读不到 = fd 已失效（USB 重枚举/设备错误），必须让上层重开
        return supported > 0 and wrote > 0

    def apply(self, quiet=False):
        with self.lock:
            if self.disabled:
                return
            if not sys.platform.startswith("linux"):
                if not quiet:
                    self.log("[VIDEO] 非 Linux 平台，跳过 V4L2 曝光/白平衡设置")
                self.logged_once = True
                return
            targets = self._targets()
            if not targets:
                return
            fd, fcntl = self._ensure_device()
            if fd is None:
                return
            ok = self._write_targets(fd, fcntl, targets, quiet)
            if not ok:
                self.log("[VIDEO] 警告: V4L2 曝光/白平衡写入失败（fd 失效或驱动拒绝），已作废缓存 fd")
                self._close_device()
            self.logged_once = True

    def get_manual(self):
        with self.lock:
            return self.manual_exposure, self.manual_gain, self.auto_exposure

    def set_manual(self, exposure, gain, quiet=False):
        """运行时切手动曝光并写入；失败时保留请求值，摄像头重开时会再应用。"""
        exposure = max(self.exposure_min, min(self.exposure_max, int(exposure)))
        gain = max(self.gain_min, min(self.gain_max, int(gain)))
        with self.lock:
            self.auto_exposure = False
            self.manual_exposure = exposure
            self.manual_gain = gain
            if self.disabled:
                return False
            if not sys.platform.startswith("linux"):
                return True
            fd, fcntl = self._ensure_device()
            if fd is None:
                return False
            targets = [
                (V4L2_CID_EXPOSURE_AUTO, 1),
                (V4L2_CID_EXPOSURE_ABSOLUTE, self.manual_exposure),
                (V4L2_CID_GAIN, self.manual_gain),
            ]
            if self.auto_white_balance:
                targets.append((V4L2_CID_AUTO_WHITE_BALANCE, 1))
            ok = self._write_targets(fd, fcntl, targets, quiet)
            if not ok:
                self._close_device()  # fd 失效/全部失败：下次 set_manual 会重新 open
                return False
            actual = self._get_ctrl(fd, fcntl, V4L2_CID_EXPOSURE_ABSOLUTE)
            if actual is not None:
                self.manual_exposure = actual
            actual_gain = self._get_ctrl(fd, fcntl, V4L2_CID_GAIN)
            if actual_gain is not None:
                self.manual_gain = actual_gain
            return True

    def set_auto(self):
        """一键自动曝光探测用：临时切自动模式。"""
        with self.lock:
            if self.disabled:
                return False
            self.auto_exposure = True
            if not sys.platform.startswith("linux"):
                return True
            fd, fcntl = self._ensure_device()
            if fd is None:
                return False
            targets = [
                (V4L2_CID_EXPOSURE_AUTO, 3),
                (V4L2_CID_EXPOSURE_AUTO_PRIORITY, 0),
            ]
            if self.auto_white_balance:
                targets.append((V4L2_CID_AUTO_WHITE_BALANCE, 1))
            ok = self._write_targets(fd, fcntl, targets, True)
            if not ok:
                self._close_device()
            return ok

    def restore(self):
        with self.lock:
            self.disabled = True
            try:
                if not self.saved or not sys.platform.startswith("linux"):
                    return
                fd, fcntl = self._ensure_device()
                if fd is None:
                    return
                saved_auto = self.saved.get(V4L2_CID_EXPOSURE_AUTO)
                for cid, value in list(self.saved.items()):
                    if cid == V4L2_CID_EXPOSURE_ABSOLUTE and saved_auto in (0, 3):
                        continue  # 恢复成自动曝光后该控件是 inactive，写不进去
                    name = V4L2_CTRL_NAMES.get(cid, "cid=0x%08X" % cid)
                    current = self._get_ctrl(fd, fcntl, cid)
                    if current == value:
                        continue
                    if self._set_ctrl(fd, fcntl, cid, value):
                        self.log("[VIDEO] 已恢复 %s 的设置前值 %d" % (name, value))
                    else:
                        self.log("[VIDEO] 警告: 恢复 %s 的设置前值 %d 失败" % (name, value))
            finally:
                self.saved = {}
                self._close_device()


class VideoStream(object):
    """循迹同一颗 XWF USB 相机的 MJPG 图传（640x480 / ~30 fps，不做图像处理）。

    线程隔离：采集线程只负责 cap.read()（无客户端时连编码都不做），发送线程只负责
    TCP 推最新一帧，自动拟合线程只在收到按键 3 时临时切自动曝光；单槽覆盖旧帧，
    绝不排队积压。控制循环只在曝光值变化时调用 set_exposure（缓存 fd 的 V4L2
    ioctl），不参与采集/编码/发送，所以图传卡住、重连、重开摄像头都不会阻塞 50 Hz。
    读帧连续失败 3 次后释放摄像头并每 1 s 重试重开，重开时重新应用当前手动曝光/
    白平衡（V4L2AutoControls 只保存最初的旧值）。
    """

    JOIN_BUDGET_S = 1.2  # 采集/网络线程合计等待上限，留出 run_remote.sh 的 2 s 窗口
    REOPEN_INTERVAL_S = 1.0
    TOKEN_MAX_BYTES = 128
    TOKEN_TIMEOUT_S = 2.0
    SEND_TIMEOUT_S = 1.0
    REPORT_INTERVAL_S = 5.0
    PROBE_AUTO_SETTLE_S = 0.8
    PROBE_MANUAL_SETTLE_S = 0.35
    PROBE_TARGET_LUMA = 110.0
    PROBE_MAX_EXPOSURE = 300  # 30 ms；自动拟合不超过此值，保持约 30 fps

    def __init__(self, cfg, verbose=False):
        self.cfg = cfg
        self.verbose = verbose
        self.cv2 = None
        self.capture = None
        self.listener = None
        self.client_conn = None
        self.client_active = False
        self.capture_thread = None
        self.net_thread = None
        self.stop_event = threading.Event()
        self.slot_condition = threading.Condition()
        self.slot = None
        self.slot_seq = 0
        self.slot_time = 0.0
        self.encode_ms = 0.0
        self.send_age_ms = 0.0
        self.frame_kb = 0.0
        self.closed = False
        self.captured = 0
        self.sent = 0
        self.clients = 0
        self.token_failed = 0
        self.encode_failures = 0
        self.send_errors = 0
        self._reopen_log_at = 0.0
        self.probe_lock = threading.Lock()
        self.probe_active = False
        self.probe_requested = False
        self.probe_stop = threading.Event()
        self.probe_wake = threading.Event()
        self.probe_frame_condition = threading.Condition()
        self.probe_luma = None
        self.probe_luma_seq = 0
        self.probe_thread = None
        self.controls = V4L2AutoControls(
            cfg.video_device,
            cfg.video_auto_exposure,
            cfg.video_auto_white_balance,
            cfg.video_exposure,
            cfg.video_gain,
            cfg.video_exposure_min,
            cfg.video_exposure_max,
            cfg.video_gain_min,
            cfg.video_gain_max,
            self.log,
        )

    # ---------- 日志 ----------
    @staticmethod
    def _stamp():
        now = time.time()
        return time.strftime("%H:%M:%S", time.localtime(now)) + (".%03d" % int((now % 1.0) * 1000.0))

    def log(self, message):
        LOGGER.log("[%s] %s" % (self._stamp(), message))

    # ---------- 曝光 ----------
    def set_exposure(self, exposure, gain):
        return self.controls.set_manual(exposure, gain)

    def get_exposure(self):
        """返回 (曝光值, 增益, 是否自动曝光)。"""
        return self.controls.get_manual()

    def request_auto_exposure(self):
        with self.probe_lock:
            if self.probe_active:
                return False
            self.probe_requested = True
        self.probe_wake.set()
        return True

    # ---------- 摄像头 ----------
    @staticmethod
    def _load_cv2():
        try:
            import cv2  # 懒加载：--dry-run 默认不开视频，不依赖 cv2
        except ImportError:
            raise VideoError(
                "无法 import cv2：车端需要 python3-opencv（sudo apt install python3-opencv），"
                "摄像头图传不可用"
            )
        except Exception as exc:
            raise VideoError("import cv2 失败: %s" % exc)
        return cv2

    def _open_capture(self):
        """打开摄像头、写参数、读第一帧验证分辨率，并应用当前 V4L2 曝光/白平衡。"""
        cfg = self.cfg
        cv2 = self.cv2
        api = cv2.CAP_V4L2 if sys.platform.startswith("linux") else cv2.CAP_ANY
        cap = None
        # 相机重开/USB 重枚举后旧 fd 已失效，先作废；apply 会重新 open
        self.controls.invalidate()
        try:
            cap = cv2.VideoCapture(cfg.video_device, api)
            if not cap.isOpened():
                raise VideoError(
                    "无法打开摄像头 %s（api=%d）：确认 by-id 链接存在、循迹程序已退出且没有其它进程占用"
                    % (cfg.video_device, api)
                )
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc("M", "J", "P", "G"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.video_width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.video_height)
            cap.set(cv2.CAP_PROP_FPS, cfg.video_fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 4)  # 必须 >=4，否则驱动降到 15 fps
            # 驱动在 open 时会把曝光/白平衡重置成默认值，先写回手动曝光/增益再读首帧；
            # 重开时 quiet=True，旧值只在第一次保存。
            # 退出过程中不要覆盖 close() 正在恢复的旧值。
            if not self.stop_event.is_set():
                self.controls.apply(quiet=self.controls.logged_once)
            ok, frame = cap.read()
            if not ok or frame is None:
                raise VideoError(
                    "摄像头已打开但读不到首帧（%s）：检查 USB 供电/线缆，必要时重新插拔"
                    % cfg.video_device
                )
            height, width = frame.shape[0], frame.shape[1]
            if width != cfg.video_width or height != cfg.video_height:
                raise VideoError(
                    "摄像头实际分辨率 %dx%d 与配置 %dx%d 不符：绝不缩放冒充标定画面，"
                    "请改 video.width/height 或换设备"
                    % (width, height, cfg.video_width, cfg.video_height)
                )
            fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
            actual_fps = float(cap.get(cv2.CAP_PROP_FPS))
            code = "".join(
                chr((fourcc >> (8 * index)) & 0xFF) if 32 <= ((fourcc >> (8 * index)) & 0xFF) < 127 else "?"
                for index in range(4)
            )
            self.log(
                "[VIDEO] 摄像头已打开: 实际 %dx%d fps=%.2f fourcc=%s convert_rgb=%.0f（请求 %dx%d@%d MJPG）"
                % (
                    width,
                    height,
                    actual_fps,
                    code,
                    cap.get(cv2.CAP_PROP_CONVERT_RGB),
                    cfg.video_width,
                    cfg.video_height,
                    cfg.video_fps,
                )
            )
            if actual_fps < cfg.video_fps * 0.8:
                self.log(
                    "[VIDEO] 警告: 实际帧率 %.1f 低于请求 %d，检查曝光/光照/USB 带宽"
                    % (actual_fps, cfg.video_fps)
                )
            return cap
        except Exception as exc:
            if cap is not None:
                try:
                    cap.release()
                except Exception:
                    pass
            if isinstance(exc, VideoError):
                raise
            raise VideoError("打开摄像头/首帧异常: %s" % exc)

    def _release_capture(self):
        cap = self.capture
        self.capture = None
        if cap is None:
            return
        try:
            cap.release()
        except Exception as exc:
            self.log("[VIDEO] 释放摄像头抛异常: %s" % exc)

    def _try_reopen(self):
        try:
            self.capture = self._open_capture()
            return True
        except VideoError as exc:
            now = time.monotonic()
            if now - self._reopen_log_at >= 10.0:
                self._reopen_log_at = now
                self.log(
                    "[VIDEO] 重开摄像头失败（每 %.0f s 重试，服务与控制继续）: %s"
                    % (self.REOPEN_INTERVAL_S, exc)
                )
        except Exception as exc:
            now = time.monotonic()
            if now - self._reopen_log_at >= 10.0:
                self._reopen_log_at = now
                self.log("[VIDEO] 重开摄像头抛异常（每 %.0f s 重试）: %s" % (self.REOPEN_INTERVAL_S, exc))
        time.sleep(self.REOPEN_INTERVAL_S)
        return False

    def _encode_and_publish(self, frame):
        cv2 = self.cv2
        encode_at = time.monotonic()
        try:
            ok, buf = cv2.imencode(
                ".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), int(self.cfg.video_jpeg_quality)]
            )
        except Exception as exc:
            self.encode_failures += 1
            if self.encode_failures <= 3:
                self.log("[VIDEO] JPEG 编码抛异常: %s" % exc)
            return
        if not ok or buf is None:
            self.encode_failures += 1
            if self.encode_failures <= 3:
                self.log("[VIDEO] JPEG 编码返回失败（imencode）")
            return
        encoded_at = time.monotonic()
        elapsed = (encoded_at - encode_at) * 1000.0
        self.encode_ms = elapsed if self.encode_ms <= 0.0 else self.encode_ms * 0.8 + elapsed * 0.2
        payload = buf.tobytes()
        with self.slot_condition:  # 单槽：旧帧直接覆盖丢弃
            self.slot = payload
            self.slot_time = encoded_at
            self.slot_seq += 1
            self.slot_condition.notify_all()  # 发送线程立即醒来，不轮询等待

    def _sample_luma(self, samples=3, timeout=0.3):
        values = []
        deadline = time.monotonic() + timeout
        last_seq = -1
        while (
            len(values) < samples
            and time.monotonic() < deadline
            and not self.probe_stop.is_set()
            and not self.stop_event.is_set()
        ):
            with self.probe_frame_condition:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    break
                self.probe_frame_condition.wait(min(0.1, remaining))
                if self.probe_luma is None or self.probe_luma_seq == last_seq:
                    continue
                last_seq = self.probe_luma_seq
                values.append(self.probe_luma)
        if not values:
            return None
        return sum(values) / len(values)

    def _run_auto_exposure_probe(self):
        exposure, gain, _ = self.controls.get_manual()
        self.log("[VIDEO] 开始自动曝光拟合：当前曝光 %d 增益 %d" % (exposure, gain))
        if not self.controls.set_auto():
            self.log("[VIDEO] 警告: 切自动曝光失败，保留手动参数")
            return
        time.sleep(self.PROBE_AUTO_SETTLE_S)
        auto_luma = self._sample_luma()
        if self.probe_stop.is_set() or self.stop_event.is_set():
            return
        if auto_luma is None:
            self.controls.set_manual(exposure, gain, quiet=True)
            self.log("[VIDEO] 警告: 自动曝光拟合失败（拿不到画面亮度），保留手动参数")
            return
        target = max(20.0, min(235.0, auto_luma))
        if not self.controls.set_manual(exposure, gain, quiet=True):
            self.log("[VIDEO] 警告: 切回手动曝光失败")
            return
        time.sleep(self.PROBE_MANUAL_SETTLE_S)

        best = None
        current = exposure
        fit_max = max(
            self.controls.exposure_min, min(self.controls.exposure_max, self.PROBE_MAX_EXPOSURE)
        )
        for _ in range(3):
            luma = self._sample_luma()
            if luma is None:
                break
            error = abs(luma - target)
            if best is None or error < best[0]:
                best = (error, current, gain)
            if error <= 8.0:
                break
            ratio = target / max(luma, 1.0)
            new_exposure = int(round(current * ratio))
            new_exposure = max(self.controls.exposure_min, min(fit_max, new_exposure))
            if new_exposure == current:
                break
            current = new_exposure
            self.controls.set_manual(current, gain, quiet=True)
            time.sleep(self.PROBE_MANUAL_SETTLE_S)

        if best is None:
            self.controls.set_manual(exposure, gain, quiet=True)
            self.log("[VIDEO] 警告: 自动曝光拟合没有有效采样，保留手动参数")
            return
        final_exposure = max(self.controls.exposure_min, min(fit_max, best[1]))
        self.controls.set_manual(final_exposure, best[2], quiet=True)
        self.log(
            "[VIDEO] 自动曝光拟合完成：曝光 %d 增益 %d（自动画面亮度 %.0f，上限 %d）"
            % (final_exposure, best[2], target, fit_max)
        )

    def _probe_loop(self):
        while not self.probe_stop.is_set():
            if not self.probe_wake.wait(0.5):
                continue
            self.probe_wake.clear()
            with self.probe_lock:
                if not self.probe_requested or self.probe_active:
                    continue
                self.probe_requested = False
                self.probe_active = True
            try:
                self._run_auto_exposure_probe()
            except Exception as exc:
                self.log("[VIDEO] 自动曝光拟合异常: %s" % exc)
            finally:
                # 拟合中途失败也必须回到手动模式，不能把自动曝光留给循迹/驾驶
                try:
                    exposure, gain, auto = self.controls.get_manual()
                    if auto:
                        self.controls.set_manual(exposure, gain, quiet=True)
                except Exception as exc:
                    self.log("[VIDEO] 警告: 拟合结束恢复手动曝光失败: %s" % exc)
                with self.probe_lock:
                    self.probe_active = False
                if not self.stop_event.is_set():
                    exposure, gain, _ = self.controls.get_manual()
                    self.log("[VIDEO] 自动曝光拟合结束：曝光 %d 增益 %d" % (exposure, gain))

    def _capture_loop(self):
        failures = 0
        frames = 0
        last_report = time.monotonic()
        while not self.stop_event.is_set():
            cap = self.capture
            if cap is None:
                self._try_reopen()
                continue
            error = None
            frame = None
            try:
                ok, frame = cap.read()
            except Exception as exc:
                ok, error = False, str(exc)
            if not ok or frame is None:
                failures += 1
                if failures >= 3:
                    self.log(
                        "[VIDEO] 连续 3 次读帧失败（最后一次: %s），释放摄像头，每 %.0f s 重试重开"
                        % (error or "read() 返回 False", self.REOPEN_INTERVAL_S)
                    )
                    self._release_capture()  # 与 read 同一线程，release 安全
                    failures = 0
                else:
                    time.sleep(0.02)
                continue
            failures = 0
            self.captured += 1
            frames += 1
            if self.probe_active:
                try:
                    luma = float(frame.mean())  # 仅自动曝光拟合期间采样，不参与图传
                except Exception:
                    luma = None
                if luma is not None:
                    with self.probe_frame_condition:
                        self.probe_luma = luma
                        self.probe_luma_seq += 1
                        self.probe_frame_condition.notify_all()
            if self.client_active:
                self._encode_and_publish(frame)
            if self.verbose:
                now = time.monotonic()
                if now - last_report >= self.REPORT_INTERVAL_S:
                    self.log(
                        "[VIDEO] 采集 %.1f fps（累计 %d 帧，客户端 %s，编码失败 %d，编码 %.1f ms）"
                        % (
                            frames / (now - last_report),
                            self.captured,
                            "已连接" if self.client_active else "无",
                            self.encode_failures,
                            self.encode_ms,
                        )
                    )
                    last_report = now
                    frames = 0

    # ---------- TCP 图传 ----------
    def _read_token(self, conn):
        """2 s 内读一行 token（UTF-8，\\n 结尾，≤128 字节）；超时/断开/非法返回 None。"""
        deadline = time.monotonic() + self.TOKEN_TIMEOUT_S
        buffer = b""
        while b"\n" not in buffer:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return None
            if len(buffer) >= self.TOKEN_MAX_BYTES:
                return None
            try:
                conn.settimeout(min(0.5, remaining))
                # 逐字节读到换行，避免把 token 行之后同一 recv 里的数据吃掉
                chunk = conn.recv(1)
            except socket.timeout:
                continue
            except OSError:
                return None
            if not chunk:
                return None
            buffer += chunk
        try:
            return buffer.split(b"\n", 1)[0].decode("utf-8").strip()
        except UnicodeDecodeError:
            return None

    def _clear_slot(self):
        with self.slot_condition:
            self.slot = None

    def _stream(self, conn, addr_text):
        last_seq = 0
        frames = 0
        last_report = time.monotonic()
        while not self.stop_event.is_set():
            with self.slot_condition:
                while not self.stop_event.is_set() and (
                    self.slot is None or self.slot_seq == last_seq
                ):
                    self.slot_condition.wait(0.5)
                if self.stop_event.is_set():
                    return
                payload = self.slot
                frame_time = self.slot_time
                last_seq = self.slot_seq
            header = struct.pack(">I", len(payload))
            try:
                # 一次 sendall 发完头+帧，避免 Nagle/半包拖延迟；超时防慢链路积压
                conn.sendall(header + payload)
            except socket.timeout:
                self.send_errors += 1
                self.log("[VIDEO] 发送超时 %.1f s（链路太慢），断开 %s" % (self.SEND_TIMEOUT_S, addr_text))
                return
            except OSError as exc:
                self.send_errors += 1
                self.log("[VIDEO] 发送失败，断开 %s: %s" % (addr_text, exc))
                return
            now = time.monotonic()
            self.frame_kb = len(payload) / 1024.0
            if frame_time > 0.0:
                age = (now - frame_time) * 1000.0
                self.send_age_ms = age if self.send_age_ms <= 0.0 else self.send_age_ms * 0.8 + age * 0.2
            self.sent += 1
            frames += 1
            if self.verbose:
                if now - last_report >= self.REPORT_INTERVAL_S:
                    self.log(
                        "[VIDEO] 发送 %.1f fps（累计 %d 帧，客户端 %s，编码后排队 %.1f ms，帧 %.1f KB）"
                        % (frames / (now - last_report), self.sent, addr_text, self.send_age_ms, self.frame_kb)
                    )
                    last_report = now
                    frames = 0

    def _serve_client(self, conn, addr):
        addr_text = "%s:%d" % (addr[0], addr[1])
        self.clients += 1
        self.log("[VIDEO] 客户端连接 %s" % addr_text)
        try:
            conn.settimeout(self.SEND_TIMEOUT_S)
            token = self._read_token(conn)
            if token is None:
                self.log("[VIDEO] 未收到令牌行，断开 %s" % addr_text)
                return
            if self.cfg.token and token != self.cfg.token:
                self.token_failed += 1
                self.log("[VIDEO] 令牌校验失败，断开 %s" % addr_text)
                return
            try:
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass
            conn.settimeout(self.SEND_TIMEOUT_S)
            self._clear_slot()
            self.client_conn = conn
            self.client_active = True
            self.log(
                "[VIDEO] 开始发送到 %s（token %s，JPEG 质量 %d）"
                % (addr_text, "已校验" if self.cfg.token else "未设置", self.cfg.video_jpeg_quality)
            )
            self._stream(conn, addr_text)
        except OSError as exc:
            self.log("[VIDEO] 客户端 %s 处理异常: %s" % (addr_text, exc))
        finally:
            self.client_active = False
            if self.client_conn is conn:
                self.client_conn = None
            self._clear_slot()
            try:
                conn.close()
            except OSError:
                pass
            self.log("[VIDEO] 客户端断开 %s（累计发送 %d 帧）" % (addr_text, self.sent))

    def _net_loop(self):
        while not self.stop_event.is_set():
            listener = self.listener
            if listener is None:
                break
            try:
                conn, addr = listener.accept()
            except socket.timeout:
                continue
            except OSError:
                if self.stop_event.is_set():
                    break
                time.sleep(0.1)
                continue
            try:
                self._serve_client(conn, addr)
            except Exception as exc:
                self.log("[VIDEO] 客户端处理抛异常: %s" % exc)
                try:
                    conn.close()
                except OSError:
                    pass

    # ---------- 生命周期 ----------
    def start(self):
        self.cv2 = self._load_cv2()
        try:
            self.capture = self._open_capture()
            listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                listener.bind((self.cfg.video_bind, self.cfg.video_port))
            except OSError as exc:
                try:
                    listener.close()
                except OSError:
                    pass
                raise VideoError(
                    "图传 TCP 端口 %s:%d 绑定失败: %s"
                    % (self.cfg.video_bind, self.cfg.video_port, exc)
                )
            listener.listen(1)
            listener.settimeout(0.2)
            self.listener = listener
            self.log(
                "[VIDEO] 图传服务监听 %s:%d（一次一个客户端，4 字节大端长度 + JPEG）"
                % (self.cfg.video_bind, self.cfg.video_port)
            )
            self.net_thread = threading.Thread(target=self._net_loop, name="video-net")
            self.net_thread.daemon = True
            self.capture_thread = threading.Thread(target=self._capture_loop, name="video-capture")
            self.capture_thread.daemon = True
            self.probe_thread = threading.Thread(target=self._probe_loop, name="video-probe")
            self.probe_thread.daemon = True
            self.net_thread.start()
            self.capture_thread.start()
            self.probe_thread.start()
        except Exception as exc:
            self.stop_event.set()
            self.probe_stop.set()
            self.probe_wake.set()
            started = time.monotonic()
            joined = self._join(self.capture_thread, started)
            self._join(self.net_thread, started)
            if joined:
                self._release_capture()
            self._close_sockets()
            # 启动中途失败也要把已改的自动曝光/白平衡恢复，不给循迹留残余
            try:
                self.controls.restore()
            except Exception as restore_exc:
                self.log("[VIDEO] 启动失败恢复 V4L2 控制抛异常: %s" % restore_exc)
            if isinstance(exc, VideoError):
                raise
            raise VideoError("图传启动异常: %s" % exc)

    def _close_client(self):
        conn = self.client_conn
        self.client_conn = None
        if conn is None:
            return
        try:
            conn.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            conn.close()
        except OSError:
            pass

    def _close_sockets(self):
        self._close_client()
        listener = self.listener
        self.listener = None
        if listener is not None:
            try:
                listener.close()
            except OSError:
                pass

    def _join(self, thread, started):
        if thread is None or thread.ident is None:
            return True  # 线程没创建/没启动，join 会抛 RuntimeError
        remaining = self.JOIN_BUDGET_S - (time.monotonic() - started)
        if remaining > 0.0:
            thread.join(remaining)
        return not thread.is_alive()

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.stop_event.set()
        self.probe_stop.set()
        self.probe_wake.set()
        with self.slot_condition:
            self.slot_condition.notify_all()  # 唤醒等待新帧的发送线程
        self.client_active = False
        self._close_sockets()
        started = time.monotonic()
        capture_joined = self._join(self.capture_thread, started)
        self._join(self.net_thread, started)
        if capture_joined:
            self._release_capture()
        else:
            # 采集线程卡在 read() 里：从主线程 release 同一个 VideoCapture 可能直接崩溃，
            # 这里不碰它，留给进程退出由内核回收（必须赶在 run_remote.sh 的 2 s 窗口内）。
            self.log(
                "[VIDEO] 警告: 采集线程 %.1f s 内未退出，不强行释放摄像头，交由进程退出回收"
                % self.JOIN_BUDGET_S
            )
        self._close_sockets()
        if capture_joined:
            try:
                self.controls.restore()  # 尽力恢复本次设置前的自动曝光/自动白平衡
            except Exception as exc:
                self.log("[VIDEO] 恢复 V4L2 控制抛异常: %s" % exc)
        else:
            self.log("[VIDEO] 采集线程未退出，跳过 V4L2 设置前值恢复（循迹启动会自行写曝光/增益）")
        if self.captured or self.sent or self.clients:
            self.log(
                "[VIDEO] 图传已关闭: 采集 %d 帧, 发送 %d 帧, 客户端 %d 个, 令牌失败 %d 次"
                % (self.captured, self.sent, self.clients, self.token_failed)
            )


class RemoteControlServer(object):
    def __init__(self, cfg, actuator, verbose):
        self.cfg = cfg
        self.actuator = actuator
        self.verbose = verbose
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((cfg.bind, cfg.port))
        self.sock.setblocking(False)

        self.motor = float(cfg.motor_neutral)
        self.steer_deg = 0.0
        self.written = None
        self.deadman = False
        self.running = True
        self.shutdown_done = False
        self.last_packet = None  # (seq, client_ms, up, down, left, right, exposure, gain, probe)
        self.last_packet_time = None
        self.client_addr = None
        self.last_telemetry = 0.0
        self.last_report = 0.0
        self.logged_keys = None
        self.stop_signal = None
        self.video = None
        self.last_exposure_cmd = None
        self.last_exposure_log = 0.0
        self.last_probe_request = False
        self.invalid = {"json": 0, "protocol": 0, "token": 0, "exposure": 0}

    # ---------- 日志 ----------
    @staticmethod
    def _stamp():
        now = time.time()
        return time.strftime("%H:%M:%S", time.localtime(now)) + (".%03d" % int((now % 1.0) * 1000.0))

    def log(self, message):
        LOGGER.log("[%s] %s" % (self._stamp(), message))

    # ---------- 网络 ----------
    def _parse_packet(self, data):
        try:
            pkt = json.loads(data.decode("utf-8"))
        except (UnicodeDecodeError, ValueError, RecursionError):
            return None, "json"
        if not isinstance(pkt, dict):
            return None, "json"
        version = pkt.get("version")
        if pkt.get("magic") != MAGIC or isinstance(version, bool) or version != VERSION:
            return None, "protocol"
        if self.cfg.token and pkt.get("token") != self.cfg.token:
            return None, "token"
        seq = pkt.get("seq")
        client_ms = pkt.get("client_ms")
        if isinstance(seq, bool) or not isinstance(seq, int) or seq < 0:
            return None, "protocol"
        if isinstance(client_ms, bool) or not isinstance(client_ms, int):
            return None, "protocol"
        values = []
        for name in ("up", "down", "left", "right"):
            value = pkt.get(name)
            if not isinstance(value, bool):
                return None, "protocol"
            values.append(value)
        exposure = pkt.get("exposure")
        gain = pkt.get("gain")
        if exposure is not None or gain is not None:
            valid = (
                not isinstance(exposure, bool)
                and not isinstance(gain, bool)
                and isinstance(exposure, int)
                and isinstance(gain, int)
                and self.cfg.video_exposure_min <= exposure <= self.cfg.video_exposure_max
                and self.cfg.video_gain_min <= gain <= self.cfg.video_gain_max
            )
            if valid:
                values.extend((exposure, gain))
            else:
                # 曝光字段坏了不能连累按键包，否则会误触发 deadman
                self.invalid["exposure"] += 1
                values.extend((None, None))
        else:
            values.extend((None, None))
        probe = pkt.get("auto_exposure_probe", False)
        if not isinstance(probe, bool):
            probe = False
        values.append(probe)
        return (seq, client_ms) + tuple(values), None

    def _receive_packets(self, now):
        for _ in range(256):
            try:
                data, addr = self.sock.recvfrom(PACKET_SIZE)
            except BlockingIOError:
                return
            except OSError:
                return
            packet, reason = self._parse_packet(data)
            if packet is None:
                # 畸形包只计数，不刷新 deadman、不改变控制目标
                self.invalid[reason] += 1
                continue
            self.last_packet = packet
            self.last_packet_time = now
            self.client_addr = addr

    def _send_telemetry(self, now):
        if self.client_addr is None:
            return
        if now - self.last_telemetry < TELEMETRY_INTERVAL_S:
            return
        self.last_telemetry = now
        packet = self.last_packet
        age_ms = 0
        if self.last_packet_time is not None:
            age_ms = max(0, int((now - self.last_packet_time) * 1000.0))
        payload = {
            "magic": MAGIC,
            "version": VERSION,
            "seq": packet[0] if packet else 0,
            "client_ms": packet[1] if packet else 0,
            "age_ms": age_ms,
            "ok": True,
            "motor": self.written[0],
            "steering": self.written[1],
            "deadman": bool(self.deadman),
        }
        if self.video is not None:
            exposure, gain, exposure_auto = self.video.get_exposure()
            payload.update(
                {
                    "exposure": exposure,
                    "gain": gain,
                    "exposure_auto": bool(exposure_auto),
                    "exposure_min": self.cfg.video_exposure_min,
                    "exposure_max": self.cfg.video_exposure_max,
                    "gain_min": self.cfg.video_gain_min,
                    "gain_max": self.cfg.video_gain_max,
                    "exposure_probe": bool(self.video.probe_active),
                }
            )
        if self.cfg.token:
            payload["token"] = self.cfg.token  # 防止同网段伪造遥测把“链路”点绿
        try:
            self.sock.sendto(json.dumps(payload, separators=(",", ":")).encode("utf-8"), self.client_addr)
        except OSError:
            pass

    # ---------- 控制 ----------
    @staticmethod
    def _approach(current, target, max_delta):
        if max_delta <= 0.0:
            return current
        if current < target:
            return min(target, current + max_delta)
        if current > target:
            return max(target, current - max_delta)
        return current

    def _step_motor(self, mode, dt):
        cfg = self.cfg
        neutral = float(cfg.motor_neutral)
        if mode == "forward":
            if self.motor < neutral:
                self.motor = self._approach(self.motor, neutral, cfg.motor_return_rate * dt)
            elif self.motor < cfg.motor_forward_start:
                self.motor = float(cfg.motor_forward_start)
            else:
                self.motor = min(float(cfg.motor_forward_max), self.motor + cfg.motor_up_rate * dt)
        elif mode == "reverse":
            if self.motor > neutral:
                self.motor = self._approach(self.motor, neutral, cfg.motor_return_rate * dt)
            elif self.motor > cfg.motor_reverse_start:
                self.motor = float(cfg.motor_reverse_start)
            else:
                self.motor = max(float(cfg.motor_reverse_limit), self.motor - cfg.motor_down_rate * dt)
        else:
            self.motor = self._approach(self.motor, neutral, cfg.motor_return_rate * dt)

    def _step_steering(self, target_deg, dt):
        cfg = self.cfg
        if target_deg == 0.0:
            rate = cfg.steer_center_rate_deg_s
        elif self.steer_deg != 0.0 and (self.steer_deg > 0.0) != (target_deg > 0.0):
            # 反打先按回中速率过零，避免瞬时满舵反向
            rate = cfg.steer_center_rate_deg_s
        else:
            rate = cfg.steer_rate_deg_s
        self.steer_deg = self._approach(self.steer_deg, target_deg, rate * dt)
        if abs(self.steer_deg) < 1e-9:
            self.steer_deg = 0.0

    def _steering_pwm(self):
        cfg = self.cfg
        if self.steer_deg >= 0.0:
            pwm = cfg.steer_center + (self.steer_deg / cfg.max_steer_deg) * (cfg.steer_max - cfg.steer_center)
        else:
            pwm = cfg.steer_center + (self.steer_deg / cfg.max_steer_deg) * (cfg.steer_center - cfg.steer_min)
        pwm = int(round(pwm))
        return max(cfg.steer_min, min(cfg.steer_max, pwm))

    def _write_outputs(self, force=False):
        cfg = self.cfg
        motor_pwm = int(round(self.motor))
        motor_pwm = max(cfg.motor_reverse_limit, min(cfg.motor_forward_max, motor_pwm))
        steering_pwm = self._steering_pwm()
        if force or (motor_pwm, steering_pwm) != self.written:
            self.actuator.write(motor_pwm, steering_pwm)
            self.written = (motor_pwm, steering_pwm)

    @staticmethod
    def _keys_desc(keys):
        up, down, left, right = keys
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
        return motor + "/" + steer

    def _log_keys(self, keys):
        if keys == self.logged_keys:
            return
        self.logged_keys = keys
        self.log(
            "[KEYS] up=%d down=%d left=%d right=%d -> %s"
            % (int(keys[0]), int(keys[1]), int(keys[2]), int(keys[3]), self._keys_desc(keys))
        )

    def _control_tick(self, packet, dt):
        up, down, left, right = packet[2], packet[3], packet[4], packet[5]
        keys = (up, down, left, right)
        self._log_keys(keys)
        if up and not down:
            motor_mode = "forward"
        elif down and not up:
            motor_mode = "reverse"
        else:
            motor_mode = "stop"
        if left and not right:
            steer_target = self.cfg.max_steer_deg
        elif right and not left:
            steer_target = -self.cfg.max_steer_deg
        else:
            steer_target = 0.0
        self._step_motor(motor_mode, dt)
        self._step_steering(steer_target, dt)

    def _handle_exposure(self, packet):
        if self.video is None:
            return
        if packet[8] and not self.last_probe_request:
            self.video.request_auto_exposure()
        self.last_probe_request = packet[8]
        self._apply_exposure(packet)

    def _apply_exposure(self, packet):
        exposure, gain = packet[6], packet[7]
        if self.video is None or exposure is None:
            return
        if self.video.probe_active:
            return  # 自动拟合期间不接受手动调整，避免互相覆盖
        if self.last_exposure_cmd == (exposure, gain):
            return
        if self.last_exposure_cmd is None and (exposure, gain) != (
            self.cfg.video_exposure,
            self.cfg.video_gain,
        ):
            self.log(
                "[VIDEO] 客户端曝光覆盖配置默认值：%d/%d -> %d/%d"
                % (self.cfg.video_exposure, self.cfg.video_gain, exposure, gain)
            )
        self.last_exposure_cmd = (exposure, gain)
        write_at = time.monotonic()
        ok = self.video.set_exposure(exposure, gain)
        write_ms = (time.monotonic() - write_at) * 1000.0
        now = time.monotonic()
        if not ok or now - self.last_exposure_log >= 0.25:
            self.last_exposure_log = now
            if ok:
                self.log(
                    "[VIDEO] 手动曝光 %d（%.1f ms）增益 %d，写入 %.1f ms"
                    % (exposure, exposure / 10.0, gain, write_ms)
                )
            else:
                self.log(
                    "[VIDEO] 警告: 设置曝光 %d 增益 %d 失败，重开摄像头时会再应用"
                    % (exposure, gain)
                )

    def _verbose_report(self, now):
        if not self.verbose or now - self.last_report < 0.5:
            return
        self.last_report = now
        self.log(
            "[PWM] motor=%d steering=%d keys=%s deadman=%d"
            % (
                self.written[0],
                self.written[1],
                self._keys_desc(self.logged_keys or (False,) * 4),
                int(self.deadman),
            )
        )
        if any(self.invalid.values()):
            self.log(
                "[DROP] 无效包 json=%d protocol=%d token=%d exposure=%d"
                % (
                    self.invalid["json"],
                    self.invalid["protocol"],
                    self.invalid["token"],
                    self.invalid["exposure"],
                )
            )
            self.invalid = {"json": 0, "protocol": 0, "token": 0, "exposure": 0}

    # ---------- 生命周期 ----------
    def install_signal_handlers(self):
        def handler(signum, frame):
            # 信号处理里不做 I/O：print 可能正持有 stdout 锁，重入会死锁
            self.stop_signal = signum
            self.running = False

        # SIGHUP：SSH/5G 断开时默认直接杀进程、不走 finally；必须接管才能回中性。
        # SIGQUIT 同理；Windows 上没有这些信号，用 getattr 兼容并跳过。
        for name in ("SIGINT", "SIGTERM", "SIGHUP", "SIGQUIT"):
            signum = getattr(signal, name, None)
            if signum is None:
                continue
            try:
                signal.signal(signum, handler)
            except (AttributeError, ValueError, OSError):
                pass

    def run(self):
        cfg = self.cfg
        self.actuator.write(cfg.motor_neutral, cfg.steer_center)
        self.written = (cfg.motor_neutral, cfg.steer_center)
        self.log(
            "开始控制循环: %d Hz, deadman=%d ms, 电机 %d/%d/%d/%d/%d, 转向 %d/%d/%d"
            % (
                cfg.loop_hz,
                cfg.deadman_ms,
                cfg.motor_reverse_limit,
                cfg.motor_reverse_start,
                cfg.motor_neutral,
                cfg.motor_forward_start,
                cfg.motor_forward_max,
                cfg.steer_min,
                cfg.steer_center,
                cfg.steer_max,
            )
        )
        self.log("等待电脑端 UDP 包...")
        nominal_dt = 1.0 / cfg.loop_hz
        last_time = time.monotonic()
        next_tick = last_time
        try:
            while self.running:
                now = time.monotonic()
                dt = min(max(now - last_time, 0.0), 0.1)
                last_time = now
                self._receive_packets(now)
                timed_out = (
                    self.last_packet_time is not None
                    and (now - self.last_packet_time) * 1000.0 > cfg.deadman_ms
                )
                if timed_out:
                    if not self.deadman:
                        self.deadman = True
                        self.log(
                            "[DEADMAN] 超过 %d ms 未收到有效包，电机=%d 转向=%d"
                            % (cfg.deadman_ms, cfg.motor_neutral, cfg.steer_center)
                        )
                        self.logged_keys = None
                    # 断连保护要求立即回中性，不按斜坡
                    self.motor = float(cfg.motor_neutral)
                    self.steer_deg = 0.0
                else:
                    if self.deadman:
                        self.deadman = False
                        self.log("[LINK] 收到有效包，恢复链路")
                    if self.last_packet is not None:
                        self._control_tick(self.last_packet, dt)
                    else:
                        self._step_motor("stop", dt)
                        self._step_steering(0.0, dt)
                self._write_outputs()
                self._send_telemetry(now)
                if not timed_out and self.last_packet is not None:
                    # 先写电机/转向、再碰 V4L2，避免曝光 ioctl 延迟停车输出
                    self._handle_exposure(self.last_packet)
                self._verbose_report(now)

                next_tick += nominal_dt
                delay = next_tick - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                elif delay < -1.0:
                    next_tick = time.monotonic()
        except KeyboardInterrupt:
            self.log("收到 Ctrl+C，准备清理")
        finally:
            if self.stop_signal is not None:
                self.log("收到信号 %d，准备清理" % self.stop_signal)
            self.shutdown()

    def shutdown(self):
        if self.shutdown_done:
            return
        self.shutdown_done = True
        self.running = False
        try:
            self.actuator.write(self.cfg.motor_neutral, self.cfg.steer_center)
            self.written = (self.cfg.motor_neutral, self.cfg.steer_center)
        except Exception as exc:
            self.log("退出清理写中性失败: %s" % exc)
        try:
            self.actuator.close()
        except Exception as exc:
            self.log("关闭执行器失败: %s" % exc)
        try:
            self.sock.close()
        except Exception:
            pass
        self.log("已退出：电机=%d 转向=%d" % (self.cfg.motor_neutral, self.cfg.steer_center))


def print_banner(cfg, args, video_enabled):
    mode = "dry-run（不访问 GPIO，可离线验证协议与斜坡）" if args.dry_run else "真机（pigpio -> GPIO）"
    print("=== XT-NetRC remote_control 车端服务端 ===", flush=True)
    print("模式: %s" % mode, flush=True)
    print("配置: %s" % args.config, flush=True)
    print("绑定: %s:%d（UDP）" % (cfg.bind, cfg.port), flush=True)
    print("本机 IPv4: %s" % ", ".join(local_ipv4_addresses()), flush=True)
    if video_enabled:
        print(
            "图传: %s %dx%d@%d MJPG, JPEG 质量 %d"
            % (cfg.video_device, cfg.video_width, cfg.video_height, cfg.video_fps, cfg.video_jpeg_quality),
            flush=True,
        )
        print(
            "图传: TCP %s:%d, 曝光 %s, 增益 %d, 自动白平衡 %s"
            % (
                cfg.video_bind,
                cfg.video_port,
                "自动" if cfg.video_auto_exposure
                else "%d（%.1f ms，范围 %d~%d）"
                % (
                    cfg.video_exposure,
                    cfg.video_exposure / 10.0,
                    cfg.video_exposure_min,
                    cfg.video_exposure_max,
                ),
                cfg.video_gain,
                "开" if cfg.video_auto_white_balance else "关",
            ),
            flush=True,
        )
    else:
        print("图传: 禁用", flush=True)
    print(
        "令牌: %s"
        % ("已设置（客户端必须一致，仅防串扰，不是加密）" if cfg.token else "未设置（只有 dry-run 允许）"),
        flush=True,
    )
    print(
        "电机: GPIO%d %d Hz range %d 中位 %d 前进 %d~%d 后退 %d~%d"
        % (
            cfg.motor_gpio,
            cfg.motor_frequency_hz,
            cfg.motor_range,
            cfg.motor_neutral,
            cfg.motor_forward_start,
            cfg.motor_forward_max,
            cfg.motor_reverse_limit,
            cfg.motor_reverse_start,
        ),
        flush=True,
    )
    print(
        "转向: GPIO%d %d Hz range %d min/center/max %d/%d/%d；命令 ±%g° 映射到 %d/%d"
        % (
            cfg.steering_gpio,
            cfg.steer_frequency_hz,
            cfg.steer_range,
            cfg.steer_min,
            cfg.steer_center,
            cfg.steer_max,
            cfg.max_steer_deg,
            cfg.steer_max,
            cfg.steer_min,
        ),
        flush=True,
    )
    print(
        "控制: loop %d Hz, deadman %d ms, motor up/down %g/%g per s, return %g per s, steer %g/%g deg/s"
        % (
            cfg.loop_hz,
            cfg.deadman_ms,
            cfg.motor_up_rate,
            cfg.motor_down_rate,
            cfg.motor_return_rate,
            cfg.steer_rate_deg_s,
            cfg.steer_center_rate_deg_s,
        ),
        flush=True,
    )
    if args.dry_run:
        print("dry-run: 不会 import pigpio；输出仅用于联调。", flush=True)


def build_arg_parser():
    parser = argparse.ArgumentParser(description="XT-NetRC 5G 遥控车端服务端（UDP + 50 Hz 斜坡控制）")
    parser.add_argument(
        "--config",
        default=str(Path(__file__).resolve().with_name("config.json")),
        help="配置文件路径（默认同目录 config.json）",
    )
    parser.add_argument("--bind", default=None, help="覆盖 network.bind 和 video.bind（可用 --video-bind 单独覆盖图传）")
    parser.add_argument("--port", type=int, default=None, help="覆盖 network.port")
    parser.add_argument("--token", default=None, help="覆盖 network.token；真机模式不能为空，dry-run 才允许为空")
    parser.add_argument("--video-port", type=int, default=None, help="覆盖 video.port（TCP 图传端口）")
    parser.add_argument("--video-bind", default=None, help="覆盖 video.bind；默认随 --bind 或 config")
    parser.add_argument("--video-device", default=None, help="覆盖 video.device（V4L2 设备路径）")
    video_group = parser.add_mutually_exclusive_group()
    video_group.add_argument(
        "--video", dest="video", action="store_true", default=None, help="强制启用图传（dry-run 下也可指定）"
    )
    video_group.add_argument(
        "--no-video",
        dest="video",
        action="store_false",
        default=None,
        help="跳过图传；比赛要求图传，仅允许台架调试",
    )
    parser.add_argument("--dry-run", action="store_true", help="不访问 GPIO，仅解包/斜坡/遥测（Windows 可用）")
    parser.add_argument("--verbose", action="store_true", help="每 0.5 s 打印实际 PWM；真机下额外打印配置 range 与 real range")
    return parser


def main(argv=None):
    args = build_arg_parser().parse_args(argv)
    try:
        cfg = load_config(args.config)
        apply_overrides(cfg, args)
    except ConfigError as exc:
        print("配置错误: %s" % exc, flush=True)
        return 2

    if not args.dry_run and not cfg.token:
        print(
            "配置错误: 真机模式要求非空 token（network.token 或 --token）。\n"
            "空 token 时同网段任何主机发一个合法 JSON 就能全油门满舵；"
            "请设置 token 并保证电脑端一致。只有 --dry-run 允许空 token。",
            flush=True,
        )
        return 2

    video_enabled = resolve_video_enabled(cfg, args)
    print_banner(cfg, args, video_enabled)
    if not video_enabled and not args.dry_run:
        print(
            "警告: 图传已禁用。比赛要求控制窗口必须有摄像头图传，"
            "--no-video 只允许台架调试。",
            flush=True,
        )
    actuator = None
    video = None
    exit_code = 0
    try:
        if args.dry_run:
            actuator = DryRunActuator()
        else:
            actuator = PigpioActuator(cfg, verbose=args.verbose)
        # 顺序固定：执行器先写中性并装好信号处理，再启动图传；图传启动期间收到
        # SIGTERM/SIGHUP 也能在启动返回后走中性/释放相机/恢复 V4L2 的清理路径。
        actuator.write(cfg.motor_neutral, cfg.steer_center)
        server = RemoteControlServer(cfg, actuator, args.verbose)
        server.install_signal_handlers()
        if video_enabled:
            video = VideoStream(cfg, verbose=args.verbose)
            server.video = video
            video.start()
        server.run()
        if server.stop_signal is not None:
            exit_code = 128 + int(server.stop_signal)  # Ctrl+C=130、SIGTERM=143
    except KeyboardInterrupt:
        print("收到 Ctrl+C，准备清理", flush=True)
        exit_code = 130
    except VideoError as exc:
        print("图传错误: %s" % exc, flush=True)
        return 1
    except (ActuatorError, OSError) as exc:
        print("错误: %s" % exc, flush=True)
        return 1
    finally:
        if actuator is not None:
            try:
                actuator.close()  # 幂等：内部会先写中性
            except Exception as exc:
                print("关闭执行器失败: %s" % exc, flush=True)
        if video is not None:
            try:
                video.close()  # 执行器已回中性后才释放摄像头、恢复 V4L2 旧值
            except Exception as exc:
                print("关闭图传失败: %s" % exc, flush=True)
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
