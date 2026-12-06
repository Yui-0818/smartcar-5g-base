# -*- coding: utf-8 -*-
"""基座硬件与运行时配置 Schema（仅包含 vehicle / camera / runtime 基础安全包络）。"""

from __future__ import annotations

from typing import Any, Dict, List, Tuple

CONFIG_FILES: Tuple[str, ...] = ("vehicle.json", "camera.json", "runtime.json")

SCHEMA_GROUPS: List[Dict[str, Any]] = [
    {
        "id": "vehicle_pwm",
        "title": "底盘执行器与安全护栏 (vehicle.json)",
        "file": "vehicle.json",
        "fields": [
            {"path": "steering_gpio", "label": "转向 GPIO", "type": "int", "min": 0, "max": 40},
            {"path": "motor_gpio", "label": "电调 GPIO", "type": "int", "min": 0, "max": 40},
            {"path": "steering_min", "label": "转向最小 PWM", "type": "int", "min": 1, "max": 20000},
            {"path": "steering_center", "label": "转向中位 PWM", "type": "int", "min": 1, "max": 20000},
            {"path": "steering_max", "label": "转向最大 PWM", "type": "int", "min": 1, "max": 20000},
            {"path": "motor_neutral", "label": "电调中位 PWM", "type": "int", "min": 1000, "max": 30000},
            {"path": "motor_min", "label": "电调起步下限 PWM", "type": "int", "min": 1000, "max": 35000},
            {"path": "motor_max", "label": "电调安全上限 PWM", "type": "int", "min": 1000, "max": 39999},
            {"path": "motor_brake_min", "label": "反接刹车下限 PWM", "type": "int", "min": 7500, "max": 20000},
            {"path": "lease_ms", "label": "看门狗命令租约 (ms)", "type": "int", "min": 50, "max": 2000},
            {"path": "max_run_s", "label": "单次最大运行时长 (s)", "type": "float", "min": 5.0, "max": 3600.0},
            {"path": "fbr_reverse_interlock", "label": "F/B/R 防误挂倒车互锁", "type": "bool"},
        ],
    },
    {
        "id": "camera_exposure",
        "title": "主相机与自动曝光闭环 (camera.json)",
        "file": "camera.json",
        "fields": [
            {"path": "main_camera.device", "label": "主相机设备路径", "type": "str"},
            {"path": "main_camera.width", "label": "画面宽度", "type": "int", "min": 160, "max": 1920},
            {"path": "main_camera.height", "label": "画面高度", "type": "int", "min": 120, "max": 1080},
            {"path": "main_camera.fps", "label": "目标帧率", "type": "float", "min": 5.0, "max": 60.0},
            {"path": "main_camera.controls.auto_regulate", "label": "启用自动曝光闭环", "type": "bool"},
            {"path": "main_camera.controls.target_luma", "label": "目标 ROI 亮度", "type": "int", "min": 30, "max": 220},
            {"path": "main_camera.controls.luma_tolerance", "label": "亮度死区容差", "type": "int", "min": 4, "max": 60},
            {"path": "main_camera.controls.min_exposure", "label": "最小曝光", "type": "int", "min": 1, "max": 1000},
            {"path": "main_camera.controls.max_exposure", "label": "最大曝光", "type": "int", "min": 1, "max": 5000},
            {"path": "main_camera.controls.min_gain", "label": "最小增益", "type": "int", "min": 0, "max": 63},
            {"path": "main_camera.controls.max_gain", "label": "最大增益", "type": "int", "min": 0, "max": 63},
        ],
    },
    {
        "id": "runtime_plugins",
        "title": "主循环与插件槽位选择 (runtime.json)",
        "file": "runtime.json",
        "fields": [
            {"path": "loop_hz", "label": "主循环频率 (Hz)", "type": "float", "min": 5.0, "max": 120.0},
            {"path": "arm_countdown_s", "label": "实车武装倒计时 (s)", "type": "float", "min": 0.0, "max": 15.0},
            {"path": "plugins.perception", "label": "感知插件名称", "type": "str"},
            {"path": "plugins.mission", "label": "决策规划插件名称", "type": "str"},
            {"path": "plugins.controller", "label": "控制插件名称", "type": "str"},
            {"path": "stream.token", "label": "图传通信 Token", "type": "str"},
        ],
    },
]


def validate_configs(data: Dict[str, Dict[str, Any]]) -> List[str]:
    """校验基座配置安全边界，返回错误消息列表（为空表示通过）。"""
    errors: List[str] = []
    v = data.get("vehicle.json", {})
    if v:
        s_min = v.get("steering_min", 0)
        s_ctr = v.get("steering_center", 0)
        s_max = v.get("steering_max", 0)
        s_rng = v.get("steering_range", 20000)
        if not (0 < s_min <= s_ctr <= s_max < s_rng):
            errors.append("vehicle.json: 转向 PWM 包络必须满足 0 < min <= center <= max < range")
        m_brk = v.get("motor_brake_min", 8000)
        m_neu = v.get("motor_neutral", 10000)
        m_min = v.get("motor_min", 10200)
        m_max = v.get("motor_max", 12000)
        m_rng = v.get("motor_range", 40000)
        if not (7500 <= m_brk < m_neu < m_min <= m_max < m_rng):
            errors.append("vehicle.json: 电调 PWM 包络必须满足 7500 <= brake_min < neutral < min <= max < range")
        lease = v.get("lease_ms", 600)
        if not (50 <= lease <= 2000):
            errors.append("vehicle.json: lease_ms 必须在 [50, 2000] 毫秒内")
    r = data.get("runtime.json", {})
    if r:
        hz = r.get("loop_hz", 30.0)
        if not (1.0 <= float(hz) <= 200.0):
            errors.append("runtime.json: loop_hz 必须在 [1, 200] 内")
    return errors
