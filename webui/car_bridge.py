# -*- coding: utf-8 -*-
"""车端按需控制桥（支持 AP/LAN 直连 SSH 与 5G FRP HTTP 隧道模式）。

设计约束：
- 零常驻轮询：仅在用户点击「刷新车况」或启停任务时发起单次通信；
- 任务互斥：遥控与自主 `car_runner` / `pwm_probe` 共用相机与 GPIO，同时仅运行其一；
- 急停优先：任务运行期间锁定同步/编译/保存，始终保留急停通道。
"""

from __future__ import annotations

import os
import shlex
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, Optional, Tuple

from .tunnel_client import TunnelClient


class CarBridge:
    """车端连接、同步、编译与任务启停桥接器。"""

    def __init__(self, repo_root: Path, log_callback: Callable[[str], None]) -> None:
        self.repo_root = Path(repo_root)
        self._log = log_callback
        self._lock = threading.RLock()
        self.env = self._load_env_car()
        self.mode = self.env.get("CAR_LINK_MODE", "ssh").strip().lower()
        self.car_ip: Optional[str] = self.env.get("CAR_HOST") or None
        self.car_user: str = self.env.get("CAR_USER", "pi")
        self.car_workdir: str = self.env.get("CAR_WORKDIR", "/home/car")
        self.core_dir: str = self.env.get("CAR_CORE_DIR", f"{self.car_workdir}/core")
        self.remote_dir: str = self.env.get("CAR_REMOTE_DIR", f"{self.car_workdir}/remote_control")

        # 急停通过远端 pkill（SSH/隧道）终止车端进程，不依赖本地阻塞子进程句柄。
        self.active_task: Optional[str] = None
        self._tunnel: Optional[TunnelClient] = None
        if self.env.get("CAR_TUNNEL_URL"):
            self._tunnel = TunnelClient(
                base_url=self.env["CAR_TUNNEL_URL"],
                token=self.env.get("CAR_TUNNEL_TOKEN", ""),
            )

    def _load_env_car(self) -> Dict[str, str]:
        env_path = self.repo_root / ".env.car"
        result: Dict[str, str] = {}
        if not env_path.is_file():
            return result
        for raw in env_path.read_text(encoding="utf-8", errors="replace").splitlines():
            line = raw.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            k, v = line.split("=", 1)
            result[k.strip()] = v.strip().strip('"').strip("'")
        return result

    def status_snapshot(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "link_mode": self.mode,
                "car_host": self.car_ip or "",
                "car_user": self.car_user,
                "core_dir": self.core_dir,
                "remote_dir": self.remote_dir,
                "active_task": self.active_task,
                "tunnel_configured": self._tunnel is not None,
            }

    def set_link_mode(self, mode: str, tunnel_url: str = "", tunnel_token: str = "") -> Tuple[bool, str]:
        mode_norm = mode.strip().lower()
        if mode_norm not in ("ssh", "tunnel"):
            return False, "link_mode 仅支持 ssh 或 tunnel"
        with self._lock:
            if mode_norm == "tunnel":
                if tunnel_url:
                    self._tunnel = TunnelClient(base_url=tunnel_url, token=tunnel_token)
                if self._tunnel is None:
                    return False, "请先提供 5G FRP 隧道地址（CAR_TUNNEL_URL）"
            self.mode = mode_norm
        self._log(f"[bridge] 链路模式已切换为 {mode_norm}")
        return True, f"已切换到 {mode_norm} 模式"

    def _car_ps1(self) -> Path:
        return self.repo_root / "scripts" / "car" / "car.ps1"

    def _run_remote_cmd(self, remote_cmd: str, timeout: float = 30.0) -> Tuple[int, str]:
        if self.mode == "tunnel" and self._tunnel is not None:
            try:
                rc, stdout_s, stderr_s, _ = self._tunnel.exec_cmd(remote_cmd, timeout_s=timeout)
                return rc, (stdout_s + stderr_s).strip()
            except Exception as exc:
                return 1, f"5G 隧道执行失败: {exc}"
        ps1 = self._car_ps1()
        if not ps1.is_file():
            return 1, f"未找到车端连接脚本: {ps1}"
        cmd = ["powershell", "-ExecutionPolicy", "Bypass", "-File", str(ps1), "run", remote_cmd]
        try:
            proc = subprocess.run(
                cmd,
                capture_output=True,
                text=True,
                encoding="utf-8",
                errors="replace",
                timeout=timeout,
            )
            return proc.returncode, (proc.stdout + proc.stderr).strip()
        except Exception as exc:
            return 1, f"执行车端命令失败: {exc}"

    def query_health(self) -> Dict[str, Any]:
        code, out = self._run_remote_cmd(
            "hostname; ls -1 /dev/video* 2>/dev/null | head -n 6; pgrep -af 'car_runner|pwm_probe|car_server' || true",
            timeout=15.0,
        )
        self._log(f"[health] rc={code} {out[:200]}")
        return {"ok": code == 0, "output": out, "snapshot": self.status_snapshot()}

    def start_runner(
        self,
        run_mode: str = "vision",
        perception: str = "",
        mission: str = "",
        controller: str = "",
    ) -> Tuple[bool, str]:
        if run_mode not in ("vision", "drive"):
            return False, "mode 仅支持 vision 或 drive"
        with self._lock:
            if self.active_task is not None:
                return False, f"当前已有任务运行中: {self.active_task}"
            args = [
                f"cd {shlex.quote(self.core_dir)}",
                "&&",
                "sudo",
                "./build/car_runner",
                "--config-dir",
                "config",
                "--mode",
                run_mode,
                "--yes",
            ]
            if perception:
                args += ["--perception", shlex.quote(perception)]
            if mission:
                args += ["--mission", shlex.quote(mission)]
            if controller:
                args += ["--controller", shlex.quote(controller)]
            self.active_task = f"car_runner:{run_mode}"
        cmd_str = " ".join(args)
        self._log(f"[runner] 启动命令: {cmd_str}")
        threading.Thread(target=self._run_background, args=(cmd_str,), daemon=True).start()
        return True, f"已下发 car_runner ({run_mode})"

    def start_pwm_probe(self, pwm_from: int = 10200, pwm_to: int = 11600, step: int = 100) -> Tuple[bool, str]:
        with self._lock:
            if self.active_task is not None:
                return False, f"当前已有任务运行中: {self.active_task}"
            self.active_task = "pwm_probe"
        cmd_str = (
            f"cd {shlex.quote(self.core_dir)} && sudo ./build/pwm_probe "
            f"--config-dir config --from {int(pwm_from)} --to {int(pwm_to)} "
            f"--step {int(step)} --yes"
        )
        self._log(f"[pwm_probe] 启动命令: {cmd_str}")
        threading.Thread(target=self._run_background, args=(cmd_str,), daemon=True).start()
        return True, "已下发 pwm_probe 硬件探针"

    def start_remote_control(self) -> Tuple[bool, str]:
        with self._lock:
            if self.active_task is not None:
                return False, f"当前已有任务运行中: {self.active_task}"
            self.active_task = "remote_control"
        cmd_str = f"cd {shlex.quote(self.remote_dir)} && bash run_remote.sh"
        self._log(f"[rc] 启动车端遥控服务: {cmd_str}")
        threading.Thread(target=self._run_background, args=(cmd_str,), daemon=True).start()
        return True, "已下发车端遥控服务"

    def emergency_stop(self) -> Tuple[bool, str]:
        self._log("[ESTOP] 触发紧急停车，正在终止车端任务并复位...")
        with self._lock:
            self.active_task = None
        if self.mode == "tunnel" and self._tunnel is not None:
            try:
                self._tunnel.exec_cmd("sudo pkill -TERM -f 'car_runner|pwm_probe|car_server' || true", timeout_s=8.0)
                return True, "已通过 5G 隧道发送急停信号"
            except Exception as exc:
                return False, f"5G 隧道急停失败: {exc}"
        code, out = self._run_remote_cmd(
            "sudo pkill -TERM -f 'car_runner|pwm_probe|car_server' || true",
            timeout=10.0,
        )
        return code == 0, out or "已发送急停信号"

    def build_remote(self) -> Tuple[bool, str]:
        with self._lock:
            if self.active_task is not None:
                return False, "任务运行期间禁止远端编译"
        cmd_str = (
            f"cd {shlex.quote(self.core_dir)} && "
            "cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DWITH_PIGPIO=ON && "
            "cmake --build build -j && ctest --test-dir build --output-on-failure"
        )
        self._log("[build] 开始车端 CMake 编译与单测...")
        code, out = self._run_remote_cmd(cmd_str, timeout=180.0)
        self._log(out[-1000:] if out else f"build rc={code}")
        return code == 0, out

    def _run_background(self, remote_cmd: str) -> None:
        try:
            code, out = self._run_remote_cmd(remote_cmd, timeout=900.0)
            if out:
                for line in out.splitlines()[-40:]:
                    self._log(line)
            self._log(f"[task] 任务结束，退出码={code}")
        finally:
            with self._lock:
                self.active_task = None
