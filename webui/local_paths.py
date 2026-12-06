# -*- coding: utf-8 -*-
"""本机环境适配：相对仓库根的数据目录、编译器与 OpenCV 头文件探测。

数据目录默认采用仓库根下相对路径 `car_data/`（已列入 `.gitignore`，不入库）；
工具链（g++ / arm-g++ / OpenCV 头文件）按环境变量、常见安装位置与 `PATH` 自动探测。四类路径都可用环境变量强制指定：

| 变量 | 含义 | 默认值 |
|---|---|---|
| `WEBUI_DATA_ROOT` | 车端日志与离线样本目录（相对路径按仓库根解析） | `car_data`（相对仓库根） |
| `WEBUI_MINGW_GPP` | 本机 x64 `g++.exe`（语法自检 + C++ 单测） | 自动探测 |
| `WEBUI_ARM_GPP` | aarch64 `g++.exe`（交叉语法自检） | 自动探测 |
| `WEBUI_OPENCV_INCLUDE` | 含 `opencv2/` 的头文件目录 | 自动探测 |

探测只做只读检查，不安装任何东西；找不到时返回 `None`，由调用方给出明确提示。
"""

from __future__ import annotations

import os
import shutil
import sys
from functools import lru_cache
from pathlib import Path
from typing import Optional, Sequence

from . import find_repo_root

DEFAULT_DATA_DIR_REL = "car_data"

# 常见 Windows 安装位置候选（优先读环境变量 WEBUI_*，未设置时再回退常见目录与 PATH）
MINGW_GPP_CANDIDATES = (
    r"C:\msys64\ucrt64\bin\g++.exe",
    r"C:\msys64\mingw64\bin\g++.exe",
    r"C:\msys64\clang64\bin\g++.exe",
    r"D:\msys64\ucrt64\bin\g++.exe",
)

ARM_GPP_CANDIDATES = (
    r"C:\Program Files (x86)\Arm GNU Toolchain arm-none-eabi\bin\aarch64-none-linux-gnu-g++.exe",
    r"C:\Program Files\Arm GNU Toolchain aarch64-none-linux-gnu\bin\aarch64-none-linux-gnu-g++.exe",
)

OPENCV_INCLUDE_CANDIDATES = (
    r"C:\opencv\build\include",
    r"D:\opencv\build\include",
    r"C:\OpenCV\build\include",
)


def _env_path(name: str) -> Optional[str]:
    raw = (os.environ.get(name) or "").strip().strip('"')
    return raw or None


def _first_file(candidates: Sequence[Optional[str]]) -> Optional[str]:
    for cand in candidates:
        if cand and Path(cand).is_file():
            return str(Path(cand))
    return None


def _first_opencv_dir(candidates: Sequence[Optional[str]]) -> Optional[str]:
    """要求目录下真的能解析到 `opencv2/core.hpp`，避免把空目录当命中。"""
    for cand in candidates:
        if not cand:
            continue
        base = Path(cand)
        if (base / "opencv2" / "core.hpp").is_file():
            return str(base)
        nested = base / "opencv4"
        if (nested / "opencv2" / "core.hpp").is_file():
            return str(nested)
    return None


def data_root(repo_root: Optional[Path] = None) -> Path:
    """数据根目录；默认相对于仓库根的 `car_data/`，若环境变量为相对路径同样按仓库根解析。"""
    base = (repo_root or find_repo_root()).resolve()
    raw = _env_path("WEBUI_DATA_ROOT")
    if not raw:
        return (base / DEFAULT_DATA_DIR_REL).resolve()
    p = Path(raw)
    return p.resolve() if p.is_absolute() else (base / p).resolve()


@lru_cache(maxsize=1)
def mingw_gpp() -> Optional[str]:
    """本机 x64 g++；优先环境变量，其次 MSYS2 常见位置、PATH。"""
    return _first_file(
        (
            _env_path("WEBUI_MINGW_GPP"),
            *MINGW_GPP_CANDIDATES,
            shutil.which("g++"),
            shutil.which("g++.exe"),
        )
    )


@lru_cache(maxsize=1)
def arm_gpp() -> Optional[str]:
    """aarch64 交叉 g++；找不到返回 None（只跳过交叉语法检查，不影响本机检查）。"""
    return _first_file(
        (
            _env_path("WEBUI_ARM_GPP"),
            *ARM_GPP_CANDIDATES,
            shutil.which("aarch64-none-linux-gnu-g++"),
            shutil.which("aarch64-linux-gnu-g++"),
        )
    )


@lru_cache(maxsize=1)
def opencv_include() -> Optional[str]:
    """含 `opencv2/` 的头文件目录；conda 布局（`Library/include/opencv4`）会自动下钻。

    除固定候选外，还会扫 `sys.prefix/envs/*` 与 `sys.prefix/../envs/*`：
    conda 装过 `opencv` 的环境（如 `deva`）自带 C++ 头文件，可直接复用，
    不必为本机再装一套 OpenCV。
    """
    env_dirs: list[str] = []
    for envs_root in (Path(sys.prefix) / "envs", Path(sys.prefix).parent / "envs"):
        if not envs_root.is_dir():
            continue
        envs = [e for e in envs_root.iterdir() if e.is_dir()]
        # 同名 `5Gcar` 环境优先
        envs.sort(key=lambda p: (p.name.lower() != "5gcar", p.name.lower()))
        for env in envs:
            env_dirs.extend(
                (
                    str(env / "Library" / "include"),
                    str(env / "Library" / "include" / "opencv4"),
                    str(env / "include"),
                    str(env / "include" / "opencv4"),
                )
            )
    extras = [
        str(Path(sys.prefix) / "Library" / "include"),
        str(Path(sys.prefix) / "Library" / "include" / "opencv4"),
        str(Path(sys.prefix) / "include"),
        str(Path(sys.prefix) / "include" / "opencv4"),
    ]
    return _first_opencv_dir((_env_path("WEBUI_OPENCV_INCLUDE"), *OPENCV_INCLUDE_CANDIDATES, *env_dirs, *extras))


def summary(repo_root: Optional[Path] = None) -> dict:
    """给页面/日志用的一行式环境摘要。"""
    base = (repo_root or find_repo_root()).resolve()
    dr = data_root(base)
    try:
        dr_disp = dr.relative_to(base).as_posix()
    except ValueError:
        dr_disp = str(dr)
    return {
        "data_root": dr_disp,
        "mingw_gpp": mingw_gpp() or "",
        "arm_gpp": arm_gpp() or "",
        "opencv_include": opencv_include() or "",
        "python": sys.executable,
        "python_version": sys.version.split()[0],
    }
