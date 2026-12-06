# -*- coding: utf-8 -*-
"""5G 智能车开源基座 WebUI 后端包。

提供零重型依赖的本地调试、基座配置管理、插件扩展注册、
车端按需 SSH/5G 隧道控制桥与双重 Deadman 遥控图传代理。
"""

from pathlib import Path

__version__ = "1.0.0"


def find_repo_root(start: Path | None = None) -> Path:
    """向上查找含 .gitignore 与 core 的仓库根目录。"""
    cur = (start or Path(__file__)).resolve()
    if cur.is_file():
        cur = cur.parent
    for _ in range(8):
        if (cur / ".gitignore").is_file() and (cur / "core").is_dir():
            return cur
        if cur.parent == cur:
            break
        cur = cur.parent
    return Path(__file__).resolve().parents[1]
