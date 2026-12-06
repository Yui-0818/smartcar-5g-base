# -*- coding: utf-8 -*-
"""基座 JSON 配置管理器：原子读写 core/config/*.json、自动备份与安全包络校验。"""

from __future__ import annotations

import copy
import json
import os
import shutil
import tempfile
import time
from pathlib import Path
from typing import Any, Dict, List, Tuple

from .config_schema import CONFIG_FILES, SCHEMA_GROUPS, validate_configs


class ConfigManager:
    """管理 core/config 下的 vehicle.json / camera.json / runtime.json。"""

    def __init__(self, repo_root: Path) -> None:
        self.repo_root = Path(repo_root)
        self.config_dir = self.repo_root / "core" / "config"
        self.backup_dir = self.repo_root / "webui" / ".backups"

    def load_all(self) -> Dict[str, Dict[str, Any]]:
        result: Dict[str, Dict[str, Any]] = {}
        for name in CONFIG_FILES:
            path = self.config_dir / name
            if path.is_file():
                result[name] = json.loads(path.read_text(encoding="utf-8"))
            else:
                result[name] = {}
        return result

    def save_all(self, updated: Dict[str, Dict[str, Any]]) -> Tuple[bool, str, List[str]]:
        current = self.load_all()
        merged = copy.deepcopy(current)
        for name in CONFIG_FILES:
            if name in updated and isinstance(updated[name], dict):
                merged[name] = updated[name]

        errors = validate_configs(merged)
        if errors:
            return False, "配置安全校验失败", errors

        self._backup_current()
        self.config_dir.mkdir(parents=True, exist_ok=True)
        for name in CONFIG_FILES:
            target = self.config_dir / name
            payload = json.dumps(merged[name], ensure_ascii=False, indent=2) + "\n"
            fd, tmp_name = tempfile.mkstemp(prefix=f".{name}.", dir=str(self.config_dir))
            try:
                with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as fh:
                    fh.write(payload)
                os.replace(tmp_name, target)
            except Exception:
                if os.path.exists(tmp_name):
                    os.unlink(tmp_name)
                raise
        return True, "配置已校验并原子保存", []

    def _backup_current(self) -> None:
        if not self.config_dir.is_dir():
            return
        stamp = time.strftime("%Y%m%d_%H%M%S")
        dst = self.backup_dir / stamp
        dst.mkdir(parents=True, exist_ok=True)
        for name in CONFIG_FILES:
            src = self.config_dir / name
            if src.is_file():
                shutil.copy2(src, dst / name)

    def get_schema(self) -> List[Dict[str, Any]]:
        return copy.deepcopy(SCHEMA_GROUPS)
