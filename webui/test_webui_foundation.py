# -*- coding: utf-8 -*-
"""WebUI 开源基座单元测试：配置校验、扩展注册表、HTTP 接口冒烟。"""

from __future__ import annotations

import json
import shutil
import tempfile
import threading
import unittest
from pathlib import Path
from urllib.request import Request, urlopen

from webui.config_manager import ConfigManager
from webui.plugin_extensions import CustomActionSpec, CustomParamSpec, create_default_registry
from webui.server import build_server


class TestWebUIFoundation(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = Path(tempfile.mkdtemp(prefix="webui_foundation_test_"))
        (self.tmp / "core" / "config").mkdir(parents=True)
        (self.tmp / "core" / "config" / "vehicle.json").write_text(
            json.dumps(
                {
                    "steering_min": 1200,
                    "steering_center": 1500,
                    "steering_max": 1800,
                    "steering_range": 20000,
                    "motor_brake_min": 8000,
                    "motor_neutral": 10000,
                    "motor_min": 10200,
                    "motor_max": 12000,
                    "motor_range": 40000,
                    "lease_ms": 600,
                }
            ),
            encoding="utf-8",
        )
        (self.tmp / "core" / "config" / "camera.json").write_text("{}", encoding="utf-8")
        (self.tmp / "core" / "config" / "runtime.json").write_text(
            json.dumps({"loop_hz": 30.0, "plugins": {"perception": "noop"}}),
            encoding="utf-8",
        )

    def tearDown(self) -> None:
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_config_manager_validation_and_atomic_save(self) -> None:
        mgr = ConfigManager(self.tmp)
        loaded = mgr.load_all()
        self.assertEqual(loaded["vehicle.json"]["steering_center"], 1500)

        # 非法 PWM 包络必须被拒绝
        bad = {"vehicle.json": dict(loaded["vehicle.json"], steering_min=1900)}
        ok, _, errors = mgr.save_all(bad)
        self.assertFalse(ok)
        self.assertTrue(errors)

        # 合法修改应成功落盘并产生备份
        good = {"vehicle.json": dict(loaded["vehicle.json"], lease_ms=500)}
        ok, _, errors = mgr.save_all(good)
        self.assertTrue(ok)
        self.assertEqual(errors, [])
        self.assertEqual(mgr.load_all()["vehicle.json"]["lease_ms"], 500)

    def test_plugin_extension_registry(self) -> None:
        reg = create_default_registry()
        reg.register_param(CustomParamSpec(key="my_k", label="自定义系数", default="2.5"))
        reg.register_action(
            CustomActionSpec(
                action_id="custom_check",
                label="自检",
                description="test",
                handler=lambda p: {"ok": True, "val": p.get("v", 1)},
            )
        )
        self.assertTrue(any(p["key"] == "my_k" for p in reg.list_params()))
        res = reg.invoke_action("custom_check", {"v": 42})
        self.assertEqual(res, {"ok": True, "val": 42})

    def test_http_server_smoke(self) -> None:
        srv = build_server("127.0.0.1", 0, repo_root=self.tmp)
        port = srv.server_address[1]
        t = threading.Thread(target=srv.serve_forever, daemon=True)
        t.start()
        try:
            with urlopen(f"http://127.0.0.1:{port}/api/status", timeout=5) as resp:
                data = json.loads(resp.read().decode("utf-8"))
                self.assertTrue(data["ok"])
                self.assertIn("extensions", data)

            req = Request(
                f"http://127.0.0.1:{port}/api/extensions/ping_extension",
                data=b'{"hello":"world"}',
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urlopen(req, timeout=5) as resp:
                ext = json.loads(resp.read().decode("utf-8"))
                self.assertTrue(ext["ok"])
                self.assertEqual(ext["echo"], {"hello": "world"})
        finally:
            srv.shutdown()
            srv.server_close()
            t.join(timeout=2)


if __name__ == "__main__":
    unittest.main()
