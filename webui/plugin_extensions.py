# -*- coding: utf-8 -*-
"""WebUI 插件与配置扩展注册表。

选手无需改动控制台主框架，只需在本文件中注册：
1. 自定义插件参数（自动渲染到 WebUI「配置」页并写入 core/config/runtime.json 的 plugins.params）；
2. 自定义快捷调试动作（自动渲染到 WebUI「扩展面板」并暴露为 POST /api/extensions/<action_id>）。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List


@dataclass
class CustomParamSpec:
    """选手自定义插件参数描述（存入 runtime.json -> plugins.params）。"""

    key: str
    label: str
    default: str = ""
    description: str = ""
    input_type: str = "text"  # text | number | select
    options: List[str] = field(default_factory=list)


@dataclass
class CustomActionSpec:
    """选手自定义 WebUI 扩展按钮与后端处理函数。"""

    action_id: str
    label: str
    description: str
    handler: Callable[[Dict[str, Any]], Dict[str, Any]]


class WebUIExtensionRegistry:
    """WebUI 扩展注册表。"""

    def __init__(self) -> None:
        self._params: Dict[str, CustomParamSpec] = {}
        self._actions: Dict[str, CustomActionSpec] = {}

    def register_param(self, spec: CustomParamSpec) -> None:
        self._params[spec.key] = spec

    def register_action(self, spec: CustomActionSpec) -> None:
        self._actions[spec.action_id] = spec

    def list_params(self) -> List[Dict[str, Any]]:
        return [
            {
                "key": p.key,
                "label": p.label,
                "default": p.default,
                "description": p.description,
                "input_type": p.input_type,
                "options": list(p.options),
            }
            for p in self._params.values()
        ]

    def list_actions(self) -> List[Dict[str, Any]]:
        return [
            {
                "action_id": a.action_id,
                "label": a.label,
                "description": a.description,
            }
            for a in self._actions.values()
        ]

    def invoke_action(self, action_id: str, payload: Dict[str, Any]) -> Dict[str, Any]:
        spec = self._actions.get(action_id)
        if spec is None:
            raise KeyError(f"未注册的扩展动作: {action_id}")
        return spec.handler(payload)


def create_default_registry() -> WebUIExtensionRegistry:
    """构建默认扩展注册表。选手可在此注册自己的算法参数与调试动作。"""
    reg = WebUIExtensionRegistry()

    # 示例：注册一个映射到 runtime.json -> plugins.params.example_gain 的参数
    reg.register_param(
        CustomParamSpec(
            key="example_gain",
            label="示例插件增益 (example_gain)",
            default="1.0",
            description="供自定义 C++ 插件通过 ctx.param_double(\"example_gain\", 1.0) 读取",
            input_type="number",
        )
    )

    # 示例：注册一个只读健康检查扩展动作
    reg.register_action(
        CustomActionSpec(
            action_id="ping_extension",
            label="测试扩展通道",
            description="验证 WebUI 自定义扩展动作注册与回调链路是否正常",
            handler=lambda payload: {
                "ok": True,
                "message": "WebUI 扩展通道正常",
                "echo": payload,
            },
        )
    )
    return reg
