# webui — PC 端开源基座控制台

在 PC 上运行的轻量本地 Web 控制台（纯 Python 标准库 + OpenCV/NumPy/Pillow），默认监听 `http://127.0.0.1:8080`。

## 模块组成

| 文件 | 作用 |
|---|---|
| `server.py` | HTTP 路由与 SSE 实时日志广播 |
| `car_bridge.py` | 车端按需控制桥（AP/LAN 直连 SSH + 5G FRP 隧道模式）：车况查询、`car_runner` / `pwm_probe` / 遥控启停、远端编译、急停 |
| `tunnel_client.py` | 纯标准库 5G FRP HTTP 隧道客户端 |
| `rc_proxy.py` | 双重 Deadman 遥控代理与 TCP 5006 MJPEG 图传接收器 |
| `config_schema.py` | 基座硬件与曝光配置安全包络定义 |
| `config_manager.py` | 原子读写 `core/config/*.json` 与自动备份 |
| `plugin_extensions.py` | **选手扩展注册表**：无需改动控制台主框架即可注册自定义算法参数与调试动作 |

## 快速启动

```powershell
.\webui\start_webui.ps1
```

首次使用前请先将根目录 `.env.car.example` 复制为 `.env.car` 并填入你的车端连接信息。
