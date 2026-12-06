# car_gateway — 车端 5G FRP HTTP 隧道网关

运行于车端的纯 Python 标准库 HTTP 网关，对外提供 `/api/gw/*` 契约，与 PC 端 [`webui/tunnel_client.py`](../webui/tunnel_client.py) 配套，在 5G 公网 FRP 隧道模式下承担状态查询、任务启停、急停、遥控转发、SSE 日志流、MJPEG 图传与 SHM 预览。

| 文件 | 作用 |
|---|---|
| `gateway.py` | 车端 HTTP 网关主程序（纯标准库，按需代理本机任务与图传） |
| `test_gateway.py` | 离线单元测试（无树莓派/相机/GPIO 依赖） |
