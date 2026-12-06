# remote_control — 电脑方向键遥控 + 摄像头图传

车端 Python 服务 + PC 端 Tkinter 客户端：电脑方向键经 UDP 5005 发送按键布尔状态，车端 50 Hz 循环做电机/转向斜坡与硬件限位，用 `pigpio` 驱动电调与转向舵机，并以 10 Hz 回传遥测；同时将相机画面编码为 JPEG 经 TCP 5006 回传。

## 组成

| 文件 | 作用 |
|---|---|
| `car_server.py` | 车端服务：UDP 收包、50 Hz 斜坡/限位、10 Hz 遥测、相机采集 + TCP 图传；支持 `--dry-run` |
| `pc_client.py` | PC 端：Tkinter 方向键、30 Hz 发送、链路/RTT/PWM/deadman 显示、640×480 图传 |
| `config.json` | 车端 GPIO、PWM、控制参数、网络 token、相机与图传参数；启动时严格校验 |
| `run_remote.sh` | 车端入口脚本：启 `pigpiod` → 运行服务 → 退出停 `pigpiod` |

## 约束与安全

- 斜坡、限位、断连保护（Deadman）全部在车端，PC 只发按键状态。
- 遥控与 `core` 自主程序互斥：两者共用同一颗相机与 GPIO，任何时刻只能运行其一。
- 首次部署前请修改 `config.json` 中的 `device`（建议使用 `/dev/v4l/by-id/...`）与 `token`。
