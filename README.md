<div align="center">

# 5G 智能车开源工程基座

**一套专为 5G 远程驾驶无人车赛项打造的 C++17 插件化「毛坯房」与全栈调试工具链**

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C.svg?logo=cplusplus)](core/CMakeLists.txt)
[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-3776AB.svg?logo=python)](requirements.txt)
[![Platform](https://img.shields.io/badge/Platform-Raspberry%20Pi%20%7C%20Linux%20%2B%20Windows%20PC-success.svg)](#快速开始)

*把踩过的硬件、安全、曝光、通信和联调大坑填平，把核心算法自研的乐趣与竞争力完整留给你。*

[为什么做这个项目](#-为什么做这个项目) · [架构一览](#-整体架构与插件数据流) · [核心能力](#-核心能力) · [快速开始](#-快速开始) · [插件开发](#-10-分钟接入你的第一个算法插件) · [文档导航](#-文档导航)

</div>

---

## 🎯 为什么做这个项目？

如果你正在备战 **5G 远程驾驶无人车**（或类似的嵌入式视觉无人小车赛项），你大概率会在真正写算法之前，被下面这些工程琐事消耗掉大半个赛季：

- 电调死区每次换电池都在漂移，一不小心冲出赛道或者误挂倒车；
- 树莓派上 USB 相机一打开就被驱动重置成自动曝光，暗光下掉到 5 fps、强光下一片惨白；
- 赛场 Wi-Fi 干扰严重、DHCP 漂移、SSH 动不动卡死，连遥控图传都接不稳；
- 视觉、控制、硬件代码糊在一个大文件里，改一行检测阈值把急停保护改崩了；
- 每次调参都要 SSH 敲一长串命令，切遥控、切自主、看日志、急停手忙脚乱。

**这就是我们开源本仓库的初衷。**

我们把备赛过程中打磨出来的**底层硬件抽象、安全护栏、自动曝光闭环、三层插件化架构、独立遥控图传、5G FRP 公网隧道网关、可扩展 WebUI 控制台和车端 AP 加固脚本**完整抽离出来，做成一间结构扎实、水电齐全、随时可以拎包入驻的**开源「毛坯房」**。

> **开源边界声明**：本仓库**刻意不包含**任何具体赛题任务算法（如循迹、辅助遥控、斑马线、红绿灯、锥桶避障、停车入库）及实车调优参数。我们希望帮后来者省去重复造轮子的工程痛苦，同时把真正的算法创新与竞技空间 100% 留给每一支参赛队伍。

---

## 🏗 整体架构与插件数据流

核心 C++17 运行时（`core/`）严格遵循**观测与控制解耦**原则，所有数据沿单向管线流动，末端由硬件安全护栏强制兜底：

```mermaid
flowchart LR
    CAM["USB 相机 / V4L2"] --> EXP["自动曝光闭环<br/>ExposureController"]
    IMU["WIT 串口 IMU"] --> EXT
    EXP --> EXT["基座扩展钩子<br/>IHalExtension"]
    EXT --> P["感知插件槽位<br/>IPerception"]
    P -->|"PerceptionPacket"| M["决策规划槽位<br/>IMission"]
    M -->|"MotionGoal"| C["控制插件槽位<br/>IController"]
    C -->|"ActuatorCommand"| GV["安全护栏<br/>GuardedVehicle"]
    GV -->|"DMA/HW PWM"| HW["转向舵机 & 电调"]
    M -.->|"旁路请求"| AUX["云台 Gimbal / 异步语音 Audio"]
```

- **默认安全开箱**：内置 `noop` 空插件始终输出 `hold_neutral = true`，装上车直接跑也绝不会误动。
- **任意一层可独立替换**：换视觉不影响控制，换控制律不动主循环，插件参数直接通过 `runtime.json` 注入。
- **双层安全兜底**：引擎层遇到无效输出 / `hold_neutral` / `emergency_stop` 立即强制回中；底层 `GuardedVehicle` 再叠加**命令租约看门狗 + PWM 硬限幅 + F/B/R 防误挂倒车互锁 + `flock` 文件互斥锁 + 越界锁存**。

---

## ✨ 核心能力

| 模块 | 目录 | 你能直接拿来用什么 |
|---|---|---|
| **C++17 开源基座** | [`core/`](core/CMakeLists.txt) | `GuardedVehicle` 安全护栏、`LiveCamera`、抗反光 5 分区截尾 `ExposureController`、`Gimbal` / `GimbalStreamer`、`WitImuReader`、异步 `Audio`、三层插件接口、`car_runner` 主运行器与 `pwm_probe` 电调探针 |
| **独立遥控与图传** | [`remote_control/`](remote_control/README.md) | UDP 5005 方向键遥控 + TCP 5006 低延迟 MJPEG 图传，斜坡/限位/Deadman 全部在车端执行，与自主程序严格互斥 |
| **5G FRP 隧道网关** | [`car_gateway/`](car_gateway/README.md) | 纯 Python 标准库 HTTP 网关（`/api/gw/*`），零后台轮询，支持公网 FRP 隧道下的车况查询、任务启停、急停、SSE 日志与图传 |
| **可扩展 WebUI 控制台** | [`webui/`](webui/README.md) | 本地浏览器控制台（支持 SSH 直连与 5G 隧道切换）：车况刷新、遥控图传、`[ESC]` 急停、远端编译、基座配置安全校验与**插件自定义扩展面板** |
| **车端连接与 AP 脚本** | [`scripts/car/`](scripts/car/README.md) | `car.ps1` 自动发现车端 IP（ARP/mDNS/端口扫描）、`cam_check.py` 相机画质自检、树莓派自建单 AP 与抗网卡省电抖动加固脚本 |
| **工程经验沉淀** | [`docs/`](docs/README.md) | 架构设计宗旨、插件与 WebUI 扩展指南、电调死区 / V4L2 曝光管道延迟 / Wi-Fi AP 抗抖动等实战踩坑笔记 |

---

## 🚀 快速开始

### 1. 环境准备

- **车端（树莓派 / Linux）**：CMake ≥ 3.16、C++17 编译器（GCC/Clang）、OpenCV 4、`libpigpio`（实车控制时）、Python 3。
- **PC 端（Windows / Linux / macOS）**：Python 3.10+，在仓库根目录安装依赖：
  ```bash
  pip install -r requirements.txt
  ```

### 2. 编译 C++17 基座并运行自检

```bash
cd core
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DWITH_PIGPIO=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

> 无树莓派硬件时，可将 `-DWITH_PIGPIO=OFF` 在任意 Linux 主机上完成编译与 `test_foundation` 单元测试。

### 3. 硬件标定与安全空跑

1. 将 [`.env.car.example`](.env.car.example) 复制为 `.env.car`，按你的小车信息填写；按实际硬件修改 `core/config/vehicle.json`、`camera.json`、`runtime.json` 及 `remote_control/config.json` 中的设备路径（强烈建议使用 `/dev/v4l/by-id/...`）与通信 `token`。
2. 实车首次上电，先用 `pwm_probe` 测出电调起步死区与转向中位：
   ```bash
   sudo ./build/pwm_probe --config-dir config --from 10200 --to 11600 --step 100 --yes
   ```
3. 以 `vision` 模式（不武装底盘）启动 `car_runner`，验证相机采集与自动曝光闭环：
   ```bash
   ./build/car_runner --config-dir config --mode vision
   ```

### 4. 启动 PC 端 WebUI 控制台

```powershell
.\webui\start_webui.ps1
```

浏览器自动打开 `http://127.0.0.1:8080`，即可一站式完成车况查询、遥控图传、远端编译、参数校验与急停。

---

## 🧩 10 分钟接入你的第一个算法插件

无需改动任何基座代码，只需三步即可把自研算法装进这间「毛坯房」：

1. 实现 [`core/src/plugin/interfaces.hpp`](core/src/plugin/interfaces.hpp) 中的 `IPerception` / `IMission` / `IController`（也可按需实现 `IHalExtension` 挂载外设或预处理）。
2. 在 [`core/src/main_runner.cpp`](core/src/main_runner.cpp) 的 `register_user_plugins()` 中注册：
   ```cpp
   registry.register_perception("my_vision", [] { return std::make_unique<MyVision>(); });
   registry.register_mission("my_mission", [] { return std::make_unique<MyMission>(); });
   registry.register_controller("my_ctrl", [] { return std::make_unique<MyController>(); });
   ```
3. 在 `core/config/runtime.json` 中切换插件名并填写自定义参数，插件内通过 `ctx.param_double("my_gain", 1.0)` 直接读取；如需在 WebUI 增加专属调试按钮，只需在 [`webui/plugin_extensions.py`](webui/plugin_extensions.py) 注册即可自动渲染。

详细教程与示例请阅读 👉 [**插件与基座扩展开发指南**](docs/PLUGIN_GUIDE.md)。

---

## 📚 文档导航

- [**软件架构与工程设计宗旨**](docs/ARCHITECTURE_PRINCIPLES.md) — 泛化优先、观测控制解耦与安全兜底红线
- [**插件与基座扩展开发指南**](docs/PLUGIN_GUIDE.md) — 三层插件、基座扩展钩子与 WebUI 扩展全流程
- [**通用硬件与系统工程踩坑经验**](docs/ENGINEERING_LESSONS.md) — 电调死区、V4L2 曝光管道延迟、树莓派 AP 与 5G 隧道实战总结

> 赛事最新规则与评分细则请直接前往比赛官网获取，本仓库不随附官方规则文档。

---

## ⚠️ 安全提示

软件看门狗与安全护栏在进程被 `SIGKILL`、系统挂起或供电异常时会失效。**任何实车测试都必须配备可靠的物理急停/断电开关，并先在架空车轮状态下验证 PWM 方向与限位后再落地运行。**

---

## 📄 开源协议与交流

本项目采用 [**MIT License**](LICENSE) 开源，欢迎各位参赛同学、老师和爱好者自由使用、二次开发或提交 PR 完善基座能力。如果这间「毛坯房」帮你少熬了几个通宵，欢迎点一颗 **Star ⭐** 支持！
