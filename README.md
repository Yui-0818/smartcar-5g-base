# smartcar-5g-base

面向**全国大学生智能车竞赛室外赛 5G 组**的 C++17 插件化开源工程基座与全栈调试工具链。

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)](core/CMakeLists.txt)
[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-3776AB.svg)](requirements.txt)
[![Platform](https://img.shields.io/badge/Platform-Raspberry%20Pi%20%7C%20Linux%20%2B%20Windows-lightgrey.svg)](#快速开始)

[项目定位](#项目定位) · [系统架构](#系统架构与插件数据流) · [模块总览](#模块总览) · [快速开始](#快速开始) · [插件开发](#接入自研算法插件) · [文档导航](#文档导航)

---

## 项目定位

在备战全国大学生智能车竞赛室外赛 5G 组的过程中，大量时间往往消耗在核心算法之外的底层工程问题上：电调死区漂移与防误挂倒车保护、树莓派 USB 相机 V4L2 自动曝光失效与管道延迟、赛场无线链路抖动、5G 公网远程联调，以及感知与控制高度耦合导致的安全隐患。

本项目将上述通用工程基础设施抽离为一间结构清晰、可直接投入实车联调的**开源工程基座（「毛坯房」）**：

- **本仓库提供**：C++17 硬件抽象与安全护栏（`GuardedVehicle`）、实时相机与抗反光自动曝光闭环（`ExposureController`）、三层单向插件槽位与基座扩展钩子、电调/舵机 PWM 探针、独立低延迟遥控与图传、5G FRP 公网 HTTP 隧道网关、可扩展 PC 端 WebUI 控制台，以及树莓派单 AP 与链路加固脚本。
- **本仓库刻意不包含**：任何具体赛题任务算法（如循迹、辅助遥控、斑马线、红绿灯、锥桶避障、停车入库）及实车标定/调优参数。我们希望帮助后续参赛队伍省去底层重复造轮子的时间，同时将核心算法的自主研发空间完整留给每一支参赛团队。

---

## 系统架构与插件数据流

核心运行时（`core/`）严格遵循**观测与控制解耦**原则，数据沿单向管线流动，末端由引擎层与硬件层实施双重安全兜底：

```mermaid
flowchart LR
    CAM["USB 相机 (V4L2)"] --> EXP["自动曝光闭环<br/>ExposureController"]
    IMU["WIT 串口 IMU"] --> EXT
    EXP --> EXT["基座扩展钩子<br/>IHalExtension"]
    EXT --> P["感知层槽位<br/>IPerception"]
    P -->|"PerceptionPacket"| M["决策规划槽位<br/>IMission"]
    M -->|"MotionGoal"| C["控制层槽位<br/>IController"]
    C -->|"ActuatorCommand"| GV["硬件安全护栏<br/>GuardedVehicle"]
    GV -->|"DMA / HW PWM"| HW["转向舵机与电调"]
    M -.->|"旁路控制"| AUX["云台 Gimbal / 异步语音 Audio"]
```

- **默认安全开箱**：内置 `noop` 空插件始终输出 `hold_neutral = true`，在接入自研算法前默认锁定中位，防止误动。
- **最小替换半径**：感知、决策规划与控制三层通过明确的值结构体解耦，任意一层均可独立替换或升级，自定义参数通过 `runtime.json` 透传。
- **双层安全护栏**：引擎层对无效输出、`hold_neutral` 或 `emergency_stop` 强制回中；底层 `GuardedVehicle` 提供命令租约看门狗、PWM 硬限幅、F/B/R 电调防误挂倒车互锁、`flock` 进程互斥锁与越界锁存。

---

## 模块总览

| 模块 | 路径 | 核心能力 |
|---|---|---|
| **C++17 开源基座** | [`core/`](core/CMakeLists.txt) | `GuardedVehicle` 安全护栏、`LiveCamera`、5 分区截尾 `ExposureController`、`Gimbal` / `GimbalStreamer`、`WitImuReader`、异步 `Audio`、三层插件接口、`car_runner` 主运行器、`pwm_probe` 硬件探针与 `CTest` 单元测试 |
| **独立遥控与图传** | [`remote_control/`](remote_control/README.md) | UDP 5005 方向键遥控与 TCP 5006 低延迟 MJPEG 图传；斜坡、限位与 Deadman 保护全部在车端执行，与自主程序严格互斥 |
| **5G FRP 隧道网关** | [`car_gateway/`](car_gateway/README.md) | 纯 Python 标准库车端 HTTP 网关（`/api/gw/*`），零后台轮询，支持公网 FRP 隧道下的车况查询、任务启停、急停、SSE 日志流与图传 |
| **可扩展 WebUI 控制台** | [`webui/`](webui/README.md) | PC 端本地控制台（支持 SSH 直连与 5G 隧道模式切换）：车况刷新、遥控图传、`[ESC]` 急停、远端编译、基座配置安全校验及插件自定义扩展面板 |
| **车端连接与 AP 脚本** | [`scripts/car/`](scripts/car/README.md) | `car.ps1` 自动发现车端 IP（ARP / mDNS / 端口扫描）、`cam_check.py` 相机画质自检、树莓派自建单 AP 与网卡防休眠加固脚本 |
| **工程文档** | [`docs/`](docs/README.md) | 架构设计宗旨、插件与 WebUI 扩展开发指南、硬件与系统工程实战总结 |

---

## 快速开始

### 1. 环境要求

- **车端（树莓派 / Linux）**：CMake >= 3.16、C++17 编译器（GCC / Clang）、OpenCV 4、`libpigpio`（实车控制时）、Python 3。
- **PC 端（Windows / Linux / macOS）**：Python 3.10+，在仓库根目录安装依赖：
  ```bash
  pip install -r requirements.txt
  ```

### 2. 编译 C++17 基座并执行单元测试

```bash
cd core
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DWITH_PIGPIO=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

无树莓派硬件时，可使用 `-DWITH_PIGPIO=OFF` 在常规 Linux 环境下完成编译并运行 `test_foundation` 单元测试。

### 3. 硬件标定与安全空跑

1. 将 [`.env.car.example`](.env.car.example) 复制为 `.env.car` 并填写车端连接信息；按实际硬件修改 `core/config/vehicle.json`、`camera.json`、`runtime.json` 及 `remote_control/config.json` 中的设备路径（推荐使用 `/dev/v4l/by-id/...`）与通信 `token`。
2. 实车首次调试时，使用 `pwm_probe` 定位电调起步死区与转向中位：
   ```bash
   sudo ./build/pwm_probe --config-dir config --from 10200 --to 11600 --step 100 --yes
   ```
3. 以 `vision` 模式（不武装底盘）运行 `car_runner`，验证相机采集与自动曝光闭环：
   ```bash
   ./build/car_runner --config-dir config --mode vision
   ```

### 4. 启动 PC 端 WebUI 控制台

```powershell
.\webui\start_webui.ps1
```

默认监听 `http://127.0.0.1:8080`，可通过浏览器统一管理车况、遥控图传、远端编译、基座配置与紧急停车。

---

## 接入自研算法插件

无需修改基座核心代码，即可将自研算法接入主循环与控制台：

1. 按需实现 [`core/src/plugin/interfaces.hpp`](core/src/plugin/interfaces.hpp) 中的 `IPerception`、`IMission`、`IController`（以及可选的基座扩展钩子 `IHalExtension`）。
2. 在 [`core/src/main_runner.cpp`](core/src/main_runner.cpp) 的 `register_user_plugins()` 中注册：
   ```cpp
   registry.register_perception("my_vision", [] { return std::make_unique<MyVision>(); });
   registry.register_mission("my_mission", [] { return std::make_unique<MyMission>(); });
   registry.register_controller("my_ctrl", [] { return std::make_unique<MyController>(); });
   ```
3. 在 `core/config/runtime.json` 中切换插件名并配置自定义参数（插件内通过 `ctx.param_double(...)` 直接读取）；如需在 WebUI 增加自定义参数或调试动作按钮，可在 [`webui/plugin_extensions.py`](webui/plugin_extensions.py) 注册。

完整开发说明请参阅 [`docs/PLUGIN_GUIDE.md`](docs/PLUGIN_GUIDE.md)。

---

## 文档导航

- [软件架构与工程设计宗旨](docs/ARCHITECTURE_PRINCIPLES.md)：泛化优先、观测控制解耦与安全兜底红线
- [插件与基座扩展开发指南](docs/PLUGIN_GUIDE.md)：C++ 三层插件、基座扩展钩子与 WebUI 扩展流程
- [通用硬件与系统工程踩坑经验](docs/ENGINEERING_LESSONS.md)：电调死区、V4L2 曝光管道延迟、树莓派 AP 与 5G 隧道实战总结

> 赛事最新规则与评分细则请以全国大学生智能车竞赛官网发布为准，本仓库不随附官方规则文档。

---

## 安全声明

软件看门狗与安全护栏在进程被 `SIGKILL`、系统挂起或供电异常时会失效。**任何实车测试都必须配备独立可靠的物理急停/断电开关，并在架空车轮状态下确认 PWM 方向与机械限位后再落地测试。**

---

## 开源协议

本项目基于 [MIT License](LICENSE) 开源，欢迎各参赛队伍与开发者使用、二次开发及提交 Issue / PR 共同完善工程基座。
