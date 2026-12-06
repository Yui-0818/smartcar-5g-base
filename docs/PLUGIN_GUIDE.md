# 插件与基座扩展开发指南

本指南说明如何在不修改基座核心代码的前提下，基于本「毛坯房」开发自己的感知、决策规划、控制算法插件，并同步扩展基座钩子与 WebUI 控制台。

---

## 1. C++ 三层插件开发（`core/src/plugin/`）

基座定义了三个严格单向的纯虚接口（见 [`core/src/plugin/interfaces.hpp`](../core/src/plugin/interfaces.hpp)）：

1. **`IPerception`**：输入 `Frame` + `ImuObservation`，返回 `PerceptionPacket`。
   - 可通过 `packet.set("my_key", my_struct)` 挂载任意自定义结构体，供下游 `IMission` 读取。
2. **`IMission`**：输入 `PerceptionPacket` + `ImuObservation`，返回 `MotionGoal`。
   - 正常行驶时需显式设置 `goal.valid = true; goal.hold_neutral = false;`；一旦遇到异常或任务完成，置 `hold_neutral = true` 或 `emergency_stop = true`，引擎会立刻强制底盘回中位。
3. **`IController`**：输入 `MotionGoal` + `ImuObservation`，返回 `ActuatorCommand`。
   - 计算出的 `PwmCommand` 最终仍会经过 `GuardedVehicle` 的安全包络校验与看门狗租约保护。

### 注册与启用步骤

1. 在 `core/src/plugin/` 下新增你的插件头文件/源文件（例如 `my_plugins.hpp`），并将 `.cpp` 加入 `core/CMakeLists.txt`。
2. 在 [`core/src/main_runner.cpp`](../core/src/main_runner.cpp) 的 `register_user_plugins()` 中注册：
   ```cpp
   registry.register_perception("my_vision", [] { return std::make_unique<MyVision>(); });
   registry.register_mission("my_mission", [] { return std::make_unique<MyMission>(); });
   registry.register_controller("my_ctrl", [] { return std::make_unique<MyController>(); });
   ```
3. 在 `core/config/runtime.json` 中切换插件名称与自定义参数：
   ```json
   "plugins": {
     "perception": "my_vision",
     "mission": "my_mission",
     "controller": "my_ctrl",
     "params": {
       "example_gain": "1.2"
     }
   }
   ```
4. 在插件中通过 `ctx.param_double("example_gain", 1.0)` 读取参数，无需修改基座的 `config.cpp`。
5. 编译后即可通过 `--list-plugins` 查看已注册插件，并用 `--perception/--mission/--controller` 在命令行临时覆盖。

---

## 2. 基座硬件/预处理扩展（`IHalExtension`）

如果你需要在主循环进入感知插件前挂载自定义逻辑（例如外接超声波/激光雷达、图像畸变矫正、自定义遥测落盘），可以实现 `IHalExtension` 并通过 `registry.register_hal_extension(...)` 注册：
- `on_init()`：引擎启动时初始化外设或资源；
- `on_frame(Frame&, ImuObservation&, const PluginContext&)`：每帧在自动曝光闭环之后、感知插件之前执行；
- `on_shutdown()`：退出时安全释放资源。

---

## 3. WebUI 控制台扩展（`webui/plugin_extensions.py`）

无需修改 `webui/server.py` 或前端代码，只需在 [`webui/plugin_extensions.py`](../webui/plugin_extensions.py) 的 `create_default_registry()` 中注册：
- **`CustomParamSpec`**：声明自定义插件参数的中文名、默认值与说明，直接对应 `runtime.json -> plugins.params`；
- **`CustomActionSpec`**：注册自定义调试动作，前端「选手自定义扩展面板」会自动渲染按钮并映射到 `POST /api/extensions/<action_id>`。
