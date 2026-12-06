#pragma once

#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "common/config.hpp"
#include "common/types.hpp"

namespace rc::hal {
class ExposureController;
}

namespace rc::plugin {

/// 传递给所有插件与扩展的只读上下文与受控服务句柄。
struct PluginContext {
    const AppConfig* config{nullptr};
    hal::ExposureController* exposure{nullptr};
    double elapsed_s{0.0};
    std::uint64_t tick{0};

    [[nodiscard]] std::string param(const std::string& key,
                                    const std::string& fallback = {}) const {
        if (!config) return fallback;
        const auto& map = config->runtime.plugins.params;
        const auto it = map.find(key);
        return it == map.end() ? fallback : it->second;
    }

    [[nodiscard]] double param_double(const std::string& key, const double fallback) const {
        const std::string raw = param(key);
        if (raw.empty()) return fallback;
        try {
            return std::stod(raw);
        } catch (...) {
            return fallback;
        }
    }

    [[nodiscard]] int param_int(const std::string& key, const int fallback) const {
        const std::string raw = param(key);
        if (raw.empty()) return fallback;
        try {
            return std::stoi(raw);
        } catch (...) {
            return fallback;
        }
    }
};

/// 基座硬件/预处理扩展槽（例如自定义测光、外接传感器桥接、自定义遥测钩子等）。
class IHalExtension {
public:
    virtual ~IHalExtension() = default;
    [[nodiscard]] virtual std::string name() const = 0;
    virtual bool on_init(const PluginContext& ctx, std::string& error) {
        (void)ctx;
        (void)error;
        return true;
    }
    virtual void on_frame(Frame& frame, ImuObservation& imu, const PluginContext& ctx) {
        (void)frame;
        (void)imu;
        (void)ctx;
    }
    virtual void on_shutdown() noexcept {}
};

/// 第一层插件槽位：感知层（消费原始帧与 IMU，输出结构化感知结果，严禁直接控制执行器）。
class IPerception {
public:
    virtual ~IPerception() = default;
    [[nodiscard]] virtual std::string name() const = 0;
    virtual bool on_init(const PluginContext& ctx, std::string& error) {
        (void)ctx;
        (void)error;
        return true;
    }
    [[nodiscard]] virtual PerceptionPacket process(const Frame& frame,
                                                   const ImuObservation& imu,
                                                   const PluginContext& ctx) = 0;
    virtual void on_reset() noexcept {}
    virtual void on_shutdown() noexcept {}
};

/// 第二层插件槽位：任务决策与规划层（消费感知结果与 IMU，输出运动目标与旁路请求）。
class IMission {
public:
    virtual ~IMission() = default;
    [[nodiscard]] virtual std::string name() const = 0;
    virtual bool on_init(const PluginContext& ctx, std::string& error) {
        (void)ctx;
        (void)error;
        return true;
    }
    [[nodiscard]] virtual MotionGoal plan(const PerceptionPacket& perception,
                                          const ImuObservation& imu,
                                          const PluginContext& ctx) = 0;
    virtual void on_reset() noexcept {}
    virtual void on_shutdown() noexcept {}
};

/// 第三层插件槽位：底层控制层（消费运动目标与 IMU，输出 PWM 指令，最终由 GuardedVehicle 兜底）。
class IController {
public:
    virtual ~IController() = default;
    [[nodiscard]] virtual std::string name() const = 0;
    virtual bool on_init(const PluginContext& ctx, std::string& error) {
        (void)ctx;
        (void)error;
        return true;
    }
    [[nodiscard]] virtual ActuatorCommand compute(const MotionGoal& goal,
                                                  const ImuObservation& imu,
                                                  const PluginContext& ctx) = 0;
    virtual void on_reset() noexcept {}
    virtual void on_shutdown() noexcept {}
};

/// 轻量级插件注册表：支持按名称注册与实例化自定义感知/规划/控制插件及基座扩展。
class PluginRegistry {
public:
    using PerceptionFactory = std::function<std::unique_ptr<IPerception>()>;
    using MissionFactory = std::function<std::unique_ptr<IMission>()>;
    using ControllerFactory = std::function<std::unique_ptr<IController>()>;
    using HalExtensionFactory = std::function<std::unique_ptr<IHalExtension>()>;

    void register_perception(const std::string& name, PerceptionFactory factory) {
        perceptions_[name] = std::move(factory);
    }
    void register_mission(const std::string& name, MissionFactory factory) {
        missions_[name] = std::move(factory);
    }
    void register_controller(const std::string& name, ControllerFactory factory) {
        controllers_[name] = std::move(factory);
    }
    void register_hal_extension(const std::string& name, HalExtensionFactory factory) {
        hal_extensions_[name] = std::move(factory);
    }

    [[nodiscard]] std::unique_ptr<IPerception> create_perception(const std::string& name) const {
        const auto it = perceptions_.find(name);
        if (it == perceptions_.end()) {
            throw std::invalid_argument("unknown perception plugin: " + name);
        }
        return it->second();
    }

    [[nodiscard]] std::unique_ptr<IMission> create_mission(const std::string& name) const {
        const auto it = missions_.find(name);
        if (it == missions_.end()) {
            throw std::invalid_argument("unknown mission plugin: " + name);
        }
        return it->second();
    }

    [[nodiscard]] std::unique_ptr<IController> create_controller(const std::string& name) const {
        const auto it = controllers_.find(name);
        if (it == controllers_.end()) {
            throw std::invalid_argument("unknown controller plugin: " + name);
        }
        return it->second();
    }

    [[nodiscard]] std::vector<std::unique_ptr<IHalExtension>> create_all_hal_extensions() const {
        std::vector<std::unique_ptr<IHalExtension>> out;
        out.reserve(hal_extensions_.size());
        for (const auto& [key, factory] : hal_extensions_) {
            (void)key;
            out.push_back(factory());
        }
        return out;
    }

    [[nodiscard]] std::vector<std::string> list_perceptions() const {
        return keys_of(perceptions_);
    }
    [[nodiscard]] std::vector<std::string> list_missions() const { return keys_of(missions_); }
    [[nodiscard]] std::vector<std::string> list_controllers() const {
        return keys_of(controllers_);
    }

private:
    template <typename Map>
    static std::vector<std::string> keys_of(const Map& m) {
        std::vector<std::string> out;
        out.reserve(m.size());
        for (const auto& [k, _] : m) out.push_back(k);
        return out;
    }

    std::unordered_map<std::string, PerceptionFactory> perceptions_;
    std::unordered_map<std::string, MissionFactory> missions_;
    std::unordered_map<std::string, ControllerFactory> controllers_;
    std::unordered_map<std::string, HalExtensionFactory> hal_extensions_;
};

}  // namespace rc::plugin
