#pragma once

#include <memory>
#include <string>

#include "hal/exposure.hpp"
#include "plugin/interfaces.hpp"

namespace rc::plugin {

/// 内置空感知插件：仅透传帧时间戳与 ROI 亮度，作为毛坯房默认安全占位实现。
class NoopPerception final : public IPerception {
public:
    [[nodiscard]] std::string name() const override { return "noop"; }

    [[nodiscard]] PerceptionPacket process(const Frame& frame, const ImuObservation& imu,
                                           const PluginContext& ctx) override {
        (void)imu;
        (void)ctx;
        PerceptionPacket pkt;
        pkt.valid = !frame.image.empty();
        pkt.captured_at = frame.captured_at;
        pkt.sequence = frame.sequence;
        pkt.confidence = pkt.valid ? 1.0 : 0.0;
        pkt.roi_luma = pkt.valid ? hal::sample_central_roi_luma(frame.image) : 0.0;
        return pkt;
    }
};

/// 内置空任务插件：始终输出 hold_neutral = true，确保毛坯房在未填入自研算法前绝不误动。
class NoopMission final : public IMission {
public:
    [[nodiscard]] std::string name() const override { return "noop"; }

    [[nodiscard]] MotionGoal plan(const PerceptionPacket& perception, const ImuObservation& imu,
                                  const PluginContext& ctx) override {
        (void)perception;
        (void)imu;
        (void)ctx;
        MotionGoal goal;
        goal.valid = true;
        goal.hold_neutral = true;
        goal.emergency_stop = false;
        goal.target_speed_mps = 0.0;
        goal.target_steering_deg = 0.0;
        goal.mode = "noop_idle";
        return goal;
    }
};

/// 内置空控制插件：始终请求中位 PWM。
class NoopController final : public IController {
public:
    [[nodiscard]] std::string name() const override { return "noop"; }

    [[nodiscard]] ActuatorCommand compute(const MotionGoal& goal, const ImuObservation& imu,
                                          const PluginContext& ctx) override {
        (void)goal;
        (void)imu;
        ActuatorCommand cmd;
        cmd.valid = true;
        cmd.request_neutral = true;
        if (ctx.config) {
            cmd.pwm.steering = ctx.config->vehicle.steering_center;
            cmd.pwm.motor = ctx.config->vehicle.motor_neutral;
        }
        cmd.note = "noop_neutral";
        return cmd;
    }
};

/// 注册所有内置默认插件。选手可仿照此函数注册自研插件。
inline void register_builtin_plugins(PluginRegistry& registry) {
    registry.register_perception("noop", [] { return std::make_unique<NoopPerception>(); });
    registry.register_mission("noop", [] { return std::make_unique<NoopMission>(); });
    registry.register_controller("noop", [] { return std::make_unique<NoopController>(); });
}

}  // namespace rc::plugin
