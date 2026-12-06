#include "plugin/runtime_engine.hpp"

#include <utility>

namespace rc::plugin {

RuntimeEngine::RuntimeEngine(const AppConfig& config, std::unique_ptr<IPerception> perception,
                             std::unique_ptr<IMission> mission,
                             std::unique_ptr<IController> controller,
                             std::vector<std::unique_ptr<IHalExtension>> hal_extensions)
    : config_(config),
      perception_(std::move(perception)),
      mission_(std::move(mission)),
      controller_(std::move(controller)),
      hal_extensions_(std::move(hal_extensions)),
      exposure_(config.main_camera.controls, config.runtime.initial_exposure_burst_s) {}

RuntimeEngine::~RuntimeEngine() { shutdown(); }

bool RuntimeEngine::initialize(std::string& error) {
    if (!perception_ || !mission_ || !controller_) {
        error = "all three plugin slots (perception, mission, controller) must be non-null";
        return false;
    }

    PluginContext ctx;
    ctx.config = &config_;
    ctx.exposure = &exposure_;
    ctx.elapsed_s = 0.0;
    ctx.tick = 0;

    for (auto& ext : hal_extensions_) {
        if (ext && !ext->on_init(ctx, error)) {
            if (error.empty()) error = "hal extension init failed: " + ext->name();
            return false;
        }
    }
    if (!perception_->on_init(ctx, error)) {
        if (error.empty()) error = "perception init failed: " + perception_->name();
        return false;
    }
    if (!mission_->on_init(ctx, error)) {
        if (error.empty()) error = "mission init failed: " + mission_->name();
        return false;
    }
    if (!controller_->on_init(ctx, error)) {
        if (error.empty()) error = "controller init failed: " + controller_->name();
        return false;
    }

    exposure_.reset();
    tick_ = 0;
    initialized_ = true;
    return true;
}

void RuntimeEngine::shutdown() noexcept {
    if (!initialized_) return;
    if (controller_) controller_->on_shutdown();
    if (mission_) mission_->on_shutdown();
    if (perception_) perception_->on_shutdown();
    for (auto& ext : hal_extensions_) {
        if (ext) ext->on_shutdown();
    }
    initialized_ = false;
}

StepOutcome RuntimeEngine::step(Frame& frame, ImuObservation& imu, const double elapsed_s,
                                hal::FrameSource* const camera_source,
                                hal::GuardedVehicle* const vehicle, hal::Gimbal* const gimbal,
                                const hal::Audio* const audio, const bool drive_enabled) {
    StepOutcome out;
    out.applied_pwm.steering = config_.vehicle.steering_center;
    out.applied_pwm.motor = config_.vehicle.motor_neutral;

    if (!initialized_) return out;

    ++tick_;
    PluginContext ctx;
    ctx.config = &config_;
    ctx.exposure = &exposure_;
    ctx.elapsed_s = elapsed_s;
    ctx.tick = tick_;

    // 1. 基座自动曝光闭环
    exposure_.update(camera_source, frame, elapsed_s);

    // 2. 基座可拓展硬件/预处理钩子
    for (auto& ext : hal_extensions_) {
        if (ext) ext->on_frame(frame, imu, ctx);
    }

    // 3. 三层严格单向插件管线
    out.perception = perception_->process(frame, imu, ctx);
    out.goal = mission_->plan(out.perception, imu, ctx);
    out.command = controller_->compute(out.goal, imu, ctx);

    // 4. 引擎级安全兜底：无效指令 / 急停 / hold_neutral 一律强制回中位
    const bool force_neutral =
        !out.goal.valid || out.goal.emergency_stop || out.goal.hold_neutral ||
        !out.command.valid || out.command.request_neutral;

    out.neutral_enforced = force_neutral;
    if (!force_neutral) {
        out.applied_pwm = out.command.pwm;
    }

    if (drive_enabled && vehicle != nullptr) {
        if (out.goal.emergency_stop) {
            vehicle->lock_neutral();
        } else {
            vehicle->submit(out.applied_pwm);
        }
    }

    // 5. 可选旁路执行（云台与语音播报）
    if (gimbal != nullptr && gimbal->active() && out.goal.has_gimbal_target) {
        gimbal->set_target(out.goal.gimbal_pan_pwm, out.goal.gimbal_tilt_pwm);
        gimbal->step(Clock::now());
    }
    if (audio != nullptr && out.goal.has_audio_request) {
        audio->speak(config_.runtime.audio_script, out.goal.audio_file, out.goal.audio_text);
    }

    out.executed = true;
    return out;
}

}  // namespace rc::plugin
