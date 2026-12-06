#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "common/config.hpp"
#include "common/types.hpp"
#include "hal/actuator.hpp"
#include "hal/audio.hpp"
#include "hal/camera.hpp"
#include "hal/exposure.hpp"
#include "hal/gimbal.hpp"
#include "plugin/interfaces.hpp"

namespace rc::plugin {

struct StepOutcome {
    bool executed{false};
    bool neutral_enforced{true};
    PerceptionPacket perception;
    MotionGoal goal;
    ActuatorCommand command;
    PwmCommand applied_pwm{};
};

/// 统一运行时引擎：按单向数据流驱动
///   FrameSource -> ExposureController -> IHalExtension -> IPerception -> IMission -> IController -> GuardedVehicle
/// 并在引擎层强制执行安全回中兜底（任何无效输出、hold_neutral 或 emergency_stop 均强制中位）。
class RuntimeEngine {
public:
    RuntimeEngine(const AppConfig& config, std::unique_ptr<IPerception> perception,
                  std::unique_ptr<IMission> mission, std::unique_ptr<IController> controller,
                  std::vector<std::unique_ptr<IHalExtension>> hal_extensions = {});

    ~RuntimeEngine();

    RuntimeEngine(const RuntimeEngine&) = delete;
    RuntimeEngine& operator=(const RuntimeEngine&) = delete;

    bool initialize(std::string& error);
    void shutdown() noexcept;

    /// 执行单帧管线步进。drive_enabled=false 时仅计算不下发底盘执行器。
    StepOutcome step(Frame& frame, ImuObservation& imu, double elapsed_s,
                     hal::FrameSource* camera_source, hal::GuardedVehicle* vehicle,
                     hal::Gimbal* gimbal, const hal::Audio* audio, bool drive_enabled);

    [[nodiscard]] const hal::ExposureController& exposure() const noexcept { return exposure_; }
    [[nodiscard]] std::uint64_t ticks() const noexcept { return tick_; }

private:
    AppConfig config_;
    std::unique_ptr<IPerception> perception_;
    std::unique_ptr<IMission> mission_;
    std::unique_ptr<IController> controller_;
    std::vector<std::unique_ptr<IHalExtension>> hal_extensions_;
    hal::ExposureController exposure_;
    std::uint64_t tick_{0};
    bool initialized_{false};
};

}  // namespace rc::plugin
