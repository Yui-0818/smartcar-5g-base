#pragma once

#include <string>

#include "common/config.hpp"
#include "common/types.hpp"

namespace rc::hal {

struct GimbalPosition {
    int pan{72};
    int tilt{73};
};

// pigpio 由 vehicle 驱动与云台共享引用：gimbal.initialize() 在 vehicle arm 之前调用，
// 引用计数保证两边共用同一个库实例；arm 仍由 vehicle 负责。
// 退出顺序是 vehicle->stop() 先回中性，再 gimbal->release()；不依赖引用计数析构顺序。
// 所有目标先夹到安全限位；析构或 release 回中位并释放 pigpio 引用。
class Gimbal {
public:
    explicit Gimbal(const GimbalConfig& config);
    ~Gimbal();

    Gimbal(const Gimbal&) = delete;
    Gimbal& operator=(const Gimbal&) = delete;

    bool initialize(std::string& error);
    void initialize_for_test();
    void initialize_for_test(int pan, int tilt);
    bool move_to(int pan, int tilt);
    void set_target(int pan, int tilt);
    bool step(TimePoint now);
    void release() noexcept;

    [[nodiscard]] bool active() const { return active_; }
    [[nodiscard]] GimbalPosition position() const { return position_; }
    [[nodiscard]] bool at_target() const noexcept {
        return position_.pan == target_.pan && position_.tilt == target_.tilt;
    }
    [[nodiscard]] GimbalPosition target() const noexcept { return target_; }

private:
    [[nodiscard]] GimbalPosition clamp_position(int pan, int tilt) const;

    GimbalConfig config_;
    GimbalPosition position_;
    GimbalPosition target_;
    TimePoint last_step_at_{};
    bool has_stepped_{false};
    bool active_{false};
    bool simulated_{false};
    bool owns_pigpio_{false};
};

}  // namespace rc::hal
