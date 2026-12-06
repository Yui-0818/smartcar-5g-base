#include "hal/gimbal.hpp"

#include <algorithm>
#include <chrono>
#include <string>
#include <thread>

#include "hal/actuator.hpp"

namespace rc::hal {

Gimbal::Gimbal(const GimbalConfig& config) : config_(config) {
    position_.pan = config_.pan_center;
    position_.tilt = config_.tilt_center;
    target_ = position_;
}

Gimbal::~Gimbal() { release(); }

bool Gimbal::initialize(std::string& error) {
    if (active_) {
        error = "gimbal already initialized";
        return false;
    }
    if (!pigpio_begin(error)) return false;
    owns_pigpio_ = true;
    simulated_ = false;

    if (pigpio_configure(config_.pan_gpio, config_.frequency_hz, config_.pwm_range) != 0 ||
        pigpio_configure(config_.tilt_gpio, config_.frequency_hz, config_.pwm_range) != 0) {
        error = "failed to configure gimbal PWM pins";
        release();
        return false;
    }
    active_ = true;
    if (!move_to(config_.start_pan, config_.start_tilt)) {
        error = "failed to move gimbal to start position";
        release();
        return false;
    }
    return true;
}

void Gimbal::initialize_for_test() {
    initialize_for_test(config_.start_pan, config_.start_tilt);
}

void Gimbal::initialize_for_test(const int pan, const int tilt) {
    release();
    position_ = clamp_position(pan, tilt);
    target_ = position_;
    last_step_at_ = TimePoint{};
    has_stepped_ = false;
    active_ = true;
    simulated_ = true;
    owns_pigpio_ = false;
}

bool Gimbal::move_to(const int pan, const int tilt) {
    if (!active_) return false;
    const GimbalPosition target = clamp_position(pan, tilt);
    target_ = target;
    // 按历史步进方式一档一档走：max_step_pwm / step_interval_ms。
    // 不允许从 73 一步跳到 95；逐步写 PWM 避免云台过冲或电机堵转。
    const int step = std::max(1, config_.max_step_pwm);
    const auto interval = std::chrono::milliseconds(std::max(1, config_.step_interval_ms));
    GimbalPosition current = position_;
    // 限位范围内最多约 100 档，500 次是防死循环的上界。
    for (int iteration = 0; iteration < 500; ++iteration) {
        if (current.pan == target.pan && current.tilt == target.tilt) {
            position_ = target;
            return true;
        }
        current.pan += std::clamp(target.pan - current.pan, -step, step);
        current.tilt += std::clamp(target.tilt - current.tilt, -step, step);
        if (!simulated_) {
            if (pigpio_pwm(config_.pan_gpio, current.pan) < 0 ||
                pigpio_pwm(config_.tilt_gpio, current.tilt) < 0) {
                return false;
            }
            std::this_thread::sleep_for(interval);
        }
        position_ = current;
    }
    return false;
}

void Gimbal::set_target(const int pan, const int tilt) {
    target_ = clamp_position(pan, tilt);
}

bool Gimbal::step(const TimePoint now) {
    if (!active_) return false;
    if (at_target()) return true;
    const auto interval = std::chrono::milliseconds(std::max(1, config_.step_interval_ms));
    if (has_stepped_ && (now - last_step_at_) < interval) {
        return at_target();
    }
    const int step_pwm = std::max(1, config_.max_step_pwm);
    GimbalPosition next = position_;
    next.pan += std::clamp(target_.pan - position_.pan, -step_pwm, step_pwm);
    next.tilt += std::clamp(target_.tilt - position_.tilt, -step_pwm, step_pwm);
    if (!simulated_) {
        if (pigpio_pwm(config_.pan_gpio, next.pan) < 0 ||
            pigpio_pwm(config_.tilt_gpio, next.tilt) < 0) {
            return false;
        }
    }
    position_ = next;
    last_step_at_ = now;
    has_stepped_ = true;
    return at_target();
}

void Gimbal::release() noexcept {
    if (active_) {
        if (!simulated_) {
            pigpio_pwm(config_.pan_gpio, config_.pan_center);
            pigpio_pwm(config_.tilt_gpio, config_.tilt_center);
        }
        position_.pan = config_.pan_center;
        position_.tilt = config_.tilt_center;
        target_ = position_;
        last_step_at_ = TimePoint{};
        has_stepped_ = false;
        active_ = false;
        simulated_ = false;
    }
    if (owns_pigpio_) {
        owns_pigpio_ = false;
        pigpio_end();
    }
}

GimbalPosition Gimbal::clamp_position(const int pan, const int tilt) const {
    GimbalPosition result;
    result.pan = std::clamp(pan, config_.pan_min, config_.pan_max);
    result.tilt = std::clamp(tilt, config_.tilt_min, config_.tilt_max);
    return result;
}

}  // namespace rc::hal
