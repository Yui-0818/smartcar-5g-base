#pragma once

#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "common/config.hpp"
#include "common/types.hpp"

namespace rc::hal {

struct VehicleProfile {
    int steering_gpio{12};
    int motor_gpio{13};
    int steering_hz{50};
    int motor_hz{200};
    int steering_range{1000};
    int motor_range{40000};
    int steering_min{70};
    int steering_center{72};
    int steering_max{73};
    int motor_neutral{10000};
    int motor_min{10200};
    int motor_max{11200};
    int motor_brake_min{7800};
    double motor_brake_max_window_s{0.35};
    bool fbr_reverse_interlock{false};
    bool allow_sustained_reverse{false};
    std::string lock_file;
};

[[nodiscard]] VehicleProfile make_profile(const VehicleConfig& config);

class VehicleDriver {
public:
    virtual ~VehicleDriver() = default;
    virtual void initialize() = 0;
    virtual void write(const PwmCommand& command) = 0;
    virtual void neutral() noexcept = 0;
};

enum class SteeringPwm { PreferHardware, Dma };

// dry_run 或未编译 RACE_WITH_PIGPIO 时返回空驱动；drive 模式默认 DMA PWM（避免占用板载模拟音频硬件 PWM）。
std::unique_ptr<VehicleDriver> make_vehicle_driver(const VehicleConfig& config,
                                                   bool dry_run,
                                                   SteeringPwm steering_pwm = SteeringPwm::Dma);

// 300ms 命令租约 + 独立看门狗 + 首次给油后的总时限。
// 任何异常、过期、越界都会先回中性并锁存 tripped，必须重新 arm 才能再动。
class GuardedVehicle {
public:
    GuardedVehicle(std::unique_ptr<VehicleDriver> driver, VehicleProfile profile,
                   std::chrono::milliseconds lease, std::chrono::milliseconds maximum_run);
    ~GuardedVehicle();

    GuardedVehicle(const GuardedVehicle&) = delete;
    GuardedVehicle& operator=(const GuardedVehicle&) = delete;

    void arm();
    void submit(const PwmCommand& command);
    void lock_neutral();
    void stop() noexcept;

    [[nodiscard]] bool armed() const;
    [[nodiscard]] bool tripped() const;
    [[nodiscard]] bool neutral_locked() const;

private:
    void watch();
    void acquire_lock();
    void release_lock() noexcept;

    std::unique_ptr<VehicleDriver> driver_;
    VehicleProfile profile_;
    std::chrono::milliseconds lease_;
    std::chrono::milliseconds maximum_run_;

    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::thread watchdog_;

    bool armed_{false};
    bool stopping_{false};
    bool tripped_{false};
    bool driving_{false};
    bool lease_active_{false};
    bool neutral_locked_{false};
    bool brake_active_{false};
    // F/B/R 电调硬件级防误挂倒车互锁：从电子刹车回中性后，重新正转前禁止二次 <neutral。
    bool brake_reverse_lock_{false};
    TimePoint refreshed_{};
    TimePoint started_{};
    TimePoint brake_started_at_{};
    int lock_fd_{-1};
};

// pigpio 由车辆驱动和云台共享，引用计数保证只初始化和终止一次。
bool pigpio_begin(std::string& error);
void pigpio_end() noexcept;
bool pigpio_active();
int pigpio_configure(int gpio, int frequency_hz, int pwm_range);
int pigpio_pwm(int gpio, int value);
int pigpio_hardware_pwm(int gpio, int frequency_hz, int value, int pwm_range);

}  // namespace rc::hal
