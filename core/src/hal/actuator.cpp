#include "hal/actuator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <sstream>
#include <stdexcept>
#include <utility>

#if defined(__linux__)
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#endif

#if defined(__linux__) && defined(RACE_WITH_PIGPIO)
#include <dlfcn.h>
#endif

namespace rc::hal {
namespace {

using namespace std::chrono_literals;

void validate_profile(const VehicleProfile& profile) {
    const bool ok =
        profile.steering_gpio >= 0 && profile.motor_gpio >= 0 &&
        profile.steering_gpio != profile.motor_gpio && profile.steering_hz > 0 &&
        profile.motor_hz > 0 && profile.steering_range > 10 && profile.motor_range > 10 &&
        profile.steering_min > 0 && profile.steering_min <= profile.steering_center &&
        profile.steering_center <= profile.steering_max &&
        profile.steering_max < profile.steering_range && profile.motor_neutral > 0 &&
        profile.motor_brake_min >= 7500 && profile.motor_brake_min < profile.motor_neutral &&
        std::isfinite(profile.motor_brake_max_window_s) &&
        (profile.allow_sustained_reverse ||
         (profile.motor_brake_max_window_s >= 0.05 && profile.motor_brake_max_window_s <= 1.50)) &&
        profile.motor_neutral < profile.motor_min && profile.motor_min <= profile.motor_max &&
        profile.motor_max < profile.motor_range;
    if (!ok) throw std::invalid_argument("invalid vehicle actuator profile");
}

class NullDriver final : public VehicleDriver {
public:
    void initialize() override {}
    void write(const PwmCommand&) override {}
    void neutral() noexcept override {}
};

#if defined(__linux__) && defined(RACE_WITH_PIGPIO)

template <class Function>
Function symbol(void* handle, const char* name) {
    void* address = dlsym(handle, name);
    if (!address) throw std::runtime_error(std::string("missing pigpio symbol: ") + name);
    Function result;
    static_assert(sizeof(result) == sizeof(address), "function pointer size mismatch");
    std::memcpy(&result, &address, sizeof(result));
    return result;
}

template <class Function>
Function optional_symbol(void* handle, const char* name) noexcept {
    void* address = dlsym(handle, name);
    if (!address) return nullptr;
    Function result;
    static_assert(sizeof(result) == sizeof(address), "function pointer size mismatch");
    std::memcpy(&result, &address, sizeof(result));
    return result;
}

struct PigpioState {
    std::mutex mutex;
    void* handle{nullptr};
    int references{0};
    bool active{false};
    std::uint32_t (*get_internals)(){nullptr};
    int (*set_internals)(std::uint32_t){nullptr};
    int (*cfg_clock)(unsigned, unsigned, unsigned){nullptr};
    int (*initialise)(){nullptr};
    void (*terminate)(){nullptr};
    int (*set_mode)(unsigned, unsigned){nullptr};
    int (*set_frequency)(unsigned, unsigned){nullptr};
    int (*set_range)(unsigned, unsigned){nullptr};
    int (*pwm)(unsigned, unsigned){nullptr};
    int (*hardware_pwm)(unsigned, unsigned, unsigned){nullptr};
};

PigpioState& pigpio_state() {
    static PigpioState state;
    return state;
}

#endif

}  // namespace

VehicleProfile make_profile(const VehicleConfig& config) {
    VehicleProfile profile;
    profile.steering_gpio = config.steering_gpio;
    profile.motor_gpio = config.motor_gpio;
    profile.steering_hz = config.steering_hz;
    profile.motor_hz = config.motor_hz;
    profile.steering_range = config.steering_range;
    profile.motor_range = config.motor_range;
    profile.steering_min = config.steering_min;
    profile.steering_center = config.steering_center;
    profile.steering_max = config.steering_max;
    profile.motor_neutral = config.motor_neutral;
    profile.motor_min = config.motor_min;
    profile.motor_max = config.motor_max;
    profile.motor_brake_min = config.motor_brake_min;
    profile.motor_brake_max_window_s = config.motor_brake_max_window_s;
    profile.fbr_reverse_interlock = config.fbr_reverse_interlock;
    profile.lock_file = config.lock_file;
    return profile;
}

bool pigpio_begin(std::string& error) {
#if defined(__linux__) && defined(RACE_WITH_PIGPIO)
    PigpioState& state = pigpio_state();
    std::lock_guard<std::mutex> lock(state.mutex);
    if (state.active) {
        ++state.references;
        return true;
    }
    state.handle = dlopen("libpigpio.so", RTLD_NOW | RTLD_LOCAL);
    if (!state.handle) state.handle = dlopen("libpigpio.so.1", RTLD_NOW | RTLD_LOCAL);
    if (!state.handle) {
        error = "cannot load libpigpio.so";
        return false;
    }
    try {
        state.get_internals =
            optional_symbol<std::uint32_t (*)()>(state.handle, "gpioCfgGetInternals");
        state.set_internals =
            optional_symbol<int (*)(std::uint32_t)>(state.handle, "gpioCfgSetInternals");
        state.cfg_clock = optional_symbol<int (*)(unsigned, unsigned, unsigned)>(
            state.handle, "gpioCfgClock");
        state.initialise = symbol<int (*)()>(state.handle, "gpioInitialise");
        state.terminate = symbol<void (*)()>(state.handle, "gpioTerminate");
        state.set_mode = symbol<int (*)(unsigned, unsigned)>(state.handle, "gpioSetMode");
        state.set_frequency =
            symbol<int (*)(unsigned, unsigned)>(state.handle, "gpioSetPWMfrequency");
        state.set_range = symbol<int (*)(unsigned, unsigned)>(state.handle, "gpioSetPWMrange");
        state.pwm = symbol<int (*)(unsigned, unsigned)>(state.handle, "gpioPWM");
        state.hardware_pwm = optional_symbol<int (*)(unsigned, unsigned, unsigned)>(
            state.handle, "gpioHardwarePWM");
    } catch (const std::exception& exception) {
        dlclose(state.handle);
        state.handle = nullptr;
        error = exception.what();
        return false;
    }
    if (state.get_internals && state.set_internals) {
        constexpr std::uint32_t kPiCfgNoSigHandler = 1u << 10;
        const std::uint32_t cfg = state.get_internals();
        state.set_internals(cfg | kPiCfgNoSigHandler);
    }
    if (state.cfg_clock) {
        // 强制 pigpio 使用 PCM 时钟（PI_CLOCK_PCM=1），避免占用 PWM 时钟导致板载 3.5 mm 音频失声。
        constexpr unsigned kPiClockPcm = 1u;
        state.cfg_clock(5u, kPiClockPcm, 0u);
    }
    if (state.initialise() < 0) {
        dlclose(state.handle);
        state.handle = nullptr;
        error = "gpioInitialise failed (need root and a free pigpio daemon?)";
        return false;
    }
    state.active = true;
    state.references = 1;
    return true;
#else
    error = "pigpio unavailable: build with -DWITH_PIGPIO=ON on Linux";
    return false;
#endif
}

void pigpio_end() noexcept {
#if defined(__linux__) && defined(RACE_WITH_PIGPIO)
    PigpioState& state = pigpio_state();
    std::lock_guard<std::mutex> lock(state.mutex);
    if (!state.active) return;
    if (state.references > 1) {
        --state.references;
        return;
    }
    state.terminate();
    state.active = false;
    state.references = 0;
    if (state.handle) dlclose(state.handle);
    state.handle = nullptr;
#endif
}

bool pigpio_active() {
#if defined(__linux__) && defined(RACE_WITH_PIGPIO)
    PigpioState& state = pigpio_state();
    std::lock_guard<std::mutex> lock(state.mutex);
    return state.active;
#else
    return false;
#endif
}

int pigpio_configure(const int gpio, const int frequency_hz, const int pwm_range) {
#if defined(__linux__) && defined(RACE_WITH_PIGPIO)
    PigpioState& state = pigpio_state();
    std::lock_guard<std::mutex> lock(state.mutex);
    if (!state.active) return -1;
    if (state.set_mode(static_cast<unsigned>(gpio), 1) < 0) return -1;
    if (state.set_frequency(static_cast<unsigned>(gpio),
                            static_cast<unsigned>(frequency_hz)) != frequency_hz)
        return -1;
    if (state.set_range(static_cast<unsigned>(gpio), static_cast<unsigned>(pwm_range)) < 0)
        return -1;
    return 0;
#else
    (void)gpio;
    (void)frequency_hz;
    (void)pwm_range;
    return -1;
#endif
}

int pigpio_pwm(const int gpio, const int value) {
#if defined(__linux__) && defined(RACE_WITH_PIGPIO)
    PigpioState& state = pigpio_state();
    std::lock_guard<std::mutex> lock(state.mutex);
    if (!state.active) return -1;
    return state.pwm(static_cast<unsigned>(gpio), static_cast<unsigned>(value));
#else
    (void)gpio;
    (void)value;
    return -1;
#endif
}

int pigpio_hardware_pwm(const int gpio, const int frequency_hz, const int value,
                        const int pwm_range) {
#if defined(__linux__) && defined(RACE_WITH_PIGPIO)
    if (frequency_hz <= 0 || pwm_range <= 0 || value < 0 || value > pwm_range) return -1;
    PigpioState& state = pigpio_state();
    std::lock_guard<std::mutex> lock(state.mutex);
    if (!state.active || !state.hardware_pwm) return -1;
    const double scaled =
        (static_cast<double>(value) * 1000000.0) / static_cast<double>(pwm_range);
    const unsigned duty = static_cast<unsigned>(std::clamp(std::llround(scaled), 0LL, 1000000LL));
    return state.hardware_pwm(static_cast<unsigned>(gpio),
                              static_cast<unsigned>(frequency_hz), duty);
#else
    (void)gpio;
    (void)frequency_hz;
    (void)value;
    (void)pwm_range;
    return -1;
#endif
}

namespace {

#if defined(__linux__) && defined(RACE_WITH_PIGPIO)
class PigpioDriver final : public VehicleDriver {
public:
    PigpioDriver(VehicleProfile profile, SteeringPwm steering_pwm)
        : profile_(std::move(profile)), steering_pwm_(steering_pwm) {
        validate_profile(profile_);
    }

    ~PigpioDriver() override {
        neutral();
        if (initialized_) pigpio_end();
    }

    void initialize() override {
        if (initialized_) throw std::logic_error("pigpio driver initialized twice");
        std::string error;
        if (!pigpio_begin(error)) throw std::runtime_error(error);
        initialized_ = true;
        use_steering_hw_pwm_ = steering_pwm_ == SteeringPwm::PreferHardware &&
            (profile_.steering_gpio == 12 || profile_.steering_gpio == 13 ||
             profile_.steering_gpio == 18 || profile_.steering_gpio == 19) &&
            pigpio_hardware_pwm(profile_.steering_gpio, profile_.steering_hz,
                                profile_.steering_center, profile_.steering_range) == 0;
        const bool steer_ok =
            use_steering_hw_pwm_ ||
            (pigpio_configure(profile_.steering_gpio, profile_.steering_hz,
                              profile_.steering_range) == 0 &&
             pigpio_pwm(profile_.steering_gpio, profile_.steering_center) >= 0);
        if (pigpio_configure(profile_.motor_gpio, profile_.motor_hz,
                             profile_.motor_range) != 0 ||
            pigpio_pwm(profile_.motor_gpio, profile_.motor_neutral) < 0 || !steer_ok) {
            neutral();
            throw std::runtime_error("failed to configure vehicle PWM pins");
        }
    }

    void write(const PwmCommand& command) override {
        if (!initialized_) throw std::logic_error("pigpio driver not initialized");
        const int steer_rc = use_steering_hw_pwm_
                                 ? pigpio_hardware_pwm(profile_.steering_gpio,
                                                       profile_.steering_hz, command.steering,
                                                       profile_.steering_range)
                                 : pigpio_pwm(profile_.steering_gpio, command.steering);
        if (steer_rc < 0 || pigpio_pwm(profile_.motor_gpio, command.motor) < 0) {
            throw std::runtime_error("pigpio PWM write failed");
        }
    }

    void neutral() noexcept override {
        if (!initialized_) return;
        pigpio_pwm(profile_.motor_gpio, profile_.motor_neutral);
        if (use_steering_hw_pwm_) {
            pigpio_hardware_pwm(profile_.steering_gpio, profile_.steering_hz,
                                profile_.steering_center, profile_.steering_range);
        } else {
            pigpio_pwm(profile_.steering_gpio, profile_.steering_center);
        }
    }

private:
    VehicleProfile profile_;
    SteeringPwm steering_pwm_;
    bool initialized_{false};
    bool use_steering_hw_pwm_{false};
};
#endif

}  // namespace

std::unique_ptr<VehicleDriver> make_vehicle_driver(const VehicleConfig& config,
                                                   const bool dry_run,
                                                   const SteeringPwm steering_pwm) {
    if (dry_run) return std::make_unique<NullDriver>();
#if defined(__linux__) && defined(RACE_WITH_PIGPIO)
    VehicleProfile profile = make_profile(config);
    validate_profile(profile);
    return std::make_unique<PigpioDriver>(std::move(profile), steering_pwm);
#else
    (void)config;
    (void)steering_pwm;
    throw std::runtime_error(
        "vehicle output unavailable: rebuild on Linux with -DWITH_PIGPIO=ON, "
        "or use --mode vision");
#endif
}

GuardedVehicle::GuardedVehicle(std::unique_ptr<VehicleDriver> driver,
                               VehicleProfile profile,
                               const std::chrono::milliseconds lease,
                               const std::chrono::milliseconds maximum_run)
    : driver_(std::move(driver)),
      profile_(std::move(profile)),
      lease_(lease),
      maximum_run_(maximum_run) {
    validate_profile(profile_);
    if (!driver_) throw std::invalid_argument("guarded vehicle requires a driver");
    if (lease_.count() <= 0 || lease_ > std::chrono::milliseconds(2000))
        throw std::invalid_argument("actuator lease out of range");
    if (maximum_run_ <= lease_ || maximum_run_ > std::chrono::seconds(3600))
        throw std::invalid_argument("actuator maximum run out of range");
}

GuardedVehicle::~GuardedVehicle() { stop(); }

void GuardedVehicle::acquire_lock() {
#if defined(__linux__)
    if (profile_.lock_file.empty()) return;
    lock_fd_ = ::open(profile_.lock_file.c_str(), O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW,
                      0600);
    if (lock_fd_ < 0 || ::flock(lock_fd_, LOCK_EX | LOCK_NB) != 0) {
        if (lock_fd_ >= 0) ::close(lock_fd_);
        lock_fd_ = -1;
        throw std::runtime_error(
            "cannot acquire actuator lock; another process may drive the car");
    }
#endif
}

void GuardedVehicle::release_lock() noexcept {
#if defined(__linux__)
    if (lock_fd_ >= 0) {
        ::flock(lock_fd_, LOCK_UN);
        ::close(lock_fd_);
        lock_fd_ = -1;
    }
#endif
}

void GuardedVehicle::arm() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (armed_ || stopping_ || tripped_)
        throw std::logic_error("vehicle already armed/stopped/tripped");
    acquire_lock();
    try {
        driver_->initialize();
        driver_->neutral();
    } catch (...) {
        release_lock();
        throw;
    }
    armed_ = true;
    driving_ = false;
    lease_active_ = false;
    neutral_locked_ = false;
    brake_active_ = false;
    brake_reverse_lock_ = false;
    refreshed_ = Clock::now();
    brake_started_at_ = TimePoint{};
    try {
        watchdog_ = std::thread(&GuardedVehicle::watch, this);
    } catch (...) {
        armed_ = false;
        driver_->neutral();
        release_lock();
        throw;
    }
}

void GuardedVehicle::submit(const PwmCommand& command) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!armed_ || stopping_ || tripped_)
        throw std::runtime_error("actuator is not armed or watchdog latched");

    const auto now = Clock::now();
    if (neutral_locked_) {
        // 停车锁定后忽略非中性驱动量并刷新喂狗时间，不触发 maximum_run_ 跳闸。
        driving_ = false;
        lease_active_ = false;
        brake_active_ = false;
        refreshed_ = now;
        try {
            driver_->neutral();
        } catch (...) {
            tripped_ = true;
            throw;
        }
        wake_.notify_all();
        return;
    }

    const bool steering_ok = command.steering >= profile_.steering_min &&
                             command.steering <= profile_.steering_max;
    const bool is_brake =
        command.motor >= profile_.motor_brake_min && command.motor < profile_.motor_neutral;
    const bool motor_ok =
        command.motor == profile_.motor_neutral || is_brake ||
        (command.motor >= profile_.motor_min && command.motor <= profile_.motor_max);
    if (!steering_ok || !motor_ok) {
        brake_active_ = false;
        tripped_ = true;
        driver_->neutral();
        std::ostringstream message;
        message << "actuator command outside hardware envelope: steering=" << command.steering
                << " (allowed [" << profile_.steering_min << ',' << profile_.steering_max
                << "]), motor=" << command.motor
                << " (allowed neutral {" << profile_.motor_neutral << "}, forward ["
                << profile_.motor_min << ',' << profile_.motor_max << "], brake ["
                << profile_.motor_brake_min << ',' << profile_.motor_neutral - 1 << "])";
        throw std::runtime_error(message.str());
    }

    // 提交时也检查租约，避免线程调度延迟把过期命令重新激活。
    if (lease_active_ &&
        (now - refreshed_ >= lease_ ||
         (driving_ && now - started_ >= maximum_run_))) {
        brake_active_ = false;
        tripped_ = true;
        driver_->neutral();
        throw std::runtime_error("actuator command lease expired or run deadline reached");
    }

    PwmCommand effective = command;
    const auto max_brake_window = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(profile_.motor_brake_max_window_s));
    if (is_brake && !profile_.allow_sustained_reverse) {
        if (profile_.fbr_reverse_interlock && brake_reverse_lock_) {
            // F/B/R 硬件防误挂倒车保护：刚释放过电子刹车且未重新正转前，屏蔽二次 <neutral，回中性。
            effective.motor = profile_.motor_neutral;
            brake_active_ = false;
        } else if (!brake_active_) {
            brake_active_ = true;
            brake_started_at_ = now;
        } else if (now - brake_started_at_ > max_brake_window) {
            brake_active_ = false;
            tripped_ = true;
            driver_->neutral();
            throw std::runtime_error("actuator reverse brake window exceeded");
        }
    } else {
        if (profile_.fbr_reverse_interlock && brake_active_ && !profile_.allow_sustained_reverse &&
            command.motor == profile_.motor_neutral) {
            // 电子刹车结束回到中性：锁存防倒车标记，直到下一次正转命令才解除。
            brake_reverse_lock_ = true;
        }
        if (command.motor > profile_.motor_neutral) {
            brake_reverse_lock_ = false;
        }
        brake_active_ = false;
    }

    lease_active_ = true;
    if (!driving_ && effective.motor != profile_.motor_neutral) {
        driving_ = true;
        started_ = now;
    }
    refreshed_ = now;
    try {
        driver_->write(effective);
    } catch (...) {
        brake_active_ = false;
        tripped_ = true;
        driver_->neutral();
        throw;
    }
    wake_.notify_all();
}

void GuardedVehicle::lock_neutral() {
    std::lock_guard<std::mutex> lock(mutex_);
    neutral_locked_ = true;
    driving_ = false;
    lease_active_ = false;
    brake_active_ = false;
    refreshed_ = Clock::now();
    if (armed_ && !stopping_ && !tripped_) {
        try {
            driver_->neutral();
        } catch (...) {
            tripped_ = true;
            throw;
        }
    }
    wake_.notify_all();
}

bool GuardedVehicle::neutral_locked() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return neutral_locked_;
}

void GuardedVehicle::watch() {
    const auto max_brake_window = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(profile_.motor_brake_max_window_s));
    std::unique_lock<std::mutex> lock(mutex_);
    while (!stopping_) {
        wake_.wait_for(lock, 10ms);
        if (stopping_) break;
        const auto now = Clock::now();
        if (!tripped_ && !neutral_locked_ &&
            ((lease_active_ && now - refreshed_ >= lease_) ||
             (driving_ && now - started_ >= maximum_run_) ||
             (brake_active_ && now - brake_started_at_ > max_brake_window))) {
            brake_active_ = false;
            tripped_ = true;
            driver_->neutral();
        }
    }
}

void GuardedVehicle::stop() noexcept {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
        if (armed_ || driving_) driver_->neutral();
        armed_ = false;
        driving_ = false;
        lease_active_ = false;
        brake_active_ = false;
    }
    wake_.notify_all();
    if (watchdog_.joinable()) watchdog_.join();
    release_lock();
}

bool GuardedVehicle::armed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return armed_;
}

bool GuardedVehicle::tripped() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return tripped_;
}

}  // namespace rc::hal
