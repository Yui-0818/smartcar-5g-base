#include <cassert>
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include <opencv2/core.hpp>

#include "common/config.hpp"
#include "hal/actuator.hpp"
#include "hal/exposure.hpp"
#include "plugin/interfaces.hpp"
#include "plugin/noop_plugins.hpp"
#include "plugin/runtime_engine.hpp"

namespace {

class MockDriver final : public rc::hal::VehicleDriver {
public:
    void initialize() override { initialized = true; }
    void write(const rc::PwmCommand& cmd) override {
        last_cmd = cmd;
        ++write_count;
    }
    void neutral() noexcept override { ++neutral_count; }

    bool initialized{false};
    rc::PwmCommand last_cmd{};
    int write_count{0};
    int neutral_count{0};
};

class CountingHalExtension final : public rc::plugin::IHalExtension {
public:
    explicit CountingHalExtension(int* counter) : counter_(counter) {}
    [[nodiscard]] std::string name() const override { return "counting_ext"; }
    void on_frame(rc::Frame&, rc::ImuObservation&, const rc::plugin::PluginContext&) override {
        if (counter_) ++(*counter_);
    }

private:
    int* counter_;
};

void test_guarded_vehicle_bounds_and_latch() {
    rc::VehicleConfig vcfg;
    vcfg.lock_file.clear();
    auto raw = std::make_unique<MockDriver>();
    auto* mock = raw.get();
    rc::hal::GuardedVehicle gv(std::move(raw), rc::hal::make_profile(vcfg),
                               std::chrono::milliseconds(150),
                               std::chrono::milliseconds(5000));
    gv.arm();
    assert(gv.armed());
    assert(!gv.tripped());

    gv.submit(rc::PwmCommand{vcfg.steering_center, vcfg.motor_min});
    assert(mock->write_count == 1);

    // 越界 PWM 必须触发安全锁存
    bool threw = false;
    try {
        gv.submit(rc::PwmCommand{vcfg.steering_max + 500, vcfg.motor_min});
    } catch (...) {
        threw = true;
    }
    assert(threw);
    assert(gv.tripped());
    gv.stop();
}

void test_exposure_luma_sampling() {
    cv::Mat dark(480, 640, CV_8UC3, cv::Scalar(40, 40, 40));
    cv::Mat bright(480, 640, CV_8UC3, cv::Scalar(200, 200, 200));
    const double luma_dark = rc::hal::sample_central_roi_luma(dark);
    const double luma_bright = rc::hal::sample_central_roi_luma(bright);
    assert(luma_dark > 35.0 && luma_dark < 45.0);
    assert(luma_bright > 195.0 && luma_bright < 205.0);
}

void test_plugin_pipeline_and_extension() {
    rc::AppConfig cfg;
    rc::plugin::PluginRegistry registry;
    rc::plugin::register_builtin_plugins(registry);
    int ext_hits = 0;
    registry.register_hal_extension("counter", [&] {
        return std::make_unique<CountingHalExtension>(&ext_hits);
    });

    rc::plugin::RuntimeEngine engine(cfg, registry.create_perception("noop"),
                                     registry.create_mission("noop"),
                                     registry.create_controller("noop"),
                                     registry.create_all_hal_extensions());
    std::string err;
    assert(engine.initialize(err));

    rc::Frame frame;
    frame.image = cv::Mat(480, 640, CV_8UC3, cv::Scalar(100, 100, 100));
    frame.sequence = 1;
    frame.captured_at = rc::Clock::now();
    rc::ImuObservation imu;

    const auto out = engine.step(frame, imu, 0.1, nullptr, nullptr, nullptr, nullptr, false);
    assert(out.executed);
    assert(out.neutral_enforced);
    assert(out.applied_pwm.motor == cfg.vehicle.motor_neutral);
    assert(out.applied_pwm.steering == cfg.vehicle.steering_center);
    assert(ext_hits == 1);
    engine.shutdown();
}

}  // namespace

int main() {
    test_guarded_vehicle_bounds_and_latch();
    test_exposure_luma_sampling();
    test_plugin_pipeline_and_extension();
    std::cout << "[test_foundation] ALL PASSED\n";
    return 0;
}
