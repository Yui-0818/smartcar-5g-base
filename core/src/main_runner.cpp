#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

#include "common/build_info.hpp"
#include "common/config.hpp"
#include "common/frame_writer.hpp"
#include "common/log.hpp"
#include "common/types.hpp"
#include "hal/actuator.hpp"
#include "hal/audio.hpp"
#include "hal/camera.hpp"
#include "hal/gimbal.hpp"
#include "hal/wit_imu.hpp"
#include "plugin/interfaces.hpp"
#include "plugin/noop_plugins.hpp"
#include "plugin/runtime_engine.hpp"

namespace {

volatile std::sig_atomic_t g_stop = 0;

void on_signal(int) { g_stop = 1; }

void install_signal_handlers() {
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
#if defined(SIGHUP)
    std::signal(SIGHUP, on_signal);
#endif
}

struct CliOptions {
    std::string config_dir{"config"};
    std::string mode{"vision"};  // vision | drive
    std::string perception;
    std::string mission;
    std::string controller;
    std::string log_dir;
    double max_run_s{0.0};
    bool yes{false};
    bool list_plugins{false};
};

void print_help() {
    std::cout
        << "car_runner - 5G 智能车开源基座主运行器（实时采集 + 三层插件管线 + 安全护栏）\n"
        << "用法:\n"
        << "  car_runner [--config-dir <dir>] [--mode vision|drive]\n"
        << "             [--perception <name>] [--mission <name>] [--controller <name>]\n"
        << "             [--max-run-s <sec>] [--log-dir <dir>] [--yes] [--list-plugins]\n";
}

bool parse_args(int argc, char** argv, CliOptions& opt, std::string& error) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto next_val = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) {
                throw std::runtime_error(std::string("missing value for ") + flag);
            }
            return argv[++i];
        };
        try {
            if (arg == "--help" || arg == "-h") {
                print_help();
                std::exit(0);
            } else if (arg == "--config-dir") {
                opt.config_dir = next_val("--config-dir");
            } else if (arg == "--mode") {
                opt.mode = next_val("--mode");
            } else if (arg == "--perception") {
                opt.perception = next_val("--perception");
            } else if (arg == "--mission") {
                opt.mission = next_val("--mission");
            } else if (arg == "--controller") {
                opt.controller = next_val("--controller");
            } else if (arg == "--max-run-s") {
                opt.max_run_s = std::stod(next_val("--max-run-s"));
            } else if (arg == "--log-dir") {
                opt.log_dir = next_val("--log-dir");
            } else if (arg == "--yes") {
                opt.yes = true;
            } else if (arg == "--list-plugins") {
                opt.list_plugins = true;
            } else {
                error = "unknown argument: " + arg;
                return false;
            }
        } catch (const std::exception& e) {
            error = e.what();
            return false;
        }
    }
    if (opt.mode != "vision" && opt.mode != "drive") {
        error = "invalid --mode (expected vision or drive): " + opt.mode;
        return false;
    }
    return true;
}

/// 选手自定义插件注册入口：在此注册自研的 IPerception / IMission / IController / IHalExtension。
void register_user_plugins(rc::plugin::PluginRegistry& registry) {
    (void)registry;
    // 示例：
    // registry.register_perception("my_vision", [] { return std::make_unique<MyVision>(); });
    // registry.register_mission("my_mission", [] { return std::make_unique<MyMission>(); });
    // registry.register_controller("my_ctrl", [] { return std::make_unique<MyController>(); });
}

}  // namespace

int main(int argc, char** argv) {
    install_signal_handlers();

    CliOptions opt;
    std::string err;
    if (!parse_args(argc, argv, opt, err)) {
        std::cerr << "[car_runner] 参数错误: " << err << "\n";
        return 2;
    }

    rc::plugin::PluginRegistry registry;
    rc::plugin::register_builtin_plugins(registry);
    register_user_plugins(registry);

    if (opt.list_plugins) {
        std::cout << "已注册插件:\n  perception:";
        for (const auto& n : registry.list_perceptions()) std::cout << " " << n;
        std::cout << "\n  mission:";
        for (const auto& n : registry.list_missions()) std::cout << " " << n;
        std::cout << "\n  controller:";
        for (const auto& n : registry.list_controllers()) std::cout << " " << n;
        std::cout << "\n";
        return 0;
    }

    rc::AppConfig config;
    try {
        config = rc::load_config(opt.config_dir);
    } catch (const std::exception& e) {
        std::cerr << "[car_runner] 配置加载失败: " << e.what() << "\n";
        return 2;
    }

    if (!opt.perception.empty()) config.runtime.plugins.perception = opt.perception;
    if (!opt.mission.empty()) config.runtime.plugins.mission = opt.mission;
    if (!opt.controller.empty()) config.runtime.plugins.controller = opt.controller;
    if (!opt.log_dir.empty()) config.runtime.logging.directory = opt.log_dir;
    if (opt.max_run_s > 0.0) config.vehicle.max_run_s = opt.max_run_s;

    const bool drive_mode = (opt.mode == "drive");

    std::unique_ptr<rc::plugin::IPerception> perception;
    std::unique_ptr<rc::plugin::IMission> mission;
    std::unique_ptr<rc::plugin::IController> controller;
    try {
        perception = registry.create_perception(config.runtime.plugins.perception);
        mission = registry.create_mission(config.runtime.plugins.mission);
        controller = registry.create_controller(config.runtime.plugins.controller);
    } catch (const std::exception& e) {
        std::cerr << "[car_runner] 插件实例化失败: " << e.what() << "\n";
        return 2;
    }

    rc::plugin::RuntimeEngine engine(config, std::move(perception), std::move(mission),
                                     std::move(controller),
                                     registry.create_all_hal_extensions());
    if (!engine.initialize(err)) {
        std::cerr << "[car_runner] 引擎初始化失败: " << err << "\n";
        return 1;
    }

    auto camera = rc::hal::make_live_camera(config.main_camera, err);
    if (!camera || !camera->start(err)) {
        std::cerr << "[car_runner] 相机启动失败: " << err << "\n";
        return 1;
    }

    std::unique_ptr<rc::hal::WitImuReader> imu_reader;
    if (config.vehicle.imu.enabled) {
        imu_reader = std::make_unique<rc::hal::WitImuReader>(config.vehicle.imu);
        std::string imu_err;
        if (!imu_reader->start(imu_err)) {
            std::cerr << "[car_runner] IMU 启动降级: " << imu_err << "\n";
        }
    }

    std::unique_ptr<rc::hal::GuardedVehicle> vehicle;
    if (drive_mode) {
        if (!opt.yes && config.runtime.arm_countdown_s > 0.0) {
            std::cout << "[car_runner] drive 模式将在 " << config.runtime.arm_countdown_s
                      << " 秒后武装底盘，按 Ctrl+C 取消...\n";
            const auto wait_end =
                rc::Clock::now() +
                std::chrono::duration_cast<rc::Clock::duration>(
                    std::chrono::duration<double>(config.runtime.arm_countdown_s));
            while (!g_stop && rc::Clock::now() < wait_end) {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            if (g_stop) {
                camera->stop();
                return 0;
            }
        }
        try {
            auto driver = rc::hal::make_vehicle_driver(config.vehicle, false);
            vehicle = std::make_unique<rc::hal::GuardedVehicle>(
                std::move(driver), rc::hal::make_profile(config.vehicle),
                std::chrono::milliseconds(config.vehicle.lease_ms),
                std::chrono::milliseconds(static_cast<int>(config.vehicle.max_run_s * 1000.0)));
            vehicle->arm();
        } catch (const std::exception& e) {
            std::cerr << "[car_runner] 底盘安全护栏初始化失败: " << e.what() << "\n";
            camera->stop();
            return 1;
        }
    }

    rc::hal::Audio audio;
    const auto start_time = rc::Clock::now();
    const auto period = std::chrono::duration_cast<rc::Clock::duration>(
        std::chrono::duration<double>(1.0 / config.runtime.loop_hz));

    std::cout << "[car_runner] 运行中 | mode=" << opt.mode
              << " | perception=" << config.runtime.plugins.perception
              << " | mission=" << config.runtime.plugins.mission
              << " | controller=" << config.runtime.plugins.controller << "\n";

    std::uint64_t last_seq = 0;
    while (!g_stop) {
        const auto loop_start = rc::Clock::now();
        const double elapsed_s = rc::seconds_between(start_time, loop_start);
        if (elapsed_s >= config.vehicle.max_run_s) {
            std::cout << "[car_runner] 达到 max_run_s 上限，安全退出。\n";
            break;
        }

        rc::Frame frame;
        if (!camera->latest(frame) || frame.sequence == last_seq) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }
        last_seq = frame.sequence;

        rc::ImuObservation imu;
        if (imu_reader) {
            imu = imu_reader->latest();
        }

        const auto outcome =
            engine.step(frame, imu, elapsed_s, camera.get(), vehicle.get(), nullptr, &audio,
                        drive_mode);

        if (engine.ticks() % 30 == 0) {
            std::cout << "[car_runner] t=" << elapsed_s << "s seq=" << frame.sequence
                      << " mode=" << outcome.goal.mode
                      << " neutral=" << (outcome.neutral_enforced ? 1 : 0)
                      << " pwm=(" << outcome.applied_pwm.steering << ","
                      << outcome.applied_pwm.motor << ")"
                      << " exp=" << engine.exposure().telemetry_pair() << "\n";
        }

        if (drive_mode && vehicle && vehicle->tripped()) {
            std::cerr << "[car_runner] GuardedVehicle 触发安全锁存，终止运行。\n";
            break;
        }

        const auto spent = rc::Clock::now() - loop_start;
        if (spent < period) {
            std::this_thread::sleep_for(period - spent);
        }
    }

    if (vehicle) vehicle->stop();
    if (imu_reader) imu_reader->stop();
    camera->stop();
    engine.shutdown();
    return 0;
}
