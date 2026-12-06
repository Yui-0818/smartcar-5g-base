// pwm_probe —— 电机起步阈值（电调死区）实车探针。不读相机，只写电机/转向 PWM。
//
// 用途：低速测试前先确认“给定 PWM 能不能让车从静止起步”，并定位起步 PWM 档位。
// 做法：先在中性位观测 1.5 s（电调解武装稳定），再按 --step 逐步抬 PWM，每档保持
//       --hold-ms，到达 --to 后保持 --top-hold-ms 观察是否稳定前进，最后逐档回中性。
// 证据：日志（.log）记录每档起点时间与保持过程；同目录 .csv 以 20 Hz 记录
//       t_s,pwm,steering，便于和摄像头录像/人工观测对齐。
//
// 用法（车端，需 root 才能开 pigpio）：
//   sudo ./build/pwm_probe --config-dir ../config --from 10200 --to 11800
//        --step 100 --hold-ms 800 --top-hold-ms 3000 --yes
//        --log-dir ./logs/pwm_probe
//
// 安全：GuardedVehicle 的 300 ms 命令租约 + 10 ms 看门狗 + max-run 总时限；
//       SIGINT/SIGTERM、任何异常、走到终点都先回中性并锁存。

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "common/config.hpp"
#include "common/log.hpp"
#include "common/types.hpp"
#include "hal/actuator.hpp"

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

struct Options {
    std::string config_dir{"config"};
    std::string log_dir;
    int from{0};          // 0 = 取 config.vehicle.motor_min
    int to{11800};
    int step{100};
    int hold_ms{800};
    int down_hold_ms{300};
    int top_hold_ms{3000};
    int settle_ms{1500};
    int steering{0};      // 0 = 取 config.vehicle.steering_center
    double max_run_s{90.0};
    bool yes{false};
    bool dry_run{false};
};

void print_help() {
    std::cout
        << "pwm_probe - motor startup threshold probe (no camera, PWM only)\n"
        << "  --config-dir <dir>   configuration directory (default: config)\n"
        << "  --log-dir <dir>      log/csv directory (default: vehicle logging dir)\n"
        << "  --from <pwm>         first step (default: vehicle.motor_min)\n"
        << "  --to <pwm>           top step (default: 11800)\n"
        << "  --step <pwm>         step size (default: 100)\n"
        << "  --hold-ms <n>        hold per step (default: 800)\n"
        << "  --top-hold-ms <n>    hold at --to after ramp (default: 3000)\n"
        << "  --settle-ms <n>      neutral settle before ramp (default: 1500)\n"
        << "  --steering <pwm>     steering PWM (default: vehicle.steering_center)\n"
        << "  --down-hold-ms <n>   hold per step while ramping down (default: 300)\n"
        << "  --max-run-s <s>      hard run limit enforced by GuardedVehicle (default: 90)\n"
        << "  --yes                skip the arming countdown (non-interactive runs)\n"
        << "  --dry-run            use the null driver: validate timing/args without GPIO\n"
        << "  --help\n";
}

bool parse_args(int argc, char** argv, Options& options, std::string& error) {
    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        const auto value = [&](const char* name) -> std::string {
            if (index + 1 >= argc)
                throw std::runtime_error(std::string("missing value for ") + name);
            return argv[++index];
        };
        try {
            if (argument == "--help" || argument == "-h") {
                print_help();
                std::exit(0);
            } else if (argument == "--config-dir") {
                options.config_dir = value("--config-dir");
            } else if (argument == "--log-dir") {
                options.log_dir = value("--log-dir");
            } else if (argument == "--from") {
                options.from = std::stoi(value("--from"));
            } else if (argument == "--to") {
                options.to = std::stoi(value("--to"));
            } else if (argument == "--step") {
                options.step = std::stoi(value("--step"));
            } else if (argument == "--hold-ms") {
                options.hold_ms = std::stoi(value("--hold-ms"));
            } else if (argument == "--down-hold-ms") {
                options.down_hold_ms = std::stoi(value("--down-hold-ms"));
            } else if (argument == "--top-hold-ms") {
                options.top_hold_ms = std::stoi(value("--top-hold-ms"));
            } else if (argument == "--settle-ms") {
                options.settle_ms = std::stoi(value("--settle-ms"));
            } else if (argument == "--steering") {
                options.steering = std::stoi(value("--steering"));
            } else if (argument == "--max-run-s") {
                options.max_run_s = std::stod(value("--max-run-s"));
            } else if (argument == "--yes") {
                options.yes = true;
            } else if (argument == "--dry-run") {
                options.dry_run = true;
            } else {
                error = "unknown argument: " + argument;
                return false;
            }
        } catch (const std::exception& exception) {
            error = exception.what();
            return false;
        }
    }
    if (options.step < 10 || options.step > 2000) {
        error = "--step must be in [10, 2000]";
        return false;
    }
    if (options.hold_ms < 100 || options.hold_ms > 20000) {
        error = "--hold-ms must be in [100, 20000]";
        return false;
    }
    if (options.top_hold_ms < 0 || options.top_hold_ms > 60000) {
        error = "--top-hold-ms must be in [0, 60000]";
        return false;
    }
    if (options.settle_ms < 0 || options.settle_ms > 10000) {
        error = "--settle-ms must be in [0, 10000]";
        return false;
    }
    if (!(options.max_run_s >= 5.0 && options.max_run_s <= 3600.0)) {
        error = "--max-run-s must be in [5, 3600]";
        return false;
    }
    return true;
}

std::string csv_path_for(const std::string& log_path) {
    if (log_path.empty()) return {};
    const std::string suffix = ".log";
    if (log_path.size() > suffix.size() &&
        log_path.compare(log_path.size() - suffix.size(), suffix.size(), suffix) == 0) {
        return log_path.substr(0, log_path.size() - suffix.size()) + ".csv";
    }
    return log_path + ".csv";
}

std::string fmt_seconds(const double seconds) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(3) << seconds;
    return stream.str();
}

// 逐档抬/降 PWM。每 50 ms 提交一次，保证不触发 300 ms 租约。
bool hold_level(rc::hal::GuardedVehicle& vehicle, const int pwm, const int steering,
                const int hold_ms, const double t_origin_s, std::ofstream& csv,
                const bool log_holds, const char* tag) {
    using clock = std::chrono::steady_clock;
    static constexpr auto tick = std::chrono::milliseconds(50);
    const auto begin = clock::now();
    auto next_sample = begin;
    bool logged_midway = false;
    while (!g_stop) {
        const auto now = clock::now();
        const double t_s =
            t_origin_s + std::chrono::duration<double>(now - begin).count() + 0.0;
        // 实际时间以调用方给出的起点为准，这里只补本档内部偏移
        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                    now - begin)
                                    .count();
        if (now >= next_sample) {
            rc::PwmCommand command{};
            command.steering = steering;
            command.motor = pwm;
            vehicle.submit(command);
            if (vehicle.tripped())
                throw std::runtime_error("watchdog latched while holding pwm=" +
                                         std::to_string(pwm));
            if (csv.is_open()) {
                csv << fmt_seconds(t_s) << ',' << pwm << ',' << steering << '\n';
                csv.flush();
            }
            next_sample = now + tick;
        }
        if (log_holds && !logged_midway && elapsed_ms >= hold_ms / 2) {
            logged_midway = true;
            rc::Logger::instance().info(std::string("hold ") + tag + " pwm=" +
                                        std::to_string(pwm) + " t=+" +
                                        fmt_seconds(t_s) + " s");
        }
        if (elapsed_ms >= hold_ms) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return !g_stop;
}

}  // namespace

int main(int argc, char** argv) {
    std::cout << std::unitbuf;
    Options options;
    std::string error;
    if (!parse_args(argc, argv, options, error)) {
        std::cerr << error << "\n";
        print_help();
        return 2;
    }
    install_signal_handlers();

    rc::AppConfig config;
    try {
        config = rc::load_config(options.config_dir);
    } catch (const std::exception& exception) {
        std::cerr << "config error: " << exception.what() << "\n";
        return 2;
    }

    const int motor_neutral = config.vehicle.motor_neutral;
    const int motor_min = config.vehicle.motor_min;
    const int motor_max = config.vehicle.motor_max;
    const int steer_min = config.vehicle.steering_min;
    const int steer_max = config.vehicle.steering_max;
    const int steer_center = config.vehicle.steering_center;

    const int from = options.from > 0 ? options.from : motor_min;
    const int to = options.to;
    const int steering = options.steering > 0 ? options.steering : steer_center;

    if (to < from) {
        std::cerr << "--to must be >= --from\n";
        return 2;
    }
    if (from < motor_min || to > motor_max) {
        std::cerr << "requested range " << from << ".." << to
                  << " outside motor envelope " << motor_min << ".." << motor_max << "\n";
        return 2;
    }
    if (steering < steer_min || steering > steer_max) {
        std::cerr << "steering " << steering << " outside envelope " << steer_min << ".."
                  << steer_max << "\n";
        return 2;
    }

    std::vector<int> levels;
    for (int pwm = from; pwm <= to; pwm += options.step) levels.push_back(pwm);
    if (levels.empty() || levels.back() != to) levels.push_back(to);

    std::string log_dir = options.log_dir;
    if (log_dir.empty()) log_dir = config.runtime.logging.directory;
    rc::Logger& logger = rc::Logger::instance();
    if (!logger.open(log_dir, "pwm_probe", error)) {
        std::cerr << error << "\n";
        return 2;
    }
    const std::string csv_path = csv_path_for(logger.file_path());
    std::ofstream csv(csv_path, std::ios::out | std::ios::trunc);
    if (csv.is_open()) csv << "t_s,pwm,steering\n";

    logger.info("pwm_probe start");
    logger.info("envelope motor " + std::to_string(motor_min) + ".." +
                std::to_string(motor_max) + " neutral=" + std::to_string(motor_neutral) +
                " steering " + std::to_string(steer_min) + ".." +
                std::to_string(steer_max) + " center=" + std::to_string(steer_center));
    logger.info("ramp from=" + std::to_string(from) + " to=" + std::to_string(to) +
                " step=" + std::to_string(options.step) + " levels=" +
                std::to_string(levels.size()) + " hold_ms=" +
                std::to_string(options.hold_ms) + " top_hold_ms=" +
                std::to_string(options.top_hold_ms) + " settle_ms=" +
                std::to_string(options.settle_ms) + " steering=" + std::to_string(steering) +
                " max_run_s=" + fmt_seconds(options.max_run_s));
    logger.info("csv=" + csv_path);
    if (to > 12000)
        logger.warn("top pwm " + std::to_string(to) +
                    " exceeds the 12000 low-speed envelope; make sure the track is clear");

    std::unique_ptr<rc::hal::GuardedVehicle> vehicle;
    try {
        auto driver = rc::hal::make_vehicle_driver(config.vehicle, options.dry_run);
        install_signal_handlers();
        vehicle = std::make_unique<rc::hal::GuardedVehicle>(
            std::move(driver), rc::hal::make_profile(config.vehicle),
            std::chrono::milliseconds(config.vehicle.lease_ms),
            std::chrono::milliseconds(
                static_cast<long long>(options.max_run_s * 1000.0)));
        logger.info(std::string("actuator driver ready") +
                    (options.dry_run ? " (dry-run: null driver, no GPIO)" : "") +
                    "; lock=" + config.vehicle.lock_file);
    } catch (const std::exception& exception) {
        logger.error(std::string("actuator setup failed: ") + exception.what());
        return 2;
    }

    if (!options.yes) {
        for (int count = 5; count > 0 && !g_stop; --count) {
            logger.info("arming in " + std::to_string(count) + " s (ctrl-c to abort)");
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
    } else {
        logger.info("arming immediately (--yes)");
    }
    if (g_stop) {
        logger.warn("interrupted before arming; motors untouched");
        return 0;
    }

    const auto t_origin = std::chrono::steady_clock::now();
    const auto elapsed_s = [&]() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - t_origin)
            .count();
    };

    int exit_code = 0;
    try {
        vehicle->arm();
        install_signal_handlers();
        logger.info("armed; settling at neutral for " + std::to_string(options.settle_ms) +
                    " ms (esc arm)");
        hold_level(*vehicle, motor_neutral, steering, options.settle_ms, elapsed_s(), csv,
                   false, "settle");
        logger.info("settle done, t=+" + fmt_seconds(elapsed_s()) + " s; ramp starts");
        for (std::size_t index = 0; index < levels.size() && !g_stop; ++index) {
            const int pwm = levels[index];
            logger.info("step " + std::to_string(index + 1) + "/" +
                        std::to_string(levels.size()) + " pwm=" + std::to_string(pwm) +
                        " t=+" + fmt_seconds(elapsed_s()) + " s");
            if (!hold_level(*vehicle, pwm, steering, options.hold_ms, elapsed_s(), csv, false,
                            "step"))
                break;
        }
        if (!g_stop && options.top_hold_ms > 0) {
            logger.info("top hold pwm=" + std::to_string(to) + " for " +
                        std::to_string(options.top_hold_ms) + " ms, t=+" +
                        fmt_seconds(elapsed_s()) + " s");
            if (!hold_level(*vehicle, to, steering, options.top_hold_ms, elapsed_s(), csv,
                            true, "top"))
                logger.warn("interrupted during top hold");
        }
        if (!g_stop) {
            logger.info("ramp down from pwm=" + std::to_string(to) + " t=+" +
                        fmt_seconds(elapsed_s()) + " s");
            for (auto it = levels.rbegin(); it != levels.rend() && !g_stop; ++it) {
                if (!hold_level(*vehicle, *it, steering, options.down_hold_ms, elapsed_s(),
                                csv, false, "down"))
                    break;
            }
        }
        vehicle->lock_neutral();
        logger.info(std::string("neutral locked") + (g_stop ? " (interrupted)" : "") +
                    " total=+" + fmt_seconds(elapsed_s()) + " s");
        if (g_stop) exit_code = 130;
    } catch (const std::exception& exception) {
        logger.error(std::string("probe aborted: ") + exception.what());
        try {
            vehicle->lock_neutral();
        } catch (...) {
        }
        exit_code = 3;
    }

    {
        std::ostringstream summary;
        summary << "step table (pwm -> t_start from run origin, ideal):";
        double t_cursor = options.settle_ms / 1000.0;
        for (std::size_t index = 0; index < levels.size(); ++index) {
            summary << "\n  #" << (index + 1) << " pwm=" << levels[index]
                    << " t=+" << fmt_seconds(t_cursor) << " s";
            t_cursor += options.hold_ms / 1000.0;
        }
        if (options.top_hold_ms > 0)
            summary << "\n  top pwm=" << to << " t=+" << fmt_seconds(t_cursor) << " s for "
                    << fmt_seconds(options.top_hold_ms / 1000.0) << " s";
        logger.info(summary.str());
    }
    logger.info("log=" + logger.file_path() + " csv=" + csv_path);
    if (csv.is_open()) csv.close();
    vehicle.reset();
    logger.close();
    return exit_code;
}
