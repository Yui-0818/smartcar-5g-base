#include "common/config.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <sstream>
#include <stdexcept>
#include <string>

#include <opencv2/core.hpp>

namespace rc {
namespace {

using Node = cv::FileNode;

[[nodiscard]] bool present(const Node& node, const char* key) {
    if (node.empty()) return false;
    const Node value = node[key];
    return !value.isNone() && !value.empty();
}

[[nodiscard]] double number(const Node& node, const char* key, const double fallback) {
    if (!present(node, key)) return fallback;
    const Node value = node[key];
    if (!value.isInt() && !value.isReal()) {
        throw std::runtime_error(std::string("config key is not numeric: ") + key);
    }
    const double v = static_cast<double>(value);
    if (!std::isfinite(v)) {
        throw std::runtime_error(std::string("config key is not finite: ") + key);
    }
    return v;
}

[[nodiscard]] int integer(const Node& node, const char* key, const int fallback) {
    return static_cast<int>(number(node, key, static_cast<double>(fallback)));
}

[[nodiscard]] bool boolean(const Node& node, const char* key, const bool fallback) {
    if (!present(node, key)) return fallback;
    const Node value = node[key];
    if (value.isInt()) return static_cast<int>(value) != 0;
    if (value.isReal()) {
        const double num = static_cast<double>(value);
        if (std::abs(num) < 1e-9) return false;
        if (std::abs(num - 1.0) < 1e-9) return true;
        throw std::runtime_error(std::string("config key is not a boolean (0/1 only): ") + key);
    }
    if (value.isString()) {
        std::string text = static_cast<std::string>(value);
        std::transform(text.begin(), text.end(), text.begin(),
                       [](const unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
        if (text == "true" || text == "1" || text == "yes" || text == "on") return true;
        if (text == "false" || text == "0" || text == "no" || text == "off") return false;
    }
    throw std::runtime_error(std::string("config key is not a boolean: ") + key);
}

[[nodiscard]] std::string text(const Node& node, const char* key, const std::string& fallback) {
    if (!present(node, key)) return fallback;
    const Node value = node[key];
    if (!value.isString()) {
        throw std::runtime_error(std::string("config key is not a string: ") + key);
    }
    return static_cast<std::string>(value);
}

cv::FileStorage open_json_if_exists(const std::filesystem::path& path, const bool required) {
    if (!std::filesystem::exists(path)) {
        if (required) {
            throw std::runtime_error("missing required config file: " + path.string());
        }
        return {};
    }
    cv::FileStorage fs(path.string(), cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
    if (!fs.isOpened()) {
        throw std::runtime_error("failed to parse JSON config file: " + path.string());
    }
    return fs;
}

void load_camera_controls(const Node& node, CameraControls& c) {
    if (node.empty()) return;
    c.enabled = boolean(node, "enabled", c.enabled);
    c.auto_exposure = integer(node, "auto_exposure", c.auto_exposure);
    c.exposure_absolute = integer(node, "exposure_absolute", c.exposure_absolute);
    c.gain = integer(node, "gain", c.gain);
    c.brightness = integer(node, "brightness", c.brightness);
    c.gamma = integer(node, "gamma", c.gamma);
    c.sharpness = integer(node, "sharpness", c.sharpness);
    c.white_balance_auto = integer(node, "white_balance_auto", c.white_balance_auto);
    c.white_balance_temperature =
        integer(node, "white_balance_temperature", c.white_balance_temperature);
    c.auto_regulate = boolean(node, "auto_regulate", c.auto_regulate);
    c.target_luma = integer(node, "target_luma", c.target_luma);
    c.luma_tolerance = integer(node, "luma_tolerance", c.luma_tolerance);
    c.min_exposure = integer(node, "min_exposure", c.min_exposure);
    c.max_exposure = integer(node, "max_exposure", c.max_exposure);
    c.min_gain = integer(node, "min_gain", c.min_gain);
    c.max_gain = integer(node, "max_gain", c.max_gain);
    c.adjust_period_s = number(node, "adjust_period_s", c.adjust_period_s);
}

void load_camera(const Node& node, CameraConfig& cam) {
    if (node.empty()) return;
    cam.device = text(node, "device", cam.device);
    cam.width = integer(node, "width", cam.width);
    cam.height = integer(node, "height", cam.height);
    cam.fps = number(node, "fps", cam.fps);
    load_camera_controls(node["controls"], cam.controls);
}

void load_vehicle(const Node& root, VehicleConfig& v) {
    if (root.empty()) return;
    v.steering_gpio = integer(root, "steering_gpio", v.steering_gpio);
    v.motor_gpio = integer(root, "motor_gpio", v.motor_gpio);
    v.steering_hz = integer(root, "steering_hz", v.steering_hz);
    v.motor_hz = integer(root, "motor_hz", v.motor_hz);
    v.steering_range = integer(root, "steering_range", v.steering_range);
    v.motor_range = integer(root, "motor_range", v.motor_range);
    v.steering_min = integer(root, "steering_min", v.steering_min);
    v.steering_center = integer(root, "steering_center", v.steering_center);
    v.steering_max = integer(root, "steering_max", v.steering_max);
    v.motor_neutral = integer(root, "motor_neutral", v.motor_neutral);
    v.motor_min = integer(root, "motor_min", v.motor_min);
    v.motor_max = integer(root, "motor_max", v.motor_max);
    v.motor_brake_min = integer(root, "motor_brake_min", v.motor_brake_min);
    v.motor_brake_max_window_s =
        number(root, "motor_brake_max_window_s", v.motor_brake_max_window_s);
    v.fbr_reverse_interlock = boolean(root, "fbr_reverse_interlock", v.fbr_reverse_interlock);
    v.wheelbase_m = number(root, "wheelbase_m", v.wheelbase_m);
    v.width_m = number(root, "width_m", v.width_m);
    v.length_m = number(root, "length_m", v.length_m);
    v.front_bumper_x_m = number(root, "front_bumper_x_m", v.front_bumper_x_m);
    v.rear_overhang_m = number(root, "rear_overhang_m", v.rear_overhang_m);
    v.lease_ms = integer(root, "lease_ms", v.lease_ms);
    v.max_run_s = number(root, "max_run_s", v.max_run_s);
    v.lock_file = text(root, "lock_file", v.lock_file);

    const Node g = root["gimbal"];
    if (!g.empty()) {
        v.gimbal.pan_gpio = integer(g, "pan_gpio", v.gimbal.pan_gpio);
        v.gimbal.tilt_gpio = integer(g, "tilt_gpio", v.gimbal.tilt_gpio);
        v.gimbal.frequency_hz = integer(g, "frequency_hz", v.gimbal.frequency_hz);
        v.gimbal.pwm_range = integer(g, "pwm_range", v.gimbal.pwm_range);
        v.gimbal.pan_min = integer(g, "pan_min", v.gimbal.pan_min);
        v.gimbal.pan_center = integer(g, "pan_center", v.gimbal.pan_center);
        v.gimbal.pan_max = integer(g, "pan_max", v.gimbal.pan_max);
        v.gimbal.tilt_min = integer(g, "tilt_min", v.gimbal.tilt_min);
        v.gimbal.tilt_center = integer(g, "tilt_center", v.gimbal.tilt_center);
        v.gimbal.tilt_max = integer(g, "tilt_max", v.gimbal.tilt_max);
        v.gimbal.start_pan = integer(g, "start_pan", v.gimbal.start_pan);
        v.gimbal.start_tilt = integer(g, "start_tilt", v.gimbal.start_tilt);
        v.gimbal.max_step_pwm = integer(g, "max_step_pwm", v.gimbal.max_step_pwm);
        v.gimbal.step_interval_ms = integer(g, "step_interval_ms", v.gimbal.step_interval_ms);
    }

    const Node imu = root["imu"];
    if (!imu.empty()) {
        v.imu.enabled = boolean(imu, "enabled", v.imu.enabled);
        v.imu.device = text(imu, "device", v.imu.device);
        v.imu.baud = integer(imu, "baud", v.imu.baud);
        v.imu.forward_axis = text(imu, "forward_axis", v.imu.forward_axis);
        v.imu.yaw_sign = number(imu, "yaw_sign", v.imu.yaw_sign);
        v.imu.pitch_sign = number(imu, "pitch_sign", v.imu.pitch_sign);
        v.imu.timeout_s = number(imu, "timeout_s", v.imu.timeout_s);
    }
}

void load_runtime(const Node& root, RuntimeConfig& r) {
    if (root.empty()) return;
    r.loop_hz = number(root, "loop_hz", r.loop_hz);
    r.arm_countdown_s = number(root, "arm_countdown_s", r.arm_countdown_s);
    r.initial_exposure_burst_s =
        number(root, "initial_exposure_burst_s", r.initial_exposure_burst_s);
    r.audio_script = text(root, "audio_script", r.audio_script);

    const Node s = root["stream"];
    if (!s.empty()) {
        r.stream.enabled = boolean(s, "enabled", r.stream.enabled);
        r.stream.udp_port = integer(s, "udp_port", r.stream.udp_port);
        r.stream.tcp_port = integer(s, "tcp_port", r.stream.tcp_port);
        r.stream.token = text(s, "token", r.stream.token);
        r.stream.jpeg_quality = integer(s, "jpeg_quality", r.stream.jpeg_quality);
        r.stream.deadman_ms = integer(s, "deadman_ms", r.stream.deadman_ms);
        r.stream.pan_rate_pwm_s = number(s, "pan_rate_pwm_s", r.stream.pan_rate_pwm_s);
        r.stream.tilt_rate_pwm_s = number(s, "tilt_rate_pwm_s", r.stream.tilt_rate_pwm_s);
    }

    const Node log = root["logging"];
    if (!log.empty()) {
        r.logging.directory = text(log, "directory", r.logging.directory);
        r.logging.save_frames = boolean(log, "save_frames", r.logging.save_frames);
        r.logging.save_every_n_frames =
            integer(log, "save_every_n_frames", r.logging.save_every_n_frames);
        r.logging.jpeg_quality = integer(log, "jpeg_quality", r.logging.jpeg_quality);
    }

    const Node p = root["plugins"];
    if (!p.empty()) {
        r.plugins.perception = text(p, "perception", r.plugins.perception);
        r.plugins.mission = text(p, "mission", r.plugins.mission);
        r.plugins.controller = text(p, "controller", r.plugins.controller);
        const Node params = p["params"];
        if (!params.empty() && params.isMap()) {
            for (auto it = params.begin(); it != params.end(); ++it) {
                const Node item = *it;
                if (item.isString()) {
                    r.plugins.params[item.name()] = static_cast<std::string>(item);
                } else if (item.isInt()) {
                    r.plugins.params[item.name()] = std::to_string(static_cast<int>(item));
                } else if (item.isReal()) {
                    std::ostringstream oss;
                    oss << static_cast<double>(item);
                    r.plugins.params[item.name()] = oss.str();
                }
            }
        }
    }
}

}  // namespace

void validate_config(const AppConfig& config) {
    const auto& v = config.vehicle;
    if (v.steering_gpio < 0 || v.motor_gpio < 0 || v.steering_gpio == v.motor_gpio) {
        throw std::invalid_argument("invalid vehicle GPIO assignment");
    }
    if (v.steering_min <= 0 || v.steering_min > v.steering_center ||
        v.steering_center > v.steering_max || v.steering_max >= v.steering_range) {
        throw std::invalid_argument("invalid steering PWM envelope");
    }
    if (v.motor_neutral <= 0 || v.motor_brake_min < 7500 ||
        v.motor_brake_min >= v.motor_neutral || v.motor_neutral >= v.motor_min ||
        v.motor_min > v.motor_max || v.motor_max >= v.motor_range) {
        throw std::invalid_argument("invalid motor PWM envelope");
    }
    if (v.lease_ms < 50 || v.lease_ms > 2000) {
        throw std::invalid_argument("vehicle.lease_ms out of safe range [50, 2000]");
    }
    if (v.max_run_s <= 0.0 || v.max_run_s > 3600.0) {
        throw std::invalid_argument("vehicle.max_run_s out of safe range (0, 3600]");
    }
    if (config.main_camera.width <= 0 || config.main_camera.height <= 0 ||
        config.main_camera.fps <= 0.0) {
        throw std::invalid_argument("invalid main_camera geometry or fps");
    }
    if (config.runtime.loop_hz <= 0.0 || config.runtime.loop_hz > 200.0) {
        throw std::invalid_argument("runtime.loop_hz out of range (0, 200]");
    }
}

AppConfig load_config(const std::string& config_dir) {
    const std::filesystem::path dir(config_dir);
    AppConfig config;

    if (auto fs = open_json_if_exists(dir / "vehicle.json", true); fs.isOpened()) {
        load_vehicle(fs.root(), config.vehicle);
    }
    if (auto fs = open_json_if_exists(dir / "camera.json", false); fs.isOpened()) {
        load_camera(fs["main_camera"], config.main_camera);
        load_camera(fs["gimbal_camera"], config.gimbal_camera);
    }
    if (auto fs = open_json_if_exists(dir / "runtime.json", false); fs.isOpened()) {
        load_runtime(fs.root(), config.runtime);
    }

    validate_config(config);
    return config;
}

}  // namespace rc
