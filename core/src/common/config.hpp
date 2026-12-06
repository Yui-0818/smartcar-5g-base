#pragma once

#include <string>
#include <unordered_map>

#include "common/build_info.hpp"

namespace rc {

struct GimbalConfig {
    int pan_gpio{22};
    int tilt_gpio{23};
    int frequency_hz{50};
    int pwm_range{1000};
    int pan_min{30};
    int pan_center{72};
    int pan_max{120};
    int tilt_min{58};
    int tilt_center{73};
    int tilt_max{120};
    int start_pan{72};
    int start_tilt{73};
    int max_step_pwm{1};
    int step_interval_ms{20};
};

struct ImuConfig {
    bool enabled{false};
    std::string device{"/dev/ttyUSB0"};
    int baud{9600};
    std::string forward_axis{"+y"};
    double yaw_sign{1.0};
    double pitch_sign{1.0};
    double timeout_s{0.35};
};

struct VehicleConfig {
    int steering_gpio{12};
    int motor_gpio{13};
    int steering_hz{50};
    int motor_hz{200};
    int steering_range{20000};
    int motor_range{40000};
    // 默认保守安全包络，实车使用前请先用 pwm_probe 标定并更新 vehicle.json。
    int steering_min{1200};
    int steering_center{1500};
    int steering_max{1800};
    int motor_neutral{10000};
    int motor_min{10200};
    int motor_max{12000};
    int motor_brake_min{8000};
    double motor_brake_max_window_s{0.35};
    // F/B/R 电调硬件防误挂倒车互锁：从电子刹车回中性后，重新正转前禁止二次 <neutral。
    bool fbr_reverse_interlock{false};
    double wheelbase_m{0.24};
    double width_m{0.28};
    double length_m{0.41};
    double front_bumper_x_m{0.33};
    double rear_overhang_m{0.08};
    int lease_ms{600};
    double max_run_s{900.0};
    std::string lock_file{"/run/lock/car-base-actuators.lock"};
    GimbalConfig gimbal;
    ImuConfig imu;
};

struct CameraControls {
    // -1 表示不写入该 V4L2 控制项。
    bool enabled{true};
    int auto_exposure{1};         // V4L2_CID_EXPOSURE_AUTO: 1 = 手动
    int exposure_absolute{150};   // V4L2_CID_EXPOSURE_ABSOLUTE
    int gain{8};
    int brightness{-1};
    int gamma{-1};
    int sharpness{-1};
    int white_balance_auto{-1};         // 0 = 手动
    int white_balance_temperature{-1};  // 2800..6500 K
    bool auto_regulate{true};
    int target_luma{100};
    int luma_tolerance{18};
    int min_exposure{1};
    int max_exposure{333};
    int min_gain{0};
    int max_gain{63};
    double adjust_period_s{0.8};
};

struct CameraConfig {
    // 建议使用 /dev/v4l/by-id/... 路径，避免 /dev/videoN 编号漂移。
    std::string device{"/dev/video0"};
    int width{640};
    int height{480};
    double fps{30.0};
    CameraControls controls;
};

struct StreamConfig {
    bool enabled{false};
    int udp_port{5005};
    int tcp_port{5006};
    std::string token{"change-me-token"};
    int jpeg_quality{80};
    int deadman_ms{500};
    double pan_rate_pwm_s{30.0};
    double tilt_rate_pwm_s{25.0};
};

struct LoggingConfig {
    std::string directory{"./logs"};
    bool save_frames{false};
    int save_every_n_frames{5};
    int jpeg_quality{85};
};

struct PluginSelection {
    std::string perception{"noop"};
    std::string mission{"noop"};
    std::string controller{"noop"};
    /// 通用扁平字符串参数表（runtime.json -> plugins.params），供自定义插件免改基座直接读取。
    std::unordered_map<std::string, std::string> params;
};

struct RuntimeConfig {
    double loop_hz{30.0};
    double arm_countdown_s{3.0};
    double initial_exposure_burst_s{2.5};
    std::string audio_script{"py/audio_speak.py"};
    StreamConfig stream;
    LoggingConfig logging;
    PluginSelection plugins;
};

struct AppConfig {
    VehicleConfig vehicle;
    CameraConfig main_camera;
    CameraConfig gimbal_camera;
    RuntimeConfig runtime;
};

/// 从指定目录加载 vehicle.json、camera.json、runtime.json 并校验安全边界。
AppConfig load_config(const std::string& config_dir);
void validate_config(const AppConfig& config);

}  // namespace rc
