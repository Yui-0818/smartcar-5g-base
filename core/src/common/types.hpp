#pragma once

#include <any>
#include <chrono>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include <opencv2/core.hpp>

namespace rc {

using Clock = std::chrono::steady_clock;
using TimePoint = Clock::time_point;

inline double seconds_between(TimePoint from, TimePoint to) noexcept {
    return std::chrono::duration<double>(to - from).count();
}

/// 相机原始帧（统一使用单调时钟采集时基）。
struct Frame {
    cv::Mat image;
    TimePoint captured_at{};
    std::uint64_t sequence{0};
};

/// 独立运动通道的 IMU 采样（用于区分欧拉角包与加速度/角速度包的新鲜度）。
struct ImuMotionSample {
    double value{0.0};
    TimePoint captured_at{};
    std::uint64_t sequence{0};
};

/// 车体坐标系 IMU 观测：
///   +forward_accel_mps2 = 车头向前加速（已扣静止零偏）
///   +yaw_deg / +yaw_rate_dps = 车头向左（逆时针）偏航
///   +pitch_deg / +pitch_rate_dps = 车头向上抬头
struct ImuObservation {
    bool valid{false};
    bool fresh{false};
    double forward_accel_mps2{0.0};
    double lateral_accel_mps2{0.0};
    double vertical_accel_mps2{9.80665};
    double pitch_rate_dps{0.0};
    double roll_rate_dps{0.0};
    double yaw_rate_dps{0.0};
    double pitch_deg{0.0};
    double roll_deg{0.0};
    double yaw_deg{0.0};
    TimePoint captured_at{};
    std::uint64_t sequence{0};
    ImuMotionSample forward_accel_sample;
    ImuMotionSample yaw_rate_sample;
};

/// 执行器底层 PWM 指令（直接送入 GuardedVehicle 安全护栏）。
struct PwmCommand {
    int steering{72};
    int motor{10000};
};

/// ---------------------------------------------------------------------------
/// 插件三层数据契约（严格单向：IPerception -> IMission -> IController -> GuardedVehicle）
/// 不包含任何具体赛题的私有状态或阈值，选手可通过 attributes 挂载自定义强类型对象。
/// ---------------------------------------------------------------------------

/// 感知层通用输出包。
struct PerceptionPacket {
    bool valid{false};
    TimePoint captured_at{};
    std::uint64_t sequence{0};
    double confidence{0.0};
    double roi_luma{0.0};

    /// 选手自定义感知结果扩展槽（例如车道线、障碍物、目标检测结果等，按 key 存取）。
    std::unordered_map<std::string, std::any> attributes;

    template <typename T>
    void set(const std::string& key, T value) {
        attributes[key] = std::move(value);
    }

    template <typename T>
    [[nodiscard]] const T* get(const std::string& key) const {
        const auto it = attributes.find(key);
        if (it == attributes.end()) return nullptr;
        return std::any_cast<T>(&it->second);
    }
};

/// 决策/规划层通用输出目标。
struct MotionGoal {
    bool valid{false};
    bool emergency_stop{false};       // 为 true 时强制触发安全停车
    bool hold_neutral{true};          // 为 true 时保持中位/停车
    double target_speed_mps{0.0};     // 期望车速（m/s）
    double target_steering_deg{0.0};  // 期望转向角（度，左正右负，具体映射由控制器插件定义）
    std::string mode{"idle"};         // 当前任务模式标签，仅用于遥测与日志

    // 可选云台与音频旁路请求
    bool has_gimbal_target{false};
    int gimbal_pan_pwm{72};
    int gimbal_tilt_pwm{73};

    bool has_audio_request{false};
    std::string audio_file;
    std::string audio_text;

    /// 选手自定义规划扩展槽（例如局部轨迹点、状态机上下文等）。
    std::unordered_map<std::string, std::any> attributes;

    template <typename T>
    void set(const std::string& key, T value) {
        attributes[key] = std::move(value);
    }

    template <typename T>
    [[nodiscard]] const T* get(const std::string& key) const {
        const auto it = attributes.find(key);
        if (it == attributes.end()) return nullptr;
        return std::any_cast<T>(&it->second);
    }
};

/// 控制层输出给安全护栏的执行器请求。
struct ActuatorCommand {
    bool valid{false};
    bool request_neutral{true};  // 为 true 时回中位（motor_neutral, steering_center）
    PwmCommand pwm{};
    std::string note;
};

}  // namespace rc
