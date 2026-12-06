#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "common/config.hpp"
#include "common/types.hpp"

namespace rc::hal {

// 将角度差归一化到 [-180, +180] 度。
[[nodiscard]] double wrap_angle_deg(double deg) noexcept;

// 纯无平台依赖的 WIT 11 字节串口协议解析器（0x55 帧头 + 累加和校验）。
// 支持通过 ImuConfig::forward_axis / yaw_sign / pitch_sign 配置安装朝向与轴重映射。
class WitImuParser {
public:
    explicit WitImuParser(const ImuConfig& config = ImuConfig{});

    void reset() noexcept;

    // 喂入任意长度串口字节流，返回本次完成更新的欧拉角（0x53）完整帧计数。
    int feed(const std::uint8_t* data, std::size_t size, TimePoint now);

    [[nodiscard]] ImuObservation latest(TimePoint now) const noexcept;
    [[nodiscard]] std::uint64_t valid_frames() const noexcept { return valid_frames_; }
    [[nodiscard]] std::uint64_t bad_checksums() const noexcept { return bad_checksums_; }
    [[nodiscard]] bool bias_ready() const noexcept { return bias_ready_; }

private:
    void handle_packet(const std::uint8_t pkt[11], TimePoint now) noexcept;

    ImuConfig config_;
    std::vector<std::uint8_t> buffer_;
    std::array<double, 3> raw_acc_{0.0, 0.0, 9.80665};
    std::array<double, 3> raw_gyro_{0.0, 0.0, 0.0};
    std::array<double, 3> raw_ang_{0.0, 0.0, 0.0};

    // 开机前若干帧自动估静止零偏（仅对加速度与角速度去零偏，不改欧拉角）。
    bool bias_ready_{false};
    int bias_samples_{0};
    std::uint64_t last_bias_accel_seq_{0};
    std::uint64_t last_bias_gyro_seq_{0};
    double sum_fwd_acc_{0.0};
    double sum_lat_acc_{0.0};
    double sum_yaw_rate_{0.0};
    double sum_pitch_rate_{0.0};
    double bias_fwd_acc_{0.0};
    double bias_lat_acc_{0.0};
    double bias_yaw_rate_{0.0};
    double bias_pitch_rate_{0.0};

    ImuObservation obs_{};
    std::uint64_t valid_frames_{0};
    std::uint64_t bad_checksums_{0};
};

// 后台非阻塞串口读取器：串口不存在或打开失败时优雅降级（ok()=false，latest().fresh=false），
// 不阻塞主控循环，不中断纯视觉降级运行。
class WitImuReader {
public:
    explicit WitImuReader(const ImuConfig& config);
    ~WitImuReader();

    WitImuReader(const WitImuReader&) = delete;
    WitImuReader& operator=(const WitImuReader&) = delete;

    bool start(std::string& error);
    void stop() noexcept;

    [[nodiscard]] bool running() const noexcept { return running_.load(); }
    [[nodiscard]] ImuObservation latest() const;
    [[nodiscard]] std::string status_summary() const;

private:
    void thread_main();

    ImuConfig config_;
    mutable std::mutex mutex_;
    WitImuParser parser_;
    std::atomic<bool> running_{false};
    std::thread worker_;
    int fd_{-1};
    std::string last_error_;
};

}  // namespace rc::hal
