#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>

#include "common/config.hpp"
#include "hal/actuator.hpp"
#include "hal/camera.hpp"
#include "hal/gimbal.hpp"

namespace rc::hal {

struct RcControlPacket {
    std::int64_t seq{0};
    std::int64_t client_ms{0};
    bool up{false};
    bool down{false};
    bool left{false};
    bool right{false};
};

// 解析 pc_client.py 发送的 UDP JSON 包（magic="rc2026", version=1）。
// 跨平台实现，便于离线单测覆盖协议与安全限幅逻辑。
bool parse_rc_control_packet(const std::string& payload, const std::string& expected_token,
                             RcControlPacket& out, std::string* reject_reason = nullptr);

// 根据当前云台 PWM 与按键状态推进一次 pan/tilt（松手与断连均保持原位不回中，tilt >= 58）。
void step_gimbal_angles(const GimbalConfig& cfg, bool up, bool down, bool left, bool right,
                        double dt_s, double pan_rate_pwm_s, double tilt_rate_pwm_s,
                        double& pan_f, double& tilt_f, int& pan_out, int& tilt_out);

struct GimbalStreamConfig {
    CameraConfig camera;
    GimbalConfig gimbal;
    int udp_port{5005};
    int tcp_port{5006};
    std::string token{};
    int jpeg_quality{75};
    int deadman_ms{500};
    double pan_rate_pwm_s{30.0};
    double tilt_rate_pwm_s{25.0};
    int motor_neutral{10000};
    int steering_center{71};
};

inline GimbalStreamConfig make_stream_config(const AppConfig& config) {
    GimbalStreamConfig sc;
    sc.camera = config.gimbal_camera;
    sc.gimbal = config.vehicle.gimbal;
    sc.udp_port = config.runtime.stream.udp_port;
    sc.tcp_port = config.runtime.stream.tcp_port;
    sc.token = config.runtime.stream.token;
    sc.jpeg_quality = config.runtime.stream.jpeg_quality;
    sc.deadman_ms = config.runtime.stream.deadman_ms;
    sc.pan_rate_pwm_s = config.runtime.stream.pan_rate_pwm_s;
    sc.tilt_rate_pwm_s = config.runtime.stream.tilt_rate_pwm_s;
    sc.motor_neutral = config.vehicle.motor_neutral;
    sc.steering_center = config.vehicle.steering_center;
    return sc;
}

// 云台图传与遥驾服务（兼容 remote_control/pc_client.py）：
// - UDP 5005：接收方向键控云台 pan/tilt（不控制底盘、松手不回中），回传 10Hz 遥测。
// - TCP 5006：按行 token 握手并连续发送 [4B big-endian len][JPEG]。
class GimbalStreamer {
public:
    explicit GimbalStreamer(GimbalStreamConfig config, Gimbal* external_gimbal = nullptr,
                            GuardedVehicle* vehicle = nullptr);
    ~GimbalStreamer();

    GimbalStreamer(const GimbalStreamer&) = delete;
    GimbalStreamer& operator=(const GimbalStreamer&) = delete;

    bool start(std::string& error);
    void stop() noexcept;

    [[nodiscard]] bool running() const noexcept { return running_.load(); }
    [[nodiscard]] int current_pan() const noexcept { return current_pan_.load(); }
    [[nodiscard]] int current_tilt() const noexcept { return current_tilt_.load(); }
    [[nodiscard]] std::uint64_t frames_sent() const noexcept { return frames_sent_.load(); }
    [[nodiscard]] std::uint64_t udp_packets() const noexcept { return udp_packets_.load(); }

private:
#ifdef __linux__
    void udp_loop();
    void tcp_loop();
#endif

    GimbalStreamConfig config_;
    Gimbal* external_gimbal_{nullptr};
    GuardedVehicle* vehicle_{nullptr};

    std::unique_ptr<FrameSource> camera_;
    std::unique_ptr<Gimbal> owned_gimbal_;
    Gimbal* active_gimbal_{nullptr};

    std::atomic<bool> running_{false};
    std::atomic<int> current_pan_{72};
    std::atomic<int> current_tilt_{73};
    std::atomic<std::uint64_t> frames_sent_{0};
    std::atomic<std::uint64_t> udp_packets_{0};

#ifdef __linux__
    int udp_fd_{-1};
    int tcp_listen_fd_{-1};
    std::thread udp_thread_;
    std::thread tcp_thread_;
#endif
};

}  // namespace rc::hal
