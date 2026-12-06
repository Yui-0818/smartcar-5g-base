#include "hal/gimbal_streamer.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstring>
#include <sstream>
#include <vector>

#include "common/log.hpp"

#ifdef __linux__
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace rc::hal {
namespace {

using namespace std::chrono_literals;

bool find_json_value_start(const std::string& json, const std::string& key, std::size_t& pos) {
    const std::string pattern = "\"" + key + "\"";
    std::size_t idx = json.find(pattern);
    while (idx != std::string::npos) {
        // 确认前一个非空白字符是 '{' 或 ','，避免命中字符串值内部伪造字段。
        std::size_t prev = idx;
        while (prev > 0 && std::isspace(static_cast<unsigned char>(json[prev - 1]))) {
            --prev;
        }
        if (prev > 0 && (json[prev - 1] == '{' || json[prev - 1] == ',')) {
            std::size_t colon = idx + pattern.size();
            while (colon < json.size() && std::isspace(static_cast<unsigned char>(json[colon]))) {
                ++colon;
            }
            if (colon < json.size() && json[colon] == ':') {
                std::size_t val = colon + 1;
                while (val < json.size() && std::isspace(static_cast<unsigned char>(json[val]))) {
                    ++val;
                }
                if (val < json.size()) {
                    pos = val;
                    return true;
                }
            }
        }
        idx = json.find(pattern, idx + pattern.size());
    }
    return false;
}

bool read_json_string(const std::string& json, const std::string& key, std::string& out) {
    std::size_t pos = 0;
    if (!find_json_value_start(json, key, pos) || json[pos] != '"') return false;
    ++pos;
    std::string val;
    while (pos < json.size()) {
        const char ch = json[pos++];
        if (ch == '\\') {
            if (pos >= json.size()) return false;
            val.push_back(json[pos++]);
        } else if (ch == '"') {
            out = val;
            return true;
        } else {
            val.push_back(ch);
        }
    }
    return false;
}

bool read_json_int(const std::string& json, const std::string& key, std::int64_t& out) {
    std::size_t pos = 0;
    if (!find_json_value_start(json, key, pos)) return false;
    std::size_t end = pos;
    if (end < json.size() && json[end] == '-') ++end;
    if (end >= json.size() || !std::isdigit(static_cast<unsigned char>(json[end]))) return false;
    while (end < json.size() && std::isdigit(static_cast<unsigned char>(json[end]))) ++end;
    if (end < json.size() &&
        (json[end] == '.' || json[end] == 'e' || json[end] == 'E')) {
        return false;
    }
    try {
        out = std::stoll(json.substr(pos, end - pos));
        return true;
    } catch (...) {
        return false;
    }
}

bool read_json_bool(const std::string& json, const std::string& key, bool& out) {
    std::size_t pos = 0;
    if (!find_json_value_start(json, key, pos)) return false;
    if (json.compare(pos, 4, "true") == 0) {
        out = true;
        return true;
    }
    if (json.compare(pos, 5, "false") == 0) {
        out = false;
        return true;
    }
    return false;
}

#ifdef __linux__
bool send_all(const int fd, const void* data, const std::size_t len) {
    const auto* bytes = static_cast<const std::uint8_t*>(data);
    std::size_t sent = 0;
    while (sent < len) {
        const ssize_t n = ::send(fd, bytes + sent, len - sent, MSG_NOSIGNAL);
        if (n > 0) {
            sent += static_cast<std::size_t>(n);
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else {
            return false;
        }
    }
    return true;
}

int create_udp_socket(const int port, std::string& error) {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        error = std::string("udp socket() failed: ") + std::strerror(errno);
        return -1;
    }
    int yes = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    int tos = 0xB8;  // DSCP EF：让云台 UDP 控制包在 Wi-Fi WMM 中优先于 TCP 图传
    ::setsockopt(fd, IPPROTO_IP, IP_TOS, &tos, sizeof(tos));
    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags >= 0) ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<std::uint16_t>(port));
    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
        error = std::string("udp bind() failed on port ") + std::to_string(port) + ": " +
                std::strerror(errno);
        ::close(fd);
        return -1;
    }
    return fd;
}

int create_tcp_listen_socket(const int port, std::string& error) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        error = std::string("tcp socket() failed: ") + std::strerror(errno);
        return -1;
    }
    int yes = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<std::uint16_t>(port));
    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
        error = std::string("tcp bind() failed on port ") + std::to_string(port) + ": " +
                std::strerror(errno);
        ::close(fd);
        return -1;
    }
    if (::listen(fd, 2) != 0) {
        error = std::string("tcp listen() failed: ") + std::strerror(errno);
        ::close(fd);
        return -1;
    }
    return fd;
}

bool read_auth_line(const int fd, std::string& out_line) {
    out_line.clear();
    char buf[512];
    std::string acc;
    while (acc.size() < 512) {
        const ssize_t n = ::recv(fd, buf, sizeof(buf) - 1, 0);
        if (n > 0) {
            acc.append(buf, static_cast<std::size_t>(n));
            const std::size_t nl = acc.find('\n');
            if (nl != std::string::npos) {
                out_line = acc.substr(0, nl);
                while (!out_line.empty() && out_line.back() == '\r') out_line.pop_back();
                return true;
            }
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else {
            return false;
        }
    }
    return false;
}
#endif

}  // namespace

bool parse_rc_control_packet(const std::string& payload, const std::string& expected_token,
                             RcControlPacket& out, std::string* reject_reason) {
    auto fail = [&](const char* reason) {
        if (reject_reason) *reject_reason = reason;
        return false;
    };

    const std::size_t first = payload.find_first_not_of(" \t\r\n");
    const std::size_t last = payload.find_last_not_of(" \t\r\n");
    if (first == std::string::npos || payload[first] != '{' || payload[last] != '}') {
        return fail("json");
    }

    std::string magic;
    std::int64_t version = -1;
    if (!read_json_string(payload, "magic", magic) || magic != "rc2026" ||
        !read_json_int(payload, "version", version) || version != 1) {
        return fail("protocol");
    }

    if (!expected_token.empty()) {
        std::string pkt_token;
        if (!read_json_string(payload, "token", pkt_token) || pkt_token != expected_token) {
            return fail("token");
        }
    }

    RcControlPacket pkt;
    if (!read_json_int(payload, "seq", pkt.seq) || pkt.seq < 0 ||
        !read_json_int(payload, "client_ms", pkt.client_ms) ||
        !read_json_bool(payload, "up", pkt.up) ||
        !read_json_bool(payload, "down", pkt.down) ||
        !read_json_bool(payload, "left", pkt.left) ||
        !read_json_bool(payload, "right", pkt.right)) {
        return fail("protocol");
    }
    out = pkt;
    return true;
}

void step_gimbal_angles(const GimbalConfig& cfg, const bool up, const bool down,
                        const bool left, const bool right, const double dt_s,
                        const double pan_rate_pwm_s, const double tilt_rate_pwm_s,
                        double& pan_f, double& tilt_f, int& pan_out, int& tilt_out) {
    const double dt = std::clamp(dt_s, 0.0, 0.25);
    const int safe_tilt_min = std::max(58, cfg.tilt_min);
    const int safe_tilt_max = std::max(safe_tilt_min, cfg.tilt_max);
    const int safe_pan_min = std::min(cfg.pan_min, cfg.pan_max);
    const int safe_pan_max = std::max(cfg.pan_min, cfg.pan_max);

    // pan PWM 增大 = 向左转；tilt PWM 增大 = 上仰（松手保持当前角不回中）。
    const double pan_dir = (left ? 1.0 : 0.0) - (right ? 1.0 : 0.0);
    const double tilt_dir = (up ? 1.0 : 0.0) - (down ? 1.0 : 0.0);

    pan_f = std::clamp(pan_f + pan_dir * pan_rate_pwm_s * dt,
                       static_cast<double>(safe_pan_min),
                       static_cast<double>(safe_pan_max));
    tilt_f = std::clamp(tilt_f + tilt_dir * tilt_rate_pwm_s * dt,
                        static_cast<double>(safe_tilt_min),
                        static_cast<double>(safe_tilt_max));

    pan_out = std::clamp(static_cast<int>(std::lround(pan_f)), safe_pan_min, safe_pan_max);
    tilt_out = std::clamp(static_cast<int>(std::lround(tilt_f)), safe_tilt_min, safe_tilt_max);
}

GimbalStreamer::GimbalStreamer(GimbalStreamConfig config, Gimbal* external_gimbal,
                               GuardedVehicle* vehicle)
    : config_(std::move(config)),
      external_gimbal_(external_gimbal),
      vehicle_(vehicle),
      current_pan_(std::clamp(config_.gimbal.start_pan, config_.gimbal.pan_min,
                              config_.gimbal.pan_max)),
      current_tilt_(std::clamp(std::max(58, config_.gimbal.start_tilt),
                               std::max(58, config_.gimbal.tilt_min),
                               config_.gimbal.tilt_max)) {}

GimbalStreamer::~GimbalStreamer() {
    stop();
}

bool GimbalStreamer::start(std::string& error) {
    if (running_.load()) return true;

#ifdef __linux__
    if (vehicle_ != nullptr) {
        try {
            vehicle_->lock_neutral();
        } catch (const std::exception& exc) {
            error = std::string("lock_neutral failed: ") + exc.what();
            return false;
        }
    }

    if (external_gimbal_ != nullptr && external_gimbal_->active()) {
        active_gimbal_ = external_gimbal_;
    } else {
        owned_gimbal_ = std::make_unique<Gimbal>(config_.gimbal);
        std::string gimbal_err;
        if (!owned_gimbal_->initialize(gimbal_err)) {
            owned_gimbal_.reset();
            error = "gimbal initialize failed: " + gimbal_err;
            return false;
        }
        active_gimbal_ = owned_gimbal_.get();
    }

    const int init_pan = std::clamp(config_.gimbal.start_pan, config_.gimbal.pan_min,
                                    config_.gimbal.pan_max);
    const int init_tilt = std::clamp(std::max(58, config_.gimbal.start_tilt),
                                     std::max(58, config_.gimbal.tilt_min),
                                     config_.gimbal.tilt_max);
    current_pan_.store(init_pan);
    current_tilt_.store(init_tilt);
    active_gimbal_->move_to(init_pan, init_tilt);

    std::string cam_err;
    for (int attempt = 0; attempt < 2; ++attempt) {
        camera_ = make_live_camera(config_.camera, cam_err);
        if (camera_ && camera_->start(cam_err)) {
            break;
        }
        if (camera_) {
            camera_->stop();
            camera_.reset();
        }
        std::this_thread::sleep_for(250ms);
    }
    if (!camera_) {
        if (owned_gimbal_) {
            owned_gimbal_->release();
            owned_gimbal_.reset();
        }
        active_gimbal_ = nullptr;
        error = "failed to open H65 gimbal camera (" + config_.camera.device + "): " + cam_err;
        return false;
    }

    udp_fd_ = create_udp_socket(config_.udp_port, error);
    if (udp_fd_ < 0) {
        camera_->stop();
        camera_.reset();
        if (owned_gimbal_) {
            owned_gimbal_->release();
            owned_gimbal_.reset();
        }
        active_gimbal_ = nullptr;
        return false;
    }

    tcp_listen_fd_ = create_tcp_listen_socket(config_.tcp_port, error);
    if (tcp_listen_fd_ < 0) {
        ::close(udp_fd_);
        udp_fd_ = -1;
        camera_->stop();
        camera_.reset();
        if (owned_gimbal_) {
            owned_gimbal_->release();
            owned_gimbal_.reset();
        }
        active_gimbal_ = nullptr;
        return false;
    }

    running_.store(true);
    udp_thread_ = std::thread(&GimbalStreamer::udp_loop, this);
    tcp_thread_ = std::thread(&GimbalStreamer::tcp_loop, this);
    {
        std::ostringstream msg;
        msg << "GimbalStreamer started: cam=" << config_.camera.device
            << " udp=" << config_.udp_port << " tcp=" << config_.tcp_port
            << " pan=" << init_pan << " tilt=" << init_tilt;
        Logger::instance().info(msg.str());
    }
    return true;
#else
    error = "GimbalStreamer sockets/V4L2 require Linux";
    return false;
#endif
}

void GimbalStreamer::stop() noexcept {
    const bool was_running = running_.exchange(false);
#ifdef __linux__
    if (tcp_listen_fd_ >= 0) {
        ::shutdown(tcp_listen_fd_, SHUT_RDWR);
        ::close(tcp_listen_fd_);
        tcp_listen_fd_ = -1;
    }
    if (udp_fd_ >= 0) {
        ::shutdown(udp_fd_, SHUT_RDWR);
        ::close(udp_fd_);
        udp_fd_ = -1;
    }
    if (udp_thread_.joinable()) udp_thread_.join();
    if (tcp_thread_.joinable()) tcp_thread_.join();
    if (camera_) {
        camera_->stop();
        camera_.reset();
    }
    if (owned_gimbal_) {
        owned_gimbal_->release();
        owned_gimbal_.reset();
    }
    active_gimbal_ = nullptr;
#endif
    if (was_running) {
        Logger::instance().info("GimbalStreamer stopped");
    }
}

#ifdef __linux__
void GimbalStreamer::udp_loop() {
    using SteadyClock = std::chrono::steady_clock;
    double pan_f = static_cast<double>(current_pan_.load());
    double tilt_f = static_cast<double>(current_tilt_.load());
    int last_pan = current_pan_.load();
    int last_tilt = current_tilt_.load();

    RcControlPacket last_pkt{};
    bool has_pkt = false;
    bool has_client = false;
    bool deadman = false;
    sockaddr_in client_addr{};
    socklen_t client_len = sizeof(client_addr);

    auto last_tick = SteadyClock::now();
    auto last_pkt_time = last_tick;
    auto last_telemetry = last_tick - 200ms;

    char buf[2048];
    while (running_.load()) {
        pollfd pfd{};
        pfd.fd = udp_fd_;
        pfd.events = POLLIN;
        const int pr = ::poll(&pfd, 1, 20);
        if (!running_.load()) break;

        const auto now = SteadyClock::now();
        const double dt = std::chrono::duration<double>(now - last_tick).count();
        last_tick = now;

        if (pr > 0 && (pfd.revents & POLLIN)) {
            for (int iter = 0; iter < 64; ++iter) {
                sockaddr_in from{};
                socklen_t from_len = sizeof(from);
                const ssize_t n = ::recvfrom(udp_fd_, buf, sizeof(buf) - 1, 0,
                                             reinterpret_cast<sockaddr*>(&from), &from_len);
                if (n <= 0) break;
                buf[n] = '\0';
                RcControlPacket pkt;
                if (parse_rc_control_packet(std::string(buf, static_cast<std::size_t>(n)),
                                            config_.token, pkt)) {
                    last_pkt = pkt;
                    has_pkt = true;
                    last_pkt_time = now;
                    client_addr = from;
                    client_len = from_len;
                    has_client = true;
                    udp_packets_.fetch_add(1);
                }
            }
        }

        const auto age_ms =
            has_pkt ? std::chrono::duration_cast<std::chrono::milliseconds>(now - last_pkt_time)
                          .count()
                    : 0;
        const int effective_deadman_ms = std::max(config_.deadman_ms, 800);
        const bool timed_out = has_pkt && age_ms > effective_deadman_ms;
        if (timed_out) {
            deadman = true;
        } else {
            deadman = false;
            if (has_pkt) {
                int next_pan = last_pan;
                int next_tilt = last_tilt;
                step_gimbal_angles(config_.gimbal, last_pkt.up, last_pkt.down, last_pkt.left,
                                   last_pkt.right, dt, config_.pan_rate_pwm_s,
                                   config_.tilt_rate_pwm_s, pan_f, tilt_f, next_pan, next_tilt);
                if ((next_pan != last_pan || next_tilt != last_tilt) &&
                    active_gimbal_ != nullptr) {
                    active_gimbal_->move_to(next_pan, next_tilt);
                    last_pan = next_pan;
                    last_tilt = next_tilt;
                    current_pan_.store(next_pan);
                    current_tilt_.store(next_tilt);
                }
            }
        }

        if (vehicle_ != nullptr) {
            try {
                vehicle_->lock_neutral();
            } catch (...) {
            }
        }

        if (has_client &&
            std::chrono::duration<double>(now - last_telemetry).count() >= 0.10) {
            last_telemetry = now;
            std::ostringstream oss;
            oss << "{\"magic\":\"rc2026\",\"version\":1"
                << ",\"seq\":" << last_pkt.seq
                << ",\"client_ms\":" << last_pkt.client_ms
                << ",\"age_ms\":" << std::max<long long>(0, age_ms)
                << ",\"ok\":true"
                << ",\"motor\":" << config_.motor_neutral
                << ",\"steering\":" << config_.steering_center
                << ",\"deadman\":" << (deadman ? "true" : "false");
            if (!config_.token.empty()) {
                oss << ",\"token\":\"" << config_.token << "\"";
            }
            oss << "}";
            const std::string reply = oss.str();
            ::sendto(udp_fd_, reply.data(), reply.size(), 0,
                     reinterpret_cast<const sockaddr*>(&client_addr), client_len);
        }
    }
}

void GimbalStreamer::tcp_loop() {
    const std::vector<int> jpeg_params = {cv::IMWRITE_JPEG_QUALITY,
                                          std::clamp(config_.jpeg_quality, 10, 100)};
    std::uint64_t last_seq = 0;
    std::vector<std::uint8_t> jpeg;
    cv::Mat resized;

    while (running_.load()) {
        pollfd pfd{};
        pfd.fd = tcp_listen_fd_;
        pfd.events = POLLIN;
        const int pr = ::poll(&pfd, 1, 100);
        if (!running_.load()) break;
        if (pr <= 0 || !(pfd.revents & POLLIN)) continue;

        sockaddr_in cli{};
        socklen_t cli_len = sizeof(cli);
        const int client_fd = ::accept(tcp_listen_fd_, reinterpret_cast<sockaddr*>(&cli), &cli_len);
        if (client_fd < 0) continue;

        int one = 1;
        ::setsockopt(client_fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        int sndbuf = 131072;  // 容纳高质 H65 JPEG 帧，同时限制内核队列避免拥塞挤爆 UDP 云台控制
        ::setsockopt(client_fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
        timeval tv{};
        tv.tv_sec = 2;
        tv.tv_usec = 0;
        ::setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        ::setsockopt(client_fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        std::string auth_line;
        if (!read_auth_line(client_fd, auth_line) ||
            (!config_.token.empty() && auth_line != config_.token)) {
            ::close(client_fd);
            continue;
        }

        Logger::instance().info("GimbalStreamer TCP client connected");
        auto last_send = std::chrono::steady_clock::now() - 200ms;
        while (running_.load()) {
            const auto now = std::chrono::steady_clock::now();
            Frame frame;
            if (now - last_send >= 125ms && camera_ && camera_->latest(frame) &&
                !frame.image.empty() && frame.sequence != last_seq) {
                last_seq = frame.sequence;
                const cv::Mat* src = &frame.image;
                if (src->cols > 1920 || src->rows > 1080) {
                    const double scale = std::min(1920.0 / static_cast<double>(src->cols),
                                                  1080.0 / static_cast<double>(src->rows));
                    const int dst_w = std::max(1, static_cast<int>(std::lround(src->cols * scale)));
                    const int dst_h = std::max(1, static_cast<int>(std::lround(src->rows * scale)));
                    cv::resize(*src, resized, cv::Size(dst_w, dst_h));
                    src = &resized;
                }
                jpeg.clear();
                if (cv::imencode(".jpg", *src, jpeg, jpeg_params) && !jpeg.empty()) {
                    const std::uint32_t size = static_cast<std::uint32_t>(jpeg.size());
                    const std::uint32_t size_be = htonl(size);
                    if (!send_all(client_fd, &size_be, sizeof(size_be)) ||
                        !send_all(client_fd, jpeg.data(), jpeg.size())) {
                        break;
                    }
                    last_send = now;
                    frames_sent_.fetch_add(1);
                }
            }
            std::this_thread::sleep_for(20ms);
        }
        ::close(client_fd);
        Logger::instance().info("GimbalStreamer TCP client disconnected");
    }
}
#endif

}  // namespace rc::hal
