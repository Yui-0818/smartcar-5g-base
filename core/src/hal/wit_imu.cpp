#include "hal/wit_imu.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <sstream>

#if defined(__linux__)
#include <cerrno>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace rc::hal {
namespace {

constexpr double kGravityMps2 = 9.80665;
constexpr double kAccScale = 16.0 * kGravityMps2 / 32768.0;
constexpr double kGyroScaleDps = 2000.0 / 32768.0;
constexpr double kAngleScaleDeg = 180.0 / 32768.0;
constexpr int kBiasWarmupSamples = 6;  // ~0.6 s at 10 Hz

double forward_acceleration(const std::array<double, 3>& acceleration,
                            const std::string& axis) noexcept {
    if (axis == "-y") return -acceleration[1];
    if (axis == "+x" || axis == "x") return acceleration[0];
    if (axis == "-x") return -acceleration[0];
    return acceleration[1];
}

bool sample_fresh(const ImuMotionSample& sample, const TimePoint now, double max_age_s) {
    return sample.sequence != 0 && sample.captured_at != TimePoint{} &&
           sample.captured_at <= now && seconds_between(sample.captured_at, now) <= max_age_s;
}

std::int16_t read_le16(const std::uint8_t lo, const std::uint8_t hi) noexcept {
    return static_cast<std::int16_t>(static_cast<std::uint16_t>(lo) |
                                     (static_cast<std::uint16_t>(hi) << 8));
}

}  // namespace

double wrap_angle_deg(double deg) noexcept {
    if (!std::isfinite(deg)) return 0.0;
    while (deg > 180.0) deg -= 360.0;
    while (deg < -180.0) deg += 360.0;
    return deg;
}

WitImuParser::WitImuParser(const ImuConfig& config) : config_(config) {
    buffer_.reserve(256);
}

void WitImuParser::reset() noexcept {
    buffer_.clear();
    raw_acc_ = {0.0, 0.0, kGravityMps2};
    raw_gyro_ = {0.0, 0.0, 0.0};
    raw_ang_ = {0.0, 0.0, 0.0};
    bias_ready_ = false;
    bias_samples_ = 0;
    last_bias_accel_seq_ = 0;
    last_bias_gyro_seq_ = 0;
    sum_fwd_acc_ = 0.0;
    sum_lat_acc_ = 0.0;
    sum_yaw_rate_ = 0.0;
    sum_pitch_rate_ = 0.0;
    bias_fwd_acc_ = 0.0;
    bias_lat_acc_ = 0.0;
    bias_yaw_rate_ = 0.0;
    bias_pitch_rate_ = 0.0;
    obs_ = ImuObservation{};
    valid_frames_ = 0;
    bad_checksums_ = 0;
}

int WitImuParser::feed(const std::uint8_t* data, const std::size_t size, const TimePoint now) {
    if (!data || size == 0) return 0;
    buffer_.insert(buffer_.end(), data, data + size);

    int angle_updates = 0;
    std::size_t idx = 0;
    while (idx + 11 <= buffer_.size()) {
        if (buffer_[idx] != 0x55) {
            ++idx;
            continue;
        }
        std::uint32_t sum = 0;
        for (std::size_t k = 0; k < 10; ++k) sum += buffer_[idx + k];
        if ((sum & 0xFFu) != buffer_[idx + 10]) {
            ++bad_checksums_;
            ++idx;
            continue;
        }
        const std::uint8_t ftype = buffer_[idx + 1];
        handle_packet(&buffer_[idx], now);
        ++valid_frames_;
        if (ftype == 0x53) ++angle_updates;
        idx += 11;
    }
    if (idx > 0) {
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(idx));
    }
    if (buffer_.size() > 512) {
        buffer_.erase(buffer_.begin(), buffer_.end() - 64);
    }
    return angle_updates;
}

void WitImuParser::handle_packet(const std::uint8_t pkt[11], const TimePoint now) noexcept {
    const std::uint8_t ftype = pkt[1];
    const double v0 = static_cast<double>(read_le16(pkt[2], pkt[3]));
    const double v1 = static_cast<double>(read_le16(pkt[4], pkt[5]));
    const double v2 = static_cast<double>(read_le16(pkt[6], pkt[7]));

    if (ftype == 0x51) {
        raw_acc_[0] = v0 * kAccScale;
        raw_acc_[1] = v1 * kAccScale;
        raw_acc_[2] = v2 * kAccScale;
        obs_.forward_accel_sample.captured_at = now;
        ++obs_.forward_accel_sample.sequence;
        return;
    }
    if (ftype == 0x52) {
        raw_gyro_[0] = v0 * kGyroScaleDps;
        raw_gyro_[1] = v1 * kGyroScaleDps;
        raw_gyro_[2] = v2 * kGyroScaleDps;
        obs_.yaw_rate_sample.captured_at = now;
        ++obs_.yaw_rate_sample.sequence;
        return;
    }
    if (ftype != 0x53) return;

    raw_ang_[0] = v0 * kAngleScaleDeg;
    raw_ang_[1] = v1 * kAngleScaleDeg;
    raw_ang_[2] = v2 * kAngleScaleDeg;

    // 轴重映射：默认横装 90°（forward_axis="+y"），可通过 ImuConfig 配置覆盖
    const double fwd_acc = forward_acceleration(raw_acc_, config_.forward_axis);
    double lat_acc = -raw_acc_[0];
    double pitch_deg = raw_ang_[0];
    double roll_deg = raw_ang_[1];
    double pitch_rate = raw_gyro_[0];
    double roll_rate = raw_gyro_[1];

    if (config_.forward_axis == "-y") {
        lat_acc = raw_acc_[0];
        pitch_deg = -raw_ang_[0];
        roll_deg = -raw_ang_[1];
        pitch_rate = -raw_gyro_[0];
        roll_rate = -raw_gyro_[1];
    } else if (config_.forward_axis == "+x" || config_.forward_axis == "x") {
        lat_acc = raw_acc_[1];
        pitch_deg = -raw_ang_[1];
        roll_deg = raw_ang_[0];
        pitch_rate = -raw_gyro_[1];
        roll_rate = raw_gyro_[0];
    } else if (config_.forward_axis == "-x") {
        lat_acc = -raw_acc_[1];
        pitch_deg = raw_ang_[1];
        roll_deg = -raw_ang_[0];
        pitch_rate = raw_gyro_[1];
        roll_rate = -raw_gyro_[0];
    }

    const double yaw_sign = (config_.yaw_sign < 0.0) ? -1.0 : 1.0;
    const double pitch_sign = (config_.pitch_sign < 0.0) ? -1.0 : 1.0;
    const double yaw_deg = wrap_angle_deg(yaw_sign * raw_ang_[2]);
    const double yaw_rate = yaw_sign * raw_gyro_[2];
    pitch_deg *= pitch_sign;
    pitch_rate *= pitch_sign;

    // 静止零偏自动学习：只在开机静止且角速度极小时采样，避免移动中污染零偏。
    if (!bias_ready_ && std::abs(yaw_rate) < 3.0 && std::abs(pitch_rate) < 3.0 &&
        std::abs(fwd_acc) < 1.5 && obs_.forward_accel_sample.sequence > last_bias_accel_seq_ &&
        obs_.yaw_rate_sample.sequence > last_bias_gyro_seq_ &&
        sample_fresh(obs_.forward_accel_sample, now, config_.timeout_s) &&
        sample_fresh(obs_.yaw_rate_sample, now, config_.timeout_s)) {
        last_bias_accel_seq_ = obs_.forward_accel_sample.sequence;
        last_bias_gyro_seq_ = obs_.yaw_rate_sample.sequence;
        sum_fwd_acc_ += fwd_acc;
        sum_lat_acc_ += lat_acc;
        sum_yaw_rate_ += yaw_rate;
        sum_pitch_rate_ += pitch_rate;
        ++bias_samples_;
        if (bias_samples_ >= kBiasWarmupSamples) {
            const double inv_n = 1.0 / static_cast<double>(bias_samples_);
            bias_fwd_acc_ = sum_fwd_acc_ * inv_n;
            bias_lat_acc_ = sum_lat_acc_ * inv_n;
            bias_yaw_rate_ = sum_yaw_rate_ * inv_n;
            bias_pitch_rate_ = sum_pitch_rate_ * inv_n;
            bias_ready_ = true;
        }
    }

    obs_.valid = true;
    obs_.fresh = true;
    obs_.forward_accel_mps2 = fwd_acc - bias_fwd_acc_;
    obs_.lateral_accel_mps2 = lat_acc - bias_lat_acc_;
    obs_.vertical_accel_mps2 = raw_acc_[2];
    obs_.pitch_rate_dps = pitch_rate - bias_pitch_rate_;
    obs_.roll_rate_dps = roll_rate;
    obs_.yaw_rate_dps = yaw_rate - bias_yaw_rate_;
    obs_.pitch_deg = pitch_deg;
    obs_.roll_deg = roll_deg;
    obs_.yaw_deg = yaw_deg;
    obs_.captured_at = now;
    ++obs_.sequence;
}

ImuObservation WitImuParser::latest(const TimePoint now) const noexcept {
    ImuObservation out = obs_;
    out.forward_accel_sample.value =
        forward_acceleration(raw_acc_, config_.forward_axis) - bias_fwd_acc_;
    out.yaw_rate_sample.value =
        ((config_.yaw_sign < 0.0) ? -raw_gyro_[2] : raw_gyro_[2]) - bias_yaw_rate_;
    if (!out.valid || out.captured_at == TimePoint{}) {
        out.fresh = false;
        return out;
    }
    const double age_s = seconds_between(out.captured_at, now);
    out.fresh = std::isfinite(age_s) && age_s >= -0.05 && age_s <= config_.timeout_s;
    return out;
}

WitImuReader::WitImuReader(const ImuConfig& config) : config_(config), parser_(config) {}

WitImuReader::~WitImuReader() { stop(); }

bool WitImuReader::start(std::string& error) {
    if (!config_.enabled) {
        error = "IMU disabled in config";
        return false;
    }
#if defined(__linux__)
    if (running_.load()) return true;
    const int fd = ::open(config_.device.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        error = "cannot open IMU device " + config_.device + ": " + std::strerror(errno);
        std::lock_guard<std::mutex> lock(mutex_);
        last_error_ = error;
        return false;
    }
    struct termios attrs {};
    if (::tcgetattr(fd, &attrs) != 0) {
        error = "tcgetattr failed on IMU device";
        ::close(fd);
        return false;
    }
    attrs.c_iflag = 0;
    attrs.c_oflag = 0;
    attrs.c_cflag = CS8 | CREAD | CLOCAL;
    attrs.c_lflag = 0;
    speed_t baud = B9600;
    if (config_.baud == 115200) baud = B115200;
    else if (config_.baud == 57600) baud = B57600;
    else if (config_.baud == 38400) baud = B38400;
    else if (config_.baud == 19200) baud = B19200;
    ::cfsetispeed(&attrs, baud);
    ::cfsetospeed(&attrs, baud);
    if (::tcsetattr(fd, TCSANOW, &attrs) != 0) {
        error = "tcsetattr failed on IMU device";
        ::close(fd);
        return false;
    }
    ::tcflush(fd, TCIFLUSH);
    fd_ = fd;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        parser_.reset();
        last_error_.clear();
    }
    running_.store(true);
    worker_ = std::thread(&WitImuReader::thread_main, this);
    return true;
#else
    error = "serial IMU reader is only supported on Linux";
    return false;
#endif
}

void WitImuReader::stop() noexcept {
    running_.store(false);
    if (worker_.joinable()) worker_.join();
#if defined(__linux__)
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
#endif
}

void WitImuReader::thread_main() {
#if defined(__linux__)
    std::uint8_t buf[256];
    while (running_.load()) {
        const ssize_t n = ::read(fd_, buf, sizeof(buf));
        if (n > 0) {
            const auto now = Clock::now();
            std::lock_guard<std::mutex> lock(mutex_);
            parser_.feed(buf, static_cast<std::size_t>(n), now);
        } else {
            if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                std::lock_guard<std::mutex> lock(mutex_);
                last_error_ = std::string("IMU read error: ") + std::strerror(errno);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
#endif
}

ImuObservation WitImuReader::latest() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return parser_.latest(Clock::now());
}

std::string WitImuReader::status_summary() const {
    std::lock_guard<std::mutex> lock(mutex_);
    const ImuObservation obs = parser_.latest(Clock::now());
    std::ostringstream s;
    s << "imu(running=" << (running_.load() ? 1 : 0)
      << " fresh=" << (obs.fresh ? 1 : 0)
      << " frames=" << parser_.valid_frames()
      << " bad_cs=" << parser_.bad_checksums()
      << " bias=" << (parser_.bias_ready() ? 1 : 0) << ")";
    if (!last_error_.empty()) s << " err=" << last_error_;
    return s.str();
}

}  // namespace rc::hal
