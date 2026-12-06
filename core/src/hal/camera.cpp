#include "hal/camera.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <opencv2/core/utility.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include "common/log.hpp"

#if defined(__linux__)
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <unistd.h>

#endif

namespace rc::hal {
namespace {

void warn_exposure_write(const ExposureWriteResult& result) noexcept {
    const auto status = [](const ExposureControlResult& control) {
        if (!control.requested) return std::string("skipped");
        if (!control.written) return std::string("rejected");
        return control.applied ? std::to_string(*control.applied) : std::string("readback_failed");
    };
    try {
        Logger::instance().warn("runtime exposure/gain adjustment failed request_id=" +
                                std::to_string(result.request_id) + " applied_seq=" +
                                std::to_string(result.applied_seq) + " readback_attempts=" +
                                std::to_string(result.readback_attempts) + " exposure=" +
                                status(result.exposure) + " gain=" + status(result.gain));
    } catch (...) {
        std::fprintf(stderr, "[WARN] runtime exposure/gain adjustment failed\n");
    }
}

}  // namespace

bool CameraExposureRegulator::maybe_apply(FrameSource& source, const double now_s,
                                          const double central_track_luma,
                                          const std::uint64_t frame_seq) noexcept {
    last_write_result_.reset();
    if (!controls_.enabled) return false;
    if (pending_request_id_ != 0) {
        const auto result = source.exposure_gain_result();
        if (!result || result->request_id != pending_request_id_) return false;
        const bool first_result = !pending_reported_;
        pending_reported_ = true;
        if (result->exposure.written || result->mode_written) exposure_known_ = false;
        if (result->gain.written) gain_known_ = false;
        if (result->exposure.applied && !exposure_known_) {
            exposure_ = *result->exposure.applied;
            exposure_known_ = true;
        }
        if (result->gain.applied && !gain_known_) {
            gain_ = *result->gain.applied;
            gain_known_ = true;
        }
        if (first_result) {
            if (result->any_written()) applied_seq_ = result->applied_seq;
            begin_cooldown(now_s);
        }
        if (result->readback_pending()) return false;
        if (!result->write_ok()) warn_exposure_write(*result);
        pending_request_id_ = 0;
        last_write_result_ = result;
        last_write_was_fast_ = pending_was_fast_;
        correction_direction_ = result->exposure.confirmed() || result->gain.confirmed()
            ? pending_direction_ : 0;
    }

    const auto adj = propose(now_s, central_track_luma, frame_seq);
    if (adj.should_apply) {
        pending_request_id_ = source.request_exposure_gain(
            adj.exposure_absolute == exposure_ ? -1 : adj.exposure_absolute,
            adj.gain == gain_ ? -1 : adj.gain);
        pending_reported_ = false;
        pending_direction_ = filtered_luma_ > controls_.target_luma ? 1 : -1;
        pending_was_fast_ = fast_active(now_s);
        if (pending_request_id_ == 0) begin_cooldown(now_s);
    }
    return last_write_result_ &&
           (last_write_result_->exposure.confirmed() || last_write_result_->gain.confirmed());
}

namespace {

using namespace std::chrono_literals;

#if defined(__linux__)
// 驱动在 open 时会把曝光/增益重置成默认值；暗光下默认自动曝光会把出帧
// 拖到 5~6 fps。这里在开始取帧前把标定好的控制值写回去。
void apply_camera_controls(const CameraConfig& config, std::string& warning) {
    if (!config.controls.enabled) return;
    const int fd = ::open(config.device.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        warning = "cannot open " + config.device + " to apply camera controls";
        return;
    }
    const struct {
        unsigned id;
        int value;
        const char* name;
    } entries[] = {
        {V4L2_CID_EXPOSURE_AUTO, config.controls.auto_exposure, "auto_exposure"},
        {V4L2_CID_EXPOSURE_ABSOLUTE, config.controls.exposure_absolute, "exposure_absolute"},
        {V4L2_CID_GAIN, config.controls.gain, "gain"},
        {V4L2_CID_BRIGHTNESS, config.controls.brightness, "brightness"},
        // 先关自动白平衡再写色温：auto=1 时 temperature 是 inactive，写了也会被拒。
        {V4L2_CID_AUTO_WHITE_BALANCE, config.controls.white_balance_auto,
         "white_balance_auto"},
        {V4L2_CID_WHITE_BALANCE_TEMPERATURE, config.controls.white_balance_temperature,
         "white_balance_temperature"},
        {V4L2_CID_GAMMA, config.controls.gamma, "gamma"},
        {V4L2_CID_SHARPNESS, config.controls.sharpness, "sharpness"},
    };
    std::string rejected;
    for (const auto& entry : entries) {
        if (entry.value < 0) continue;
        v4l2_control control{};
        control.id = entry.id;
        control.value = entry.value;
        if (::ioctl(fd, VIDIOC_S_CTRL, &control) < 0) {
            rejected += std::string(" ") + entry.name;
        }
    }
    ::close(fd);
    if (!rejected.empty()) warning = "camera controls rejected:" + rejected;
}
#endif

class LiveCamera final : public FrameSource {
public:
    explicit LiveCamera(CameraConfig config) : config_(std::move(config)) {}

    ~LiveCamera() override { stop(); }

    bool start(std::string& error) override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (running_) {
            error = "camera already running";
            return false;
        }
        int api = cv::CAP_ANY;
#if defined(__linux__)
        api = cv::CAP_V4L2;
#endif
        // V4L2 掉线/驱动异常时 open/read 会抛 cv::Exception；start() 跑在调用线程上，
        // 不在这里收住异常就会把整段启动逻辑带走（上层没有对应的 catch）。
        try {
            if (!capture_.open(config_.device, api)) {
                error = "cannot open camera: " + config_.device;
                return false;
            }
            capture_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
            capture_.set(cv::CAP_PROP_FRAME_WIDTH, config_.width);
            capture_.set(cv::CAP_PROP_FRAME_HEIGHT, config_.height);
            capture_.set(cv::CAP_PROP_FPS, config_.fps);
            capture_.set(cv::CAP_PROP_BUFFERSIZE, 4);

#if defined(__linux__)
            std::string control_warning;
            apply_camera_controls(config_, control_warning);
            if (!control_warning.empty()) {
                std::fprintf(stderr, "[WARN] %s\n", control_warning.c_str());
            }
#endif

            // 用第一帧确认实际分辨率；分辨率不符直接失败，绝不缩放冒充标定画面。
            cv::Mat first;
            if (!capture_.read(first) || first.empty()) {
                error = "camera opened but produced no frame: " + config_.device;
                capture_.release();
                return false;
            }
            if (first.cols != config_.width || first.rows != config_.height) {
                error = "camera resolution mismatch: requested " +
                        std::to_string(config_.width) + "x" + std::to_string(config_.height) +
                        ", got " + std::to_string(first.cols) + "x" +
                        std::to_string(first.rows) + " from " + config_.device;
                capture_.release();
                return false;
            }
            latest_.image = first;
            latest_.captured_at = Clock::now();
            latest_.sequence = 1;
            has_frame_ = true;
            {
                const int fourcc = static_cast<int>(capture_.get(cv::CAP_PROP_FOURCC));
                const char code[5] = {static_cast<char>(fourcc & 0xff),
                                      static_cast<char>((fourcc >> 8) & 0xff),
                                      static_cast<char>((fourcc >> 16) & 0xff),
                                      static_cast<char>((fourcc >> 24) & 0xff), '\0'};
                std::fprintf(stderr,
                             "[INFO] camera negotiated %dx%d fps=%.2f fourcc=%s convert_rgb=%.0f\n",
                             first.cols, first.rows, capture_.get(cv::CAP_PROP_FPS), code,
                             capture_.get(cv::CAP_PROP_CONVERT_RGB));
            }
        } catch (const std::exception& exception) {
            error = "camera open/first frame threw: " + std::string(exception.what());
            if (capture_.isOpened()) capture_.release();
            return false;
        }
        error_.clear();
#if defined(__linux__)
        exposure_request_.reset();
        exposure_result_.reset();
        exposure_in_flight_ = false;
#endif
        running_ = true;
        captured_ = 0;
        started_at_ = Clock::now();
        // 四个入口都只看布尔返回值、没人 catch start()：这里 rethrow 就是 std::terminate。
        // 线程没建起来时也没有可 join 的对象，直接按“启动失败”返回让上层统一走错误路径。
        std::string thread_error = "cannot create camera capture thread";
        bool thread_started = false;
        try {
            thread_ = std::thread(&LiveCamera::run, this);
            thread_started = true;
        } catch (const std::exception& exception) {
            thread_error += std::string(": ") + exception.what();
        } catch (...) {
        }
        if (!thread_started) {
            running_ = false;
            error = thread_error;
            try {
                capture_.release();
            } catch (...) {
                std::fprintf(stderr, "[WARN] camera release after thread failure threw\n");
            }
            return false;
        }
        return true;
    }

    void stop() noexcept override {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            running_ = false;
        }
        if (thread_.joinable()) thread_.join();
        std::lock_guard<std::mutex> lock(mutex_);
        if (capture_.isOpened()) {
            // USB 掉线后 release() 会抛异常；stop() 是 noexcept，抛出去就是 std::terminate，
            // 而此刻电机可能还在转，所以只记录、不打断收尾。
            try {
                capture_.release();
            } catch (const std::exception& exception) {
                std::fprintf(stderr, "[WARN] camera release threw on stop: %s\n", exception.what());
            } catch (...) {
                std::fprintf(stderr, "[WARN] camera release threw an unknown exception on stop\n");
            }
        }
        const double seconds = std::chrono::duration<double>(Clock::now() - started_at_).count();
        if (seconds > 0.1) {
            std::fprintf(stderr, "[INFO] camera captured %llu frames in %.2f s (%.2f fps)\n",
                         static_cast<unsigned long long>(captured_), seconds,
                         static_cast<double>(captured_) / seconds);
        }
    }

    bool latest(Frame& frame) const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!has_frame_) return false;
        frame = latest_;
        return true;
    }

    bool ok() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return running_ && error_.empty();
    }

    std::string error() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return error_;
    }

    std::uint64_t request_exposure_gain(int exposure, int gain) noexcept override {
#if defined(__linux__)
        if (exposure < 0 && gain < 0) return 0;
        std::lock_guard<std::mutex> lock(mutex_);
        if (!running_ || exposure_request_ || exposure_in_flight_ ||
            (exposure_result_ && exposure_result_->readback_pending())) return 0;
        exposure_request_ = ExposureRequest{++exposure_request_id_, exposure, gain};
        return exposure_request_id_;
#else
        (void)exposure;
        (void)gain;
        return 0;
#endif
    }

    std::optional<ExposureWriteResult> exposure_gain_result() const noexcept override {
#if defined(__linux__)
        std::lock_guard<std::mutex> lock(mutex_);
        return exposure_result_;
#else
        return std::nullopt;
#endif
    }

private:
#if defined(__linux__)
    struct ExposureRequest {
        std::uint64_t id;
        int exposure;
        int gain;
    };

    ExposureWriteResult apply_exposure_gain(const ExposureRequest& request,
                                             std::uint64_t applied_seq) const noexcept {
        ExposureWriteResult result{request.id, applied_seq,
                                   {request.exposure >= 0, false, std::nullopt},
                                   {request.gain >= 0, false, std::nullopt}};
        const int fd = ::open(config_.device.c_str(), O_RDWR | O_NONBLOCK);
        if (fd < 0) return result;

        const auto apply_control = [&](unsigned id, int value, ExposureControlResult& status) {
            if (!status.requested) return;
            v4l2_control ctrl{};
            ctrl.id = id;
            ctrl.value = value;
            status.written = ::ioctl(fd, VIDIOC_S_CTRL, &ctrl) == 0;
            if (!status.written && id == V4L2_CID_EXPOSURE_ABSOLUTE) {
                v4l2_control auto_ctrl{};
                auto_ctrl.id = V4L2_CID_EXPOSURE_AUTO;
                auto_ctrl.value =
                    (config_.controls.auto_exposure >= 0) ? config_.controls.auto_exposure : 1;
                result.mode_written = ::ioctl(fd, VIDIOC_S_CTRL, &auto_ctrl) == 0;
                ctrl.value = value;
                status.written = ::ioctl(fd, VIDIOC_S_CTRL, &ctrl) == 0;
            }
        };
        apply_control(V4L2_CID_EXPOSURE_ABSOLUTE, request.exposure, result.exposure);
        apply_control(V4L2_CID_GAIN, request.gain, result.gain);

        if (result.exposure.requested) read_control(fd, V4L2_CID_EXPOSURE_ABSOLUTE, result.exposure);
        if (result.gain.requested) read_control(fd, V4L2_CID_GAIN, result.gain);
        ::close(fd);
        return result;
    }

    static void read_control(int fd, unsigned id, ExposureControlResult& status) noexcept {
        v4l2_control ctrl{};
        ctrl.id = id;
        if (::ioctl(fd, VIDIOC_G_CTRL, &ctrl) == 0 && ctrl.value >= 0) {
            status.applied = ctrl.value;
        }
    }

    void reconcile_readback(ExposureWriteResult& result) const noexcept {
        ++result.readback_attempts;
        const int fd = ::open(config_.device.c_str(), O_RDWR | O_NONBLOCK);
        if (fd < 0) return;
        if (result.exposure_unknown()) read_control(fd, V4L2_CID_EXPOSURE_ABSOLUTE, result.exposure);
        if (result.gain_unknown()) read_control(fd, V4L2_CID_GAIN, result.gain);
        ::close(fd);
    }
#endif

    void run() {
        int failures = 0;
#if defined(__linux__)
        Clock::time_point retry_readback_at{};
#endif
        while (true) {
#if defined(__linux__)
            std::optional<ExposureRequest> request;
            std::optional<ExposureWriteResult> reconcile;
            std::uint64_t applied_seq = 0;
#endif
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!running_) break;
#if defined(__linux__)
                request = std::exchange(exposure_request_, std::nullopt);
                exposure_in_flight_ = request.has_value();
                applied_seq = latest_.sequence;
                if (!request && exposure_result_ && exposure_result_->readback_pending() &&
                    Clock::now() >= retry_readback_at) {
                    reconcile = exposure_result_;
                }
#endif
            }
            try {
#if defined(__linux__)
                if (request) {
                    const auto result = apply_exposure_gain(*request, applied_seq);
                    std::lock_guard<std::mutex> lock(mutex_);
                    exposure_result_ = result;
                    exposure_in_flight_ = false;
                    retry_readback_at = Clock::now() + 100ms;
                } else if (reconcile) {
                    reconcile_readback(*reconcile);
                    std::lock_guard<std::mutex> lock(mutex_);
                    exposure_result_ = reconcile;
                    retry_readback_at = Clock::now() + 100ms;
                }
#endif
                cv::Mat image;
                if (!capture_.read(image) || image.empty()) {
                    if (++failures >= 100) {
                        std::lock_guard<std::mutex> lock(mutex_);
                        error_ = "camera stopped delivering frames: " + config_.device;
                        running_ = false;
                        break;
                    }
                    std::this_thread::sleep_for(5ms);
                    continue;
                }
                failures = 0;
                std::lock_guard<std::mutex> lock(mutex_);
                latest_.image = std::move(image);
                latest_.captured_at = Clock::now();
                ++latest_.sequence;
                has_frame_ = true;
                ++captured_;
            } catch (const std::exception& exception) {
                // USB 掉线时 read() 会抛 cv::Exception；若让它逃出 std::thread 就是
                // std::terminate，而此刻电机可能还在转，所以必须在这里收住并干净退出。
                std::lock_guard<std::mutex> lock(mutex_);
                error_ = "camera capture threw: " + std::string(exception.what());
                running_ = false;
                break;
            } catch (...) {
                std::lock_guard<std::mutex> lock(mutex_);
                error_ = "camera capture threw an unknown exception: " + config_.device;
                running_ = false;
                break;
            }
        }
    }

    CameraConfig config_;
#if defined(__linux__)
    std::uint64_t exposure_request_id_{0};
    std::optional<ExposureRequest> exposure_request_;
    std::optional<ExposureWriteResult> exposure_result_;
    bool exposure_in_flight_{false};
#endif
    mutable std::mutex mutex_;
    cv::VideoCapture capture_;
    std::thread thread_;
    Frame latest_;
    bool has_frame_{false};
    bool running_{false};
    std::string error_;
    std::atomic<unsigned long long> captured_{0};
    Clock::time_point started_at_{Clock::now()};
};

}  // namespace

std::unique_ptr<FrameSource> make_live_camera(const CameraConfig& config,
                                              std::string& error) {
    if (config.device.empty()) {
        error = "camera device path is empty";
        return nullptr;
    }
    return std::make_unique<LiveCamera>(config);
}

}  // namespace rc::hal
