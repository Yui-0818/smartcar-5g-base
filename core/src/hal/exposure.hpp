#pragma once

#include <cstdint>

#include <opencv2/core.hpp>

#include "common/config.hpp"
#include "common/types.hpp"
#include "hal/camera.hpp"

namespace rc::hal {

/// 对图像下方中央梯形 ROI 做 5 分区截尾亮度采样（10%~40% 分位数，抑制高光/大面积亮斑干扰）。
[[nodiscard]] double sample_central_roi_luma(const cv::Mat& image) noexcept;

/**
 * 共享相机自动曝光/增益控制器。
 *
 * 设计要点：
 * 1. 基于乘性 EV 模型与 V4L2 管道延迟守卫（每次写入后跳过缓冲帧并等待驱动回读）；
 * 2. 支持启动初期“快速收敛突发窗口”（initial_burst_duration_s）与稳态周期微调；
 * 3. 统一受 CameraControls::enabled 与 CameraControls::auto_regulate 门控；
 * 4. 支持自定义测光值或直接传入图像帧使用内置抗反光 ROI 测光。
 */
class ExposureController {
public:
    explicit ExposureController(const CameraControls& controls = CameraControls{},
                                double initial_burst_duration_s = 0.0) noexcept;

    void reset() noexcept;
    void reset(int exposure_absolute, int gain) noexcept;
    void freeze(bool enabled) noexcept;
    void trigger_fast_burst(double now_s, double duration_s) noexcept;

    bool update(FrameSource* source, double now_s, double roi_luma,
                std::uint64_t frame_seq = 0) noexcept;

    bool update(FrameSource* source, const Frame& frame, double now_s) noexcept;

    [[nodiscard]] double last_luma() const noexcept { return last_luma_; }
    [[nodiscard]] bool has_luma() const noexcept { return has_luma_; }
    [[nodiscard]] bool exposure_known() const noexcept { return regulator_.exposure_known(); }
    [[nodiscard]] bool gain_known() const noexcept { return regulator_.gain_known(); }
    [[nodiscard]] int current_exposure() const noexcept { return regulator_.exposure(); }
    [[nodiscard]] int current_gain() const noexcept { return regulator_.gain(); }
    [[nodiscard]] std::string telemetry_pair() const {
        return exposure_telemetry_value(regulator_.known_exposure()) + "/" +
               exposure_telemetry_value(regulator_.known_gain());
    }
    [[nodiscard]] bool last_adjusted() const noexcept { return last_adjusted_; }
    [[nodiscard]] bool last_adjusted_burst() const noexcept { return last_adjusted_burst_; }
    [[nodiscard]] bool last_apply_ok() const noexcept { return last_apply_ok_; }
    [[nodiscard]] std::uint64_t adjust_count() const noexcept { return adjust_count_; }
    [[nodiscard]] bool fast_active(double now_s) const noexcept {
        return regulator_.fast_active(now_s);
    }
    [[nodiscard]] bool settled_ready(int confirm_frames = 2) const noexcept;
    [[nodiscard]] bool frozen() const noexcept { return regulator_.frozen(); }
    [[nodiscard]] bool at_limit() const noexcept { return regulator_.at_limit(); }
    [[nodiscard]] bool active() const noexcept {
        return controls_.enabled && controls_.auto_regulate;
    }
    [[nodiscard]] const CameraControls& controls() const noexcept { return controls_; }

private:
    CameraControls controls_;
    CameraExposureRegulator regulator_;
    double initial_burst_duration_s_{0.0};
    bool initial_burst_pending_{false};
    double last_luma_{0.0};
    bool has_luma_{false};
    bool last_adjusted_{false};
    bool last_adjusted_burst_{false};
    bool last_apply_ok_{false};
    std::uint64_t adjust_count_{0};
};

}  // namespace rc::hal
