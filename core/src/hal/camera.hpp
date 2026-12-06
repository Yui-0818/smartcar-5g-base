#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "common/config.hpp"
#include "common/types.hpp"

namespace rc::hal {

// 文本遥测用 unknown，JSON 遥测用 null；确认值始终编码为十进制整数。
inline std::string exposure_telemetry_value(const std::optional<int>& value,
                                            const char* unknown = "unknown") {
    return value ? std::to_string(*value) : unknown;
}

struct ExposureControlResult {
    bool requested{false};      // 本请求是否写入此控制项
    bool written{false};        // 驱动是否接受了写操作
    std::optional<int> applied; // 驱动回读值，可能与请求值不同

    [[nodiscard]] bool confirmed() const noexcept { return written && applied.has_value(); }
};

struct ExposureWriteResult {
    static constexpr unsigned kMaxReadbackAttempts = 5;

    std::uint64_t request_id{0};  // 请求标识，独立于相机帧序号
    std::uint64_t applied_seq{0}; // 实际应用前最后完成的采集帧序号
    ExposureControlResult exposure;
    ExposureControlResult gain;
    bool mode_written{false};    // 手动模式回退写入同样可能影响随后的帧
    unsigned readback_attempts{0};  // 不含写入后立即进行的首轮回读

    [[nodiscard]] bool exposure_unknown() const noexcept {
        return (exposure.written || mode_written) && !exposure.applied;
    }
    [[nodiscard]] bool gain_unknown() const noexcept { return gain.written && !gain.applied; }
    [[nodiscard]] bool needs_readback() const noexcept { return exposure_unknown() || gain_unknown(); }
    [[nodiscard]] bool readback_pending() const noexcept {
        return needs_readback() && readback_attempts < kMaxReadbackAttempts;
    }
    [[nodiscard]] bool write_ok() const noexcept {
        return (!exposure.requested || exposure.confirmed()) &&
               (!gain.requested || gain.confirmed());
    }
    [[nodiscard]] bool any_written() const noexcept {
        return exposure.written || gain.written || mode_written;
    }
};

// 相机线程只写最新帧，主线程每次读一份副本；不缩放、不静默换设备。
class FrameSource {
public:
    virtual ~FrameSource() = default;

    virtual bool start(std::string& error) = 0;
    virtual void stop() noexcept = 0;
    virtual bool latest(Frame& frame) const = 0;
    virtual bool ok() const = 0;
    virtual std::string error() const = 0;
    // 返回非零请求标识仅表示入队。先读取匹配标识的回执，再使用确认值。
    virtual std::uint64_t request_exposure_gain(int, int) noexcept { return 0; }
    virtual std::optional<ExposureWriteResult> exposure_gain_result() const noexcept {
        return std::nullopt;
    }
};

struct ExposureAdjustment {
    bool should_apply{false};
    int exposure_absolute{0};
    int gain{0};
};

// Pure-C++ closed-loop exposure/gain regulator steering central track ROI luma
// into [target_luma - luma_tolerance, target_luma + luma_tolerance] using a
// unified multiplicative EV model (calibrated on XWF: ~4-frame V4L2 pipeline
// latency, exp-first up to max_exposure for 30 fps, then exponential gain).
class CameraExposureRegulator {
public:
    static constexpr double kGainDoubleSteps = 16.0;
    static constexpr double kBlackFloorLuma = 9.5;
    static constexpr int kSettleFrames = 6;  // 4-frame V4L2 buffer + 1-frame async capture overlap + 1 margin

    explicit CameraExposureRegulator(const CameraControls& controls = CameraControls{}) noexcept
        : controls_(controls) {
        reset();
    }

    void reset() noexcept {
        const int min_exp = std::max(1, controls_.min_exposure);
        const int max_exp = std::max(min_exp, controls_.max_exposure);
        const int init_exp = controls_.exposure_absolute >= 0
            ? controls_.exposure_absolute : min_exp + (max_exp - min_exp) / 2;
        const int init_gain = controls_.gain >= 0 ? controls_.gain : controls_.min_gain;
        reset(init_exp, init_gain);
    }

    void reset(const int exposure_absolute, const int gain) noexcept {
        const int min_exp = std::max(1, controls_.min_exposure);
        const int max_exp = std::max(min_exp, controls_.max_exposure);
        const int min_gain = std::max(0, controls_.min_gain);
        const int max_gain = std::max(min_gain, controls_.max_gain);
        exposure_ = std::clamp(exposure_absolute, min_exp, max_exp);
        gain_ = std::clamp(gain, min_gain, max_gain);
        last_adjust_s_ = -1.0;
        has_adjusted_ = false;
        frozen_ = false;
        fast_until_s_ = -1.0;
        last_frame_seq_ = 0;
        frames_since_write_ = kSettleFrames;
        applied_seq_.reset();
        last_write_result_.reset();
        in_band_frames_ = 0;
        at_limit_ = false;
        luma_filter_ready_ = false;
        correction_direction_ = 0;
    }

    void freeze(const bool enabled) noexcept {
        frozen_ = enabled;
        if (enabled) {
            in_band_frames_ = 0;
            at_limit_ = false;
            luma_filter_ready_ = false;
            correction_direction_ = 0;
        }
    }

    // 撤板/起步时解除冻结，缩短调节间隔，同时保留尚未排空的相机管线。
    void trigger_fast_burst(const double now_s, const double duration_s) noexcept {
        frozen_ = false;
        fast_until_s_ = std::isfinite(now_s) ? (now_s + std::max(0.0, duration_s)) : -1.0;
        in_band_frames_ = 0;
        at_limit_ = false;
        luma_filter_ready_ = false;
        correction_direction_ = 0;
    }

    [[nodiscard]] bool fast_active(const double now_s) const noexcept {
        return fast_until_s_ >= 0.0 && std::isfinite(now_s) && now_s <= fast_until_s_;
    }

    [[nodiscard]] bool settled_ready(const int confirm_frames = 2) const noexcept {
        if (!controls_.auto_regulate) return true;
        return pending_request_id_ == 0 && exposure_known_ && gain_known_ &&
               (in_band_frames_ >= std::max(1, confirm_frames) || at_limit_);
    }

    // 无硬件的同步仿真入口，保留按已观测帧数计算的模拟管线。
    [[nodiscard]] ExposureAdjustment update(double now_s, double central_track_luma,
                                            std::uint64_t frame_seq = 0) noexcept {
        const auto adj = propose(now_s, central_track_luma, frame_seq);
        if (adj.should_apply) {
            exposure_ = adj.exposure_absolute;
            gain_ = adj.gain;
            correction_direction_ = filtered_luma_ > controls_.target_luma ? 1 : -1;
            begin_cooldown(now_s);
            frames_since_write_ = 0;
        }
        return adj;
    }

    // 实时入口只按匹配请求的真实回执推进已确认状态。
    bool maybe_apply(FrameSource& source, double now_s, double central_track_luma,
                     std::uint64_t frame_seq = 0) noexcept;

    // 回读耗尽后可按最近确认值继续调节，遥测仍保持未知直到相关控制项得到回读。
    [[nodiscard]] bool exposure_known() const noexcept { return exposure_known_; }
    [[nodiscard]] bool gain_known() const noexcept { return gain_known_; }
    [[nodiscard]] int exposure() const noexcept { return exposure_; }
    [[nodiscard]] int gain() const noexcept { return gain_; }
    [[nodiscard]] std::optional<int> known_exposure() const noexcept {
        return exposure_known_ ? std::optional<int>(exposure_) : std::nullopt;
    }
    [[nodiscard]] std::optional<int> known_gain() const noexcept {
        return gain_known_ ? std::optional<int>(gain_) : std::nullopt;
    }
    [[nodiscard]] double last_adjust_s() const noexcept { return last_adjust_s_; }
    [[nodiscard]] bool frozen() const noexcept { return frozen_; }
    [[nodiscard]] bool at_limit() const noexcept { return at_limit_; }
    [[nodiscard]] int in_band_frames() const noexcept { return in_band_frames_; }
    [[nodiscard]] const CameraControls& controls() const noexcept { return controls_; }
    [[nodiscard]] const std::optional<ExposureWriteResult>& last_write_result() const noexcept {
        return last_write_result_;
    }
    [[nodiscard]] bool last_write_was_fast() const noexcept { return last_write_was_fast_; }

private:
    [[nodiscard]] ExposureAdjustment propose(const double now_s,
                                             const double central_track_luma,
                                             const std::uint64_t frame_seq) noexcept {
        const bool new_frame = frame_seq == 0 || frame_seq > last_frame_seq_;
        if (frame_seq > 0 && new_frame) {
            last_frame_seq_ = frame_seq;
            if (frames_since_write_ < 1000) ++frames_since_write_;
        }
        if (!new_frame || !controls_.auto_regulate || frozen_ || !std::isfinite(now_s) ||
            !std::isfinite(central_track_luma)) {
            return {false, exposure_, gain_};
        }

        const bool fast = fast_active(now_s);
        // 序号缺失时按调节间隔等待，避免拿旧曝光的读数重建 EMA。
        const double min_time_s = frame_seq > 0
            ? (fast ? 0.14 : std::max(0.16, controls_.adjust_period_s))
            : (fast ? 0.16 : std::max(0.05, controls_.adjust_period_s));
        if (has_adjusted_ && now_s < last_adjust_s_) last_adjust_s_ = now_s;
        const double elapsed = now_s - last_adjust_s_;
        // 快速路径保留既有最短等待。常规 EMA 跳过整组六帧，以干净的第七帧建状态。
        const int first_stable_frame = kSettleFrames + (fast ? 0 : 1);
        const bool isolating = frame_seq > 0 && applied_seq_
            ? frame_seq <= *applied_seq_ || frame_seq - *applied_seq_ <= kSettleFrames
            : (frame_seq > 0 ? frames_since_write_ < first_stable_frame : elapsed < min_time_s);
        if (has_adjusted_ && isolating) {
            return {false, exposure_, gain_};
        }

        // 正常巡航只按相机新帧更新 EMA。起步和撤板时直接使用当前帧，保留快速追光。
        constexpr double kLumaTimeConstantS = 0.18;
        const double sample_dt = now_s - last_luma_s_;
        const double max_filter_gap_s = std::max(kLumaTimeConstantS, controls_.adjust_period_s);
        if (fast || !luma_filter_ready_ || sample_dt <= 0.0 || sample_dt >= max_filter_gap_s) {
            filtered_luma_ = central_track_luma;
            // 快速模式的直通读数不进入随后常规巡航的滤波状态。
            luma_filter_ready_ = !fast;
        } else {
            const double alpha = 1.0 - std::exp(-sample_dt / kLumaTimeConstantS);
            filtered_luma_ += alpha * (central_track_luma - filtered_luma_);
        }
        last_luma_s_ = now_s;
        if (has_adjusted_ && elapsed < min_time_s) {
            return {false, exposure_, gain_};
        }

        const double target = static_cast<double>(controls_.target_luma);
        const double tol = static_cast<double>(std::max(1, controls_.luma_tolerance));
        const double error = filtered_luma_ - target;
        const int direction = error > 0.0 ? 1 : -1;
        // 达到外侧阈值才启动，回到更窄范围才停；若跨过目标，则重新使用外侧阈值。
        const double stop_band = direction == correction_direction_ && !fast
            ? std::max(1.0, 0.60 * tol) : tol;
        if (std::abs(error) <= stop_band) {
            correction_direction_ = 0;
            if (in_band_frames_ < 1000) ++in_band_frames_;
            at_limit_ = false;
            return {false, exposure_, gain_};
        }
        in_band_frames_ = 0;

        const int min_exp = std::max(1, controls_.min_exposure);
        const int max_exp = std::max(min_exp, controls_.max_exposure);
        const int min_gain = std::max(0, controls_.min_gain);
        const int max_gain = std::max(min_gain, controls_.max_gain);

        double ratio = 1.0;
        if (filtered_luma_ <= (kBlackFloorLuma + 5.0)) {
            ratio = fast ? 6.0 : 2.5;
        } else if (filtered_luma_ >= 242.0) {
            ratio = fast ? 0.22 : 0.45;
        } else {
            const double sig = std::max(filtered_luma_ - kBlackFloorLuma, 1.5);
            const double tsig = std::max(target - kBlackFloorLuma, 10.0);
            const double exponent = fast ? 0.88 : 0.65;
            const double raw = std::pow(tsig / sig, exponent);
            ratio = std::clamp(raw, fast ? 0.20 : 0.45, fast ? 5.5 : 2.2);
        }

        const auto adj = monotonic_step(std::clamp(exposure_, min_exp, max_exp),
                                        std::clamp(gain_, min_gain, max_gain),
                                        min_exp, max_exp, min_gain, max_gain,
                                        ratio, direction > 0);
        at_limit_ = !adj.should_apply;
        return adj.should_apply ? adj : ExposureAdjustment{false, exposure_, gain_};
    }

    void begin_cooldown(double now_s) noexcept {
        last_adjust_s_ = now_s;
        has_adjusted_ = true;
        luma_filter_ready_ = false;
        at_limit_ = false;
    }

    static double to_ev(const int exp, const int gain) noexcept {
        return static_cast<double>(std::max(1, exp)) *
               std::exp2(static_cast<double>(std::max(0, gain)) / kGainDoubleSteps);
    }

    static void from_ev(const double ev, const int min_exp, const int max_exp,
                        const int min_gain, const int max_gain,
                        int& out_exp, int& out_gain) noexcept {
        const double ev_min = to_ev(min_exp, min_gain);
        const double ev_max = to_ev(max_exp, max_gain);
        const double clamped = std::clamp(ev, ev_min, ev_max);
        const double base_gain_mult = std::exp2(static_cast<double>(min_gain) / kGainDoubleSteps);
        const double knee_ev = static_cast<double>(max_exp) * base_gain_mult;
        if (clamped <= knee_ev) {
            out_exp = std::clamp(
                static_cast<int>(std::lround(clamped / base_gain_mult)), min_exp, max_exp);
            out_gain = min_gain;
        } else {
            out_exp = max_exp;
            const double gain_f =
                kGainDoubleSteps * std::log2(clamped / static_cast<double>(max_exp));
            out_gain = std::clamp(static_cast<int>(std::lround(gain_f)), min_gain, max_gain);
        }
    }

    static ExposureAdjustment monotonic_step(const int exp, const int gain,
                                               const int min_exp, const int max_exp,
                                               const int min_gain, const int max_gain,
                                               const double ratio, const bool darken) noexcept {
        int next_exp = exp;
        int next_gain = gain;
        const double target_ev = to_ev(exp, gain) *
                                 (darken ? std::min(1.0, ratio) : std::max(1.0, ratio));

        // 分别限制快门和增益的方向。增益模型有误差时，也不会用反向改快门抵消调光。
        // 在可行范围内仍优先延长快门以少用增益，压暗时先释放不必要的增益。
        if (darken) {
            from_ev(target_ev, min_exp, exp, min_gain, gain, next_exp, next_gain);
        } else {
            from_ev(target_ev, exp, max_exp, gain, max_gain, next_exp, next_gain);
        }

        // 量化后若没动，在方向一致的硬件区间内推进一档。
        if (next_exp == exp && next_gain == gain) {
            if (darken) {
                if (gain > min_gain) --next_gain;
                else if (exp > min_exp) --next_exp;
            } else {
                if (exp < max_exp) ++next_exp;
                else if (gain < max_gain) ++next_gain;
            }
        }
        return {next_exp != exp || next_gain != gain, next_exp, next_gain};
    }

    CameraControls controls_;
    double filtered_luma_{0.0};
    double last_luma_s_{0.0};
    bool luma_filter_ready_{false};
    int correction_direction_{0};
    int exposure_{120};
    int gain_{8};
    double last_adjust_s_{-1.0};
    bool has_adjusted_{false};
    bool frozen_{false};
    double fast_until_s_{-1.0};
    std::uint64_t last_frame_seq_{0};
    int frames_since_write_{kSettleFrames};
    std::uint64_t pending_request_id_{0};
    bool pending_reported_{false};
    bool exposure_known_{true};
    bool gain_known_{true};
    int pending_direction_{0};
    bool pending_was_fast_{false};
    bool last_write_was_fast_{false};
    std::optional<std::uint64_t> applied_seq_;
    std::optional<ExposureWriteResult> last_write_result_;
    int in_band_frames_{0};
    bool at_limit_{false};
};

std::unique_ptr<FrameSource> make_live_camera(const CameraConfig& config,
                                              std::string& error);

}  // namespace rc::hal
