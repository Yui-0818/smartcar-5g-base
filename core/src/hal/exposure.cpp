#include "hal/exposure.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace rc::hal {
namespace {

double trimmed_roi_luma(const std::array<int, 256>& histogram, const int count) noexcept {
    if (count <= 0) return 0.0;
    constexpr double kLowerQuantile = 0.10;
    constexpr double kUpperQuantile = 0.40;
    const double first = count * kLowerQuantile;
    const double last = count * kUpperQuantile;
    int seen = 0;
    double sum = 0.0;
    for (std::size_t luma = 0; luma < histogram.size() && seen < last; ++luma) {
        const int next = seen + histogram[luma];
        const double overlap = std::min(static_cast<double>(next), last) -
                               std::max(static_cast<double>(seen), first);
        if (overlap > 0.0) sum += static_cast<double>(luma) * overlap;
        seen = next;
    }
    return sum / (last - first);
}

}  // namespace

double sample_central_roi_luma(const cv::Mat& img) noexcept {
    if (img.empty() || img.rows <= 0 || img.cols <= 0) return 0.0;
    if (img.type() != CV_8UC3 && img.type() != CV_8UC1) return 0.0;

    const int rows = img.rows;
    const int cols = img.cols;
    const int v_start = std::clamp((rows * 260) / 480, 0, rows - 1);
    const int v_end = std::clamp((rows * 440) / 480, v_start + 1, rows);
    const double u_center = 0.5 * static_cast<double>(cols);
    const double top_half = (80.0 / 640.0) * static_cast<double>(cols);
    const double bot_half = (120.0 / 640.0) * static_cast<double>(cols);
    const double denom = static_cast<double>(std::max(1, v_end - v_start));
    const int row_step = std::max(1, rows / 120);
    const int col_step = std::max(1, cols / 160);

    constexpr int kStripCount = 5;
    std::array<std::array<int, 256>, kStripCount> histograms{};
    std::array<int, kStripCount> counts{};
    std::array<int, 256> pooled_histogram{};
    int pooled_count = 0;
    const bool color = (img.channels() == 3);

    for (int r = v_start; r < v_end; r += row_step) {
        const double t = static_cast<double>(r - v_start) / denom;
        const double half_w = top_half + (bot_half - top_half) * t;
        const int u0 = std::clamp(static_cast<int>(u_center - half_w), 0, cols - 1);
        const int u1 = std::clamp(static_cast<int>(u_center + half_w), u0 + 1, cols);
        const uchar* row = img.ptr<uchar>(r);
        const int row_samples = 1 + (u1 - u0 - 1) / col_step;
        pooled_count += row_samples;
        int sample = 0;
        int c = u0;
        for (int strip = 0; strip < kStripCount; ++strip) {
            const int end = (2 * row_samples * (strip + 1) + kStripCount - 1) /
                            (2 * kStripCount);
            counts[strip] += end - sample;
            auto& histogram = histograms[strip];
            for (; sample < end; ++sample, c += col_step) {
                unsigned luma = row[c];
                if (color) {
                    const uchar* bgr = row + 3 * c;
                    luma = (29u * bgr[0] + 150u * bgr[1] + 77u * bgr[2] + 128u) >> 8;
                }
                ++histogram[luma];
                ++pooled_histogram[luma];
            }
        }
    }

    std::array<double, kStripCount> tile_luma{};
    std::size_t populated = 0;
    for (int i = 0; i < kStripCount; ++i) {
        if (counts[i] > 0) tile_luma[populated++] = trimmed_roi_luma(histograms[i], counts[i]);
    }
    if (populated == 0) return 0.0;
    std::sort(tile_luma.begin(), tile_luma.begin() + static_cast<std::ptrdiff_t>(populated));
    const double strip_median =
        0.5 * (tile_luma[(populated - 1) / 2] + tile_luma[populated / 2]);
    const double pooled_luma = trimmed_roi_luma(pooled_histogram, pooled_count);
    return std::min(strip_median, pooled_luma);
}

ExposureController::ExposureController(const CameraControls& controls,
                                       const double initial_burst_duration_s) noexcept
    : controls_(controls),
      regulator_(controls),
      initial_burst_duration_s_(
          (std::isfinite(initial_burst_duration_s) && initial_burst_duration_s > 0.0)
              ? initial_burst_duration_s
              : 0.0),
      initial_burst_pending_(initial_burst_duration_s_ > 0.0) {}

void ExposureController::reset() noexcept {
    regulator_.reset();
    initial_burst_pending_ = (initial_burst_duration_s_ > 0.0);
    last_luma_ = 0.0;
    has_luma_ = false;
    last_adjusted_ = false;
    last_adjusted_burst_ = false;
    last_apply_ok_ = false;
    adjust_count_ = 0;
}

void ExposureController::reset(const int exposure_absolute, const int gain) noexcept {
    regulator_.reset(exposure_absolute, gain);
    initial_burst_pending_ = false;
    last_adjusted_ = false;
    last_adjusted_burst_ = false;
    last_apply_ok_ = false;
}

void ExposureController::freeze(const bool enabled) noexcept {
    if (enabled) {
        initial_burst_pending_ = false;
    }
    regulator_.freeze(enabled);
}

void ExposureController::trigger_fast_burst(const double now_s, const double duration_s) noexcept {
    initial_burst_pending_ = false;
    regulator_.trigger_fast_burst(now_s, duration_s);
}

bool ExposureController::settled_ready(const int confirm_frames) const noexcept {
    if (!active()) return true;
    return regulator_.settled_ready(confirm_frames);
}

bool ExposureController::update(FrameSource* const source, const double now_s,
                                const double roi_luma,
                                const std::uint64_t frame_seq) noexcept {
    if (std::isfinite(roi_luma)) {
        last_luma_ = roi_luma;
        has_luma_ = true;
    }
    last_adjusted_ = false;
    last_adjusted_burst_ = false;
    last_apply_ok_ = false;

    if (source == nullptr || !active() || !std::isfinite(now_s)) {
        return false;
    }

    if (initial_burst_pending_ && !regulator_.frozen() && std::isfinite(roi_luma)) {
        initial_burst_pending_ = false;
        regulator_.trigger_fast_burst(now_s, initial_burst_duration_s_);
    }

    last_adjusted_ = regulator_.maybe_apply(*source, now_s, roi_luma, frame_seq);
    const auto& result = regulator_.last_write_result();
    last_apply_ok_ = result && result->write_ok();
    last_adjusted_burst_ = last_adjusted_ && regulator_.last_write_was_fast();
    if (last_adjusted_) ++adjust_count_;
    return last_adjusted_;
}

bool ExposureController::update(FrameSource* const source, const Frame& frame,
                                const double now_s) noexcept {
    double luma = std::numeric_limits<double>::quiet_NaN();
    if (!frame.image.empty()) {
        luma = sample_central_roi_luma(frame.image);
    }
    return update(source, now_s, luma, frame.sequence);
}

}  // namespace rc::hal
