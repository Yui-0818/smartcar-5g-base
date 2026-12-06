#include "common/frame_writer.hpp"

#include <algorithm>
#include <exception>
#include <utility>
#include <vector>

#include <opencv2/imgcodecs.hpp>

namespace rc::common {
namespace {

const char* extension_of(const FrameImageFormat format) noexcept {
    return format == FrameImageFormat::Png ? ".png" : ".jpg";
}

bool save_image(const std::string& path, const cv::Mat& image, const FrameImageFormat format,
                const int quality) {
    std::vector<int> params;
    if (format == FrameImageFormat::Jpeg) {
        params = {cv::IMWRITE_JPEG_QUALITY, quality};
    }
    return cv::imwrite(path, image, params);
}

}  // namespace

FrameWriter::FrameWriter(const FrameImageFormat format, const int jpeg_quality,
                         const bool want_raw, const bool want_overlay,
                         const std::size_t max_queued_pairs)
    : extension_(extension_of(format)),
      format_(format),
      quality_(std::clamp(jpeg_quality, 0, 100)),
      want_raw_(want_raw),
      want_overlay_(want_overlay),
      capacity_(std::max<std::size_t>(1, max_queued_pairs)) {
    worker_ = std::thread([this] { run(); });
}

FrameWriter::~FrameWriter() { stop(); }

bool FrameWriter::submit(const std::filesystem::path& base_path, const cv::Mat& raw,
                         const cv::Mat& overlay) {
    const std::string base = base_path.string();
    try {
        Job job;
        job.base = base;
        if (want_raw_ && !raw.empty()) job.raw = raw.clone();
        if (want_overlay_ && !overlay.empty()) job.overlay = overlay.clone();
        if (job.raw.empty() && job.overlay.empty()) return false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopping_) {
                ++dropped_;
                return false;
            }
            // 有界队列 + 丢弃最旧：始终保留最新 N 对，绝不为了让老帧落盘而阻塞控制循环。
            while (queue_.size() >= capacity_) {
                queue_.pop_front();
                ++dropped_;
            }
            queue_.push_back(std::move(job));
        }
        wake_.notify_one();
        return true;
    } catch (const std::exception&) {
        // clone 失败（通常是内存不足）不能让异常回到控制循环：这一对按丢弃计。
        std::lock_guard<std::mutex> lock(mutex_);
        ++dropped_;
        return false;
    }
}

void FrameWriter::stop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    wake_.notify_one();
    if (worker_.joinable()) worker_.join();
}

long FrameWriter::queued() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<long>(queue_.size());
}

long FrameWriter::written() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return written_;
}

long FrameWriter::files_written() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return files_written_;
}

long FrameWriter::files_failed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return files_failed_;
}

long FrameWriter::dropped() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return dropped_;
}

// 写一个文件；空图直接跳过（对应只存 raw 或只存 overlay 的配置），不计成功/失败。
void FrameWriter::write_one(const std::string& path, const cv::Mat& image,
                            const FrameImageFormat format, const int quality, int& ok,
                            int& fail) {
    if (image.empty()) return;
    bool saved = false;
    try {
        saved = save_image(path, image, format, quality);
    } catch (const std::exception&) {
        saved = false;
    }
    if (saved) {
        ++ok;
    } else {
        ++fail;
    }
}

void FrameWriter::run() {
    for (;;) {
        Job job;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
            if (queue_.empty()) {
                if (stopping_) return;  // 队列已排空才退出，保证 stop() 之后磁盘计数一致
                continue;
            }
            job = std::move(queue_.front());
            queue_.pop_front();
        }
        int ok = 0;
        int fail = 0;
        try {
            write_one(job.base + "_raw" + extension_, job.raw, format_, quality_, ok, fail);
            write_one(job.base + "_overlay" + extension_, job.overlay, format_, quality_, ok,
                      fail);
        } catch (const std::exception&) {
            // 工作线程里逃出异常会直接 std::terminate；这一对按写失败计。
            ++fail;
        } catch (...) {
            ++fail;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            files_written_ += ok;
            files_failed_ += fail;
            if (fail == 0 && ok > 0) ++written_;
        }
    }
}

}  // namespace rc::common
