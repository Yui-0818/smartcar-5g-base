#pragma once

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>

#include <opencv2/core.hpp>

namespace rc::common {

// 存图编码格式；默认参数/质量由调用方配置决定。
enum class FrameImageFormat { Png, Jpeg };

// 单线程异步存图组件：
//   - 控制线程只做 clone + 入队，绝不同步 imwrite、绝不阻塞控制循环；写盘由内部 worker
//     线程按 FIFO 顺序执行。
//   - 队列以“帧对”为单位（一对 = raw + overlay 两个文件，按 want_* 裁剪），有界
//     （构造参数 max_queued_pairs 对，默认 8）；队列满时**丢弃最旧的一对**（保留最新
//     N 对），只累加 dropped()，不会无界增长，也不会阻塞 submit 调用方。
//   - stop()/析构会把已入队的图全部写完再 join，可重复调用；因此退出后
//     written()/files_written()/files_failed() 与磁盘状态一致（summary 依赖这一点）。
//   - 所有计数线程安全，可在控制线程任意时刻读取。
//
// 复用口径（main_race 接线见 task 报告）：
//   rc::common::FrameWriter writer(rc::common::FrameImageFormat::Jpeg, 90, true, true);
//   writer.submit(session_dir / "frames" / "0001", frame.image, composed_overlay);
//     // base_path 不含扩展名，也不含 "_raw"/"_overlay" 后缀：
//     //   want_raw=true     -> 写 <base>_raw.jpg
//     //   want_overlay=true -> 写 <base>_overlay.jpg
//     // overlay 传 composed_overlay（主线程画完），传空 Mat 即跳过该文件。
//   ... 退出前 writer.stop()，再读 written()/files_written()/files_failed()/dropped()
//   写 summary 或 frames.csv。注意 submit()==true 只代表“已入队且没有被丢弃”，不代表
//   文件已经落盘；需要“文件确实写成功”的调用方（如 race_main 的 frames.csv）应在
//   submit 成功后写索引行，并在 summary 里用 dropped()/files_failed() 如实上报差异。
class FrameWriter {
public:
    static constexpr std::size_t kDefaultMaxQueuedPairs = 8;  // 默认最多积压 8 对

    FrameWriter(FrameImageFormat format, int jpeg_quality, bool want_raw, bool want_overlay,
                std::size_t max_queued_pairs = kDefaultMaxQueuedPairs);
    ~FrameWriter();

    FrameWriter(const FrameWriter&) = delete;
    FrameWriter& operator=(const FrameWriter&) = delete;

    // base_path 不含扩展名；在调用线程只 clone + 入队。
    // 返回 true 仅表示这一对真的进了队列；clone 失败、队列已停止都返回 false。
    // 队列满时会先丢弃最旧的一对（dropped()+1）再入队。
    bool submit(const std::filesystem::path& base_path, const cv::Mat& raw,
                const cv::Mat& overlay);

    // 置停止并 join；worker 会把已入队的图写完再退出。可重复调用。
    void stop();

    // 当前队列深度（帧对数）。
    [[nodiscard]] long queued() const;
    // 完整写完的帧对数（该对的所有请求文件都成功才算）。
    [[nodiscard]] long written() const;
    // 成功写出的单文件数。
    [[nodiscard]] long files_written() const;
    // 写失败的单文件数。
    [[nodiscard]] long files_failed() const;
    // 被丢弃的帧对数（队列满丢弃最旧、已停止、clone 失败）。
    [[nodiscard]] long dropped() const;

private:
    struct Job {
        std::string base;
        cv::Mat raw;
        cv::Mat overlay;
    };

    void run();
    static void write_one(const std::string& path, const cv::Mat& image,
                          FrameImageFormat format, int quality, int& ok, int& fail);

    std::string extension_;
    FrameImageFormat format_;
    int quality_;
    bool want_raw_;
    bool want_overlay_;
    std::size_t capacity_;

    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::deque<Job> queue_;
    std::thread worker_;
    bool stopping_{false};
    long written_{0};
    long files_written_{0};
    long files_failed_{0};
    long dropped_{0};
};

}  // namespace rc::common
