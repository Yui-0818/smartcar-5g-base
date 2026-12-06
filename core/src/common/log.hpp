#pragma once

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>

namespace rc {

enum class LogLevel { Debug, Info, Warn, Error };

// 日志同时写文件和控制台；控制台频率由调用方节流，状态切换事件立即打印。
class Logger {
public:
    static Logger& instance();

    bool open(const std::string& directory, const std::string& prefix, std::string& error);
    void close() noexcept;

    // 入队写日志前同步落盘，避免后续硬件驱动在 stderr 输出更早。
    void startup(const std::string& message);

    void log(LogLevel level, const std::string& message);
    void debug(const std::string& message) { log(LogLevel::Debug, message); }
    void info(const std::string& message) { log(LogLevel::Info, message); }
    void warn(const std::string& message) { log(LogLevel::Warn, message); }
    void error(const std::string& message) { log(LogLevel::Error, message); }

    [[nodiscard]] bool opened() const;
    [[nodiscard]] std::string file_path() const;

private:
    Logger() = default;
    ~Logger() { close(); }
    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;

    struct Entry {
        LogLevel level{LogLevel::Info};
        std::string line;
    };

    void drain();

    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::deque<Entry> queue_;
    std::thread worker_;
    bool stopping_{false};
    std::size_t dropped_{0};
    std::string path_;
    std::ofstream file_;
};

}  // namespace rc
