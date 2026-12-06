#include "common/log.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace rc {
namespace {

const char* level_name(const LogLevel level) noexcept {
    switch (level) {
        case LogLevel::Debug:
            return "DEBUG";
        case LogLevel::Info:
            return "INFO";
        case LogLevel::Warn:
            return "WARN";
        case LogLevel::Error:
            return "ERROR";
    }
    return "INFO";
}

std::string timestamp() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t seconds = std::chrono::system_clock::to_time_t(now);
    const auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(
                            now.time_since_epoch())
                            .count() %
                        1000;
    std::tm local{};
#if defined(_WIN32)
    localtime_s(&local, &seconds);
#else
    localtime_r(&seconds, &local);
#endif
    std::ostringstream stream;
    stream << std::put_time(&local, "%Y-%m-%d %H:%M:%S") << '.' << std::setfill('0')
           << std::setw(3) << millis;
    return stream.str();
}

std::string filename_stamp() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t seconds = std::chrono::system_clock::to_time_t(now);
    const auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(
                            now.time_since_epoch())
                            .count() %
                        1000;
    std::tm local{};
#if defined(_WIN32)
    localtime_s(&local, &seconds);
#else
    localtime_r(&seconds, &local);
#endif
    std::ostringstream stream;
    stream << std::put_time(&local, "%Y%m%d_%H%M%S") << '_' << std::setfill('0')
           << std::setw(3) << millis;
    return stream.str();
}

}  // namespace

Logger& Logger::instance() {
    static Logger logger;
    return logger;
}

bool Logger::open(const std::string& directory, const std::string& prefix,
                  std::string& error) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (worker_.joinable() || file_.is_open()) {
        error = "logger already opened: " + path_;
        return false;
    }
    if (!directory.empty()) {
        std::error_code code;
        std::filesystem::create_directories(directory, code);
        if (code) {
            error = "cannot create log directory " + directory + ": " + code.message();
            return false;
        }
        path_ = (std::filesystem::path(directory) /
                 (prefix + "_" + filename_stamp() + ".log"))
                    .string();
        file_.open(path_, std::ios::out | std::ios::app);
        if (!file_.is_open()) {
            error = "cannot open log file: " + path_;
            path_.clear();
            return false;
        }
    }
    queue_.clear();
    stopping_ = false;
    dropped_ = 0;
    try {
        worker_ = std::thread(&Logger::drain, this);
    } catch (const std::exception& exception) {
        error = exception.what();
        if (file_.is_open()) file_.close();
        path_.clear();
        return false;
    } catch (...) {
        error = "cannot create logger worker thread";
        if (file_.is_open()) file_.close();
        path_.clear();
        return false;
    }
    return true;
}

void Logger::startup(const std::string& message) {
    const std::string line = timestamp() + " [INFO] " + message;
    std::lock_guard<std::mutex> lock(mutex_);
    std::cout << line << std::endl;
    if (file_.is_open()) file_ << line << '\n' << std::flush;
}

void Logger::close() noexcept {
    try {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        wake_.notify_one();
        if (worker_.joinable()) worker_.join();
        std::lock_guard<std::mutex> lock(mutex_);
        if (file_.is_open()) file_.close();
        path_.clear();
        queue_.clear();
        stopping_ = false;
        dropped_ = 0;
    } catch (...) {
    }
}

void Logger::log(const LogLevel level, const std::string& message) {
    std::string line =
        timestamp() + " [" + level_name(level) + "] " + message;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopping_ || !worker_.joinable()) {
            if (!stopping_) std::cout << line << std::endl;
            return;
        }
        constexpr std::size_t kQueueCapacity = 128;
        if (queue_.size() >= kQueueCapacity) {
            ++dropped_;
            if (level == LogLevel::Info || level == LogLevel::Debug) return;
            const auto victim =
                std::find_if(queue_.begin(), queue_.end(), [](const Entry& entry) {
                    return entry.level == LogLevel::Info || entry.level == LogLevel::Debug;
                });
            queue_.erase(victim != queue_.end() ? victim : queue_.begin());
        }
        queue_.push_back(Entry{level, std::move(line)});
    }
    wake_.notify_one();
}

void Logger::drain() {
    for (;;) {
        Entry entry;
        std::size_t dropped = 0;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
            dropped = dropped_;
            dropped_ = 0;
            if (queue_.empty()) break;
            entry = std::move(queue_.front());
            queue_.pop_front();
        }
        if (dropped > 0) {
            const std::string warning = "log entries dropped=" + std::to_string(dropped);
            std::cout << warning << std::endl;
            if (file_.is_open()) file_ << warning << '\n' << std::flush;
        }
        std::cout << entry.line << std::endl;
        if (file_.is_open()) file_ << entry.line << '\n' << std::flush;
    }
}

bool Logger::opened() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return file_.is_open();
}

std::string Logger::file_path() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return path_;
}

}  // namespace rc
