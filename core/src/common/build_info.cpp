#include "common/build_info.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>

#include <opencv2/core/persistence.hpp>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#elif defined(__linux__)
#include <unistd.h>
#endif

#if __has_include("common/build_version.hpp")
#include "common/build_version.hpp"
#else  // 仅供不经过 CMake 的源码语法检查。
#define RACE_GIT_REV "unknown"
#define RACE_GIT_TAG "untagged"
#define RACE_CONFIG_DEFAULTS_SHA "unknown"
#define RACE_LANE_DEFAULTS_SHA "unknown"
#endif

namespace rc {
namespace {

// FIPS 180-4 SHA-256；流式读取可执行文件，避免启动时把二进制完整装进内存。
class Sha256 {
public:
    void update(std::string_view data) {
        bytes_ += data.size();
        for (const unsigned char value : data) append(value);
    }

    std::string finish() {
        const std::uint64_t bits = bytes_ * 8;
        append(0x80);
        while (used_ != 56) append(0);
        for (int shift = 56; shift >= 0; shift -= 8) {
            append(static_cast<std::uint8_t>(bits >> shift));
        }
        constexpr char hex[] = "0123456789abcdef";
        std::string digest;
        digest.reserve(64);
        for (const auto word : state_) {
            for (int shift = 28; shift >= 0; shift -= 4) {
                digest += hex[(word >> shift) & 0xf];
            }
        }
        return digest;
    }

private:
    void append(std::uint8_t byte) {
        block_[used_++] = byte;
        if (used_ == block_.size()) {
            compress();
            used_ = 0;
        }
    }

    static std::uint32_t rotate(std::uint32_t value, unsigned n) noexcept {
        return (value >> n) | (value << (32 - n));
    }

    void compress() {
        static constexpr std::uint32_t constants[] = {
            0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
            0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
            0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
            0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
            0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
            0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
            0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
            0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
            0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
            0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
            0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
        };
        std::array<std::uint32_t, 64> words{};
        for (std::size_t i = 0; i < 16; ++i) {
            words[i] = (std::uint32_t{block_[4 * i]} << 24) |
                       (std::uint32_t{block_[4 * i + 1]} << 16) |
                       (std::uint32_t{block_[4 * i + 2]} << 8) | block_[4 * i + 3];
        }
        for (std::size_t i = 16; i < words.size(); ++i) {
            const auto a = words[i - 15], b = words[i - 2];
            const auto s0 = rotate(a, 7) ^ rotate(a, 18) ^ (a >> 3);
            const auto s1 = rotate(b, 17) ^ rotate(b, 19) ^ (b >> 10);
            words[i] = words[i - 16] + s0 + words[i - 7] + s1;
        }

        auto [a, b, c, d, e, f, g, h] = state_;
        for (std::size_t i = 0; i < words.size(); ++i) {
            const auto s1 = rotate(e, 6) ^ rotate(e, 11) ^ rotate(e, 25);
            const auto choose = (e & f) ^ (~e & g);
            const auto t1 = h + s1 + choose + constants[i] + words[i];
            const auto s0 = rotate(a, 2) ^ rotate(a, 13) ^ rotate(a, 22);
            const auto majority = (a & b) ^ (a & c) ^ (b & c);
            h = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + s0 + majority;
        }
        const std::array<std::uint32_t, 8> result{a, b, c, d, e, f, g, h};
        for (std::size_t i = 0; i < state_.size(); ++i) state_[i] += result[i];
    }

    std::array<std::uint32_t, 8> state_{
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
        0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
    };
    std::array<std::uint8_t, 64> block_{};
    std::size_t used_{0};
    std::uint64_t bytes_{0};
};

std::filesystem::path executable_path() {
#if defined(__linux__)
    return "/proc/self/exe";
#elif defined(_WIN32)
    std::wstring path(32768, L'\0');
    const auto length = ::GetModuleFileNameW(nullptr, path.data(), static_cast<DWORD>(path.size()));
    if (length == 0 || length >= path.size()) return {};
    path.resize(length);
    return path;
#else
    return {};
#endif
}

std::string binary_sha256() {
    std::ifstream executable(executable_path(), std::ios::binary);
    if (!executable) return "unavailable";
    Sha256 digest;
    std::array<char, 16384> bytes;
    while (executable.read(bytes.data(), bytes.size()) || executable.gcount() > 0) {
        digest.update(std::string_view(bytes.data(), static_cast<std::size_t>(executable.gcount())));
    }
    return executable.eof() && !executable.bad() ? digest.finish() : "unavailable";
}

std::string escape_session_id(std::string_view id) {
    constexpr char hex[] = "0123456789ABCDEF";
    std::string escaped;
    for (const unsigned char c : id) {
        if (c <= ' ' || c == 0x7f || c == '%') {
            escaped += '%';
            escaped += hex[c >> 4];
            escaped += hex[c & 0xf];
        } else {
            escaped += static_cast<char>(c);
        }
    }
    return escaped;
}

std::string new_session_id() {
    const auto timestamp = std::chrono::system_clock::now().time_since_epoch();
#if defined(__linux__)
    const auto pid = ::getpid();
#elif defined(_WIN32)
    const auto pid = ::GetCurrentProcessId();
#else
    const auto pid = 0;
#endif
    return std::to_string(std::chrono::duration_cast<std::chrono::microseconds>(timestamp).count()) +
           "-" + std::to_string(pid);
}

}  // namespace

cv::FileStorage ConfigSourceDigests::open_json(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) return {};
    std::ostringstream content;
    content << input.rdbuf();
    if (input.bad() || content.bad()) {
        throw std::runtime_error("cannot read configuration file: " + path.string());
    }

    // OpenCV 解析的同一份快照进入摘要。CRLF 归一化匹配 WebUI 跨平台同步。
    const auto bytes = content.str();
    cv::FileStorage file(bytes, cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON |
                                cv::FileStorage::MEMORY);
    if (file.isOpened()) {
        Sha256 digest;
        std::size_t start = 0;
        while (start < bytes.size()) {
            const auto end = bytes.find("\r\n", start);
            if (end == std::string::npos) break;
            digest.update(std::string_view(bytes).substr(start, end - start));
            digest.update("\n");
            start = end + 2;
        }
        digest.update(std::string_view(bytes).substr(start));
        files_.insert_or_assign(path.filename().string(), digest.finish());
    }
    return file;
}

void ConfigSourceDigests::runtime(std::string_view name, const char* value) {
    runtime(name, std::string_view(value));
}

void ConfigSourceDigests::runtime(std::string_view name, std::string_view value) {
    runtime_.insert_or_assign(std::string(name), std::string(value));
}

void ConfigSourceDigests::runtime(std::string_view name, bool value) {
    runtime(name, value ? "1" : "0");
}

void ConfigSourceDigests::runtime(std::string_view name, int value) {
    runtime(name, std::to_string(value));
}

void ConfigSourceDigests::runtime(std::string_view name, double value) {
    std::ostringstream encoded;
    encoded.imbue(std::locale::classic());
    encoded << std::setprecision(std::numeric_limits<double>::max_digits10) << (value == 0 ? 0.0 : value);
    runtime(name, encoded.str());
}

std::string ConfigSourceDigests::sha256(const bool use_lane_defaults) const {
    Sha256 digest;
    digest.update("config.hpp=" RACE_CONFIG_DEFAULTS_SHA "\n");
    if (use_lane_defaults) digest.update("lane_settings.hpp=" RACE_LANE_DEFAULTS_SHA "\n");
    for (const auto& [name, hash] : files_) {
        digest.update(name);
        digest.update("=");
        digest.update(hash);
        digest.update("\n");
    }
    for (const auto& [name, value] : runtime_) {
        digest.update("runtime.");
        digest.update(name);
        digest.update("=");
        digest.update(std::to_string(value.size()));
        digest.update(":");
        digest.update(value);
        digest.update("\n");
    }
    return digest.finish();
}

std::string build_info_line(const std::string_view target, const ConfigSourceDigests& sources,
                            const bool use_lane_defaults, std::string session_id) {
    if (session_id.empty()) session_id = new_session_id();
    return "build_info session_id=" + escape_session_id(session_id) + " target=" + std::string(target) +
           " git_rev=" RACE_GIT_REV " git_tag=" RACE_GIT_TAG " bin_sha256=" + binary_sha256() +
           " config_sha256=" + sources.sha256(use_lane_defaults);
}

}  // namespace rc
