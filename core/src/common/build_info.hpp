#pragma once

#include <filesystem>
#include <map>
#include <string>
#include <string_view>

namespace cv {
class FileStorage;
}

namespace rc {

// 只保存成功解析的配置来源摘要。路径变更不会影响相同配置内容的标识。
class ConfigSourceDigests {
public:
    cv::FileStorage open_json(const std::filesystem::path& path);
    void runtime(std::string_view name, const char* value);
    void runtime(std::string_view name, std::string_view value);
    void runtime(std::string_view name, bool value);
    void runtime(std::string_view name, int value);
    void runtime(std::string_view name, double value);
    [[nodiscard]] std::string sha256(bool use_lane_defaults) const;

private:
    std::map<std::string, std::string> files_;
    std::map<std::string, std::string> runtime_;
};

std::string build_info_line(std::string_view target, const ConfigSourceDigests& sources,
                            bool use_lane_defaults = false, std::string session_id = {});

}  // namespace rc
