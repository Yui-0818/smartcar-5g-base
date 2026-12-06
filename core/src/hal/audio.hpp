#pragma once

#include <string>

namespace rc::hal {

// 播报是旁路任务：Linux 下 fork python 脚本后台播放，控制线程绝不等待音频。
// 非 Linux 或脚本缺失只记日志，不影响行驶。
class Audio {
public:
    Audio() = default;

    void speak(const std::string& script, const std::string& file,
               const std::string& text) const;
};

}  // namespace rc::hal
