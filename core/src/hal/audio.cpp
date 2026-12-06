#include "hal/audio.hpp"

#include <string>

#include "common/log.hpp"

#if defined(__linux__)
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace rc::hal {

void Audio::speak(const std::string& script, const std::string& file,
                  const std::string& text) const {
#if defined(__linux__)
    if (script.empty() || (file.empty() && text.empty())) {
        Logger::instance().warn("audio skipped: script or speech content is empty");
        return;
    }
    const pid_t pid = ::fork();
    if (pid < 0) {
        Logger::instance().warn("audio skipped: fork failed");
        return;
    }
    if (pid == 0) {
        // 二次 fork，让孙进程被 init 收养，避免控制进程等待整段语音。
        const pid_t grandchild = ::fork();
        if (grandchild == 0) {
            if (file.empty()) {
                ::execlp("python3", "python3", script.c_str(), "--text", text.c_str(),
                         static_cast<char*>(nullptr));
            } else {
                ::execlp("python3", "python3", script.c_str(), "--file", file.c_str(),
                         static_cast<char*>(nullptr));
            }
            ::_exit(127);
        }
        ::_exit(grandchild < 0 ? 1 : 0);
    }
    int status = 0;
    ::waitpid(pid, &status, 0);
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
        Logger::instance().warn("audio helper could not be spawned");
    }
#else
    (void)script;
    (void)file;
    (void)text;
    Logger::instance().warn("audio ignored: not running on Linux");
#endif
}

}  // namespace rc::hal
