#!/usr/bin/env bash
# 车端唯一推荐入口：启动 pigpiod -> 前台跑 car_server.py -> 退出时停 pigpiod。
#
#   bash run_remote.sh --dry-run --verbose     # 先验证配置与协议
#   bash run_remote.sh                         # 真机
#   bash run_remote.sh --bind 0.0.0.0 --port 5005 --token change-me-token
#
# 为什么必须停 pigpiod：core 自主程序用 libpigpio 直连 GPIO，运行期间不能有 pigpiod。
# 本脚本退出（正常结束、Ctrl+C、kill -TERM、SSH 断开 SIGHUP、服务端被 kill -9）
# 都会停掉 pigpiod；先 systemctl stop（最多 2 s），再等 0.5 s，
# 仍存活则 SIGKILL 强停，只有停完确认 `pgrep -x pigpiod` 为空才报“可供循迹”。
# 停 pigpiod 失败或仍有残留进程时打印错误并以退出码 3 结束，禁止启动循迹。
# 脚本自身被 kill -9、整组被杀或断电时没有软件兜底，只能物理断电。

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SERVER_PID=""
PIGPIOD_STARTED=0
START_OK=0
CLEANED=0
if [ -d /run/lock ] && [ -w /run/lock ]; then
    PID_FILE="/run/lock/rc2026-remote.pid"
else
    PID_FILE="/tmp/rc2026-remote.pid"
fi

write_pid_file() {
    printf 'script_pid=%s\nserver_pid=%s\n' "$$" "$SERVER_PID" > "$PID_FILE" 2>/dev/null || true
}

cleanup() {
    local rc=$?
    if [ "$CLEANED" -eq 1 ]; then
        return 0
    fi
    CLEANED=1
    # 清理期间不再响应新的中断，避免 kill/wait 被打断
    trap '' INT TERM HUP

    if [ -n "$SERVER_PID" ] && kill -0 "$SERVER_PID" 2>/dev/null; then
        echo "[run_remote] 停止 car_server.py（pid=$SERVER_PID）"
        kill -TERM "$SERVER_PID" 2>/dev/null || true
        # 最多等约 2 s（20 x 0.1 s），让服务端写完中性并关闭 pigpio
        local i=0
        while [ "$i" -lt 20 ] && kill -0 "$SERVER_PID" 2>/dev/null; do
            sleep 0.1
            i=$((i + 1))
        done
        if kill -0 "$SERVER_PID" 2>/dev/null; then
            echo "[run_remote] 服务端 2 s 内未退出，发送 SIGKILL" >&2
            kill -KILL "$SERVER_PID" 2>/dev/null || true
        fi
        wait "$SERVER_PID" 2>/dev/null || true
    fi
    SERVER_PID=""

    if [ "$PIGPIOD_STARTED" -eq 1 ]; then
        # timeout 防止 systemctl 卡死；-n 保证不会停下来等密码
        timeout 2 sudo -n systemctl stop pigpiod || true
        # pigpiod 偶发卡在 stop-sigterm：再等 0.5 s，仍未退出就强停
        local i=0
        while [ "$i" -lt 5 ] && pgrep -x pigpiod >/dev/null 2>&1; do
            sleep 0.1
            i=$((i + 1))
        done
        if pgrep -x pigpiod >/dev/null 2>&1; then
            echo "[run_remote] pigpiod 未在 3 s 内退出，发送 SIGKILL" >&2
            sudo -n systemctl kill -s KILL pigpiod 2>/dev/null || \
                sudo -n pkill -KILL -x pigpiod 2>/dev/null || true
            sleep 0.3
        fi
        if ! pgrep -x pigpiod >/dev/null 2>&1; then
            if [ "$START_OK" -eq 1 ]; then
                echo "[run_remote] pigpiod 已停止，车端可供循迹程序使用"
            else
                echo "[run_remote] pigpiod 已停止（本次启动未完成，未放开循迹）" >&2
            fi
        else
            echo "[run_remote] 错误: pigpiod 仍在运行（pgrep 找到进程），禁止启动循迹；请手工 sudo systemctl stop pigpiod，必要时物理断电" >&2
            rc=3
        fi
    fi
    rm -f "$PID_FILE" 2>/dev/null || true
    exit "$rc"
}

# 正常退出 / INT / TERM / HUP / QUIT 都走 cleanup
trap cleanup EXIT INT TERM HUP QUIT

write_pid_file
echo "[run_remote] 启动 pigpiod"
# start 之前就置位：start 执行期间收到 INT/TERM/HUP 时 cleanup 也会尝试停 pigpiod
PIGPIOD_STARTED=1
if ! sudo -n systemctl start pigpiod; then
    echo "[run_remote] 错误: 启动 pigpiod 失败（sudo -n systemctl start pigpiod）" >&2
    echo "[run_remote] 确认车端 sudo 免密且已安装 pigpiod 后重试" >&2
    exit 1
fi
START_OK=1

# 不用 nohup：保持服务端是前台作业，脚本能被 kill -TERM 正常清理
python3 "$SCRIPT_DIR/car_server.py" "$@" &
SERVER_PID=$!
write_pid_file
echo "[run_remote] car_server.py 已启动: pid=$SERVER_PID（参数: $*）"

# 等它结束；服务端被 kill -9 时 wait 也会返回，随后 EXIT trap 停 pigpiod
wait "$SERVER_PID"
rc=$?
SERVER_PID=""
exit "$rc"
