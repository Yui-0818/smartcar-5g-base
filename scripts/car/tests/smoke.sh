#!/usr/bin/env bash
# 车端冒烟自测脚本：覆盖函数定义 + for 循环 + $(...) 命令替换 + 引号嵌套。
# 只读操作，不触碰车端任何工程目录。
set -u

greet() {
    local who="$1"
    echo "hello, ${who}"
}

sum_list() {
    local total=0
    for n in "$@"; do
        total=$((total + n))
    done
    echo "$total"
}

echo "=== smoke start ==="

# $(...) 命令替换 + 管道
kernel="$(uname -sr)"
uptime_line="$(cut -d' ' -f1 /proc/uptime)"
echo "kernel=${kernel}"
echo "uptime_seconds=${uptime_line}"

# 函数定义 + 参数
greet "car"
echo "sum=$(sum_list 1 2 3 4)"

# for 循环 + 通配 + 条件
found=0
for f in /dev/video*; do
    if [ -e "$f" ]; then
        found=$((found + 1))
    fi
done
echo "video_nodes=${found}"

# 单引号内嵌双引号、双引号内嵌命令替换
printf '%s\n' "quoted: \"double\" and 'single'"

# 工作目录（只读查看，不修改）
echo "pwd=$(pwd)"

echo "=== smoke done rc=0 ==="
exit 0
