# scripts/car/ap — 车端自建单 AP 脚本

在树莓派上创建独立 2.4 GHz AP（默认 SSID `5G-SMARTCAR-AP`，网关 `10.42.0.1/24`），避免现场热点不稳定或 DHCP 漂移导致的连接中断，同时附带 `stabilize_ap.sh` 关闭网卡省电休眠以消除 SSH/图传抖动。

## 使用方法

1. 将本目录同步到车端工作目录（如 `~/car_ap/`）。
2. 执行 `sudo bash prepare.sh` 初始化默认 SSID 与凭据文件（可按需修改状态文件中的 SSID 与密码）。
3. 执行 `sudo bash switch_to_ap.sh` 切换到车端自建 AP；必要时执行 `sudo bash stabilize_ap.sh` 加固链路。
