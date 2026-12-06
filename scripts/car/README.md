# scripts/car — 车端连接、自检与 AP 脚本

车端 IPv4 随现场热点 DHCP 变化，`car.ps1` 负责自动发现并封装 SSH/SCP。凭据从仓库根 `.env.car` 读取（参考 `.env.car.example`），SSH 私钥默认 `~/.ssh/id_ed25519_car`。

## 发现策略

- L1：本机直连网段的 `arp -a`，按树莓派 OUI 匹配。
- L2：mDNS。
- L3：TCP 22 扫描。
- AP 模式下地址固定为 `10.42.0.1`。

## 子命令

| 子命令 | 作用 |
|---|---|
| `ip` | 只打印车端 IP |
| `check` | 连通性 + 身份自检 |
| `run <命令>` | 车端执行单条命令 |
| `script <本地.sh>` | 上传并执行本地脚本 |
| `put <本地> <远端>` | SCP 上传；相对远端路径挂在 `CAR_WORKDIR` 下 |
| `get <远端> <本地>` | SCP 下载 |
| `shell` | 交互 SSH |

## 配套文件

- `cam_check.py`：车端相机曝光/画质只读自检（亮度均值、过曝/欠曝比例、锐度、实测帧率）。
- `ap/`：树莓派自建单 AP 与抗 Wi-Fi 省电抖动加固脚本（见 [`ap/README.md`](ap/README.md)）。
- `tests/smoke.sh`：只读冒烟检查脚本。
