# 隐私与数据暴露审查

审查类型：只读静态审查

审查范围：摄像头、遥测、认证信息、日志与配置的采集、传输和留存

结论：存在隐私与敏感信息暴露风险，重点在未加密的车载图传/遥测、隧道 TLS 校验和部署配置管理。

本审查未发现仓库中已提交的真实凭据；配置文件中的 token 为公开占位值或模板值。网络风险是否可被远程触达，取决于实际部署的监听地址、防火墙、AP 隔离和隧道配置。以下结论基于代码与默认配置静态检查，未连接车端或验证实际网络部署。

## 发现摘要

| # | Severity | File | Lines | Vulnerability | Confidence |
|---|----------|------|-------|---------------|------------|
| 1 | 🟠 HIGH | `remote_control/config.json`; `remote_control/car_server.py`; `core/src/hal/gimbal_streamer.cpp` | 32–45; 1123–1177, 1452–1480; 146, 167 | 遥控图传/遥测使用明文传输，默认监听 `0.0.0.0` 且配置为公开占位 token；可暴露实时画面、车辆遥测和 token（C++ `GimbalStreamer` 启用后存在同类问题） | 10/10 |
| 2 | 🟠 HIGH | `webui/tunnel_client.py`; `webui/car_bridge.py`; `car_gateway/gateway.py` | 314–337, 525–527, 706–708, 816–836, 926–928; 41–45, 79; 642–648 | 隧道客户端默认关闭 HTTPS 证书与主机名校验，且 4 个流/预览接口将 gateway token（及视频 token）放在 URL 查询参数中；中间人或代理日志可能泄露 token，进而访问全部网关接口 | 10/10 |
| 3 | 🟡 MEDIUM | `webui/server.py` | 113–179, 183–261, 266–278 | WebUI 读写与控制接口均无认证/TLS；默认仅本机 `127.0.0.1` 绑定，但改为远程监听时可暴露配置、状态、日志、视频并允许外部触发控制操作 | 10/10 |
| 4 | 🟡 MEDIUM | `README.md`; `.gitignore`; `webui/config_manager.py`; `core/config/runtime.json` | 84; 1–13; 36–72; 6–15 | 部署指引要求修改受版本控制的配置文件；WebUI 配置备份（覆盖 `core/config/*.json`）无清理期限，实际 token 可能进入 Git 历史或长期留在本机明文备份中 | 9/10 |

## 详细说明与建议

### 1. 车载图传与遥测明文传输

`remote_control/config.json` 默认将控制（UDP 5005）和图传（TCP 5006）绑定到 `0.0.0.0`，token 使用公开占位值 `change-me-token`，且图传默认启用。`remote_control/car_server.py` 通过明文 TCP 在 token 校验后发送 JPEG；UDP 遥测包含电机/转向 PWM、deadman、帧序号、曝光/增益及 token，也没有加密。此外，C++ 核心的 `core/src/hal/gimbal_streamer.cpp` 同样监听 `INADDR_ANY`（`0.0.0.0`）进行明文 UDP/TCP 通信，且 `core/config/runtime.json` 中 `stream.token` 默认值同为 `change-me-token`（该流服务默认关闭）。

服务运行且端口可从外部网络到达时，知道默认 token 的设备可能读取实时画面；同网段或路径上的观察者可能看到遥测和 token。画面可能包含人脸、车牌或周边环境。实际可达性取决于车端防火墙、WPA2 单 AP 隔离或本机 loopback 隧道部署方式。

**建议：** 部署前务必更换默认 token；切勿将 5005/5006 端口直接暴露到公网或不可信 Wi-Fi；仅在受保护的单 AP / VPN 或本机 loopback + 加密隧道环境中使用。token 只能用于鉴权，不能替代传输加密。

### 2. 隧道客户端默认不验证 TLS 证书与 URL 传递 token

`webui/tunnel_client.py` 的 `insecure_tls` 默认值为 `True`，HTTPS 请求会关闭证书与主机名校验；`webui/car_bridge.py` 在初始化（第 41–45 行）及 `set_link_mode()` 切换模式（第 79 行）创建客户端时均沿用该默认值。同时，客户端在 `/api/gw/task/stream`、`/api/gw/rc_ws`、`/api/gw/video` 和 `/api/gw/shm_preview` 四个接口中将 gateway token（视频接口还包含 `video_token` / `rc_token`）拼接到 URL 查询参数中，服务端 `car_gateway/gateway.py` 亦接受 `?token=` 鉴权。

若网络路径上存在中间人，对方可能冒充隧道服务器读取或篡改传输数据并获取 token；反向代理或 FRP 访问日志也可能记录含 token 的完整 URL。由于该 gateway token 同时保护 `/api/gw/exec` 等网关全部接口，泄露后影响范围不限于视频与日志。若部署使用纯 HTTP，传输本身也没有 TLS 保护。

**建议：** 生产或公网环境启用证书与主机名校验，仅在受控测试场景允许跳过校验；隧道只使用 HTTPS；优先仅通过 `X-Gateway-Token` 请求头传递 token，避免在 URL 查询参数中携带凭据，并注意控制 FRP/反代日志留存。

### 3. WebUI 远程监听时缺少访问控制

`webui/server.py` 提供 `/api/status`（返回仓库路径与车端连接信息）、`/api/config`（返回包含 `stream.token` 在内的 `core/config/*.json`）、`/api/logs/stream`、`/api/video.mjpg` 以及配置保存、任务启停与远端编译等 `POST` 接口，所有路由均未做认证且没有 TLS。默认绑定 `127.0.0.1:8080`，仅本机可访问；若改为 `0.0.0.0` 或其他远程可达地址，网络上的访问者可能读取配置、日志和画面，并触发车端控制或编译任务。

**建议：** 保持 `127.0.0.1` loopback 绑定；需要远程访问时，通过 SSH 端口转发或受认证且启用 HTTPS 的反向代理保护，不要直接暴露无认证 WebUI。

### 4. 配置秘密与备份留存

`README.md` 指示部署时修改 `remote_control/config.json` 和 `core/config/runtime.json` 中的通信 token；这两个文件受 Git 跟踪，未在 `.gitignore` 中排除。当前仓库只有占位 token，但若将实际 token 写入并提交，凭据会留在 Git 历史中。此外，`webui/config_manager.py` 在保存配置前会将 `core/config/*.json`（其中 `runtime.json` 含 `stream.token`；不含 `remote_control/config.json` 与 `.env.car`）复制到 `webui/.backups/`；该目录虽已被 `.gitignore` 忽略，但代码没有备份数量上限或清理期限，旧 token 可能长期留在本机明文备份中。

**建议：** 不要将真实 token 提交到 Git 仓库（建议使用本地未跟踪配置或环境变量管理凭据）；若误提交真实 token，应立即轮换凭据并清理 Git 历史；定期清理 `webui/.backups/` 或限制本机目录访问权限。

## 数据采集与留存观察

- **摄像头：** 遥控图传默认启用；WebUI 代理在内存中保留最新 JPEG。PC 端录制功能仅在显式传入 `record_dir` 时才会写 JPEG 和 `telemetry.csv`，未发现默认启动路径传入该参数。核心运行时 `save_frames` 默认关闭，未发现运行器默认调用帧写入器。
- **IMU 与音频：** IMU 默认禁用；启用后由核心程序读取并传入运行引擎，未发现默认网络上传路径。代码存在扬声器播报，未发现麦克风采集。
- **日志：** WebUI 日志缓存在内存中，最多 400 条；网关任务输出最多保留 8 个任务、每个任务最多 2000 行。外部终端、systemd 或其他系统级服务的日志行为不在本仓库控制范围内。
- **临时图像：** WebUI 扫描二维码时，会将当前帧写入 `webui/.tmp`，正常流程会在 `finally` 中删除；进程异常退出后可能遗留临时图片，需注意清理。
- **网关：** 默认监听 `127.0.0.1`，启动时必须提供 `CAR_GW_TOKEN` 或 `--token`，降低了误暴露风险；但根路径 `GET /` 免认证返回 `hostname`、`uptime_s` 与 `active_task`，公网部署时仍应使用强随机 token 并关注反向代理暴露范围。

## 审查限制

本次为只读静态审查，未修改业务代码，未启动服务或连接车端硬件。无法确认部署现场的防火墙、AP 隔离、FRP 访问日志、系统级日志策略以及实际自定义配置；因此网络风险的外部可达性需结合部署环境验证。
