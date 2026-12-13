# XPlat FishBot V4.0.0 — Mobile Control Edition

面向 [FishBot 四驱 V2 板卡](boards/fishbot_4wd_v2/README.md)的底盘控制与工程平台。ESP32-S3 的 Local、Mobile、micro-ROS、Hybrid 固件和 Linux 虚拟底盘共用 C99 运动学、速度规划、PI、安全监督和状态估计。Host 可独立重放故障，ROS 2 Humble 可在本机建图与导航。

当前板端采用 [X 型麦轮名义参数](docs/control.md)。USB 可复核四路原始计数，手机页面识别麦轮。

**当前 4.0.0 尚未发行。本车可在专用热点使用现场手动驾驶。** 连接后在设备页输入 OLED 上的 8 位配对码，再从控制页申请控制权和运动许可。 `commissioned=false`，轮位和方向待签收。M2 曾未起转，超声近距记录不符，IMU 安装与里程未标定。软件关断不能证明电机已经失能。真实网络、闭环和负载待独立验收。请先读[实物限制](docs/verification.md)及[材料归属](notices/README.md)。

## 打开手机控制台

在 Linux x86_64 独立检出中准备 GCC、系统 Python 3.10 或 3.12、pip、Node 24.14.1 与 npm 11.11.0。

```bash
bash scripts/web.sh build
bash scripts/mobile.sh
```

本机打开 http://127.0.0.1:8765/。在设备页核对虚拟底盘，进入控制页申请控制权、等待静止和就绪，再申请运动许可。松手撤销。手机经可信 HTTPS 接入时参见[虚拟底盘](docs/host.md)和[实物接入](docs/network.md)。本车在 [现场手动模式](docs/network.md) 使用固定热点，无需证书。本车在[手动驾驶设置](docs/web.md)可选悬空正向上限 31.1 cm/s。普通松手会关断输出，默认保留控制权 2 分钟。

[操作手册](docs/web.md) · [协议 v1](docs/mobile-protocol.md) · [仲裁决定](docs/decisions/0003-mobile.md) · [版本说明](docs/release-4.0.0.md)

## 快速开始软件验证

在 Linux 或 WSL 的 Linux 文件系统中，从仓库根运行。准备 Bash、Python 3.10+、jsonschema、GCC/G++、ASan 和 UBSan。无需 SDK 或设备。

```bash
bash scripts/check.sh
bash scripts/build.sh sil "$HOME/fishbot-sil-$(git rev-parse --short HEAD)"
python3 -B scripts/preview.py
```

SIL 输出路径必须尚不存在。查看 `report.json`、同名输入和 CSV，按[模型与指标](docs/control.md)解读。打开 `build/preview/index.html` 可用方向键浏览 40 张 C 渲染帧。常见故障先查 [OLED 页面与故障码](docs/panel.md)及串口的 `fishbot`、`timing`。切页和重连均不会清除锁存。

## 从配置到装配

[产品清单](project.json)选择板卡与应用，[组件清单](src/component.json)列出应用源码。CPU1 每 10 ms 处理一次控制，CPU0 负责感知、仪表和可选通信。详见[运行合同](docs/architecture.md)与[设计决定](docs/decisions/0001-control.md)。

- [板级描述](boards/fishbot_4wd_v2/pinmap.json)保存插座、符号和签收状态。[产品配置](config/product.json)保存底盘、SI 参数、标定来源与独立仿真假设。按 [Schema](config/product.schema.json) 修改后运行 `python3 -B scripts/profile.py --write` 并审阅生成头，再运行快速检查。静态输入需重建及重启，禁止手改快照。
- 当前只接收观测模式。单轮治具和四轮模式都需要独立实物证据与受审的映射，当前配置器拒绝二者。现场手动授权独立保存在目标板上，启动后仅对专用 Mobile 热点的配对会话有效。网络参数取自启动期 NVS，仓库不保存实际值。
- [构建与冷复验](docs/build.md)说明如何固定 XPlat v0.6.0、ESP-IDF v5.5.6、工具链和通信源对象。设好 `XPLAT`，集成版另设 `CACHE`。固件冷构建拒绝已有模式目录。日常增量在模式名前加 `--incremental`。

```bash
bash scripts/build.sh host
bash scripts/build.sh local
bash scripts/build.sh microros
bash scripts/web.sh build
bash scripts/build.sh mobile
bash scripts/build.sh hybrid
bash scripts/qemu.sh build/local/current
bash scripts/qemu.sh build/microros/build
```

## ROS 2 与交付

在独立 Humble 终端按[主机图与接口](docs/ros2.md)安装依赖，用空闲域执行 `FISHBOT_ROS_DOMAIN=81 bash scripts/ros_check.sh "$(mktemp -d)"`。模拟建图和 Nav2 使用本机激光及虚拟底盘。两端从同一提交重建。按网关章节连接手机浏览器，实物 UTC 观测入口禁止请求运动。

按[软件放行条件](docs/verification.md)在同一提交运行隔离复验、远端 CI、独立审查与 QA。保留仓外证据，禁止发布未经授权的工件。参与开发前阅读[工程维护规则](AGENTS.md)。
