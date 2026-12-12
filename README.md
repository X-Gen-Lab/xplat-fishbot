# XPlat FishBot 四驱 V2

ESP32-S3 四驱底盘的本地观测与 ROS 2 集成固件。两种镜像共享同一套运动学、控制保护、感知和单色仪表。硬件入口见[板图、接线与保留资源](boards/fishbot_4wd_v2/README.md)。

**本配置禁止驱动。** `commissioned=false`，轮位映射未签收，单路掩码仅约束测试配置。M2 未起转，超声近距读数与挡板距离不符。真实 Agent、方向、闭环和负载未验。任何显示、消息或网络配置都不能解除此限制。下列命令只做软件验证。

## 在 Linux 或 WSL 开始

从仓库根运行。建议在 Linux 文件系统中使用干净检出。快速检查需要 Bash、Python 3.10+、GCC/G++ 与 UBSan。像素预览只依赖标准库和本机 C 编译器。

```bash
bash scripts/check.sh
python3 -B scripts/preview.py
```

打开 `build/preview/index.html`，用鼠标或左右键查看真实 C 渲染器输出的 30 张合成状态帧。查看[页面与诊断](docs/panel.md)了解故障码、刷新限制和预览含义。

## 装配与依赖

[project.json](project.json)选择产品，[应用清单](src/component.json)唯一列出应用源码。[project.host.json](project.host.json)是运动学主机装配。CPU1 每 10 ms 控制一次，CPU0 独占感知与显示，集成版另启通信任务。参见[所有权、时间和消息合同](docs/architecture.md)。

1. 将 `XPLAT` 指向按[版本锁](dependencies/xplat.lock.json)检出的干净 XPlat v0.6.0。配置其主机依赖。复验组合使用 CPython 3.12、jsonschema（Draft 2020-12）、GCC/G++ 11.4、GNU ld 2.42。执行 `bash scripts/check.sh "$XPLAT"` 增加解析、导出与主机回放。
2. 按[目标](boards/fishbot_4wd_v2/target.json)的 `sdk_commit` 准备 ESP-IDF v5.5.6 和子模块，安装 ESP32-S3 工具并加载该 SDK 的 `export.sh`。检查 `IDF_PATH`、`IDF_PYTHON_ENV_PATH`、`IDF_TOOLS_PATH`、Xtensa GCC 14.2、CMake、Ninja 和 pyserial。集成版还需系统 `/usr/bin` 下的 Humble 构建工具、colcon、CMake、Ninja、Git 和 tar。
3. 本地版不需要 ROS 依赖。集成版将 `CACHE` 指向仓外的 micro-ROS Git 对象缓存。只有显式 `--fetch` 会尝试联网。离线机器直接执行第二行。缺少对象时按报错的仓库和提交补齐，保留[锁文件](dependencies/repos.lock.json)不变。

```bash
python3 -B scripts/restore.py "$CACHE" --fetch
python3 -B scripts/restore.py "$CACHE"
```

## 构建与验证

```bash
bash scripts/build.sh local "$XPLAT"
bash scripts/build.sh microros "$XPLAT" "$CACHE"
bash scripts/qemu.sh build/local/current
bash scripts/qemu.sh build/microros/build
```

两个构建各需不存在的模式目录。复建前将对应的 `build/local` 或 `build/microros` 移到仓外，勿复用旧 stage。产物分别为 `app.bin/app.elf/link.map` 和 `fishbot_v2.bin/.elf/.map`。QEMU 需 Espressif 的 `qemu-system-xtensa` 与对应 IDF Python 环境，使用虚拟 4 MB Flash。板上已有分区与模型分区有差别，交付不包含刷机步骤。

另开无 IDF 环境的 Ubuntu 22.04 终端，准备 ROS 2 Humble、colcon、robot_state_publisher、tf2_ros、rosidl 与两个 [ROS 包](ros2/src) 的 package.xml 依赖。执行 `bash scripts/ros_check.sh "$(mktemp -d)"`。该命令构建并启动本机 DDS 测试图，域 81 需空闲。

遇到故障先读 OLED 的 F 码和串口 `fishbot`、`timing` 日志。检查 `disabled`、`commissioned`、首故障与传感器状态，切页不会清锁。构建错误优先检查依赖修订、工具版本和输出目录。更多见[验收与实物边界](docs/verification.md)、[维护规则](AGENTS.md)和[归属说明](notices/README.md)。
