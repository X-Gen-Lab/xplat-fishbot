# 构建、复验与内部候选

在 Linux 或 WSL 的 Linux 文件系统中运行。所有入口从仓库根执行，参数中的目录用绝对路径。主机依赖及 ROS 2 准备见 [README](../README.md) 和 [ROS 2 使用](ros2.md)。本车的独立 Mobile 固件支持[现场手动驾驶](network.md)，即使 `commissioned=false` 也可经配对和授权产生驱动输出。其他未签收构建保持禁能。

## 输入

- [产品清单](../project.json)选择应用与硬件。四种固件共用 XPlat 解析后的组件、设备绑定、版本和板级默认值。Mobile、micro-ROS 和 Hybrid 使用同一导出入口，按模式选择附加源和依赖。XPlat 版本来自[平台锁](../dependencies/xplat.lock.json)。`XPLAT` 必须指向该提交的干净检出。
- [板级目标](../boards/fishbot_4wd_v2/target.json)固定 SDK 提交。准备 ESP-IDF v5.5.6 及全部递归子模块，加载其环境，检查 `IDF_PATH`、`IDF_TOOLS_PATH`、`IDF_PYTHON_ENV_PATH`、Xtensa GCC、Ninja、CMake 和 Espressif QEMU。CI 的 Linux x86-64、CPython 3.12.12 依赖见[逐包摘要](../dependencies/idf-python.lock)，含 esptool 源码包。按 [CI 环境脚本](../scripts/ci_setup.sh)先安装构建依赖，再用锁安装其余包。该脚本面向临时 runner，会修改系统包，勿在开发机直接执行。

| 模式 | 固件附加输入 | 运行边界 |
|---|---|---|
| `local` | 无 | XPlat 原生本地控制与诊断 |
| `mobile` | [mDNS 锁](../dependencies/mdns.lock.json)、Web 包 | SoftAP 或 STA，设备页面与 WebSocket |
| `microros` | [通信锁](../dependencies/repos.lock.json)、消息及 colcon | STA 连接已配置的 micro-ROS Agent |
| `hybrid` | 上述两组依赖 | 单 Wi-Fi 所有者。仅 STA 且存在有效 Agent 地址时启动 ROS 会话 |

网络配置、安全边界和恢复步骤见[设备网络](network.md)。所有模式使用相同的未签收板级配置。设备密钥、Wi-Fi 口令和证书不进入构建输入。

### 准备仓外源缓存

`CACHE` 只保存 Git 源对象。micro-ROS 有 28 个固定提交，构建使用系统 `/usr/bin` 中的 colcon、CMake 与 Ninja，SDK Python 由 CMake 显式传入。mDNS 从独立的固定提交导出 `components/mdns`，与 micro-ROS 共用缓存根。按模式选择命令，Hybrid 需要两组。

```bash
# 首次联网准备
python3 -B scripts/restore.py "$CACHE" --fetch
python3 -B scripts/restore.py "$CACHE" --mdns --fetch

# 离线核对
python3 -B scripts/restore.py "$CACHE"
python3 -B scripts/restore.py "$CACHE" --mdns
```

### 准备内嵌页面

Mobile 与 Hybrid 使用 [Web 工程](../clients/web/package.json)锁定的 Node.js 24.14.1、npm 11.11.0。在同一 Linux 检出内运行，首次安装需要访问依赖源或完整 npm 缓存。Web 源码变化后重建。

```bash
bash scripts/web.sh build
```

该入口执行 `npm ci`、类型检查、单元测试、打包和摘要核对。固件入口复核 `src/`、构建工具配置和依赖锁的逐文件摘要，校验 `dist/SHA256SUMS`，要求还原后的 HTML 逐字节一致。上限为原文 256 KiB、gzip 64 KiB。只有 gzip 内容由 ESP-IDF 嵌入，镜像验收在 ELF 和 BIN 中分别核对唯一副本，另核对 mDNS 导出树。整个固件阶段无须 npm、联网取包或预装前端服务器。摘要用于发现漂移，双检出重建用于核对来源。

## 构建路径

```bash
bash scripts/build.sh host
bash scripts/build.sh sil "$HOME/fishbot-traces"

# 日常开发，以下以 Mobile 为例
bash scripts/build.sh --incremental mobile

# 在新检出中依次冷建四种固件并在虚拟 Flash 启动
bash scripts/build.sh local
bash scripts/qemu.sh "$PWD/build/local/current"
for mode in mobile microros hybrid; do
    bash scripts/build.sh "$mode"
    bash scripts/qemu.sh "$PWD/build/$mode/build"
done
```

`host` 需要 `XPLAT`。四种固件都可使用环境变量，也接受显式位置参数 `"$XPLAT"`，非 Local 模式再接 `"$CACHE"`。SIL 输出目录必须是新路径。在独立 Humble shell 中运行 `bash scripts/build.sh ros "$HOME/fishbot-ros"`。

| 入口 | 可复用内容 | 输出与验证 |
|---|---|---|
| 四模式增量 | XPlat 导出和 Ninja 构建树 | `build/dev-模式/摘要/build/fishbot_v4.*`。每次重新解析和导出，核对整个旧树，按内容刷新 C 和头文件。图、工具、配置、消息、Web 输入或锁变化使用另一棵树 |
| Local 冷构建 | SDK 与工具 | XPlat 原生 configure、locked build、verify，输出 `build/local/current/{app.bin,app.elf,link.map}` |
| 其余三种冷构建 | SDK、工具、锁定的 Git 对象、已核验的 Web 包（适用时） | 核对编译数据库、选用源、消息副本、实际链接与生效 Kconfig。输出 `build/模式/build/fishbot_v4.{bin,elf,map}` |

冷路径拒绝已有模式目录。输入不全、摘要漂移或中途失败时先保存故障目录，用新检出复建。开发树的 Local ELF 名称和 SDK 调用路径与资格构建不同。禁止将开发树改名作为资格输入。每个成功构建在模式目录或增量树中记录 `fishbot-build.json`，包括 Git 身份、宿主编排和 SDK 各自的解释器及包、实际加载的校验依赖摘要、工具、子模块、构建时长、配置及镜像摘要。QEMU 使用虚拟 Flash 和指令时钟，运行中须持续离线禁能、无首故障且周期递增。其统计不外推到实板。

## 隔离复验

设备适配器可单独运行 `bash tests/esp_idf/mobile.sh`。它对 Mobile 与 Hybrid 的真实 C 处理程序注入 SDK 事件、NVS 读写结果及握手回调，在 ASan 和 UBSan 下检查失败及恢复，并变异 Web 输入。此层不包含射频、真实 TLS 握手或 Flash 断电行为。

准备 [Host 锁](../dependencies/mobile-host.lock)适用的系统 Python、pip、上述 Node 环境以及 Playwright 浏览器。首次使用先运行 `bash scripts/web.sh build`，再运行 `(cd clients/web && npx playwright install chromium webkit)`。浏览器系统依赖按 [CI 工作流](../.github/workflows/ci.yml)准备。资格入口会在两份新检出中各构建一次 Web 包。

准备 Nexus 样式检出 `NEXUS`、clang-format 14.0.6、gersemi 0.29.2、ROS 2 Humble 和独立的 Agent 安装根 `FISHBOT_AGENT_PREFIX`。可用 `bash scripts/agent_build.sh "$HOME/fishbot-agent"` 联网构建，然后设置 `export FISHBOT_AGENT_PREFIX="$HOME/fishbot-agent/install"`。若 ROS 使用仓外 overlay，可令 `FISHBOT_ROS_ENV` 指向自己审核的本地环境脚本。ROS 检查使用隔离环境，避免 SDK Python 影响系统 ROS。

```bash
out="$HOME/fishbot-qualification-$(git rev-parse --short HEAD)"
bash scripts/build.sh qualification "$out"
(cd "$out/candidate" && sha256sum -c SHA256SUMS)
```

该入口要求干净 Git 工作区和仓外新目录。两次检出同一提交，运行 Host、平台、样式、SIL、WebSocket、浏览器、四套冷构建及各自 QEMU、DDS、移动网关与 Agent。对比两次输入记录、Web 清单和四种固件 BIN、ELF、MAP 的原始 SHA256，包括集成库摘要，仅在比较两份原始构建记录时排除耗时。单次执行标识、命令、退出状态和输出摘要单独加入复验回执。范围限同一宿主和依赖环境，路径变化也可能改变 MAP。失败时保留 `a/`、`b/` 和日志以便调查。通过后 `receipt/checks.json` 绑定源码、镜像及证据，`candidate/` 含四种模式的 BIN、ELF、MAP 和 Web 包、各自的启动器与分区表、可重建的 Git 源包及 ROS 源码、配置与 Schema、依赖锁、环境、SPDX 源码物料、许可、结果和限制。单独运行 `bash scripts/build.sh package "$HOME/fishbot-candidate"` 只核对当前检出的四套冷产物和 Web 包并生成内部候选，未附独立资格结论。

在生成镜像记录前，以实际 SDK 配置、符号表、节、MAP、注册和反汇编检查 RTC 分发、欠压处理与传递调用。脚本针对锁定的 Xtensa 工具和 ESP32-S3，断言异常路径单独核查缓存保护。虚拟启动前核对启动器、分区表、应用、ELF 描述和偏移，与预期的 4 MB 映像逐字节核对。任何变更均要求重新生成受验材料。

从 `qualification` 导出的完整回执可在同一提交、环境和冷工件上由 `python3 -B scripts/package.py 仓外新目录 --evidence 原复验目录/receipt` 复用。该入口校验两次检出的身份、各步骤的完整命令结构、输出目录归属、每项结果和实际模式，拒绝单模式 CI 子集。SIL 报告和 ROS 清单的摘要同时写入生成日志和步骤记录，导入时逐场景校对指标、时间线及各核心包版本。ROS 任一子进程异常退出都会使资格失败。生产者在复验目录的 `receipt.sha256` 单独保存原始索引摘要，并输出到资格日志。移动完整回执时，将该文件放在 `receipt/` 的同级，按原始资格输出独立核对，禁止从待导入文件重新生成。导入还要复核 QEMU 的原始状态和周期、Agent 两次连接的实际时长、收发计数与断连。它只能核对内部材料的一致性，原始运行来源须由独立角色确认。

## 远端门禁

[工作流](../.github/workflows/ci.yml)在 push、PR 与手动运行。[影响分析](../scripts/ci_impact.py)选择 Host、Web、平台、SIL、固件、ROS 和 Agent 等任务。固件任务在新目录中冷编译两次并顺序执行模型。缓存限依赖输入及按构建脚本锁定的 Host Agent，产品镜像始终从源码重建。汇总任务检查每个选中任务的实际返回值，上传 14 天的软件验证回执和仿真数据。手动运行和推送到 `codex/qualification/` 下的专用分支均强制所有门并重建、核验内部包。工作流只有读取仓库权限，不上传固件或签发 Release。

远端结果须以对应提交的运行记录为准。独立审查、独立 QA、再分发授权及实物签收分别留证。退回失败候选时从上一受验提交重新检出，重新构建和比较，不改写已公开历史。
