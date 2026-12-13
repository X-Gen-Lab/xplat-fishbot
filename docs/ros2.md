# ROS 2 Humble 主机图

主机包从完整产品检出构建。`fishbot_interfaces` 生成两端共用的三种定长消息，
`fishbot_bringup` 安装桥、诊断、参考模型、导航入口和虚拟底盘。建图、导航
和生命周期由系统的 SLAM Toolbox 与 Nav2 提供。车体只有一套静态传感器描述，
轮位由[产品配置](../config/product.json)生成。未取得机械标定时，参考模型
只适合可视化。模拟半径、尺寸和噪声不代表实物。

## 本机运行

使用独立 Ubuntu 22.04 终端，不加载 IDF 环境。准备构建工具、CMake、
`python3-colcon-common-extensions`、`python3-jsonschema`、`libboost-thread-dev`、
`libboost-serialization-dev`、Humble ROS Base、
`ros-humble-rosidl-default-generators`、`ros-humble-robot-state-publisher`、
`ros-humble-tf2-ros-py`、`ros-humble-diagnostic-msgs`、
`ros-humble-nav2-bringup`、`ros-humble-slam-toolbox` 和
[清单依赖](../ros2/src/fishbot_bringup/package.xml)。从仓库根运行。

```bash
out=$(mktemp -d)
FISHBOT_ROS_DOMAIN=81 bash scripts/ros_check.sh "$out"
source /opt/ros/humble/setup.bash
source "$out/install/setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=81
ros2 launch fishbot_bringup robot.launch.py mode:=simulation stack:=navigation
```

选用空闲独立域 1–101。全部仿真节点使用同一域，其他终端也需加载相同环境。
脚本将所选环境中 ROS 包版本与清单摘要写入 `$out/ros-packages.tsv`。
测试启动安装后的节点，验证只读诊断、麦轮横移、未签收拒绝、过期撤销与传感器失效，再用
虚拟底盘的激光和里程建立地图，调用 Nav2 的 `NavigateToPose` 并检查运动和撤销。
目标为地图 x=0.55 m，Nav2 的平面位置容差为 0.12 m，另用里程独立检查
距该目标不超过 0.13 m。该调用经过真实本机 DDS，未经过无线电或 micro-ROS Agent。

| 启动参数 | 运行职责 |
|---|---|
| `mode:=bridge` | 主机桥、只读诊断和模型。标准 `/cmd_vel` 与 `/teleop/cmd_vel` 作为独立来源，单次许可只选其一 |
| `mode:=diagnostics` | 仅读取 `/fishbot/status` 并发布 `/diagnostics`，不提供许可服务 |
| `mode:=simulation` | 本机 C 控制器与虚拟底盘，默认差速。可选 `mecanum:=true`。所有板端协议与许可服务移至 `/sim/fishbot/*` |
| `mode:=simulation stack:=mapping` | 6 m 方形虚拟房间、平面激光、SLAM Toolbox，使用单独的[建图参数](../ros2/src/fishbot_bringup/config/virtual_slam.yaml) |
| `mode:=simulation stack:=navigation` | 在同一在线地图上启动 Nav2，`/cmd_vel` 归导航来源。前向速度上限 0.10 m/s，转速上限 0.60 rad/s |
| `mode:=mapping` | 需要独立测量的 `model`、`params` 和 `calibrated:=true`。使用真实激光及 SLAM Toolbox |
| `mode:=navigation` | 同上，另需已验地图 YAML 的 `map` 路径。Nav2 启动定位与规划，`/cmd_vel` 归导航来源 |

虚拟导航在启动子进程前指定[本机 Fast DDS 配置](../ros2/src/fishbot_bringup/config/virtual_dds.xml)。
它只允许 127.0.0.1，向系统申请 2 MiB 的 UDP 接收缓冲以容纳同时发现时的突发流量。
内核可限制实际大小，配置不修改系统参数。需要接入的仿真客户端在初始化 ROS 前也应设置
`FASTRTPS_DEFAULT_PROFILES_FILE="$(ros2 pkg prefix --share fishbot_bringup)/config/virtual_dds.xml"`
并导出该变量。资格测试使用独立进程自动设置，实物终端应独立启动。

虚拟底盘和建图进程共用[单线程执行器](../ros2/src/fishbot_bringup/virtual_executor.h)。
SIGINT 和 SIGTERM 只设置停止标记。主线程等当前回调结束并移除节点，再关闭 ROS
上下文。这样，底盘的状态、关节和激光发布不会跨过上下文的有效期。

虚拟建图与导航使用本机 Humble 的异步 SLAM Toolbox 库。`virtual_slam`
在关闭上下文前断开 TF 监听与激光过滤器，关闭后等待地图和变换发布线程结束。
该顺序依赖 Humble 2.6.10 的接口与线程所有权，升级前要重验。实物入口保持
系统的建图启动文件。验收检查动作、里程、禁能反馈，并按进程名和进程号逐个
核对启动和正常退出。完整测试应包含三次底盘仿真和一次虚拟建图。

仿真图拒绝实物参数、默认域及非本机传输。实物建图与导航拒绝仓内参考模型。
`calibrated` 仅声明主机外参的来源，不能授权电机。当前固件拒绝驱动。不要在
同一 DDS 域同时运行仿真和实物图，也不要将虚拟协议重映射到实物接口。

## 协议与时间

主机桥是每个图中唯一发布 `odom → base_link` 的节点。机器人状态发布器拥有
车体到各传感器和车轮的变换。实物参考图的车轮固定，模拟车轮按 C 模型轴距
和轮径计算关节角。SLAM Toolbox 或地图定位负责 `map → odom`，两者互斥。
主机没有第二次融合。所有坐标使用 SI，前、左、上为 x、y、z 正轴。

| 话题或服务 | 类型与 QoS | 合同 |
|---|---|---|
| `/fishbot/enable` | SetBool，可靠 | true 需要新鲜的零速、已签收、禁能和 IDLE 令牌。成功仅代表申请已发出，需要匹配 ARMED 确认。false 立即请求撤销 |
| `/fishbot/permit` | Permit，可靠，发布深度 1 | 申请携带会话与请求号。重复撤销直到观察到更新的禁能、清除许可且进入 STOP、FAULT 或换令牌的 IDLE |
| `/fishbot/drive` | DriveCommand，尽力，深度 1 | 申请后需要新速度帧，每 50 ms 至多发送一次，TTL 上限 250 ms，不重复续租旧帧 |
| `/fishbot/status` | Feedback，尽力，桥深度 1 | 每 20 ms 至多一次。150 ms 未收到或采样年龄达 200 ms 时撤销 |
| `/cmd_vel`、`/teleop/cmd_vel` | Twist，尽力，订阅深度 1 | 无时间戳，以本机接收时间为限，150 ms 断流撤销。手动输入打断导航，必须重新申请 |
| `/odom`、`/tf` | Odometry、TFMessage，可靠 | 新鲜有效里程，位置 m、角度 rad、速度 m/s 与 rad/s。平面协方差按 x、y、yaw 行主序嵌入 ROS 6×6，未观测轴方差设为 10⁶。无效协方差停止发布 |
| `/imu/data_raw`、`/range` | Imu、Range，尽力，深度 1 | 源时刻、设备坐标、m/s²、rad/s、m。未提供姿态，原始噪声未知。重复或失效样本停发 |
| `/joint_states`、`/scan` | JointState、LaserScan，仿真可靠 | 仿真 50 Hz 车轮弧度和角速率、10 Hz 全周光束。实物图需要外部激光，当前不发布实物关节位置 |
| `/diagnostics` | DiagnosticArray，可靠，深度 5 | 10 Hz 只读快照。失联标记 STALE 并保留最后观测的故障数 |

导航还要求有效里程、300 ms 内的新鲜激光、500 ms 内的地图定位。定位的 TF
允许最多 100 ms 的发布前推，超前量不延长有效期。实物 AMCL 的
`transform_tolerance` 应在此限度内。实物桥使用 UTC 微秒校验跨设备采样时间。
来源间隔与撤销定时器始终使用单调时钟。

虚拟图只允许在同一 Linux 主机和独立域运行。每个域只启动一个模拟器。
它以本机 CLOCK_MONOTONIC 微秒为时间轴，按 100 Hz 发送 `/clock`。
机器人模型、SLAM、Nav2 和仿真客户端启用 `use_sim_time`。同一步的反馈、
关节、扫描、里程和 TF 共用微秒精度的采集戳。桥与诊断按解析后的虚拟状态
话题选择同一单调时钟。这样即使不同 DDS 话题乱序，年龄也不依赖最新的
`/clock` 包。仿真暂停或断流时看门仍会运行。不得将虚拟戳作为 UTC 使用。
导航仿真只在第一步前等待许可与驱动发布端同时匹配。桥先建立反馈通道再声明这两个发布端。
匹配只用于安排启动顺序，不授予运动许可。开始采样后即使两个发布端都离开，模拟器仍继续
推进、检查到期和发送状态。该条件不改变独立仿真、实体模式、看门期限或导航启动预算。
模拟器为只读诊断提供可靠的最新一帧，历史深度 1，控制桥仍只请求尽力传输。
失联或超龄仍报告 STALE，恢复后以新帧展示控制器保留的历史。实物状态的 QoS 不变。
底盘每次推进固定 10 ms，传感器相对年龄来自模型。实时发布受宿主调度影响，
确定性重放以无 DDS 的 SIL 场景为准。

模拟器记录最近 26 个模型步的本机采集时刻，覆盖 250 ms 上限及当前步。
签发与接收时刻都以各自最近且不晚于该时刻的模型步为原点，
步内偏移统一限制在 0 至 9999 µs。这样延迟调度时，两端都位于同一条模型时间轴。
缺失历史、签发时间在未来、任一时间域超龄均拒绝。控制器继续按模型时间
检查命令是否早于授权。有效期取两域剩余时间的较小值，并在下一步检查
本机截止点，防止主机暂停期间旧许可被后来的命令续用。

板端 IMU 有效期为 50 ms。桥端另检查包含传输的 100 ms 上限，超声为 250 ms。
两种传感器各自要求采样时间递增且模 2³² 序号前进，会话重建后重新建基线。
[Agent 试验](../scripts/agent_check.sh)另在域 87、UDP 8888 运行独立的
Micro XRCE-DDS Agent。它把生产会话代码与锁定客户端编译为 Linux 程序，
以测试接口替代板级时钟、应用与网络状态。测试先建立 Humble 读写端点，再启动限时客户端。
两次会话各要求至少 70 帧、保持至少 4.3 秒并完成许可、零速度、撤销和断连。
仍用独立 UTC 校验和生产同步检查，失步或任一端失败均判本次试验失败。
客户端分开判断资源清理结果、全程同步状态和预期断连终态。
[在线与归档的共用判据](../scripts/agent_result.py)复核两次会话的反馈、时长、状态转换和请求计数。
该试验不覆盖 ESP32 无线链路。

### 虚拟导航图的正常结束顺序

在同一本地域完成目标或取消导航，停止速度来源，调用 `/sim/fishbot/enable`
撤销。等到新反馈确认禁能且授权代次为零后再结束导航生命周期。保持
`ros2 launch` 运行，在已加载同一环境的另一个终端执行下列步骤。

```bash
ros2 service call /lifecycle_manager_navigation/manage_nodes nav2_msgs/srv/ManageLifecycleNodes '{command: 4}'
for server in controller_server smoother_server planner_server behavior_server bt_navigator waypoint_follower velocity_smoother; do
    ros2 lifecycle get "/$server"
done
```

七个节点都应为 finalized。确认底盘仍有新鲜的禁能反馈，再在启动终端结束 launch。
直接向活动节点同时发出终止信号可能与清理并发，不能用作正常关闭证明。
[导航复验](../tests/ros2/navigation_test.py)走同一管理服务，逐个读回状态并检查新反馈。
管理器的返回值不能单独证明所有转换成功。停止服务不替代撤权。
虚拟图中，禁能确认帧必须属于当前会话。采集时刻与周期都应前进。导航撤权应答和最后一项
生命周期读回各自建立单调微秒基准。相应帧采集必须严格晚于本次基准，到达检查时的年龄须在
[0, 200000) 微秒，同时要求无故障、STOP 或 IDLE、禁能和授权代次归零。

V3 的 Feedback 追加两组 3×3 协方差和融合标记。两端需从同一修订重新编译。
虚拟测试图之间重建 DDS 读写端点，逐帧核对会话，在同一图内比对零速申请、许可、ARMED 的请求号和授权代次。桥和诊断节点收到终止信号后先退出回调循环，桥在上下文仍有效时发送撤销，再销毁节点和上下文。发送不代表设备已确认关断。

Humble CDR 含封装头的消息长度由测试核对。反馈 280 B，许可及驱动各 52 B。V3 修复版在原尾部追加 off_failed、timing_failed、fault_write_mask、off_failures、timing_faults，诊断保留失联前最后一帧的历史。所有发送端、接收端与类型支持须一起重建。Humble 生成器的十进制上限小于 binary32 的最大值，可往返的速度分量绝对值上限取下一档 `0x1.fffffcp+127`。越界或非有限值清除该来源的缓存，活动来源立即撤销。
50 Hz 反馈和 20 Hz 控制分别对应 14.0 与 1.04 kB/s 的序列化载荷上限。
这些数值不含协议开销、重传或发现流量。

## V4 浏览器与虚拟导航

浏览器通过[本机服务](../scripts/mobile.sh)使用同一份[手机协议](mobile-protocol.md)。
以下运行域只连接同一台 Linux 主机上的虚拟机器人。命令行应使用系统
Python 3.10 和 ROS Humble，构建页面还需要 [Web 锁定工具链](../scripts/web.sh)。
运行前关闭同域旧图。令两个终端中的 `out` 指向上述 `ros_check.sh` 完成的同一目录。

```bash
source /opt/ros/humble/setup.bash
source "$out/install/setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=81
# 在空域自动执行一次真实 WebSocket、ROS 2、Nav2、撤权和退出复验。
bash scripts/mobile.sh --test-ros
# 复验退出后，在终端一启动交互图。
ros2 launch fishbot_bringup robot.launch.py mode:=simulation stack:=navigation
```

终端二同样加载环境及域，在仓库根执行 `bash scripts/mobile.sh --ros`。
用浏览器打开 `http://127.0.0.1:8765/`，等待 SLAM 地图、位姿和导航服务出现。
先取得租约，保持禁能静止。在地图选取目标，建议在虚拟房间从 (0,0)
选择 (0.55,0)，再提交。手动控制另走零速 ARM，导航自行等待对应零速
ARMED 反馈。取消后必须等旧动作终止、下游规划速度停止、底盘反馈禁能，
重新取得租约再手动控制。退出前先取消并确认禁能，再停 Web 进程，
最后按上文的生命周期顺序退出导航图。

完整浏览器复验需要先按 [Web 脚本](../scripts/web.sh)安装锁定依赖、
构建页面并准备 Chromium。将环境变量 `FISHBOT_ROS_BROWSER` 指向
尚不存在的绝对目录，再运行 `bash scripts/mobile.sh --test-ros`。
该入口先在空域中独立验证只读接收，再验证手机协议与 Nav2，
最后另启一套图和服务，驱动浏览器取图、选点、取消、完成和交还控制。
指定目录保存实测截图和消息记录。各轮退出均检查进程结果，
导航图均需完成生命周期关闭并取得新的禁能反馈。

### 观察实物反馈

在与仿真分离的本地域启动 micro-ROS Agent，同一域只保留一个
`/fishbot/status` 来源。在安装了相同接口的终端设置
`ROS_LOCALHOST_ONLY=1` 和与 Agent 一致的 `ROS_DOMAIN_ID`，
运行 `bash scripts/mobile.sh --ros-observe`。该入口只订阅实物状态，
不创建运动许可、速度发布端或导航动作客户端。即使反馈含已签收标记，
申请控制和停止请求也都返回 `OBSERVE_ONLY`。实物急停须依赖独立途径。

[只读适配器](../integrations/ros/gateway.py)把 UTC 采集戳投影到本机
单调时间。年龄上界包含 40 ms 板端同步预算和本机成对读钟耗时。
未来时间戳、年龄上界达到 150 ms、成对读钟超过 1 ms，或相邻读数
的 UTC 偏移变化超过 20 ms 时不展示该帧。未建立运动会话前可显示
会话号为零的 FAULT。恢复后仍需新采样和前进的周期。
[只读回归](../tests/ros2/observe_test.py)在隔离域用合成 UTC 消息验证
失联、关断失败、无控制发布者及禁止操作，不构成板端测量。

### 控制来源和时钟

- 虚拟图只支持同一 Linux 网络命名空间、同一 ROS 域。网关 CLAIM 和桥的普通
  enable 先独占一个域内的抽象 Unix 套接字名称 fishbot.sim.v1.域号。
  它不传输数据，绑定即互斥，进程退出后由内核回收。撤销时记录当前空闲令牌。持锁至旧快照过期（至少 150 ms）及新令牌或新会话的 IDLE 禁能反馈持续静止 100 ms，
  导航另等动作清理。多网关不能同时获得控制租约。域外访问或跨机共享不在合同内。
  这项互斥不赋予底盘运动许可，不替代生产控制器的序号、代次和时效检查。
- [C 适配器](../integrations/ros/external.c)与[rclpy 客户端](../integrations/ros/gateway.py)
  共用一个串行通信线程和单槽，撤销优先。同一 `Feedback.msg` 经
  [生成器](../integrations/ros/fields.py)生成本机 ABI，启动时按安装后的
  消息逐项核对。观测必须有新采集时刻和推进的周期。网关在 150 ms
  处判失联，申请租约前还检查 100 ms 连续静止计数和禁能。目标轮速、
  占空比和电池未在原消息中提供，对外为 null。
- `/sim/fishbot/mobile/` 下的 permit、drive、navigation、heartbeat、active
  只在虚拟桥接入。手机不发布最终的底盘话题。原桥统一处理 ROS 手动、
  导航和手机请求，仍然是唯一许可和速度发布者。手动请求转发原会话、
  空闲令牌或 ARM 代次、序号和原始签发时刻。ARMED 以同一帧采集
  时间为下界，两个 DDS 订阅方的回调次序不影响合法速度。
  连续发包间隔至少 50 ms，
  中间只保留最新合格命令。停机清队，晚到帧不能延长有效期。
  上一条 ACK 的票据可能已消耗近一周期，浏览器在两次输入间独立取票。
- 导航许可和网关心跳分开。仅匹配的动作进入 ACTIVE 后才转发规划速度。
  ARMED 后等待首条规划输出最多 1.5 s，期间只能根据新心跳发零速。
  网关心跳或规划速度断流 150 ms 时桥撤权。客户端 TIME_SYNC 中断
  300 ms 时移动服务撤销租约。桥和客户端都不替代底盘最终的截止判断。
  无时间戳的 Twist 仍只能证明本地接收时间。仿真域要求可信、单一的
  Nav2 发布方，不能从 Twist 推断其动作代次。
- 软件停止优先独立请求底盘撤权，再异步等待 `NavigateToPose` 终态。
  另查 FollowPath 子动作、规划速度至少 150 ms 无新样本、同一会话在撤销
  后的新 STOP 或新令牌 IDLE 禁能反馈。未完成清理前保留控制屏障。
  取消失败、3 s 清理超时或网关异常退出时禁止自动接管，须先检查图中
  的实际动作与禁能状态，必要时重新启动整套虚拟图。虚拟图中 Humble
  的行为树子动作 RPC 等待取 100 ms，覆盖 20 Hz 控制器的两个周期。
  默认 20 ms 曾在取消时先于 FollowPath 返回。该参数不参与运动命令过期。
- NAVIGATION 中 `pose` 使用实时 map→odom 变换和同一反馈的 odom 位姿。
  `/map` 至多 32768 个栅格，原点按 [x,y,yaw]，数据按行从底部递增。
  `/plan` 至多 512 点。地图每秒至多传一次，省略字段时保留上次地图，
  失效时显式传 null。地图和路径两秒过期，定位 500 ms 过期。
  应答接纳目标后，终态仍由动作结果和独立禁能证据决定。

`--ros` 只选择现有差速仿真图，要求本机隔离域，拒绝把实物状态话题作为
仿真反馈源。正式设备未签收且没有独立网络信任证据，不能用于无线运动验收。
ROS 实物桥和 Agent 的原有观察、失步与撤销合同继续适用。
