# FishBot Mobile Protocol v1

同源 WebSocket 路径 `/ws`，单个文本帧为平坦 JSON 对象，输入最多 512 B。
每个请求有 `v:1,type,id`，id 为正的递增 uint32，除 HELLO 外还要携带响应里的 session（正的安全整数）。
响应带 v、type、id、session。ACK 有 op，ERROR 有 code。重复请求不会重复执行。
无数组输入，无未知字段，无多余键、转义或非有限数。Host 连接至多 4 个，板端至多 2 个。

| 请求 | 附加字段 | 响应 |
|---|---|---|
| HELLO / DEVICE_INFO | 无 | DEVICE_INFO，含 name、firmware、mode（host/mobile/hybrid/ros）、network、simulated、commissioned、manual、motion、auth_required、authenticated、navigation、configurable、mecanum、config_version、linear、yaw |
| AUTH | key 字符串，现场手动使用 8 位一次性数字 | ACK，失败返回 ERROR |
| TIME_SYNC | 可选 ticket，导航续租必须携带 | TIME_SYNC，ticket 为本会话不可预测的短期编号，issued_us 为单调微秒 |
| CLAIM_CONTROL | 专用热点可带 idle_s | ACK 带 lease，等 TELEMETRY 的 ready 才能 ARM |
| ARM | lease、ticket、可选 duty_pct、可选整组 kp100、ki100、kd1000 | 零速度申请，ACK 只确认入队，等 ARMED、arm_epoch 和本轮限幅回读 |
| DRIVE | lease、ticket、arm_epoch、seq、vx、vy、wz | ACK 入队，执行看 last_seq |
| RELEASE | lease | ACK 撤销，结果看 disabled 和 state |
| STOP | 无 | 任一认证者软件停止并撤销，ACK 不保证关断 |
| CONFIG | config_version、mode（ap/sta）、ssid、password | 仅认证且可配置，停机时原子提交，ACK 带 config_version 和 pending=true，重启后须重新读取版本 |
| NAV_GOAL | lease、ticket、x、y、yaw | 仅 ROS，静止时提交 map 坐标，等待 NAVIGATION |
| NAV_CANCEL | lease | 取消和撤权，等待结果 |

服务推送 TELEMETRY（10 Hz，故障时另发同结构 FAULT），键为 state（大写）、reason（数字）、fresh、commissioned、disabled、stationary、withdrawing、owner（NONE/MOBILE_WIFI/ROS_TELEOP/ROS_NAVIGATION/SERVICE）、mine、lease（仅自己的，否则 0）、ready、arm_epoch、last_seq、sample_us、cycle、worst_us、missed、timing_faults、off_failures、off_failed、failed_wheel、faults、write_mask、mecanum、target（4 轮 m/s）、wheel（4 轮 m/s）、duty、counts、twist（vx,vy,wz）、pose（x,y,yaw）、gyro、accel、range_m、battery_v、imu_us、sonar_us、heap、largest、stack。缺测项为 null。
每份 TELEMETRY 和 ACK 都可带新 ticket。客户端稳定输入时以约 50 ms 周期发送。新版专用热点确认运动许可后，连续变化的非零速度最短间隔为 20 ms。首个非零速度和紧急归零独立处理。正常速度仅允许一条未确认，归零可以越过回执等待，但不能越过线上的上一帧。本车专用热点报告 `drive_ttl_ms=500`，仅其 DRIVE 使用 500 ms。ARM 和其他模式仍用 150 ms。到期含等号，seq 为本次 ARM 后递增正 uint32，超过上限须重新连接。
米、秒、弧度，x 朝前，y 朝左，逆时针为正，已签收为左前右前左后右后。未签收且无现场手动授权时按插座 M1–M4 传原始计数、输出和掩码，轮速、目标、里程和车体速度为 null。simulated 为真时签收字段仅描述虚拟模型。差速禁止 vy。
虚拟底盘支持麦轮，前端选择差速时将横轴映射为转向并令 vy 为零。切换真实轮型需要重新构建。
导航独立推送 NAVIGATION，含 status、pose、path（坐标对列表）、remaining_m、map（width、height、resolution、origin 等与 data 占用栅格），无数据时不得合成地图。

## 手动驾驶的输出上限

已确认本车 500 ms 手动许可时，WebSocket 有 1 至 512 字节待发数据，客户端推迟常规 DRIVE，不消耗序号或改写上次发送时刻。重试时使用当前意图与有效票据。普通 DRIVE 待确认或套接字有积压时跳过诊断 TIME_SYNC。首帧零速与单次回中零速可以在上述范围内提交，后续非零速度仍需通过原有回读检查。STOP 和 RELEASE 不等待缓冲清空。发送前待发量超过 512 字节仍断开，序号耗尽仍请求撤销。该策略不更改服务端截止时间或旧版客户端的规则。

现场手动热点为 WebSocket 连接设置 TCP_NODELAY，避免短回复的帧头和载荷分别写出时等待前一段的确认。设置失败会拒绝连接，保留原有接收、发送和控制时限。其他连接保持原设置。

支持本地闭环的 DEVICE_INFO 提供整数百分数 `max_duty_pct`。本版上限为 100。未签收时仍可查看能力和保存浏览器偏好，`manual=true` 表示单板手动能力，仅在 Mobile 专用 SoftAP 下与 `commissioned=false` 同时使用。DEVICE_INFO 和 TELEMETRY 均需确认此能力，同时满足 motion、当前连接认证、控制权、状态和有效租约。本模式按名义参数报告轮速、目标和车体速度，pose 仍为 null。连接建立、认证或保存偏好都不会启动电机。

专用热点的现场手动模式额外报告 `pid_default`，为三个定点整数的数组。Kp 与 Ki 以百分之一为单位，Kd 以千分之一为单位。固件默认数组为 `[360,1200,10]`。ARM 可同时指定三个独立的无符号整数字段 `kp100`（50 到 400）、`ki100`（0 到 1600）、`kd1000`（0 到 30）。全省略时使用固件默认，部分省略、越界、非手动模式提交或在 DRIVE 中携带都会拒绝。设定仅作用于当前 arm_epoch，释放后清除，不写入 NVS。ARMED 和 RUN 的新鲜遥测通过 `pid` 数组报告实际生效参数。新版页面核对该数组与本次申请完全一致才开始发送 DRIVE，回读缺失或不符时请求撤销。无此能力的旧服务仍使用原协议。

手机只能在 ARM 中指定正整数 `duty_pct`，超过 100 返回 RANGE，超过本机配置返回 LIMIT。DRIVE 不接受这个字段。外部 ROS 网关不发布此能力，收到这种 ARM 会拒绝。旧客户端省略字段时采用原配置 `default_duty`，该值不会随手机上限上调。

有运动许可的本地控制器在实时遥测中回传 `duty_limit_pct`。手机收到匹配的本次许可、代次和限幅后才发送速度。回读缺失或不匹配即请求撤销。关断及撤销不要求限幅回读。退出这次驾驶后控制器恢复默认值。

## 类型与权限

整数使用十进制无符号记法。session、lease、ticket、arm_epoch 大于零且至多 2⁵³−1，
响应中 0 表示无关联。id 和 seq 不回绕，重连重建会话。config_version 为 uint32。
速度、地图位置和角度为有限实数，数字表示最长 32 B。字符串使用可打印 ASCII，
不含双引号和反斜线。请求只允许表中的键。协议未知时重新协商客户端版本，禁止降级发送速度。
未成功解码时错误响应的 id 或 session 可为 0。推送无 id，控制服务输出小于 2048 B。
只读信息中的 name、mode、network、firmware 为字符串，能力为布尔值，linear 和 yaw 为 SI 上限。
轮组是四元素数组，姿态、速度、加速度和角速度是三元素数组。占空比为有符号归一化值。
传感器时间及 issued_us 使用本机单调微秒。heap、largest、stack 以字节为单位。
fresh 失败时不得展示旧读数为当前状态。诊断原因与[状态机](architecture.md)同步，位掩码的最低位对应第一轮。
故障变化和状态变化触发额外推送。重连后用新状态核对首因和累计计数。

现场手动模式中，battery_v 为板端估计电压，缺测为 null。supply_ready 为供电就绪，supply_min_v 为本车识别值。供电未就绪时拒绝运动请求并返回 POWER，已持有的租约撤销。no_progress 按 M1 至 M4 从低位表示无反馈提示。high_ms 是各轮高占空比连续无同向反馈的最长毫秒数。F008 的 stall 对象包含 ms、pwm_pct、input_v 和 target_mps，描述首个故障轮的触发条件。

HELLO 每个连接一次，允许未认证者读取信息、时间与推送。
除无密钥的虚拟回环外，控制操作要求 AUTH。标准配对密钥为 16–64 B。本车专用手动热点只接受屏幕上的 8 位一次性数字。连续失败达到三次需重新连接。
配置仅在实现支持、无待应用配置、无租约且禁能静止时提交。ssid 为 1–31 B，password 为 8–63 B。
AP 名由设备标识确定。提交匹配的原版本，成功递增一次，待重启后核对落盘和实际接入，详见[网络配置](network.md)。
软件停止不要求持有租约。只读 UTC 网关连停止也不转发。未签收且没有本车现场手动授权的配置拒绝运动。
导航目标 x、y 限 ±1000 m，yaw 限 ±3.141593 rad；地图、路径及定位有效期见[网关](ros2.md)。

## 失效和重试

- 本车专用热点的 DEVICE_INFO 报告 `idle_s=120`、`linear=0.311`、`yaw=1.582697`。CLAIM_CONTROL 可选整数 `idle_s` 取 30、120、300、600。持有者的遥测 `idle_left_s` 按秒向上取整。计时从申请开始，ARM 和有效非零 DRIVE 重置空闲时钟，零速心跳不重置。到期撤销。普通松手发送零速 DRIVE，留在 RUN，保持许可与 PID。等待 last_seq 覆盖归零帧、disabled 为真且 write_mask 为零，才再次发出非零速度。
- 服务记录本地手动 DRIVE 提交成功后零与非零切换的首个序号。控制快照在 RUN 覆盖该序号后，允许持有者在下一次轮询提前收到一帧遥测。归零还要确认 disabled 且 write_mask 为零。同状态心跳不会覆盖待确认序号。普通遥测仍约 10 Hz。ACK 表示受理，执行结果以新鲜遥测为准。
- 申请后、ARM 前，带上述参数的连接用有效 TIME_SYNC 将通信期限续到票据签发后 5 s，仍受空闲时钟限制。省略参数的待命租约上限 5 s。ARM 至首条 DRIVE 仍受 150 ms 握手时限约束。此后每条手动 DRIVE 按签发后 500 ms 截止，独立空闲上限继续生效。每个连接仅保留最近 8 张票。请求凭据签发时刻不得早于租约、已用票据和 ARM 确认边界。速度有效期从签发算起，服务端和控制器均检查，绝不按接收时间重新起算。
- 导航每约 75 ms 用最近的票发 TIME_SYNC，仅有效凭据可将租约续到该票签发后 300 ms。普通对时成功不等于续租成功。命令截止与规划器健康检查仍独立生效。
- 请求只有一次副作用。重复 id 被拒绝，不能自动重发丢失应答的 ARM 或配置。用新 id 读取信息及最新遥测核对。合法租约下的错误 DRIVE 可导致撤销。速度只保留最新合格值。
- Host 每连接每秒最多 100 帧，满员时拒绝连接。遥测遇写缓冲积压跳过，发送超时断开，ROS 独立导航推送最多 512 KiB。板端限额与失败策略见[设备接入](network.md)。TCP 不承诺确定性延迟。

| ERROR.code | 原因及处理 |
|---|---|
| SIZE、JSON、FIELD、VALUE、RANGE、VERSION | 长度、语法、字段、取值、范围或版本不合规。修正编码，超长帧也可能直接断开 |
| SESSION、SEQUENCE、AUTH | 连接代次、顺序或认证不合规。禁止沿用旧租约 |
| BUSY、LEASE、NOT_READY、NOT_ARMED | 占用或状态不满足。等待实际禁能静止与匹配的许可 |
| EXPIRED、STALE、LIMIT | 来源过期、反馈失效或速度超限。放弃原意图并检查最新状态 |
| OBSERVE_ONLY、UNAVAILABLE、NAV_REJECTED | 受限模式、未装配能力或目标被拒绝。不得绕过能力查询 |
| CONFLICT、CONFIG_FAILED、STOP_FAILED | 配置版本失配、更新失败或撤销未被确认。重新核对版本、状态与关断结果 |
