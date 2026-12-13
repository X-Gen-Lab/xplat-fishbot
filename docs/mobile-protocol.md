# FishBot Mobile Protocol v1

同源 WebSocket 路径 `/ws`，单个文本帧为平坦 JSON 对象，输入最多 512 B。
每个请求有 `v:1,type,id`，id 为正的递增 uint32，除 HELLO 外还要携带响应里的 session（正的安全整数）。
响应带 v、type、id、session。ACK 有 op，ERROR 有 code。重复请求不会重复执行。
无数组输入，无未知字段，无多余键、转义或非有限数。连接至多 4 个。

| 请求 | 附加字段 | 响应 |
|---|---|---|
| HELLO / DEVICE_INFO | 无 | DEVICE_INFO，含 name、firmware、mode（host/mobile/hybrid/ros）、network、commissioned、motion、auth_required、authenticated、navigation、configurable、mecanum、config_version、linear、yaw |
| AUTH | key 字符串 | ACK，失败返回 ERROR |
| TIME_SYNC | 无 | TIME_SYNC，ticket 为本会话不可预测的短期编号，issued_us 为单调微秒 |
| CLAIM_CONTROL | 无 | ACK 带 lease，等 TELEMETRY 的 ready 才能 ARM |
| ARM | lease、ticket | 零速度申请，ACK 只确认入队，等 ARMED 和 arm_epoch |
| DRIVE | lease、ticket、arm_epoch、seq、vx、vy、wz | ACK 入队，执行看 last_seq |
| RELEASE | lease | ACK 撤销，结果看 disabled 和 state |
| STOP | 无 | 任一认证者软件停止并撤销，ACK 不保证关断 |
| CONFIG | config_version、mode（ap/sta）、ssid、password | 仅认证且可配置，停机时原子提交，ACK 带 config_version |
| NAV_GOAL | lease、ticket、x、y、yaw | 仅 ROS，静止时提交 map 坐标，等待 NAVIGATION |
| NAV_CANCEL | lease | 取消和撤权，等待结果 |

服务推送 TELEMETRY（10 Hz，故障时另发同结构 FAULT），键为 state（大写）、reason（数字）、fresh、commissioned、disabled、owner（NONE/MOBILE_WIFI/ROS_TELEOP/ROS_NAVIGATION/SERVICE）、mine、lease（仅自己的，否则 0）、ready、arm_epoch、last_seq、sample_us、cycle、worst_us、missed、timing_faults、off_failures、off_failed、failed_wheel、faults、write_mask、mecanum、target（4 轮 m/s）、wheel（4 轮 m/s）、duty、counts、twist（vx,vy,wz）、pose（x,y,yaw）、gyro、accel、range_m、battery_v、imu_us、sonar_us、heap、largest、stack。缺测项为 null。
每份 TELEMETRY 和 ACK 都可带新 ticket。客户端以 50 ms 周期发送，过期 150 ms（含等号），seq 为本次 ARM 后递增正 uint32，超过上限须重新连接。
米、秒、弧度，x 朝前，y 朝左，逆时针为正，左前右前左后右后。差速禁止 vy。
虚拟底盘支持麦轮，前端选择差速时将横轴映射为转向并令 vy 为零。切换真实轮型需要重新构建。
导航独立推送 NAVIGATION，含 status、pose、path（坐标对列表）、remaining_m、map（width、height、resolution、origin 等与 data 占用栅格），无数据时不得合成地图。
