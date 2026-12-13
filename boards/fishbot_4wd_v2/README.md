# FishBot 四驱 V2 板卡与源码对照

**按板图辨认方向**　USB 在左，天线在右。上边从左到右是电池、M4、M3、M2、M1。最右侧六针座是 M1。中间四针座是 OLED，下方四针座是超声波或摄像头接口，右侧两针座是 CAN。图中的板号为 `fishbot-motion-control-4driver v2.0.0`。实板芯片版本 v0.2 与 PCB 版号是两个不同字段。

![用户提供的 FishBot 四驱 V2 接口板图](fishbot-4wd-v2.jpg)

依据为用户提供的四驱板图、[FishROS 运动控制源码](https://github.com/fishros/fishbot_motion_control_microros_four_driver_v2/tree/f877bf6dee9ce0c9080225bd5da9ee6e5708e874)、配套驱动和 2026-12-12 实测。早前的蓝板图有两个步进和两个直流电机接口，布局不适用于本表。可下载[机读对照表](pinmap.json)与[冻结的 XPlat 板描述](board.json)。

## 六针电机座

按图从左往右读取每个插座的 **OUT1−、GND、E1、E2、3V3、OUT1+**。E1、E2 是插座第 3、4 脚。表中的 IN1、IN2 是 ESP32-S3 控制驱动芯片的 GPIO，OUT 是驱动芯片接到电机的输出端。不能把两者当作同一组引脚。

| 插座 | 官方索引 | 板级 IN1 / IN2 | 插座 E1 / E2 的 GPIO | 官方电机参数 A / B | 官方编码器 A / B | 正指令的 PWM / 持低脚 |
|---|---:|---:|---:|---:|---:|---:|
| M1 | 0 | 4 / 5 | 6 / 7 | **5 / 4** | 6 / 7 | 5 / 4 |
| M2 | 1 | 15 / 16 | 17 / 18 | 15 / 16 | **18 / 17** | 15 / 16 |
| M3 | 2 | 8 / 3 | 20 / 19 | **3 / 8** | 20 / 19 | 3 / 8 |
| M4 | 3 | 46 / 9 | 10 / 11 | 46 / 9 | **11 / 10** | 46 / 9 |

[四驱初始化](https://github.com/fishros/fishbot_motion_control_microros_four_driver_v2/blob/f877bf6dee9ce0c9080225bd5da9ee6e5708e874/src/fishbot.cpp#L164-L173)与[电机库输出选择](https://github.com/fishros/Esp32McpwmMotor/blob/145c06da90599769419abd46d858f17b4f018929/Esp32McpwmMotor.cpp#L50-L79)共同决定正向。正 PWM 在 A 脚输出，B 脚持低。按本产品的插座顺序，电机符号为 `[-1,+1,-1,+1]`，编码器符号为 `[+1,-1,+1,-1]`。如果应用已经按官方实参重新排过引脚，就不能再叠加这次换向。

[编码器库](https://github.com/fishros/Esp32PcntEncoder/blob/7cce8d01fa2d343878f3e70c71d95cb51a387316/Esp32PcntEncoder.cpp#L33-L86)对 AB 两相的上升沿和下降沿都计数，一个完整正交周期对应四个计数。对相同的 A/B 输入，参考库按低电平翻转，本端口按高电平翻转且交换了边沿加减，组合后的符号相同。M2、M4 的 A/B 顺序与物理 E1/E2 相反。两个实现的计数溢出累加机制与滤波配置不同，不能凭相同的数值认定滤波时间相等。

## 其他接口

| 功能 | GPIO 或配置 | 证据与限制 |
|---|---|---|
| 主控与存储 | ESP32-S3，240 MHz，4 MB Flash | [官方板定义](https://github.com/fishros/fishbot_motion_control_microros_four_driver_v2/blob/f877bf6dee9ce0c9080225bd5da9ee6e5708e874/boards/fishbot_motion_control_four_driver_v2.json)使用 QIO、80 MHz、no_ota.csv。实板检测到 S3 v0.2，此前启动日志为 DIO。现板 app0 起点 0x10000、容量 2 MiB。两种构建采用独立的 0x177000 字节应用分区，不能假定与现板分区一致 |
| 下载与控制台 | Type-C，CH340，UART0 TX43 / RX44 | 115200。Type-A 标作对外供电，不能按调试口使用 |
| OLED | GND / 5V / SCL13 / SDA12 | [官方初始化](https://github.com/fishros/fishbot_motion_control_microros_four_driver_v2/blob/f877bf6dee9ce0c9080225bd5da9ee6e5708e874/lib/Displays/fishbot_display.cpp#L14-L21)使用 SSD1306 128×64、7 位地址 0x3C。实测应答，用户确认显示。板图 5V 是电源标记，数据线电压未测 |
| 板载 IMU | 与屏幕共享 SDA12、SCL13 | 官方主工程使用 MPU6050 分支。本板实际由 旧固件识别为 LSM6DS3TR-C 兼容分支，地址 0x6A，采用寄存器 ID、配置回读及采样验证。未核定丝印、轴向与偏置 |
| 电压采样 | GPIO14，ADC 输入 | [官方读取](https://github.com/fishros/fishbot_motion_control_microros_four_driver_v2/blob/f877bf6dee9ce0c9080225bd5da9ee6e5708e874/src/fishbot.cpp#L187-L191)将引脚毫伏数乘 5.02。此前按此估算，观测约 4.86 V 和 11.52 V 两种状态。采样点电压不能替代驱动端电压或电流测量 |
| 超声波 / 摄像头 | VCC / T21 / R47 / GND | 图上共用接口。本工程使用 TRIG21、ECHO47。官方运动主工程未找到测距实现。未实测回波电平和摄像头复用 |
| 功能键 / LED | BOOT GPIO0、LED GPIO48、独立 RST | [官方按键](https://github.com/fishros/fishbot_motion_control_microros_four_driver_v2/blob/f877bf6dee9ce0c9080225bd5da9ee6e5708e874/src/fishbot.cpp#L103-L162)处理换页、传输方式与轮型。本产品未绑定 GPIO0 作为输入，采用自动切页 |
| CAN | CANL / CANH，示例 TX1、RX2 | 脚号来自[独立四驱 CAN 示例](https://github.com/fishros/example_four_driver_v2/blob/2a8aa1c1b0ae0dccaff965db8309d0fa68fbd36e/can_driver/src/main.cpp#L5-L6)。未验证收发或终端电阻 |
| 扩展排针 | IO 行从左到右为 48、45、35、36、37、38、39、40、41、42，另有 5V、GND | 48 已用于 LED。0、3、45、46 为绑带脚。19、20 与原生 USB 功能复用且已给 M3 编码器。35–37 是否可用还要看模组存储连接，见 [ESP32-S3 GPIO 说明](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32s3/api-reference/peripherals/gpio.html) |

## 资源边界

[板描述](board.json)给出路线，[装配](../../project.json)选择设备、超声接口与 GPIO14 板端电压采样。PCNT 使用 4/4 单元，RMT RX 使用 1/4。两组 MCPWM 各管两个插座，每周期固定 500 格。独立 Mobile 镜像使用 500 kHz 时间基准，载波 1 kHz。其他模式保留 10 MHz 时间基准和 20 kHz 载波。感知任务通过 ESP-IDF 单次采样和曲线校准读取 GPIO14，使用参考分压系数 5.02。CAN、摄像头和按键没有产品运行时绑定。

[观测配置](../../src/app/profile.h)采用 X 型麦轮名义模型，左右轮距 177 mm，前后轴距 216 mm，每计数 0.076159 mm。几何量、实际极性及机械安装仍待签收。[参数依据与复核](../../docs/control.md)。插座号与逻辑轮位必须分别记录，四个 verified_wheel_position 保持空值。

在仓库根目录执行 `python3 -B scripts/check_reference.py`，编译实际配置后与独立表比对。参见[验收要求与实物限制](../../docs/verification.md)。
