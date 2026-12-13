# Linux 虚拟 FishBot

在 Linux x86_64 工作树中准备 GCC、POSIX 线程、Bash、OpenSSL、
系统 CPython 3.10 或 3.12 和 pip、Node 24.14.1、npm 11.11.0。
首次构建需要访问包源或已有完整缓存。WSL 建议使用 Linux 文件系统。
Python wheel 校验见 [Host 锁](../dependencies/mobile-host.lock)，
可通过 FISHBOT_HTTP_PYTHON 指定对应解释器，ROS Humble 用系统 3.10。

```bash
bash scripts/web.sh build
bash scripts/mobile.sh
```

打开 http://127.0.0.1:8765/ 按[操作说明](web.md)先申请再 ARM。
回环默认使用已签收的独立虚拟麦轮配置，不连接任何实物。
Ctrl+C 退出，重启服务不保留之前的租约。每个进程只持有一个底盘。
可换用以下任一参数组合。

| 参数 | 行为 |
|---|---|
| `--differential` | 选择差速，服务端拒绝非零横移 |
| `--observe` | 未签收仿真，拒绝运动 |
| `--seed 42 --load .2 --jitter 300` | 非零 uint32 种子，额外负载 0–0.65，采样抖动 0–1000 µs |
| `--fault feedback` | 选择反馈异常。其余可选 write、off、timing、stall、sensors，分别验证写入、关断、时序、堵转和感知失效 |
| `--headless --port 8766` | 只开放协议，供测试使用 |
| `--ros` 或 `--ros-observe` | 按 [ROS 图](ros2.md)接入本机隔离仿真或只读 UTC 反馈，禁用本地运动模型 |

## 受控局域网

要在手机上访问虚拟底盘，在同网段 Linux 主机选择实际 RFC 1918 接口 IPv4。
准备含该 IP SAN 的可信服务器证书链、对应私钥和独立随机配对文件，限服务账户读取，
全部放在仓外。配对文件使用 16–64 个可打印 ASCII 字符，不含双引号和反斜杠。
令 LAN_IP、CERT、TLS_KEY、PAIR_FILE 分别指向地址和文件后运行

```bash
bash scripts/mobile.sh --bind "$LAN_IP" --cert "$CERT" --tls-key "$TLS_KEY" --key-file "$PAIR_FILE"
```

手机访问 `https://<该 IPv4>:8765/`，校验证书后在设备页配对。不要禁用证书检查。
不监听公网或通配地址。WSL 的本机回环转发不保证手机路由可达。
实物使用单独的[接入合同](network.md)。

## 证据与边界

```bash
bash scripts/mobile.sh --test
bash scripts/mobile.sh --test --only-stability --reconnect 1000 --seconds 86400
bash scripts/build.sh sil "$HOME/fishbot-sil-$(git rev-parse --short HEAD)"
```

WebSocket 进程用 aiohttp 管理传输，调用同一 C99 编解码与准入服务。
独立 pthread 用单调时钟每 10 ms 调用邮箱、生产控制器和四轮模型。
迟到一个周期撤销，不追赶重放。执行结果取自控制器完成的快照。
测试记录 DRIVE 往返、首次执行的 RUN 和释放后的 STOP 禁能反馈，后两项包括推送与调度。
长测每分钟增加一次申请、运动、撤销和静止复核，采样 RSS、描述符与线程数。
默认两秒抽测不能替代完整 86400 秒。SIL 在确定性时钟双跑，归档输入、CSV 和报告。
模型参数及误差解释见[控制验证](control.md)。所有这些结果均不代表实物性能。
