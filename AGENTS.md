# 工程维护

- 先读 [README](README.md)、[运行合同](docs/architecture.md) 和 [验收条件](docs/verification.md)，检查 Git 工作树并保留用户修改。技术决策用中文，公开符号与 Conventional Commit 标题用英文。
- 产品只从 `project.json` 装配。修改源码清单、接线或接口时同步独立对照和负例。不得手改生成头。纯组件禁用 SDK，驱动和 ROS 依赖分别止于端口和集成层。
- 设备公共代码 C99，主机消费检查 C++17。按 Nexus 配置用 4 空格、80 列、附着式花括号和靠类型的指针。公开符号 `fb_`、类型 `_t`、常量 `FB_`、静态对象 `s_`，外部 ABI 名称按原约定。用反斜线 Doxygen 说明单位、寿命、上下文、失败输出与借用关系。
- 运行 `bash scripts/check.sh "$XPLAT"` 和 `python3 -B scripts/style.py --nexus "$NEXUS"`，按改动复建相关固件、模型及 ROS。显示改动须审阅预览后才更新帧摘要。需独立审查和隔离复验同一文件集。
- 保持未签收配置禁能。授权与硬件验收分别记录。软件测试不操作设备。凭据、缓存、日志、历史报告和交付物不得进入 Git。
