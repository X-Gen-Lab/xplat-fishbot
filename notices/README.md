# 材料归属

本工程为本地开发与验证交付。产品自有代码和 ROS 包未附对外授权，按 NOASSERTION 管理。[XPlat 锁](../dependencies/xplat.lock.json) 指定的源码树中 `host/packaging/README.md` 也将平台自有材料的公开发行列为未放行。下列许可只覆盖各自材料，不授予整个产品对外分发权。

| 材料 | 来源与随附文本 |
|---|---|
| Nexus 样式 | 根目录格式配置取自 Nexus，见 [MIT 许可](NEXUS-STYLE-LICENSE)。无 Nexus 运行库链接 |
| ESP-IDF | [目标修订](../boards/fishbot_4wd_v2/target.json) 的顶层 LICENSE 与 [Apache-2.0](LICENSE) 字节相同。子组件另遵各自声明。ESP-IDF 中 FreeRTOS-Kernel 的 [MIT 文本](FreeRTOS-Kernel.txt) 对应 Copyright (C) 2021 Amazon.com, Inc. or its affiliates. All Rights Reserved. |
| micro-ROS | [来源锁](../dependencies/repos.lock.json) 的 `.` 对应 micro_ros_espidf_component。其顶层 [LICENSE](LICENSE)、[NOTICE](NOTICE) 和[第三方说明](3rd-party-licenses.txt)分别保留。其余仓库的原始声明随锁定提交在外部依赖中保留 |
| Host 联调 | [Micro XRCE-DDS Agent v2.4.3](https://github.com/eProsima/Micro-XRCE-DDS-Agent/tree/73622810d984349b80bbac0ef55fc0b694d62222) 及依赖仅在仓外构建。顶层 Apache-2.0。修订见[构建脚本](../scripts/agent_build.sh)，不将 Agent 或主机 ROS 发行版打入固件包 |
| 编译器运行库 | 收录 XPlat 随附的 [GCC 运行库例外](xplat/GCC-runtime-exception.txt) 和 [GPL-3](xplat/GPL-3.txt) 供核对 |
| 板卡 | [板图](../boards/fishbot_4wd_v2/README.md)由用户提供，FishROS 参考源码及电机、编码器和 CAN 示例的修订见[机读记录](../boards/fishbot_4wd_v2/pinmap.json)。未打包对应源码树 |

构建使用外部 SDK、工具链和固定 Git 对象。本地验证所得固件未取得公开发行结论。公开交付前还需核对实际链接对象、SDK 子组件、图像和产品权利人的授权范围。
