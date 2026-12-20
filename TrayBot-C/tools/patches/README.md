# 私有 Mesa 构建输入

`mesa-build-lock.json` 和 `mesa-d3d12-command-signature-key.patch` 原样取自 [four-wheel-steering-agv-inspection](https://github.com/chubbyk-uu/four-wheel-steering-agv-inspection/tree/acc384662bbb9409a2d64de7bedaadd383fddd41/tools/patches)，随附其 [Apache License 2.0](LICENSE-APACHE-2.0)。补丁修正 D3D12 命令签名缓存的查找键。

TrayBot 的 [wsl_mesa.py](../wsl_mesa.py) 直接读取锁定参数，从 Launchpad 下载校验过的 Ubuntu 源包与依赖，独立构建。仓库没有随附 Mesa 源码包、驱动二进制或 Ubuntu 开发包。上游组件的许可信息见相应源包。运行步骤见[换机说明](../../docs/Restore.md#wslg-的私有-mesa)。
