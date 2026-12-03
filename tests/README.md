# 测试索引

| 内容 | 位置 | 验证范围 |
| --- | --- | --- |
| G1 转换和配置单元测试 | [模块 tests](../modules/chassis/unitree_g1_dora_node/tests/) | 数据映射、输入拒绝、配置边界；不启动机器人 |
| G1 Dora 离线验证 | [g1_odometry](g1_odometry/README.md) | 真实 Dora 1.1.0 两节点回放、原生 C API 回归和 SDK2 本机合成回环 |

单元测试代码保留在现有模块目录。这里集中列出运行说明和实际记录。离线样本均为合成数据，不能作为真实 G1 采集证据。
