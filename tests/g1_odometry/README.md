# F-03.3 G1 里程计离线测试

对应功能说明：[doc/g1_odometry.md](../../doc/g1_odometry.md)。本任务选择里程计结果接入 Dora 数据流，并增加真实 Pure Pursuit 消费接口到 mock 命令的离线检查。各次记录只覆盖其原始执行范围；未开展真实 G1 验证。

## 目录组织

本地按“任务 → 单次运行 → 原始证据”组织：

```text
tests/g1_odometry/
├── README.md
├── TEMPLATE/                 # 后续运行的记录模板
└── g1-20261201T090804Z/
    ├── README.md             # 环境、输入输出、实际结果及范围
    ├── commands.md           # 原执行argv与复现示例分开
    ├── run.json              # 结构化字段
    ├── manifest.copy.json    # 原清单快照
    ├── verify.log            # 归档完整性检查
    ├── SHA256SUMS
    └── raw/                  # 原32个文件，逐字节保留
```

模板和原始记录仍仅在本地整理，本次代码 PR 不包含它们；本说明不提供指向未提交目录的链接。产品代码与必要 C++ 单元测试仍在原模块目录。新增可复用测试代码包括 `fixtures/control_replay_fixture.cpp`、`check_control_consumer.py`、`fixtures/consumer_output_failure_stub.cpp` 与 `check_output_failure.py`；它们与本地单次运行 raw 记录分开保存。

## 已有记录

| run-id | 主回放首条header UTC | 范围 | 原始记录状态 |
| --- | --- | --- | --- |
| g1-20261201T090804Z | 2026-12-01T09:08:04.940235942Z | demo Ubuntu、Dora1.1.0、SDK2与合成输入 | 本地留存，后续另行归档；真实G1未验证 |

run-id取自原两节点回放首条Odometry.header.stamp的UTC秒（发布端主机接收时钟）；不是整理当天的新运行。构建、原生C API、SDK2回环等阶段各自的原始命令与结果均保留，不能当作同一时刻的采集。

## 后续记录字段

每次用新的g1-UTC目录，记录任务、操作者/设备、OS和版本、Dora/SDK/代码身份、实际argv/cwd/相关环境、配置快照、topic/type/坐标/时钟约定、输入输出数量、通过/失败/预期拒绝、失败原因和校验和。未执行写未执行，无法恢复的字段写未记录。模板只适用于记录结构，不会预先宣布测试通过。

## 从仓库根目录复现

按技术说明设置SDK并编译，再执行：

```bash
ctest --test-dir build/modules/chassis/unitree_g1_dora_node --output-on-failure
mkdir -p /tmp/g1-f033-evidence
dora run apps/g1_odometry_replay.yml --stop-after 2s \
  --env ODOMETRY_LOG_FILE=/tmp/g1-f033-evidence/received-odometry.jsonl
```

这是复现示例，不是新增执行记录。验收同时核对退出码和下游消息，明确区分合成回放、SDK2本机回环与真实G1采集。

目录和字段组织借鉴 pilot-1 的 P-03.4 模板；不套用该任务的相机、场景或 episode 标准。本地记录整理不计为新增运行，也没有操作机器人或上传任务记录。

## 控制消费回归与真实 Dora 图

先按 [编译说明](../../doc/g1_odometry.md#离线控制消费回放)构建 G1 源节点、PP 节点和 `g1_control_replay_fixture`。PP 独立构建选项为 `BUILD_PURE_PURSUIT_DORA_NODE=ON`、`BUILD_TESTING=ON`，并显式设置 `DORA_INCLUDE_DIR` 与 `DORA_NODE_API_LIB`；仅跑状态校验 core 测试可在另一构建目录设置 `BUILD_PURE_PURSUIT_DORA_NODE=OFF`，无需 Dora。

Native C API 脚本驱动实际 PP 二进制，使用新的输出目录保存输入和输出；从仓库根目录执行：

```bash
python3 tests/g1_odometry/check_control_consumer.py \
  --node build/modules/planner/local_planner/pure_pursuit_dora/pure_pursuit_dora_node \
  --config modules/planner/local_planner/pure_pursuit_dora/config/odometry_guard.json \
  --output /tmp/g1-f033-control-native-new-run
```

脚本应检查命令值与事件先后，不能把“没有输出”计为停车通过：

脚本包含 8 组场景：`missing_expired`、`fresh_then_timeout`、`source_invalid`、`source_order`、`invalid_path`、`source_eof`、`legacy_ignored`、`velocity_used`。断言使用生产节点的命令与状态输出先后关系：阻塞状态之前必须实际发出零速，重新接受合格状态之前不能继续输出非零命令。原生测试输出中的 `time_offset_secs` 是 HLC 元数据，不用它计算实际停车延迟或判断严格的发送时间窗口。

| 场景 | 应核对的输出 |
| --- | --- |
| 尚无反馈或样本已过期 | timer 输出零速，不能用旧状态启动 |
| 新鲜样本 → 超时 | 先有正常非零 mock 命令，截止后零速；源 `valid` 单独不能恢复 |
| 源 `invalid/stale/eof/stopped` 或坏消息 | 清除可用状态并立即零速，随后 timer 持续零速 |
| 重复/倒序 seq 或 source stamp、clock/frame/scope 不符 | 拒绝并停止；坏候选不推进成功接受的顺序水位 |
| 空、坏格式或异帧 path | 停止且不再使用旧路径；新合格路径与反馈可以恢复 |
| guard 模式注入 legacy `pose`/`Odometry` | 不能启用或覆盖原子反馈 |
| 新合格反馈恢复 | 新样本之后可重新产生正常 mock 命令，状态与接受字段可对照 |
| 位姿不变、实测速度改变 | 在同一弯曲路径上，实测 `vx` 改变实际 PP 转向结果；验证速度被消费 |

状态校验 core 测试使用可控时钟补充检查年龄边界、未来时间、时钟回退和数值异常；实际脚本覆盖情况以脚本代码及该次输出为准，不从此表推定已经运行全部场景。

构建时检测到 `python3` 后，PP 的 CTest 还包含输出故障回归：

```bash
ctest --test-dir build/modules/planner/local_planner/pure_pursuit_dora --output-on-failure
```

`pure_pursuit_output_failure_check` 使用生产节点入口和算法，替换 C API 传输：先产生真实非零命令，再使 `status` 发送失败。检查器要求节点在故障后实际尝试发出零速，并以退出码 1 报错；检查器自身退出 0 才算通过。它不链接原生 libDora，不证明实际网络故障或硬件停车。

实际 Dora 图把现有 G1 replay 源、生产 PP 节点和记录 fixture 连在一起：

```bash
mkdir -p /tmp/g1-f033-control-graph-new-run
dora run apps/g1_odometry_control_replay.yml --stop-after 2s \
  --env CONTROL_REPLAY_LOG_FILE=/tmp/g1-f033-control-graph-new-run/control.jsonl
```

`g1_control_replay_fixture --path` 按 `g1_odom` 提供直线路径并保持在线；`--sink` 把 PP 的 `cmd_vel/status` 记录为含 `port`、`data`、`received_unix_ns` 的 JSONL。核对源 `Odometry` 与 PP 接受的 pose/vx 是否来自同条样本，并核对 EOF/失效后的零速。源输出、下游输出、stderr、执行退出码及使用的配置都应随本次运行保存；不以图成功启动代替消费行为通过。

## 记录与验收范围

为新增修复分别记录 core、native C API 和真实 Dora 图的实际命令、代码身份、配置、日志路径、退出码、输入/输出数量与结论，保留失败执行。既有 2026-12-01 记录和官方资料审阅日期不得改写成新增测试日期。

2026-12-03 在 demo Ubuntu 上使用 Dora CLI 1.1.0 完成一轮消费接口验证：G1 模块 CTest 4/4、PP 模块 CTest 3/3（其中状态校验 211/211），上述 native 场景 8/8；默认 legacy 接口的命令与修复前二进制一致。实际四节点数据流接受 seq 0、1 的两条合成状态，sink 记录 32 条命令，其中 6 条为非零，源 EOF 后记录 23 条零速，数据流退出 0。

该轮原始证据在 demo 的 `/home/demo/g1-f033-validation/consumer-fix-20261202T094359Z/green-1796262990663558019/`，包括 `summary.json`、实际命令日志、native 输入输出、`control.jsonl` 和源码 SHA256 清单。远端工作树基于 `a9257f58ef025247f4edce6f1a8f3b56c3ca95c8`，13 个运行相关文件按哈希与本机修复版本一致；不将远端 HEAD 当作修复版本身份。旧节点忽略反馈的复现、故障修复前失败以及 HLC 时间窗口断言失败均另行保留，不覆盖为通过。原始证据仍未随代码提交到 GitHub 或登记到 pilot-1。

[pilot-1 #37](https://github.com/dorarobotics-dev/pilot-1/issues/37)未规定消息字段 schema。其定位、路径规划、横纵向控制及异常可查目标与实际 PP 字段的映射见 [产品字段对照](../../doc/g1_odometry.md#37-目标与当前消费字段对照)。本回归用于检查合成状态被真实 PP 消费、失效停止规则与 mock 输出接口；即使通过，也不能证明 G1 走动、定位精度、标准底盘独立数据流或不少于三处航点的任务完成。
