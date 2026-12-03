# Unitree G1 只读里程计 Dora 节点

本模块将显式配置的 SDK2 状态样本或合成 JSONL 回放转换为仓库现有的扁平 `OdomMessage`，通过原生 Dora 1.1 C API 输出。数据流不依赖 ROS、ROS 2 bridge 或 TF，不包含底盘运动控制接口。

官方 G1 里程计文档已明确 `rt/odommodestate`（500 Hz）、`rt/lf/odommodestate`（20 Hz）与共享 `unitree_go::msg::dds_::SportModeState_` 的绑定，以及位置/速度单位和 `w,x,y,z` 四元数顺序。官方中英文对线速度参考系的描述存在冲突；源时钟、三轴 gyro 和机身几何中心到 URDF 的对应仍待确认，实际固件服务可用性也未验证。`config/sdk2.yaml` 的 `unknown` 速度参考系和空网卡是有意保留的拒绝启动值，不能作为可直接连接机器人的默认配置。

详细契约、官方来源及证据边界见 [G1 里程计接入说明](../../../doc/g1_odometry.md)。

## 独立编译

以下命令从仓库根目录执行，输出目录与 `apps/g1_odometry*.yml` 的二进制路径一致。需要 C++17、CMake、nlohmann_json、yaml-cpp、OpenSSL、线程库，以及与运行时匹配的原生 Dora 1.1 C SDK。

```bash
cmake -S modules/chassis/unitree_g1_dora_node \
  -B build/modules/chassis/unitree_g1_dora_node \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_G1_DORA_NODE=ON \
  -DBUILD_TESTING=ON \
  -DG1_WITH_UNITREE_SDK2=OFF \
  -DDORA_INCLUDE_DIR="$PWD/third_party/dora/include" \
  -DDORA_NODE_API_LIB="$PWD/third_party/dora/lib/libdora_node_api_c.a"
cmake --build build/modules/chassis/unitree_g1_dora_node --parallel
ctest --test-dir build/modules/chassis/unitree_g1_dora_node --output-on-failure
```

如果 Dora SDK 位于其他目录，替换 `DORA_INCLUDE_DIR` 和 `DORA_NODE_API_LIB`。前者必须包含 `node_api.h`，后者必须指向实际 C API 库文件。只编译适配器及其单元测试时可用独立目录并设置 `-DBUILD_G1_DORA_NODE=OFF`，此时不构建 Dora 节点或 YAML 配置测试。

启用 SDK2 接收源时，在上述配置命令中将开关改为以下值，再重新编译：

```bash
  -DG1_WITH_UNITREE_SDK2=ON \
  -DUNITREE_SDK2_ROOT=/absolute/path/to/unitree-sdk2-install
```

`UNITREE_SDK2_ROOT` 指向官方 SDK2 的**安装前缀**，其中应存在 `lib/cmake/unitree_sdk2/unitree_sdk2Config.cmake`。使用官方仓库 `unitreerobotics/unitree_sdk2` 的固定提交 `b7fec6020eb93d4c059a6edf19905e12a75a8d3d`；安装前缀中的架构和编译依赖需与运行平台一致。启用此构建选项本身不会连接机器人。

## 合成回放

从仓库根目录运行：

```bash
dora run apps/g1_odometry_replay.yml --stop-after 2s
```

该数据流使用 `config/replay.yaml` 和 `examples/odometry.jsonl`，不初始化 DDS。记录节点将收到的里程计打印为 JSONL；`status` 打印到 stderr。可设置 `ODOMETRY_LOG_FILE`，让记录节点同时写入该路径。文件读取完后，状态变为 `eof`，不会循环回放；上述命令在两秒后停止全部节点。也可省略 `--stop-after`，使用 Ctrl-C 停止。

样例和回放输出均标为合成数据。两节点图检查消息转换、Dora 节点间传输及接收解析；下述控制消费图增加真实 PP 消费接口与 mock 命令检查。两者均不能作为 G1 实机里程计、行走或三航点到达验证证据。

## 真实 PP 消费与 mock 控制回放

`apps/g1_odometry_control_replay.yml` 在现有回放源之后接入生产 `pure_pursuit_dora_node`，使用 `--state-config ../modules/planner/local_planner/pure_pursuit_dora/config/odometry_guard.json`。PP 需要另行独立编译；其 `BUILD_PURE_PURSUIT_DORA_NODE=ON` 构建需要 Dora include/lib，复现配置同时启用 `BUILD_TESTING=ON`；设为 `OFF` 时 core 测试无需 Dora。完整命令见 [编译说明](../../../doc/g1_odometry.md#离线控制消费回放)。

配置 JSON 显式包含 `expected_frame_id`、`expected_child_frame_id`、`max_age_ms`、`allowed_validation_scopes`；示例为 `g1_odom` / `g1_base`、500 ms、仅 `synthetic_offline`。PP 的 `navigation_state` 接收本节点完整扁平 `Odometry`，同一样本原子更新位姿和 `vx`；`state_status` 接收本节点 `status`，另接同帧 `path` 与 `timer`。此模式忽略旧 `pose`/`Odometry` 输入，未启用该选项的 legacy 模式保留旧入口。

无效或过期源状态、EOF/停止、坏路径、frame/clock/order 等校验不符会清除可用反馈并发零速；`valid` 状态本身不能恢复旧样本。恢复需要新的合格里程计，坏路径还需重新提供合格路径。初始年龄依据标为 `host_receive_unix` 的 header，之后依据 monotonic 已过时间；源 stamp 仅用于递增检查，不用于算龄。

G1 模块的 `g1_control_replay_fixture --path` 提供同帧直线路径，`--sink` 消费 PP 的 `cmd_vel/status`，仅记录 JSONL，不连接机器人。先构建 G1、PP 和 fixture，再从仓库根目录运行：

```bash
cmake --build build/modules/chassis/unitree_g1_dora_node \
  --target g1_control_replay_fixture --parallel
mkdir -p /tmp/g1-f033-control-evidence
dora run apps/g1_odometry_control_replay.yml --stop-after 2s \
  --env CONTROL_REPLAY_LOG_FILE=/tmp/g1-f033-control-evidence/control.jsonl
```

这是复现示例，未预先声明本次修复测试通过。Native C API 回归脚本为 `tests/g1_odometry/check_control_consumer.py --node PATH --config PATH --output DIR`，详细记录要求见 [测试入口](../../../tests/g1_odometry/README.md)。与 [pilot-1 #37](https://github.com/dorarobotics-dev/pilot-1/issues/37) 的对照只限真实 PP 消费字段，不代替其标准底盘运动和三航点任务验收。

## 输入输出与配置

| 项目 | 内容 |
| --- | --- |
| 输入 `tick` | 示例为 `dora/timer/millis/50`，在 Dora 事件线程读取最新样本 |
| 输出 `Odometry` | 扁平 JSON：`header`、`child_frame_id`、`pose`、`twist`，附加 `metadata` |
| 输出 `status` | `waiting`、`valid`、`invalid`、`stale`、`eof`、`stopped` 等状态变化 |
| 配置入口 | `--config FILE`；没有命令行参数时使用 `G1_ODOMETRY_CONFIG_FILE` |
| 回放路径 | `replay.file` 相对 YAML 配置文件所在目录解析 |

`velocity_frame` 必须显式为 `body` 或 `odom`。`odom` 表示输入线速度在父坐标系，适配器用归一化姿态的逆旋转转为子坐标系；`body` 表示输入已经在子坐标系。角速度向量直接写入子坐标系 twist；启用真实输入前必须确认 gyro 对应关系，当前没有自动识别、外参标定或 gyro 坐标变换。

源时间戳在同一次节点运行中必须严格递增；重复或倒序样本会被拒绝。固件重启导致源时间戳回退时，需重启本节点以建立新的时间序列。

`apps/g1_odometry.yml` 是 SDK2 接收数据流入口。确认目标固件服务可用性、未决坐标语义并显式填写网卡后才能使用；不应将 `unknown` 改成猜测值来绕过配置校验。代码只创建 `ChannelSubscriber`，不创建 SDK publisher，也不调用 `LocoClient`、运动服务切换或其他控制 API。

本项目测试入口为 [tests/g1_odometry](../../../tests/g1_odometry/README.md)。原始离线执行记录在本地 `tests/g1_odometry/g1-20261201T090804Z/raw/` 留存，本次代码 PR 不包含该目录，后续另行归档。实际结论以原始日志和输入输出为准；真实 G1 验证尚未开展。
