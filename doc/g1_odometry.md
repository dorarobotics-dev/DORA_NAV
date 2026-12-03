# G1 里程计接入纯 Dora 数据流

`modules/chassis/unitree_g1_dora_node` 提供接收、转换和转发节点；`odometry_logger_dora_node` 提供独立接收解析节点。现有 `pure_pursuit_dora_node` 通过显式启用的状态校验模式消费同一条完整里程计，原子更新位姿和实测速度。节点通过原生 Dora 1.1 C API 交换 JSON，不依赖 ROS、ROS 2 bridge、ROS 消息生成或 TF。

该模块不计算 SLAM 或新的里程计估计。它接收已有结果，校验样本并映射为仓库现有消息。SDK2 路径只有订阅，没有 publisher、`LocoClient`、运动指令、控制权切换或运动服务释放操作。

## 官方来源与已知边界

SDK 来源固定为 [Unitree 官方 unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2)，提交 [b7fec6020eb93d4c059a6edf19905e12a75a8d3d](https://github.com/unitreerobotics/unitree_sdk2/commit/b7fec6020eb93d4c059a6edf19905e12a75a8d3d)。本模块不从其他本地 G1 工程取得 SDK 或接口定义。

以下结论来自已核对的官方 G1 服务文档与上述固定 SDK 提交；文档确认与实际固件可用性验证分开记录。

| 内容 | 官方依据与当前边界 |
| --- | --- |
| G1 里程计 topic/type | [官方中文里程计服务说明](https://support.unitree.com/home/zh/G1_developer/odometer_service_interface)及[英文说明](https://support.unitree.com/home/en/G1_developer/odometer_service_interface)明确列出 `rt/odommodestate`（500 Hz）与 `rt/lf/odommodestate`（20 Hz），示例订阅 `unitree_go::msg::dds_::SportModeState_`。这已是文档确认的绑定，实际设备的服务版本及发布情况仍未验证 |
| 共享 `unitree_go::msg::dds_::SportModeState_` | [官方字段定义](https://github.com/unitreerobotics/unitree_sdk2/blob/b7fec6020eb93d4c059a6edf19905e12a75a8d3d/include/unitree/idl/go2/SportModeState_.hpp)包含 `stamp`、`position[3]`、`velocity[3]`、`imu_state`，是本模块编译使用的 schema |
| `unitree_hg::msg::dds_::SportModeState_` | [官方 HG 定义](https://github.com/unitreerobotics/unitree_sdk2/blob/b7fec6020eb93d4c059a6edf19905e12a75a8d3d/include/unitree/idl/hg/SportModeState_.hpp)只有 `fsm_id`、`fsm_mode`、`task_id`、`task_time`，不能用来读取本模块所需的位姿和速度 |
| position 与轴定义 | 官方中文说明将 `position` 定义为机身几何中心在世界坐标系中的位置，单位 m；世界原点为开机时该中心的地面投影，轴向为前、左、上，右手系。该中心与具体 URDF link 的对应和外参尚未确认 |
| quaternion 与单位 | 官方里程计说明明确四元数顺序 `w,x,y,z`、归一化要求；欧拉角单位 rad，线速度单位 m/s，`yaw_speed` 为机器人 z 轴角速度，单位 rad/s。文档没有据此明确三轴 `imu_state.gyroscope` 的完整契约 |
| 线速度参考系 | [官方中文正文](https://doc-cdn.unitree.com/11/709/zh/11_709_zh)描述为机器人坐标系，[英文正文](https://doc-cdn.unitree.com/11/709/en/11_709_en)描述为世界坐标系；二者冲突，不能据此任选一个作为目标固件的事实 |
| 源 stamp 结构 | [官方 TimeSpec 定义](https://github.com/unitreerobotics/unitree_sdk2/blob/b7fec6020eb93d4c059a6edf19905e12a75a8d3d/include/unitree/idl/go2/TimeSpec_.hpp)为 `int32 sec` 与 `uint32 nanosec`；采样/发布时间角色、epoch、同步与重启行为仍未明确 |
| 服务前提 | 官方里程计文档要求 State Estimator ≥ 1.0.0.1，并说明依赖高层运动控制，不能在底层开发模式使用；未在本次工作中启动或切换机器人服务 |

`g1_odom`、`g1_base` 是本模块可配置的帧名称，不代表已经核实它们等于 G1 URDF 的 `pelvis` 或 `base_link`。官方文档尚未解决三轴 gyro 参考系、机身几何中心到 URDF 的变换、源时钟，以及世界原点复位/连续性等全部部署契约；Go2 示例和字段同名不能补足这些信息。

随附 `config/sdk2.yaml` 保留 `velocity_frame: unknown` 和空 `network_interface`。配置加载会拒绝这些未填写值，在确认接口之前不会建立 SDK2 订阅。应取得目标固件的版本化记录或厂商说明后，显式填写网卡并选择 `body` 或 `odom`，不能用猜测绕过校验。官方文档已经确认 topic/type，不等于本次已连接真实 G1。

官方还提供 [SLAM 导航服务接口](https://support.unitree.com/home/zh/G1_developer/slam_navigation_services_interface)（[正文](https://doc-cdn.unitree.com/11/734/zh/11_734_zh)）：建图及重定位里程计 topic 分别为 `rt/unitree/slam_mapping/odom`、`rt/unitree/slam_relocation/odom`，类型为 `nav_msgs::msg::dds_::Odometry_`。文档要求相应 `unitree_slam`、`lidar_driver` 服务及固件 ≥ 1.5.3，其参考点是 Mid360-IMU，不能直接当作机身中心。它们仅为后续可选来源：当前适配器没有实现、编译或运行这条接入路径；[官方示例源码包](https://oss-global-cdn.unitree.com/static/dd442abf94ec44f599095cb15c3e298b.zip)的资料审阅也不计为功能验证。

## 数据流与线程边界

```text
官方 SDK2 ChannelSubscriber ──> 单槽最新 Sample ──> Dora tick / 校验转换 ──> Odometry
合成 JSONL 回放 ──────────────────────────────────────┘                   └─> status
                                                                         │
                                                    odometry_logger <────┤
                                                                         └─> Pure Pursuit
同帧合成路径 ─────────────────────────────────────────────────────────────────> │
                                          仅记录的 mock sink <── cmd_vel/status ┘
```

SDK 回调只复制原始字段并捕获主机接收时钟，不执行 Dora API、JSON 序列化或磁盘操作。SDK 接收队列和应用收件箱均有界；每个 tick 只消费最新样本，不能用此路径保证记录全部 SDK 样本。新的无效样本也会覆盖旧样本，避免保留旧的有效位姿来掩盖当前输入错误。

回调异常会锁存失败状态并清除待消费样本，主线程读取时报告错误。停止时先关闭收件箱并清除样本，再在收件箱锁外关闭 channel。回调捕获共享收件箱，不捕获节点对象指针。

## 消息与坐标约定

输出使用 `msg/nav_msgs/odom_message.hpp` 定义的扁平 `OdomMessage`。`pose.position` 和 `pose.orientation` 直接位于 `pose` 下；没有额外 `pose.pose` 或 covariance 包装。示例结构如下，数值仅用于说明格式：

```json
{
  "header": {
    "stamp": {"sec": 1700000000, "nanosec": 0},
    "frame_id": "g1_odom",
    "seq": 0
  },
  "child_frame_id": "g1_base",
  "pose": {
    "position": {"x": 1.0, "y": 2.0, "z": 0.8},
    "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
  },
  "twist": {
    "linear": {"x": 0.2, "y": 0.0, "z": 0.0},
    "angular": {"x": 0.0, "y": 0.0, "z": 0.0}
  },
  "metadata": {
    "source_stamp": {"sec": 123, "nanosec": 0},
    "source_clock_domain": "unknown",
    "header_stamp_role": "host_receive_unix",
    "validation_scope": "synthetic_offline"
  }
}
```

| 输入字段 | 输出映射与要求 |
| --- | --- |
| `position[3]` | `pose.position.x/y/z`；调用方应确认它表示父坐标系下指定机体基准点的位置，单位为 m；不做基准点平移或单位换算 |
| `imu_state.quaternion[4]` | 输入约定 `w,x,y,z`，输出命名字段 `x,y,z,w`；要求表示子坐标系到父坐标系的姿态 |
| `velocity[3]` | `velocity_frame: body` 时直接进入 `twist.linear`；为 `odom` 时用姿态的逆旋转转换到子坐标系；输入单位应为 m/s |
| `imu_state.gyroscope[3]` | 三轴完整复制为 `twist.angular`，不以 `yaw_speed` 替代；输入必须已对应子坐标系，单位应为 rad/s |

当前没有 gyro frame 配置、gyro 外参变换或机体基准点转换。需要在部署时确认这些关系，不能仅凭线速度的 `velocity_frame` 配置推断其他字段。适配器要求 quaternion 有限、非零且模长与 1 的差不超过 `0.01`，通过后归一化；非有限向量、错误维度和无效时间分量会被拒绝。

## 时间与有效性

`header.stamp` 使用主机接收时的 Unix 时间，角色由 `metadata.header_stamp_role: host_receive_unix` 标明。SDK 的 `stamp.sec/nanosec` 原样保存在 `metadata.source_stamp`，`source_clock_domain` 保持 `unknown`。不将源 stamp 假定为 Unix 时间，不把机器人启动计时转换为 epoch，也不根据两个不同钟域直接计算传输延迟。

发布端样本年龄只使用主机 monotonic 接收时钟。默认 `sample_timeout_s: 0.5`；超过限制、到达时间在当前 monotonic 时间之后或时间值无效的样本不发布。源 stamp 在同一次节点运行中必须严格递增：重复和倒序均被拒绝，不能靠刷新主机接收时间将冻结的源时间伪装为新数据。固件重启或源时钟归零后需重启本节点，建立新的源时间序列。

无新鲜数据时通过 `status` 报告等待、无效或过期等情况，不持续重发旧里程计。`status.contract_verified_on_g1` 保持 `false`；SDK2 输出的 `validation_scope` 为 `live_sdk2_unverified`，这个名称不代表该次运行已经连接或验证了真实 G1。

## Pure Pursuit 真实消费接口与失效处理

`pure_pursuit_dora_node --state-config FILE` 启用完整里程计消费模式。配置文件是 JSON，离线示例为 `modules/planner/local_planner/pure_pursuit_dora/config/odometry_guard.json`：

```json
{
  "expected_frame_id": "g1_odom",
  "expected_child_frame_id": "g1_base",
  "max_age_ms": 500,
  "allowed_validation_scopes": ["synthetic_offline"]
}
```

四个字段均须显式提供；父子帧必须非空且不同，scope 白名单非空，`max_age_ms` 为大于 0 且不超过 60000 的有限数值。离线配置仅允许 `synthetic_offline`，不会接受 `live_sdk2_unverified`。`max_age_ms` 是消费者自身的有效期限制，与源端的 `sample_timeout_s` 分别配置。

| PP 接口 | 消费契约 |
| --- | --- |
| 输入 `navigation_state` | 完整扁平 OdomMessage，连接 G1 节点 `Odometry`；同一合格样本原子更新 `pose.x/y/yaw` 和实测 `vx` |
| 输入 `state_status` | 连接 G1 节点 `status`；`waiting/invalid/stale/eof/stopped` 撤销当前状态，`valid` 本身不更新位姿、速度或有效期 |
| 输入 `path` | `{"header":{"frame_id":"g1_odom"},"poses":[{"x":0,"y":2},{"x":4,"y":2}]}`；路径必须与配置父帧一致，坐标有限，解析完成后整体替换 |
| 输入 `timer` | 周期检查状态有效性并计算命令；示例每 50 ms 触发 |
| 输出 `cmd_vel` | 沿用 `{"linear":{"x":...},"angular":{"z":...}}`；本离线图仅连接记录 fixture |
| 输出 `status` | 提供消费就绪、执行或阻塞原因及接受样本信息，供 mock sink 记录与输入对照 |

启用此模式后，旧 `pose` 和 `Odometry` 输入不能更新控制反馈。未传 `--state-config` 时保留原 `pose`、`Odometry`、`path`、`goal`、`timer` 入口及兼容行为；这不意味着 legacy 模式自动获得本节的校验和有效期保证。

消费者检查完整位姿和 twist 的数值、四元数、父子 frame、scope 白名单，以及 `metadata.header_stamp_role: host_receive_unix`。接收时用当前主机 Unix 时间与 header 比较，拒绝未来或已过期的样本；之后将初始年龄加上 monotonic 已过时间，不用变化后的系统日历时间延长有效期。monotonic 时钟回退也撤销状态。`metadata.source_stamp` 只用于同次运行的严格递增检查，不用于不同钟域之间算龄；`header.seq` 同样必须严格递增。这个递增规则属于应用策略，不是已确认的 G1 固件时钟保证。

坏状态、坏消息、超时、frame/scope/clock/order 不符或坏路径均清除可用反馈缓存，并发出零速；后续 timer 保持零速，不继续使用旧位姿或实测速度。有效的源 `status` 不会重新启用旧样本，恢复需要新的完整合格里程计；坏路径还需要重新提供合格路径。拒绝的候选样本不会推进上次接受的 seq/source stamp 水位，失效也不会重置这些水位。源时间归零后需重新建立节点运行序列。超时停车检查依赖 Dora timer 和事件循环正常运行，本次未增加独立硬件 watchdog。

首个成功样本确定该次运行的 `source_clock_domain`。完整候选样本若随后切换钟域，消费者锁存需要重启的状态；不能通过切回原字符串重新启用旧时间序列。本离线图在同一主机运行；跨机部署前还需确认发布端的主机接收 Unix 时间与消费端时钟可比较。

状态校验模式对任一已订阅输入关闭采取保守策略：发出零速并退出。因此离线路径 fixture 发布一次路径后仍保持运行，直到数据流停止；可选 `goal` 若接入，也不能在发送后立即关闭上游进程。

此模式下输出发送失败视为致命错误：退出前尝试通过 `cmd_vel` 再发送一次零速，并以非零退出码报告失败。即使故障发生在非零命令之后的 `status` 输出，也执行这次停车尝试；若命令通道本身不可用，软件不能保证零速已经送达。随附故障注入回归通过替换 C API 传输验证生产入口的处理顺序，不代表实际传输故障或硬件停车验证。

## #37 目标与当前消费字段对照

[pilot-1 #37](https://github.com/dorarobotics-dev/pilot-1/issues/37)要求锁定 DORA_NAV 版本，接入定位、路径规划与横纵向控制，并在标准底盘的独立数据流完成不少于三处航点，具备任务执行和异常状态反馈。该 issue 没有规定消息字段 schema；下表列出的是本仓库现有 Pure Pursuit 的实际消费关系。

| 当前消息字段/接口 | PP 实际用途 | 与 #37 目标的关系及证据边界 |
| --- | --- | --- |
| `pose.position.x/y`、`pose.orientation.x/y/z/w` | 得到二维位置及 yaw，用于路径跟踪 | 提供定位反馈消费接口；合成样本不证明 G1 定位精度或机体外参 |
| `twist.linear.x` | 实测前向速度，用于自适应前视距离 | 原子地与位姿配对；不是实机横纵向控制性能验收 |
| `twist.linear.y/z`、`twist.angular.x/y/z` | 完整性及有限数校验；PP 不直接使用这些分量计算命令 | 字段可被接收不等于三轴 gyro 的 G1 物理语义已确认 |
| `header.frame_id`、`child_frame_id`、`path.header.frame_id` | 绑定状态与路径的父子帧 | 仅做显式同帧检查，没有 TF 或未知外参补偿 |
| `header.stamp/seq`、`metadata.source_stamp/header_stamp_role/validation_scope` | 年龄、顺序及来源范围校验 | 提供可检查的输入拒绝规则；源 epoch 和实际固件时间契约仍待确认 |
| `path.poses[].x/y`、输出 `cmd_vel` | 调用既有 PP 算法生成前进和转向命令 | 检查真实控制消费节点的离线接线和命令；命令仅送 mock，不连接底盘 |
| 源 `status`、消费 `status` | 撤销无效状态，并记录阻塞/执行信息 | 为异常可查提供离线记录；不代替 #37 的完整任务受理、结束状态机及三航点记录 |

本次范围是合成输入到真实 PP 消费接口、再到 mock 命令的离线匹配。没有 G1 行走、标准底盘运动或三航点到达验收，也不据此宣称 #37 完成。

## 编译和运行

从仓库根目录独立编译模块，可以避免配置整个导航栈。默认回放构建不需要 Unitree SDK2：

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

需要 C++17、CMake、nlohmann_json、yaml-cpp、OpenSSL、线程库和原生 Dora 1.1 C SDK。Dora SDK 路径可以替换：`DORA_INCLUDE_DIR` 内必须存在 `node_api.h`，`DORA_NODE_API_LIB` 必须是实际 C API 库文件。

SDK2 构建在同一配置命令中使用 `-DG1_WITH_UNITREE_SDK2=ON` 和 `-DUNITREE_SDK2_ROOT=/absolute/path/to/unitree-sdk2-install`。后者为上述官方提交的安装前缀，需包含 `lib/cmake/unitree_sdk2/unitree_sdk2Config.cmake`；它不是 SDK 源码目录。构建选项只增加接收源，运行 `source: replay` 时仍不会初始化 DDS。

合成回放命令：

```bash
dora run apps/g1_odometry_replay.yml --stop-after 2s
```

该数据流向 `g1_odometry_dora_node` 发送 50 ms tick，把 `Odometry/status` 连接到 `odometry_logger_dora_node`。默认 JSONL 文件有两条合成样本，按 `replay.period_s: 0.1` 消费；相对路径基于 YAML 文件所在目录。EOF 后保持 `eof` 状态，不循环回放；上述命令在两秒后停止，也可省略 `--stop-after` 并使用 Ctrl-C。`ODOMETRY_LOG_FILE` 可为记录节点指定额外的接收 JSONL 输出文件。

### 离线控制消费回放

PP 可从仓库根目录独立配置和编译，`BUILD_PURE_PURSUIT_DORA_NODE=ON` 需要匹配的原生 Dora C SDK：

```bash
cmake -S modules/planner/local_planner/pure_pursuit_dora \
  -B build/modules/planner/local_planner/pure_pursuit_dora \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_PURE_PURSUIT_DORA_NODE=ON \
  -DBUILD_TESTING=ON \
  -DDORA_INCLUDE_DIR="$PWD/third_party/dora/include" \
  -DDORA_NODE_API_LIB="$PWD/third_party/dora/lib/libdora_node_api_c.a"
cmake --build build/modules/planner/local_planner/pure_pursuit_dora --parallel
ctest --test-dir build/modules/planner/local_planner/pure_pursuit_dora --output-on-failure
```

仅编译状态校验 core 测试时，改用独立构建目录并设置 `-DBUILD_PURE_PURSUIT_DORA_NODE=OFF -DBUILD_TESTING=ON`，无需 Dora include/lib。不要在同一构建目录混用 core-only 与节点构建结果。

控制回放还需要上述 G1 模块构建中的 `g1_control_replay_fixture` target。fixture 的 `--path` 模式提供同帧直线路径，`--sink` 模式记录命令和状态；它不调用 SDK 或底盘命令接口。

```bash
cmake --build build/modules/chassis/unitree_g1_dora_node \
  --target g1_control_replay_fixture --parallel
mkdir -p /tmp/g1-f033-control-evidence
dora run apps/g1_odometry_control_replay.yml --stop-after 2s \
  --env CONTROL_REPLAY_LOG_FILE=/tmp/g1-f033-control-evidence/control.jsonl
```

该图把原 G1 回放节点的 `Odometry/status` 接入真实 PP 的 `navigation_state/state_status`，PP 的 `cmd_vel/status` 仅送 sink。sink 记录每条消息的 `port`、`data` 与主机接收时间。Native C API 回归脚本及记录要求见 [测试入口](../tests/g1_odometry/README.md)。以上为复现命令，不是本次修复已经运行或通过的声明。

SDK2 接收入口为 `apps/g1_odometry.yml`，它引用 `config/sdk2.yaml`。其网卡名应为实际 NIC 名称，`sdk2.domain_id` 配置范围为 `0..232`。随附配置会被拒绝，直到部署者明确填入所需字段并确认接口语义。节点只接受 `--config FILE`，或在没有命令行参数时读取 `G1_ODOMETRY_CONFIG_FILE`。

## 验证证据

合成 JSONL 回放用于检查解析、数值映射、错误拒绝、时间规则和真实 Dora 节点之间的传输。`ReadReplaySample` 将其明确标记为 `synthetic_offline`；回放格式约定 gyro 已在 body/child 坐标系。这些输入不来自 G1 录制，不能证明目标 G1 固件上的服务实际可用，也不能证明机器人固件的坐标、时钟或运动学语义。

本项目测试入口为 [tests/g1_odometry/README.md](../tests/g1_odometry/README.md)。2026-12-01 的原始构建日志、输入输出与配置快照保留在本地，本次代码 PR 不包含这些原始记录，后续另行归档。该次验证使用合成输入，未开展真实 G1 验证。

可复现的接收证据命令（文件由下游记录节点写入）：

```bash
mkdir -p /tmp/g1-f033-evidence
dora run apps/g1_odometry_replay.yml --stop-after 2s \
  --env ODOMETRY_LOG_FILE=/tmp/g1-f033-evidence/received-odometry.jsonl
cat /tmp/g1-f033-evidence/received-odometry.jsonl
```

原始执行命令、配置、构建日志、接收 JSONL 和实际结论在本地 `tests/g1_odometry/g1-20261201T090804Z/raw/` 留存，本次代码 PR 不包含该目录。新的验证应使用新的记录目录，并保留失败结果；不能将资料整理计为重新运行。

## 数据流输入输出与配置索引

| 位置 | 接口或配置 | 用途 |
| --- | --- | --- |
| Dora 输入 | `tick: dora/timer/millis/50` | 在事件线程消费最新一条样本 |
| 节点输出 | `Odometry` | 现有扁平 OdomMessage：header、child_frame_id、pose、twist及metadata |
| 节点输出 | `status` | 等待、有效、无效、过期、EOF、停止状态及计数 |
| 下游输入 | `odometry_logger/Odometry`、`odometry_logger/status` | 解析并记录接收到的消息 |
| 回放配置 | `modules/chassis/unitree_g1_dora_node/config/replay.yaml` | 合成数据、body速度、g1_odom/g1_base、0.1s回放周期、0.5s超时 |
| SDK2配置 | `modules/chassis/unitree_g1_dora_node/config/sdk2.yaml` | 显式指定topic、网卡、domain、速度参考系；随附值尚未填写完整 |
| 数据流 | `apps/g1_odometry_replay.yml`、`apps/g1_odometry.yml` | 分别选择回放与 SDK2 输入 |
| 消费配置 | `modules/planner/local_planner/pure_pursuit_dora/config/odometry_guard.json` | PP 的父子帧、有效期及 scope 白名单 |
| 控制回放 | `apps/g1_odometry_control_replay.yml` | G1 合成回放 → 真实 PP → mock 命令/状态记录 |
| 测试 fixture | `g1_control_replay_fixture --path / --sink` | 同帧路径与 JSONL 记录；sink 使用 `CONTROL_REPLAY_LOG_FILE` |
| Native 回归 | `tests/g1_odometry/check_control_consumer.py` | 驱动实际 PP 二进制，检查状态失效、过期及恢复后的命令 |

节点配置入口为 `--config FILE`，未给命令行参数时读取 `G1_ODOMETRY_CONFIG_FILE`。`replay.file` 相对配置文件所在目录解析。

目录分工参照 [dorobot2 PR #20](https://github.com/dorobot-org/dorobot2/pull/20/changes)：产品说明沿用本仓库已有的 `doc/`，项目测试材料在 `tests/`。该示例另外通过 [pilot-1 PR #145](https://github.com/dorarobotics-dev/pilot-1/pull/145) 登记任务证据。当前只完成 DORA_NAV 项目内整理；按任务规则向 pilot-1 登记记录是后续独立的提交动作，尚未执行。
