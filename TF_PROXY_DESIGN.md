# 通用 TF 工具与可选代理方案

## 默认用法

```bash
ros2 launch tf_visual_tools tf_publisher.launch.py
```

默认启动 `tf_publisher_node` 和带 `boonray.rviz` 的 RViz。普通模式以 50 Hz 发布启用的调整值，不接管、不停止、不修改车辆原发布器。Add / Remove、Manipulate 和 Save / Load 均可独立使用，无需代理或接管脚本。

普通模式不能用来调整已有的 TF tree：原发布器仍在写同样的帧，TF2 对同一
`parent/child` 只保留先到的那条边。要微调已有 tree 必须用下面的代理模式。

## 普通模式与代理模式对比

| 方面        | 普通模式                     | 代理模式                                         |
| ----------- | ---------------------------- | ------------------------------------------------ |
| 启动        | `tf_publisher.launch.py`   | `tf_publisher_takeover.launch.py`              |
| 主要用途    | 新建、演示和操纵自己的 TF    | 微调一棵已经存在的 TF tree                       |
| 发布话题    | 只发布 `/tf`，50 Hz        | 独占 `/tf` 和 `/tf_static`                   |
| 原始 tree   | 不读取、不缓存               | 从 `_original` 话题读取并缓存整棵树            |
| Static 语义 | 启用的 TF 也周期发到 `/tf` | 保持 static，变化时写 `/tf_static`             |
| 取消调整    | 删除自己创建的 TF            | 恢复该边的缓存原始值                             |
| 快照        | 保存自己创建的 TF            | 保存整棵树的原始值、生效值、类型和 modified 标志 |
| 操作和风险  | 简单，不停止或修改原发布器   | 需要正确重定向源并处理发布者冲突                 |

普通模式的优点是启动简单、适合新建坐标系和交互式标记，不干预其他节点；
缺点是原发布器继续写同名边时，插件值不能可靠地取代它，也没有可恢复的
原始缓存。代理模式的优点是只覆盖选中的边、保持原始 static/dynamic 类型、
可恢复原值且下游订阅无需修改；代价是启动顺序、源话题和 ROS 域都要配置正确。

普通模式的 **Enable publishing** 只启用插件内的 TF，**不等于接管原始 tree**。
代理可以读取并微调已发现的直接边，但不能凭自身停止车辆 bring-up 已经启动的
外部发布器；真实车辆接管仍需后文的隔离脚本。

选择建议：新建 TF、学习工具或简单演示用普通模式；本地已有 tree 的标定用
代理模式；真车外部发布器使用代理加运行时接管脚本。

## 代理模式快速上手

两个终端。第一条启动代理和 RViz：

```bash
ros2 launch tf_visual_tools tf_publisher_takeover.launch.py
```

`tf_source_launch` 默认是 `none`，即不在这里启动任何 TF 源，启动日志会打印
第二条命令。演示静态树：

```bash
ros2 launch tf_visual_tools airy_static_tree.launch.py \
  tf_static_topic:=/tf_static_original
```

演示动态树（二选一，不要同时启动）：

```bash
ros2 launch tf_visual_tools airy_dynamic_tree.launch.py \
  tf_topic:=/tf_original
```

**topic 参数必须带。** 两个 tree launch 默认发布真实的 `/tf`、`/tf_static`；
不带参数就会与代理冲突，表现为 `/tf_static` 有两个发布者而代理在
`/tf_static_original` 上收不到任何数据。想回到一条命令启动静态树，用
`tf_source_launch:=airy_static_tree.launch.py`。

## Airy 演示树：两个 launch 与两个发布节点

这里不是四种模式，而是两组“launch 配置 + 实际发布节点”：

| 文件                                     | 角色                    | 行为                                                                           |
| ---------------------------------------- | ----------------------- | ------------------------------------------------------------------------------ |
| `launch/airy_static_tree.launch.py`    | 静态树的启动配置        | 启动静态节点并传入四条边和 topic 参数                                          |
| `launch/airy_dynamic_tree.launch.py`   | 动态树的启动配置        | 启动动态节点并传入四条边、topic 和周期参数                                     |
| `scripts/airy_static_tf_publisher.py`  | 真正的 static 发布节点  | 四条边合并为一条消息，以 transient-local QoS 发到 `/tf_static`，启动时发一次 |
| `scripts/airy_dynamic_tf_publisher.py` | 真正的 dynamic 发布节点 | 默认每 0.02 秒刷新时间戳，以 50 Hz 发到 `/tf`                                |

两组发布的演示树和默认数值相同：

```text
map -> odom -> base_link -> imu_link -> rslidar
```

区别是 **TF 类型和发布语义，不是外参数值**。static 适合固定外参，后加入的
RViz 也能收到保留消息；dynamic 用于测试周期转发和时间戳更新。两组会发布
相同的四条边，所以不要同时启动，否则是在制造同名边的竞争，不是互补。

### 直接使用发布节点

两个 Python 节点本身就是完整实现，不是只能由 launch 调用，也不能用
`ros2 launch` 直接启动。跳过 launch 时可以用 `ros2 run`：

```bash
# 独立使用，直接发布正式 static TF
ros2 run tf_visual_tools airy_static_tf_publisher.py

# 配合代理，源必须改发 /tf_static_original
ros2 run tf_visual_tools airy_static_tf_publisher.py \
  --ros-args -p tf_static_topic:=/tf_static_original

# 独立使用，直接发布正式 dynamic TF
ros2 run tf_visual_tools airy_dynamic_tf_publisher.py

# 配合代理，源必须改发 /tf_original
ros2 run tf_visual_tools airy_dynamic_tf_publisher.py \
  --ros-args -p tf_topic:=/tf_original
```

两个演示 launch 的 `use_sim_time` 默认都是 `false`，实时使用时不用额外传入；
节点本身不声明这个参数，只有确实使用 `/clock` 的自定义节点才需要配置它。

launch 与 `ros2 run` 的取舍：launch 更短、集中保存演示参数，适合重复启动；
直接运行节点更明确，适合调试节点本身。两种方式发布的 TF 没有区别，目录名
也不影响发布能力。`CMakeLists.txt` 必须把两个脚本安装到包的 `lib/` 目录，
`ros2 run` 才能找到它们。

这两个实现使用普通 `rclpy` publisher，而不是 `tf2_ros` broadcaster。ROS 2
没有规定必须使用 broadcaster 类：static/dynamic 的区别是话题、QoS 和发布方式，
消息类型都是 `tf2_msgs/TFMessage`。普通 publisher 允许通过参数修改话题名，
正好满足代理的 `_original` 重定向；两个 broadcaster 类则硬编码正式话题名。

**无论选 launch 还是直接运行节点，代理模式下的话题重定向都不能省。** 源与
代理同时写正式 `/tf` 或 `/tf_static`，就会产生冲突。

调整时在 **Manipulate** 页导入**直接边**：父帧填 `from:`，子帧填 `to:`。
`base_link` 到 `rslidar` 是经由 `imu_link` 组合出来的间接变换，面板会用
`This is a composed transform` 拒绝它。此时应调整 `imu_link -> rslidar`，或
`base_link -> imu_link`。GUI 用 `tf2::BufferCore::_getParent` 查询真实直接父帧，
不再依赖 `lookupTransform` 的返回值判断——后者对间接变换同样返回
`header.frame_id == parent`，因此原来的判断恒为假。

普通模式的 **Enable publishing** 按钮不等于接管；接管是
`manage_existing_tf` 代理，由上面的 launch 文件负责。

验证生效值：

```bash
ros2 run tf2_ros tf2_echo imu_link rslidar
ros2 topic info /tf_static    # publisher count 必须为 1
```

## 目标

不修改原车发布源码或 launch 文件，通过运行时接管让插件读取全部 TF，在 RViz 中选择并微调任意 TF，再统一对外发布。

未调整的 TF 保持原值，调整后的 TF 使用插件值，取消调整后恢复原值。本方案不绑定车辆、传感器或固定 TF 名称。

## 数据流

```text
原动态发布器 ──> /tf_original        ──┐
                                      ├─> 插件统一处理 ──> /tf、/tf_static
原静态发布器 ──> /tf_static_original ──┘
```

最终 `/tf` 和 `/tf_static` 只能由插件代理发布。其他订阅节点继续使用正式 topic，无需修改。

## 统一处理

Dynamic 和 static 共用以下逻辑：

1. 从原始 topic 读取并缓存全部 TF，按 `parent -> child` 标识。
2. GUI 可导入任意已发现的 TF，不限制传感器或 child frame。
3. 未启用调整：转发该 TF 的缓存原始值。Dynamic 在转发/恢复时刷新时间戳，Static 保留原时间戳。
4. 启用调整：该 TF 使用插件值，其他 TF 仍使用原值。
5. Disable：恢复该 TF 的原始值。
6. 保存、加载、导出、接管和退出恢复使用同一套流程。
7. 不自动保存或写入车辆标定配置。

## 必要的发布差异

统一操作逻辑，但不混淆 ROS 2 的 TF 类型：

| 原始类型 | 输出           | 发布语义                                                            |
| -------- | -------------- | ------------------------------------------------------------------- |
| Dynamic  | `/tf`        | 以 50 Hz 发布当前缓存：已调整条目使用覆盖值，未调整条目使用缓存原值 |
| Static   | `/tf_static` | 使用 transient-local QoS；值变化时发布，不周期重发                  |

TF 不得从 static 转为 dynamic，也不得从 dynamic 转为 static。输出保留原 parent、child 和 static/dynamic 类型。Dynamic 使用新的发布时间，避免停用覆盖后旧时间戳继续压过原值；Static 保留原时间戳。

## 完整 TF Tree 保存与加载

保存必须包含当前发现的**完整 TF tree**，不能只保存被修改的 TF。

- 每条 TF 保存 parent、child、dynamic/static 类型、原始值、当前生效值及是否被修改。
- 平移和四元数均完整保存，避免欧拉角转换引入额外误差。
- 未修改的 TF 加载后使用当前缓存原始值；已修改的 TF 经用户确认后自动启用保存的调整值。
- 加载的文件作为完整快照，与原始发布器共同接管时必须逐条校验；出现缺失或重复 TF 时明确提示，不静默丢弃。
- Dynamic TF 的历史时间戳不作为固定值反复重发；加载后重新生成发布时间。Static TF 保留其 static 语义。
- 保存文件不自动覆盖原车配置。保存快照与写回车辆标定是两个独立操作。

## 运行时接管

1. 读取原发布节点的实际参数和 TF，保存恢复基线。
2. 使用原可执行文件和参数启动隔离发布器，仅在启动命令中 remap：
   - `/tf` -> `/tf_original`
   - `/tf_static` -> `/tf_static_original`
3. 验证隔离发布器的参数和实际 TF 与基线一致。
4. 启动插件代理（初始关闭转发），确认原发布器与隔离发布器拓扑后停止旧发布进程。
5. 确认正式 topic 仅由代理发布、隔离 topic 仍由指定隔离节点发布，再启用转发。
6. 不停止整套车辆 launch；不修改原源码或原 launch 文件。

接管改变的是运行时进程和启动参数，而不是原车代码。

## 同一 ROS 域内的其他发布者

代理只能重定向由它自己启动的发布者。若同一 `ROS_DOMAIN_ID` 上还有别的进程（同一台机器的另一个终端，或另一台机器上的整套 stack）也在发布 `/tf` 或 `/tf_static`，TF2 对同一 `parent/child` 只保留先到的那条边，代理的覆盖值会被静默丢弃——表现为"GUI 改了但 RViz 没反应"。

典型症状：`ros2 topic info /tf_static` 的发布者数量大于 1；`ros2 node list` 出现 `there are nodes in the graph that share an exact name`。

代理启动 3 秒后会自检一次，发现同名话题上有其他发布者就打印 WARN
`Other nodes also advertise ...` 并点名节点。这只是提示：已停止但未退干净的
进程在 DDS 上仍留有端点，也会触发它，而此时它抢不走任何帧。看到告警先用
`ros2 topic echo` 确认对方是否真的还在发数据，再按以下顺序处理：

1. 停掉多余的那份发布器（确认它确实不属于当前标定会话后再停）。
2. 或者给整个标定会话指定独立域：`ros2 launch tf_visual_tools tf_publisher_takeover.launch.py domain_id:=42`，RViz 也用 `ROS_DOMAIN_ID=42` 启动。`domain_id` 默认 `inherit`，即沿用当前环境。

隔离域下代理与源是唯一发布者，覆盖立即生效。注意此时其他终端必须显式 `export ROS_DOMAIN_ID=42` 才能看到这些话题。

## 退出与恢复

1. 停止插件代理和隔离发布器；任一停止失败则禁止启动原发布器并明确报警。
2. 使用原参数、原节点名及原 topic 恢复原发布进程。
3. 先验证正式 TF 仅由原节点发布，再等待完整基线 TF 集合并验证参数。
4. 恢复失败时明确报警，不得启动重复发布器。

## 实现范围

- 扩展现有通用代理和运行时接管脚本，支持 dynamic/static 全部 TF。
- GUI 沿用统一操作，不添加特定车辆或传感器的分支。
- 不依赖固定车辆 broadcaster 或额外初始 TF 文件方案；保留用户已有的独立 launch 文件。
- 保持单一对外发布源，禁止原发布器绕过代理写正式 topic。

## 车辆侧操作约束

接管只针对明确选定的一个 TF 发布进程，不停止 `vehicle_launch.py`，不修改车辆源码或 launch 文件。实际接管前必须停车，并确认原节点的父进程不会自动重启它。

先运行只读预检，检查节点、可执行文件、原 cwd、参数文件和 TF 基线：

```bash
bash scripts/isolate_static_tf_publisher.sh --check \
  --node /perception/preprocess/static_tf_publisher \
  --executable /path/to/static_tf_publisher \
  --backup-dir "$HOME/calibration_backup"
```

只有确认进程身份、原工作目录、参数文件、正式 TF 类型和观察窗口后才可进入接管。`--observe-seconds` 默认 30 秒；低频 TF 应增大该窗口并人工核对完整基线，脚本无法发现观察期间从未发布的 TF。

接管需显式 `--require-stationary` 和 `--confirm-no-respawn`，按提示确认后执行。接管脚本必须在前台运行，使用 **Ctrl-C** 恢复，不能使用 Ctrl-Z 挂起、直接关闭终端或另开重复代理。恢复会验证原节点、参数和基线 TF；显示 `RESTORE BLOCKED` 或 `RESTORE NOT VERIFIED` 时不得移动车辆或启动另一份发布器。

脚本保留原 argv 的应用参数、ROS `--` 分隔符、cwd 和通信环境。原参数 YAML 与命令行覆盖按 Humble 实际规则解析，以原节点有效参数服务校正，再合并为一份绝对路径的 resolved YAML；隔离与恢复进程用该 YAML 替代原参数文件和 `-p`，不重复应用覆盖。若原节点使用参数服务无法表示的动态配置或观察不到全部 TF，不应自动接管。
