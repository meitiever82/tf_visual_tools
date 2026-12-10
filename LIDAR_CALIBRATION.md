# 1163 三雷达 TF 微调

## 安全边界

- 仅在车辆静止、有人看护时接管；先运行 `--check`，不修改节点。
- 不要同时让原发布器和普通 `tf_publisher_node` 发布同名 TF。
- `/tf_static` 中的 LiDAR 外参是最终持久缓存。本接管器会同步更新该缓存。
- TF 接管不修改 `bevfusion`、`boonray_lidar_calibrate` 等节点自己读取的六参数外参。
  所以先用原始点云在 RViz 中调整；最终生效需同步相应节点配置并重启动相关节点。
- 默认不自动写车辆标定配置。保存后先检查，再由现场负责人决定是否替换。

## 路径

```bash
ROOT=/home/nvidia/Desktop/robotruck/slotA/test_install20260924_2.1
source /opt/ros/humble/setup.bash
source "$ROOT/install/setup.bash"
source "$ROOT/install_calibration/setup.bash"
```

原始发布器的基线保存在 `config/shitoumei-1163-original.yaml`。接管脚本每次
也会保存一个带时间戳的完整有效参数、实际 TF 和原进程命令行备份。

## 1. 只读导入

保持车辆节点和原 `tf_publisher` 不变。启动一个新的 RViz，其中不启动发布节点：

```bash
ros2 launch tf_visual_tools lidar_calibration.launch.py \
  start_publisher:=false \
  rviz_config:="$ROOT/install_calibration/tf_visual_tools/share/tf_visual_tools/launch/shitoumei_1163.rviz"
```

进入 **Manipulate** 页，点 **Load 3 LiDARs (read only)**。此时可查看、修改
六个数值但不会发送给 TF 发布器。不要点击 Enable publishing。
`start_publisher` 默认是 `false`；现场接管时不要设为 `true`。

建议小步长：平移 `0.005 m`，姿态 `0.1 deg`。界面顺序为
`x y z roll pitch yaw`，角度为度。

## 2. 接管（需要现场明确确认）

关闭旧 RViz 和旧 `tf_publisher`（例如旧 `tf_publisher.launch.py` 的启动终端）。
不要停止整个 `vehicle_launch.py`。另开终端：

```bash
"$ROOT/install_calibration/tf_visual_tools/lib/tf_visual_tools/isolate_static_tf_publisher.sh" --check
"$ROOT/install_calibration/tf_visual_tools/lib/tf_visual_tools/isolate_static_tf_publisher.sh" --take-over
```

第二条命令会短暂停止 `/perception/preprocess/static_tf_publisher`，原节点以
`static_tf_publisher_original` 在 `/tf_original`、`/tf_static_original` 继续运行。
代理保留其他 TF，LiDAR 只在启用后覆盖。不要在这一步启动普通 tf_publisher。
接管前先比较隔离发布器的完整有效参数和三条实际 TF；不一致就不会停止原节点。
原节点先尝试 SIGINT，超时后只对已核对可执行文件和 ROS 域的精确 PID 尝试 SIGTERM。
如果原节点仍未停止，清理替代节点并退出，不启动重复发布器。看到
`Calibration proxy active` 才表示原节点已停止、可以开始校准。

然后在另一终端用 `start_publisher:=false` 启动隔离校准 RViz（不要使用默认 true，
否则会有第二个代理）。接管成功后导入三条 TF，确认每条**只读状态**及数值。
逐条点击 **Enable publishing**，在弹窗中确认。选中的条目才会生效，禁用恢复原值。
平移步长 `0.005 m`，角度步长 `0.1 deg`，可在输入框调整。

`Ctrl-C` 停止接管并恢复原发布器；恢复脚本比较有效参数和三条 TF 的实际数值。
若出现 `RESTORE NOT VERIFIED`，不得移动车辆。恢复脚本保留原节点名、命名空间、
QoS 和全部参数，但原节点现在由接管脚本管理，而不是原 launch 管理。
**结束标定后必须先确认恢复成功，停止独立恢复进程，再从现场终端正常启动原
`vehicle_launch.py`，使节点重新纳入车辆 launch 管理。** 不要让两个发布器同时运行。

## 3. 保存

在 **Save / Load** 页保存为 `.tf` 文件，然后转换六参数：

```bash
python3 "$ROOT/install_calibration/tf_visual_tools/lib/tf_visual_tools/save_lidar_calibration.py" tuned.tf \
  --baseline "$ROOT/install_calibration/tf_visual_tools/share/tf_visual_tools/config/shitoumei-1163-original.yaml" \
  --output "$ROOT/calibration_backup/shitoumei-1163-calibrated.yaml"
```

输出顺序为车辆使用的 `roll pitch yaw x y z`，不是 RViz 的 `x y z roll pitch yaw`。
GUI 和车辆参数采用不同欧拉角乘法顺序。导出器使用旋转矩阵转换并验证等价性；
两者角度字符串不应直接逐项比较。

导出文件不会自动应用。应用前另存原始 YAML，备份
`static_tf_publisher`、`perception_common` 和 bootloader 参数文件，检查实际加载顺序。
只有停车并由现场负责人批准后才修改、重启相关节点；同时记录精确恢复命令。

## 验证

```bash
ros2 topic info /tf
ros2 topic info /tf_static
ros2 run tf2_ros tf2_echo base_link top_lidar_frame
ros2 run tf2_ros tf2_echo base_link left_lidar_frame
ros2 run tf2_ros tf2_echo base_link right_lidar_frame
```

比较重叠区域的平面边缘、立柱和地面。车辆运动或点云时间不同步时不能据此判定外参。
