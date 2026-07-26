# Sentry 建图导航工作区

本工作区提供 ROS 2 Humble 下的**建图（mapping）**与**已知地图导航（navigation）**双模式。当前交付以轻量二维仿真形成完整闭环；实机雷达链已接通，但真实底盘驱动和里程计尚未提供，因此不能把本版本当作实机导航安全认证。

## 架构

```text
Nav2 / teleop
      │ /cmd_vel
      ▼
planar_sim_node（仿真）或未来真实底盘
      ├── /odom + odom → base_footprint
      └── /lidar/points
                │
                ▼
pointcloud_to_laserscan → /scan
                ├── SLAM Toolbox → map → odom（mapping）
                └── AMCL → map → odom（navigation）
```

静态 TF 由 `robot_state_publisher` 发布：

```text
base_footprint → base_link → lidar_link
```

TF 所有权不能重复：mapping 由 SLAM Toolbox 发布 `map → odom`；navigation 由 AMCL 发布；仿真器或真实底盘发布 `odom → base_footprint`。

导航控制使用 Nav2 MPPI 的 `DiffDrive` 模型；当前采用 `batch_size=512`、20 个预测步、1 次迭代，并关闭轨迹可视化，以控制桌面机或嵌入式 CPU/内存开销。3D 点云 `/lidar/points` 只进入局部 `VoxelLayer` 做近场避障；`/scan` 仍由点云切片生成，供 SLAM Toolbox、AMCL 和地图匹配使用。

## 资源安全默认值

- 仿真最多运行 1200 秒，可用 `max_runtime_sec` 缩短；到期关闭整套 launch。
- 相机默认关闭，避免四路 1280×720 未压缩图像约 158 MB/s 的负载。
- 不自动录制 rosbag、不自动保存地图、不无限循环 PCAP。
- 点云 DDS 深度为 1；仿真点云 360 射线、5 Hz；Nav2 costmap 与规划频率已降低。
- `resource_guard.py` 每 2 秒检查磁盘、inode、可用内存和运行日志：
  - 空闲磁盘低于 15 GiB 告警、低于 10 GiB 关闭；
  - 可用内存连续 3 次低于 1 GiB 关闭；
  - inode 可用低于 5% 或本次运行日志达到 256 MiB 关闭。
- RoboSense 包装层默认只发布点云，原始包和 IMU 默认关闭；PCAP 默认单次播放。

## 依赖

系统需要 ROS 2 Humble、Nav2、SLAM Toolbox、Xacro，以及官方点云投影包。

```bash
sudo apt-get install --no-install-recommends ros-humble-pointcloud-to-laserscan
```

本次环境因 sudo 需要交互密码，未能将该包写入系统；测试时只把官方 deb 解压到 `/tmp` 临时 overlay。正式运行前必须执行上述安装。

## 构建

从 GitHub 克隆时请带上 RoboSense 驱动子模块：

```bash
git clone --recurse-submodules git@github.com:aleafofwutong/mapping_and_navigation.git
```

已有工作区可执行 `git submodule update --init --recursive`。

避免无界并行构建：

```bash
cd /home/aleafofwutong/sentry_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --parallel-workers 2 \
  --packages-select \
  sentry_interfaces sentry_hardware sentry_description \
  sentry_simulation sentry_gazebo sentry_navigation sentry_bringup
source install/setup.bash
```

如果切换到 `--symlink-install` 时遇到旧的 `ament_cmake_python` 目录冲突，只清理报错包对应的生成子目录后重建；不要删除源码或地图。

## Gazebo + RViz 可视化

系统保留两种互斥仿真后端：

- `simulator:=planar`：默认轻量后端，启动快、资源占用低。
- `simulator:=gazebo`：Classic Gazebo 物理和三维画面，可与 RViz 同时运行。

RViz 默认等待仿真模型和轮子 TF 就绪后再启动，并默认关闭局部 costmap 叠层。某些显卡会在主地图与 costmap 同时使用 RViz 的 8-bit 地图着色器时出现纹理采样器冲突，表现为画面逐渐发黄或消失；需要检查 costmap 时可在 RViz Displays 中手动启用 `Local Costmap`。

只查看 Gazebo 模型和 RViz：

```bash
ros2 launch sentry_gazebo visualize.launch.py \
  gazebo_gui:=true use_rviz:=true max_runtime_sec:=1200
```

Gazebo 建图并同时显示 RViz：

```bash
ros2 launch sentry_bringup bringup.launch.py \
  mode:=mapping platform:=sim simulator:=gazebo \
  gazebo_gui:=true use_rviz:=true max_runtime_sec:=1200
```

Gazebo 已知地图导航：

```bash
ros2 launch sentry_bringup bringup.launch.py \
  mode:=navigation platform:=sim simulator:=gazebo \
  gazebo_gui:=true use_rviz:=true \
  map:=/home/aleafofwutong/sentry_ws/src/sentry_navigation/maps/sim_room.yaml
```

无桌面或远程机器可设 `gazebo_gui:=false use_rviz:=false`。Gazebo 后端会发布 `/clock`、`/odom`、`odom → base_footprint` 和 `/lidar/points`；固定 link TF 仍由 robot_state_publisher 发布。不要同时运行 planar 和 Gazebo，以免重复发布里程计和点云。

## 演示视频

以下录屏展示当前 Gazebo、RViz 和 Nav2 导航流程。视频使用 Git LFS 管理，克隆后需要安装 Git LFS 才能取得完整文件。

- [导航演示 1（3 分 18 秒）](docs/demo/output.mp4)
- [导航演示 2（1 分 23 秒）](docs/demo/output2.mp4)
- [导航演示 3（3 分 26 秒）](docs/demo/output3.mp4)

## 建图模式

```bash
source /opt/ros/humble/setup.bash
source /home/aleafofwutong/sentry_ws/install/setup.bash
ros2 launch sentry_bringup bringup.launch.py \
  mode:=mapping platform:=sim use_rviz:=true max_runtime_sec:=1200
```

另开终端手动控制：

```bash
source /opt/ros/humble/setup.bash
source /home/aleafofwutong/sentry_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### 安全保存地图

保存工具拒绝路径穿越、覆盖现有文件和低于 10 GiB 的磁盘空间：

```bash
ros2 run sentry_navigation safe_save_map.py office_01 \
  --output-dir /home/aleafofwutong/sentry_ws/src/sentry_navigation/maps
```

地图不会定时保存，必须显式调用。

## 导航模式

仿真导航会自动向 AMCL 重试发布原点初始位姿；实机模式不会自动发布，必须在 RViz 中使用 **2D Pose Estimate**。

```bash
ros2 launch sentry_bringup bringup.launch.py \
  mode:=navigation platform:=sim use_rviz:=true \
  map:=/home/aleafofwutong/sentry_ws/src/sentry_navigation/maps/sim_room.yaml \
  max_runtime_sec:=1200
```

RViz 中使用 **Nav2 Goal** 工具发送单个目标，它调用 `/navigate_to_pose`。不要在 Navigation 2 面板没有添加 waypoint 时点击 **Start Navigate Through Poses**；空列表会被 Nav2 拒绝并进入恢复行为，看起来像“导航崩溃”。多点导航必须先在面板中添加至少两个 waypoint。命令经 velocity smoother 输出到 `/cmd_vel`，仿真器在 0.5 秒没有新命令时制动。

若 RViz 扫描不显示，先关闭重复 RViz 实例，再检查：

```bash
ros2 topic info -v /scan
```

`pointcloud_to_laserscan`、AMCL 和 local costmap 应使用 `BEST_EFFORT`；RViz 默认用 `/map_visualization` 的 MarkerArray 显示地图，并关闭 LaserScan、Odometry、TF 及 costmap 叠层，避免高频显示残留和部分显卡的地图着色器冲突，需要检查扫描时再手动启用 LaserScan。Gazebo 模式下自动初始位姿会等待仿真时钟与 `odom → base_footprint` TF，不应再出现 Unix 时间戳对 Gazebo秒数的 extrapolation。

## 真实雷达模式

```bash
ros2 launch sentry_bringup bringup.launch.py \
  mode:=mapping platform:=hardware use_rviz:=true
```

上线前必须修改：

- `src/sentry_hardware/config/params.yaml` 中主机网卡 IP、端口和雷达型号；
- Xacro 中底盘长宽高、雷达 xyz/rpy；
- 点云转扫描的高度窗口、量程和角度；
- Nav2 footprint、速度、加速度和安全距离。

PCAP 回放示例（默认不循环）：

```bash
ros2 launch sentry_hardware hardware.launch.py \
  msg_source:=3 pcap_path:=/absolute/path/sample.pcap pcap_repeat:=false
```

## 验证命令

```bash
colcon test --packages-select \
  sentry_simulation sentry_description sentry_navigation sentry_bringup
colcon test-result --verbose

ros2 topic hz /odom
ros2 topic hz /lidar/points
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo base_link lidar_link
```

## 场景资产一致性

地图、Gazebo world 和轻量 planar 场景均由同一个 [room_geometry.yaml](src/sentry_simulation/config/room_geometry.yaml) 生成。修改房间或障碍后执行：

```bash
/usr/bin/python3 src/sentry_simulation/scripts/generate_room_assets.py
/usr/bin/python3 src/sentry_simulation/scripts/generate_room_assets.py --check
```

不要单独手改 PGM/world/sim_world，否则 RViz规划地图会再次与 Gazebo碰撞不一致。

## 常见问题

- **找不到 `pointcloud_to_laserscan`**：安装 `ros-humble-pointcloud-to-laserscan` 后重新 source。
- **AMCL/全局 costmap 等待 `map` TF**：navigation 模式必须先设置初始位姿；仿真入口会自动设置，实机用 RViz 设置。
- **雷达没有数据**：检查 `host_address` 是否是本机接收网卡 IP、DIFOP/MSOP 端口和防火墙。
- **resource guard 主动关闭**：先检查 `df -h`、`df -i`、`free -h` 和 `runtime_logs/`，不要直接降低阈值掩盖资源问题。
- **需要录包**：只录白名单 topic，设持续时间、文件大小和缓存上限；不要同时录四路图像、原始雷达包和全量点云。

## 实机尚未完成

- 真实 `/cmd_vel` 底盘执行器与急停；
- 编码器/轮速里程计及真实 `odom → base_footprint`；
- 底盘运动学与硬件速度/制动限制；
- 实测 footprint、雷达六自由度外参及盲区；
- IMU 时间同步、轴向、噪声/协方差和融合；
- 实机 AMCL 精度、动态避障和断连恢复测试。

在上述项目完成前，只能将 hardware 模式用于传感器与建图联调，不能用于无人值守运动。
