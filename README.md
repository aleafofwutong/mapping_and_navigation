# Sentry 建图导航工作区

本工作区提供 ROS 2 Humble 下的**建图（mapping）**与**已知地图导航（navigation）**双模式。当前交付以轻量平面运动仿真和三维激光雷达感知形成完整闭环；实机雷达链已接通，但真实底盘驱动和里程计尚未提供，因此不能把本版本当作实机导航安全认证。

项目后续开发已迁移到 `CyanTempest/ATEC-mapping_navigation`。本仓库保留现有 X30 基线和历史演示，新增资料通过独立分支合入，不会强制覆盖旧版本；A2、Gemini 336L、视觉定位和拾取准备位导航的后续实现应在新仓库中继续评审与集成。

## 架构

```text
Nav2 / teleop
      │ /cmd_vel
      ├── physical_walk（可选 Lite3）→ X30 12 个腿关节（Gazebo）
      ▼
planar_sim_node / Gazebo 四足接触 / 未来真实底盘
      ├── /odom + odom → base_footprint
      └── 3D LiDAR → /lidar/points (PointCloud2)
                         ├── VoxelLayer（三维近场避障）
                         └── pointcloud_to_laserscan → /scan
                                      ├── SLAM Toolbox（mapping）
                                      └── AMCL（navigation）
```

模型 TF 由 `robot_state_publisher` 发布；Gazebo 中四条腿的关节角来自 `/joint_states`：

```text
base_footprint → base_link
                 ├── lidar_link
                 ├── FL_HIP → FL_THIGH → FL_SHANK → FL_FOOT
                 ├── FR_HIP → FR_THIGH → FR_SHANK → FR_FOOT
                 ├── HL_HIP → HL_THIGH → HL_SHANK → HL_FOOT
                 └── HR_HIP → HR_THIGH → HR_SHANK → HR_FOOT
```

TF 所有权不能重复：mapping 由 SLAM Toolbox 发布 `map → odom`；navigation 由 AMCL 发布；仿真器或真实底盘发布 `odom → base_footprint`。

导航控制使用 Nav2 MPPI 的 `DiffDrive` 模型；当前采用 `batch_size=512`、20 个预测步、1 次迭代，并关闭轨迹可视化，以控制桌面机或嵌入式 CPU/内存开销。3D 点云 `/lidar/points` 只进入局部 `VoxelLayer` 做近场避障；`/scan` 仍由点云切片生成，供 SLAM Toolbox、AMCL 和地图匹配使用。

## 资源安全默认值

- 仿真最多运行 1200 秒，可用 `max_runtime_sec` 缩短；到期关闭整套 launch。
- 相机默认关闭，避免四路 1280×720 未压缩图像约 158 MB/s 的负载。
- 不自动录制 rosbag、不自动保存地图、不无限循环 PCAP。
- 点云 DDS 深度为 1；仿真雷达默认 240×12 线、垂直视场 -15°~15°、4 Hz；Nav2 costmap 与规划频率已降低。
- `resource_guard.py` 每 2 秒检查磁盘、inode、可用内存和运行日志：
  - 空闲磁盘低于 15 GiB 告警、低于 10 GiB 关闭；
  - 可用内存连续 3 次低于 1 GiB 关闭；
  - inode 可用低于 5% 或本次运行日志达到 256 MiB 关闭。
- RoboSense 包装层默认只发布点云，原始包和 IMU 默认关闭；PCAP 默认单次播放。

## 依赖

系统需要 ROS 2 Humble、Nav2、SLAM Toolbox、Xacro，以及ROS官方点云投影包。

```bash
sudo apt-get install --no-install-recommends \
  ros-humble-pointcloud-to-laserscan \
  ros-humble-gazebo-ros2-control \
  ros-humble-ros2-controllers
```

以上依赖在当前测试环境已安装；新机器构建前需要执行上述安装。

## 构建

从 GitHub 克隆时请带上 RoboSense 驱动子模块：

```bash
git clone --recurse-submodules git@github.com:CyanTempest/ATEC-mapping_navigation.git
```

已有工作区可执行 `git submodule update --init --recursive`。

避免无界并行构建：

```bash
cd /home/aleafofwutong/sentry_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --parallel-workers 2 \
  --packages-select \
  sentry_interfaces sentry_hardware sentry_description \
  sentry_simulation sentry_quadruped_control sentry_gazebo \
  sentry_navigation sentry_bringup
source install/setup.bash
```

如果切换到 `--symlink-install` 时遇到旧的 `ament_cmake_python` 目录冲突，只清理报错包对应的生成子目录后重建；不要删除源码或地图。

## Gazebo + RViz 可视化

系统保留两种互斥仿真后端：

- `simulator:=gazebo`：默认后端，启用 Classic Gazebo 物理、三维画面和四足步态。
- `simulator:=planar`：轻量后端，启动快、资源占用低，但 X30 四条腿固定不动。

默认机器人外观已替换为 Deep Robotics X30，原始文件保留在 `src/sentry_description/urdf/X30.urdf`，导航适配模型位于 `x30_body.xacro`。Gazebo 中 12 个腿关节由 `sentry_quadruped_control` 驱动：默认 `physical_walk` 模式根据 `/cmd_vel` 生成 75% 支撑相的四拍足端轨迹，步幅按每条腿的局部速度乘支撑相时间计算，用带 HipX 的 X30 三维逆运动学得到关节角，并用 IMU 航向保持抑制直行偏航。节点包含 2 秒站立过渡、起停速度渐变、命令/传感器超时、关节限位和速率限制。

Gazebo 模型没有隐藏轮或差速驱动插件。由于当前 X30 碰撞体和惯量是联调模型，足端接触产生的水平冲量不足以提供可重复的导航运动，因此 Gazebo 专用插件会锁定根部高度、横滚/俯仰和无命令时的平面位姿；收到新鲜 `/cmd_vel` 后按机体速度积分 `x/y/yaw`，腿部仍由 `physical_walk` 生成并执行，作为可视化和关节控制闭环。该平面运动辅助只适用于仿真，不能用于真实 X30。仿真通过 Gazebo 真值位姿发布 `/ground_truth/odom`，再转换为 Nav2 使用的 `/odom` 和 `odom -> base_footprint`。Lite3 ONNX 权重不是按 X30 质量、惯量和腿长重新训练的策略，因此默认不叠加策略残差，也不能未经真机动力学和安全验证直接部署到 X30。

两个仿真后端都发布三维点云 `/lidar/points`。轻量后端输出 12×240 的有组织点云，并对地面、墙体和立方体障碍物执行三维射线求交；Gazebo 后端使用相同的扫描规格，但会压缩掉无回波射线，因此消息可能是 `height=1` 的非组织点云。SLAM Toolbox 和 AMCL 仍要求二维 `LaserScan`，所以系统只从雷达中心高度附近切片生成兼容话题 `/scan`，原始三维点云不会被替换或降维。

默认规格相较 360×16、5 Hz 将点吞吐量降低约 60%。Gazebo 默认不绘制传感器射线，但 RViz 仍显示按高度着色的三维点云。需要进一步降低负载时，可在启动命令后追加：

```bash
lidar_horizontal_samples:=180 lidar_vertical_samples:=8 lidar_rate_hz:=3.0
```

该低负载档位会把水平角分辨率降低到约 2°，动态障碍更新周期增加到约 333 ms；地图边缘会略粗，远处细小障碍物的漏检概率也会提高，不建议实机高速运行时直接沿用。

RViz 默认等待仿真模型和里程计 TF 就绪后再启动，并默认关闭局部 costmap 叠层。某些显卡会在主地图与 costmap 同时使用 RViz 的 8-bit 地图着色器时出现纹理采样器冲突，表现为画面逐渐发黄或消失；需要检查 costmap 时可在 RViz Displays 中手动启用 `Local Costmap`。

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

默认使用 `quadruped_control_mode:=physical_walk`，策略残差为 0。可设为 `hybrid_trot` 试验 Lite3 残差、设为 `trot` 使用旧状态名运行确定性步态，或设为 `lite3` 对比原始直连策略；只让 X30 保持站姿时追加 `quadruped_policy_enabled:=false`。运行后可检查：

```bash
ros2 topic echo /quadruped_controller/status --once
ros2 control list_controllers
```

运动时正常状态应为 `physical_walk_active`，静止时为 `standing_ready`；`joint_state_broadcaster` 和 `x30_leg_controller` 应为 `active`。

无桌面或远程机器可设 `gazebo_gui:=false use_rviz:=false`。Gazebo 后端会发布 `/clock`、`/odom`、`odom → base_footprint` 和 `/lidar/points`；固定 link TF 仍由 robot_state_publisher 发布。不要同时运行 planar 和 Gazebo，以免重复发布里程计和点云。

## 演示视频

最新的 27.5 秒录屏展示 A2 + Gemini 336L 在 Gazebo 中完成地面塑料瓶检测、RGB-D 大致定位、闭环短距停靠并进入 `pickup_pose_ready`。该录屏对应后续联调版本；本仓库的可运行代码基线仍为 X30。

[![A2 + Gemini 336L 物品检测、停靠与拾取准备位演示](artifacts/object_perception/object_pickup_ready_30deg_final.png)](artifacts/object_perception/object_pickup_ready_30deg.mp4)

- [打开或下载最新 MP4 演示（27.5 秒，640 x 400，10 FPS）](artifacts/object_perception/object_pickup_ready_30deg.mp4)

以下历史录屏展示 X30 基线的 Gazebo、RViz 和 Nav2 导航流程。三个长视频继续使用 Git LFS 管理，克隆后需要安装 Git LFS 才能取得完整文件。

- [导航演示 1（3 分 18 秒）](docs/demo/output.mp4)
- [导航演示 2（1 分 23 秒）](docs/demo/output2.mp4)
- [导航演示 3（3 分 26 秒）](docs/demo/output3.mp4)

## 物品 STL 资产

三个用户提供的原始二进制 STL 已按英文文件名归档，几何内容未重建或简化。模型单位为毫米；在 URDF/Gazebo 中作为视觉网格使用时应设置 `scale="0.001 0.001 0.001"`，以米为单位得到下表尺寸。碰撞几何建议另用同量级的低面数圆柱或盒体，避免直接用高面数三角网格拖慢物理仿真。

| 类别 | 仓库路径 | STL 包围盒（毫米） | SHA-256 |
| --- | --- | ---: | --- |
| 塑料瓶 | [`plastic_bottle.stl`](src/sentry_gazebo/meshes/litter/plastic_bottle.stl) | 50.997 x 50 x 85 | `2579ed4ca509b901a4338ffd9823412094fcfbdd3538c1d0c8a5175f4301de2f` |
| 西瓜皮 | [`watermelon_rind.stl`](src/sentry_gazebo/meshes/litter/watermelon_rind.stl) | 38.305 x 86.224 x 26.838 | `7b4c127145d109f1bdfd3b0372f1efd5748a81f25de01184392c26a01e8419f3` |
| 易拉罐 | [`aluminum_can.stl`](src/sentry_gazebo/meshes/litter/aluminum_can.stl) | 66 x 66 x 115 | `562375aa0ae060d400b7f2ebcd37f37c236342c0a0b6e84075e63817aa2246a2` |

## 建图模式

```bash
source /opt/ros/humble/setup.bash
source /home/aleafofwutong/sentry_ws/install/setup.bash
ros2 launch sentry_bringup bringup.launch.py \
  mode:=mapping platform:=sim simulator:=gazebo \
  gazebo_gui:=true use_rviz:=true max_runtime_sec:=1200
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
  mode:=navigation platform:=sim simulator:=gazebo \
  gazebo_gui:=true use_rviz:=true \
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
- X30 躯干高度、雷达 xyz/rpy 和实际站姿；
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
ros2 topic echo /lidar/points --once --field height
ros2 topic echo /lidar/points --once --field width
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
- X30 关节状态、步态控制器、足端接触和机身状态估计；
- 编码器/轮速里程计及真实 `odom → base_footprint`；
- 底盘运动学与硬件速度/制动限制；
- 实测 footprint、雷达六自由度外参及盲区；
- IMU 时间同步、轴向、噪声/协方差和融合；
- 实机 AMCL 精度、动态避障和断连恢复测试。

在上述项目完成前，只能将 hardware 模式用于传感器与建图联调，不能用于无人值守运动。

## 启动命令

```bash
ros2 launch sentry_bringup bringup.launch.py   mode:=navigation platform:=sim simulator:=gazebo   disk_warning_gib:=8.0 disk_stop_gib:=5.0
```
