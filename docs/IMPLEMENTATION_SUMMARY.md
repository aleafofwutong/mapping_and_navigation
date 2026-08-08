# 建图导航实施总结

日期：2026-07-22

## 交付内容

- 新增轻量平面运动闭环仿真包 `sentry_simulation`：消费 `/cmd_vel`，发布 `/odom`、TF 和随位姿变化的三维点云；包含三维射线求交、碰撞检测、命令超时和有限运行时长。
- 将机器人描述替换为 X30 躯干、四条完整腿链和雷达的参数化 Xacro，并以 `base_footprint` 作为导航根坐标系。
- 接入官方 `pointcloud_to_laserscan`、SLAM Toolbox、map saver、map_server、AMCL 与 Nav2。
- 提供 10 m × 8 m、0.05 m 分辨率的参考地图（200 × 160）。
- 提供 mapping/navigation、sim/hardware 统一入口和 RViz 配置。
- 新增安全地图保存工具，拒绝覆盖、路径穿越和低磁盘空间。
- 新增资源守护，默认关闭相机、录包、原始雷达包和 IMU。
- 加固 RoboSense 包装层：小型有界对象池、丢帧计数、原子退出、可取消 packet executor、参数校验、单次 PCAP、安全 PointCloud2 上限。

## 资源结果

| 项目 | 开始 | 完成 |
|---|---:|---:|
| 根分区可用 | 34 GiB | 34 GiB |
| inode 使用率 | 12% | 12% |
| 工作区大小 | 55 MiB | 162 MiB |
| 本次 runtime_logs | 小于 1 MiB（未达到 guard 阈值） | 小于 1 MiB |

工作区增长主要来自新增源码、地图及选择性 RelWithDebInfo 构建产物，没有生成 rosbag、PCAP 或周期地图文件。系统安装的 `pointcloud_to_laserscan` 预计约 1.5 MiB；因 sudo 需要交互密码，本次未写入 `/opt/ros`，只用官方 deb 的 `/tmp` 临时 overlay 完成集成测试。

## 验证结果

### 已通过

- 选择性构建：`sentry_interfaces`、`sentry_hardware`、`sentry_description`、`sentry_simulation`、`sentry_navigation`、`sentry_bringup`。
- Xacro/URDF：成功解析，根 link 为 `base_footprint`，包含 `base_link → lidar_link` 和四条 X30 腿链。
- 仿真单元测试：5 个 GTest 全部通过（角度归一、二维/三维射线相交、速度逼近、碰撞拒绝）。
- 汇总测试：10 tests，0 errors，0 failures，0 skipped。
- 参考 PGM：P5、200 × 160、32000 像素；map_server 成功创建并读取 YAML/PGM。
- mapping headless：仿真、robot_state_publisher、点云投影、SLAM Toolbox、map saver lifecycle、resource guard 全部启动；SLAM 注册扫描传感器；有限时长后全部干净退出。
- navigation lifecycle：AMCL、planner_server、controller_server 均到 `active [3]`；本地化与导航 lifecycle manager 均报告 managed nodes active。
- `NavigateToPose`：0.6 m 仿真目标被接受并返回 `SUCCEEDED`。
- RoboSense 参数防护：不存在的 PCAP 路径会以非零状态立即退出，不进入空 spin 或无限重试。
- 安全保存工具：能拒绝 `../bad` 路径穿越式地图名。
- 资源守护：在实际 mapping/navigation 启动中运行，有限仿真结束后收到 SIGINT 并正常退出。

### 未执行或未完成

- 没有进行 30 分钟或 2 小时耐久测试；仅执行了多次 6–30 秒有界集成运行。
- 没有真实 RoboSense、PCAP 样本或底盘，因此未验证雷达收包、硬件运动和实机导航。
- 没有在本机永久安装 `ros-humble-pointcloud-to-laserscan`；用户需执行 README 中的 apt 命令。
- 未进行真实地图采集后再导航；闭环目标测试使用匹配仿真世界的参考地图。

## Gazebo 与 RViz 扩展

- 新增 `sentry_gazebo` 包，使用已安装的 Classic Gazebo 11、`gazebo_ros2_control`、P3D 真值位姿和多线 ray 传感器插件。
- Gazebo world 与参考地图一致：10 m × 8 m 房间、三组相同矩形障碍。
- X30 躯干、腿段和足端均配置惯量与碰撞体；四足关节由 Gazebo 接触模型驱动，仿真专用根部稳定器按新鲜 `/cmd_vel` 提供可重复的平面运动，并发布 `/clock`、`/ground_truth/odom`、`/odom`、`odom → base_footprint` 和 `/lidar/points`。根部稳定器不适用于真实 X30。
- bringup 支持互斥 `simulator:=planar|gazebo`，默认使用可驱动四足关节的 Gazebo；planar 保留为固定腿轻量后端。Gazebo 后端统一启用 `use_sim_time`，planar 保持墙上时钟。
- 修复 planar 对 `base_footprint → lidar_link` 的重复 TF；现在固定 link TF 仅由 robot_state_publisher 发布。
- RViz 配置用 MarkerArray 绘制 `/map_visualization` 地图，并默认按 Z 轴着色显示三维点云；LaserScan、Odometry、TF 及 costmap 叠层默认关闭，避免高频显示残留和部分显卡的地图着色器冲突。
- 旧的隐藏轮 Headless Gazebo 与 Nav2 结果已经作废。当前 Gazebo 已完成无界面四足控制与 Nav2 短距离目标回归；由于使用仿真专用根部平面运动辅助，结果不代表真实 X30 的足端推进性能。
- 本次环境没有可用图形桌面验证截图；Gazebo GUI 与 RViz 的 launch 路径已提供。

## 用户现场日志修复

- 解码原 `sim_room.pgm` 后发现6个内部障碍，而 Gazebo/planar只有3个且坐标不同。现已增加唯一 `room_geometry.yaml` 和确定性生成器；新PGM只有外墙连通区域+3个障碍，尺寸为200×160。
- 自动初始位姿原先未显式使用sim time并固定减0.2秒，产生epoch时间与Gazebo秒数混用。现改为显式`use_sim_time`，等待`/clock`及`odom → base_footprint` TF，并使用已存在的TF时间戳只发布一次。
- 原四轮模型只驱动前轮。现用官方`num_wheel_pairs=2`配置前后两对joint，四轮直行测试约前进0.76 m，Gazebo确认两对轮直径/轮距均被加载。
- Nav2 footprint扩大到0.64×0.56 m，覆盖轮外廓；planar使用0.42 m保守碰撞半径。
- `/scan`运行时端点已验证：publisher、AMCL和local costmap均为BEST_EFFORT；transform tolerance放宽至0.20 s。
- RViz默认关闭LaserScan、Odometry和TF显示，并移除global/local costmap叠层；地图由`sentry_navigation`的`map_marker_publisher`转换为MarkerArray，以规避高频消息过滤队列累积和部分显卡的GLSL sampler错误。
- RViz启动延迟到Gazebo模型和轮子TF就绪后；导航仍在后台使用原始`/map`、LaserScan和costmap，MarkerArray只负责可视化。
- navigation定位链的map_server/amcl lifecycle切换改为有界重试，避免Gazebo加载较慢时固定1.5秒时序导致map_server永远未激活。
- 用户日志中的`NavigateThroughPoses`携带空poses，是action abort和recovery而非进程崩溃。文档现明确单目标使用Nav2 Goal；多点导航必须先添加waypoint。
- 修复后Gazebo headless导航：initial pose在sim time 0.378 s发布，localization/navigation lifecycle均active，0.6 m NavigateToPose返回SUCCEEDED；日志中没有extrapolation、QoS incompatibility、空viapoint、tick-rate exceeded、lifecycle pause或进程崩溃。

### 2026-07-24 MPPI 与 3D 点云验证

- 局部控制器切换为 `nav2_mppi_controller::MPPIController`（`DiffDrive`）；使用 `batch_size=512`、`time_steps=20`、`iteration_count=1`、`visualize=false` 控制算力和内存。
- 局部 costmap 使用 `VoxelLayer` 订阅 `/lidar/points`；仅保留 4 m × 4 m、8 层、0.10 m 垂直分辨率的有界体素窗口，不发布 voxel map。SLAM/AMCL 继续使用低成本 `/scan`。
- Gazebo headless 连续发送 `(1.0, 0.0)` 和 `(0.0, 1.0)` 两个 `NavigateToPose`，均返回 `SUCCEEDED`。第二个目标结束时 Gazebo 模型约为 `(0.123, 1.078)`，`map → base_footprint` 约为 `(0.124, 1.071)`，与目标容差一致。
- 本次验证未保留 Gazebo、Nav2 或调试 echo 后台进程；结束时工作区约 172 MiB、runtime_logs 约 4.6 MiB、可用内存约 7.2 GiB、磁盘可用约 33 GiB。

### 2026-08-03 多线三维雷达升级

- planar 与 Gazebo 仿真雷达均升级为多线三维扫描；当前资源友好默认值为 240×12 线、垂直视场 -15°~15°、4 Hz，话题保持 `/lidar/points`，上层接口不变。
- planar 仿真新增地面、墙体和立方体障碍物的三维射线求交，输出 12×240 有组织点云；实测单帧 2311 个有效回波，雷达坐标系 Z 范围为 -0.550~0.450 m，频率为 4.00 Hz。
- Gazebo headless 实测单帧 2222 个有效回波，Z 范围为 -0.653~0.348 m，频率约 3.94 Hz；插件压缩无回波射线后输出非组织点云。
- 完整 mapping 链验证通过：三维点云切片得到 720 个 `/scan` 角度采样，其中 240 个有效量程，`scan_time=0.25 s`，SLAM Toolbox 成功注册传感器并干净退出。
- 相比初始 360×16、5 Hz 配置，默认点吞吐量从 28,800 点/秒降到 11,520 点/秒，减少 60%；Gazebo 默认关闭传感器射线绘制以降低 GUI 负载。

### 2026-08-04 X30 模型替换

- 保留用户提供的 `X30.urdf`，并安装 `torso.dae`、`hip.dae`、左右大腿和小腿网格；RViz 与 Gazebo 均使用 X30 躯干和四条完整腿链。
- Gazebo 已移除不可见轮和差速驱动插件；大腿、小腿和足端均有碰撞体，足端摩擦系数为 1.6，底座运动由四足接触产生。
- 仿真真值位姿发布到 `/ground_truth/odom`，转换节点负责输出 Nav2 使用的 `/odom` 和 `odom -> base_footprint`。

### 2026-08-04 Lite3 策略适配

- 新增 `sentry_quadruped_control` C++ 包，集成 `DeepRoboticsLab/Lite3_rl_deploy` 的 45 输入、12 输出 ONNX 策略；模型对应部署仓库提交 `305d8e41f8e19227f7c534b89ffa3627a2c05f06`。
- X30 的 12 个腿关节在 Gazebo 中改为原 URDF 定义的 revolute 轴向与限位，并由 `gazebo_ros2_control`、`ForwardCommandController` 和 100 Hz 关节状态链控制；站姿为每腿 `[0, -0.65, 1.30]`。
- 新增 100 Hz Gazebo IMU。策略观测由机身角速度、投影重力、`/cmd_vel`、关节位置/速度与上一动作组成，推理频率默认 50 Hz。
- 安全限制包括 2 秒站立过渡、0.5 秒速度命令看门狗、0.25 秒 IMU/关节状态看门狗、原始动作裁剪、X30 关节限位和 6 rad/s 命令速率限制；异常时回到站姿。
- 默认控制改为 `physical_walk`：X30 两连杆逆解生成 75% 支撑相的四拍步态，默认不叠加 Lite3 残差，并用 IMU 航向保持修正直行偏航；保留 `hybrid_trot`、`trot` 与 `lite3` 模式用于隔离和对比。
- `physical_walk` 现在将线速度、角速度换算为每条腿髋点处的局部速度，按支撑相时间计算前后/侧向步幅，并通过 HipX-HipY-Knee 三维逆运动学生成目标；Gazebo 根部运动与腿部使用一致的速度渐变。
- 单进程 DART 接触动力学使用实际部署 xacro 验证：`0.15 m/s` 指令的 18 秒行走阶段前进 `1.247 m`，横向漂移 `0.012 m`，最大横滚/俯仰分别为 `0.080/0.077 rad`，实际关节运动幅度达到 `0.311 rad`。
- 旧的隐藏轮 mapping/navigation 动态结果不再代表当前物理模型；需要在宿主 Gazebo 中重新完成四足推进、建图和 Nav2 回归后再记录性能结果。

## 已知限制和注意事项

1. RoboSense vendor 驱动仍会为池中每个点云对象保留较高容量；本项目没有修改 vendor 源码。包装层将对象池限制为 3 个有效槽、PointCloud2 限制为 64 MiB、DDS 深度限制为 1，但实机首次大帧仍可能形成明显 RSS 高水位。
2. `resource_guard` 防止低磁盘/内存继续运行，但不会自动删除用户数据或历史日志。
3. 仿真自动初始位姿只在 `platform=sim` 且 `mode=navigation` 时启用；hardware 必须人工设置初始位姿。
4. 默认 X30 站姿高度、雷达位姿与 Nav2 footprint 是保守联调值，不是实测标定结果。
5. 当前无真实底盘接口，hardware navigation 虽能启动感知/定位配置，但不能形成运动闭环。
6. 当前 `physical_walk` 是确定性四拍步态和航向保持控制，不是按 X30 动力学训练的 RL 策略；仿真 `/odom` 使用 Gazebo 真值，真机仍需要足端接触状态估计和独立里程计。

## 实机上线前清单

- [ ] 提供并测试 `/cmd_vel` 执行器、急停和 0.5 秒命令看门狗。
- [ ] 发布真实 `/odom` 与 `odom → base_footprint`，验证时间戳和协方差。
- [ ] 实测底盘包络、轮距/运动学、雷达 xyz/rpy 并更新 Xacro/footprint。
- [ ] 实测点云高度切片、盲区、最小/最大有效量程。
- [ ] 校准 IMU 轴向、时间同步、噪声与协方差，再决定是否接入 robot_localization。
- [ ] 做静态墙面、原地旋转、闭环建图、AMCL 重定位、动态障碍与断连恢复测试。
- [ ] 完成至少 30 分钟资源观测，再做显式、有人监护的 2 小时耐久测试。
- [ ] 若录包，使用白名单、分段、总空间预算和有限缓存。
