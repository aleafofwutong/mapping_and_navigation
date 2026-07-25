# 建图导航实施总结

日期：2026-07-22

## 交付内容

- 新增轻量二维闭环仿真包 `sentry_simulation`：消费 `/cmd_vel`，发布 `/odom`、TF 和随位姿变化的有界点云；包含碰撞检测、射线求交、命令超时和有限运行时长。
- 建立参数化 Xacro 模型及 `base_footprint → base_link → lidar_link` 静态 TF。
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
- Xacro/URDF：成功解析，根 link 为 `base_footprint`，子链为 `base_link → lidar_link`。
- 仿真单元测试：4 个 GTest 全部通过（角度归一、射线相交、速度逼近、碰撞拒绝）。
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

- 新增 `sentry_gazebo` 包，使用已安装的 Classic Gazebo 11、`libgazebo_ros_diff_drive.so` 和 `libgazebo_ros_ray_sensor.so`。
- Gazebo world 与参考地图一致：10 m × 8 m 房间、三组相同矩形障碍。
- 新增差速轮、支撑轮、碰撞体、惯量和 CPU ray 传感器；发布 `/clock`、`/odom`、`odom → base_footprint` 和 `/lidar/points`。
- bringup 支持互斥 `simulator:=planar|gazebo`；Gazebo 后端统一启用 `use_sim_time`，planar 保持墙上时钟。
- 修复 planar 对 `base_footprint → lidar_link` 的重复 TF；现在固定 link TF 仅由 robot_state_publisher 发布。
- RViz 配置用 MarkerArray 绘制 `/map_visualization` 地图，保留 RobotModel 和规划路径；LaserScan、Odometry、TF 及 costmap 叠层默认关闭，避免高频显示残留和部分显卡的地图着色器冲突。
- Headless Gazebo 验证通过：模型成功 spawn，`/clock`、`/odom`、`/lidar/points`、`/scan` 类型正确；持续 `/cmd_vel` 后里程计从约 0 m 前进到约 0.79 m。
- Gazebo + Nav2 验证通过：localization/navigation lifecycle 均 active，0.6 m `NavigateToPose` 目标返回 `SUCCEEDED`，所有进程在有限运行时间后干净退出。
- 本次环境没有可用图形桌面验证截图；Gazebo GUI 与 RViz 的 launch 路径已提供，headless 数据链和导航闭环已验证。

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

## 已知限制和注意事项

1. RoboSense vendor 驱动仍会为池中每个点云对象保留较高容量；本项目没有修改 vendor 源码。包装层将对象池限制为 3 个有效槽、PointCloud2 限制为 64 MiB、DDS 深度限制为 1，但实机首次大帧仍可能形成明显 RSS 高水位。
2. `resource_guard` 防止低磁盘/内存继续运行，但不会自动删除用户数据或历史日志。
3. 仿真自动初始位姿只在 `platform=sim` 且 `mode=navigation` 时启用；hardware 必须人工设置初始位姿。
4. 默认 Xacro 尺寸、雷达位姿与 Nav2 footprint 是保守联调值，不是实测标定结果。
5. 当前无真实底盘接口，hardware navigation 虽能启动感知/定位配置，但不能形成运动闭环。

## 实机上线前清单

- [ ] 提供并测试 `/cmd_vel` 执行器、急停和 0.5 秒命令看门狗。
- [ ] 发布真实 `/odom` 与 `odom → base_footprint`，验证时间戳和协方差。
- [ ] 实测底盘包络、轮距/运动学、雷达 xyz/rpy 并更新 Xacro/footprint。
- [ ] 实测点云高度切片、盲区、最小/最大有效量程。
- [ ] 校准 IMU 轴向、时间同步、噪声与协方差，再决定是否接入 robot_localization。
- [ ] 做静态墙面、原地旋转、闭环建图、AMCL 重定位、动态障碍与断连恢复测试。
- [ ] 完成至少 30 分钟资源观测，再做显式、有人监护的 2 小时耐久测试。
- [ ] 若录包，使用白名单、分段、总空间预算和有限缓存。
