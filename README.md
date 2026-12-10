# Z-LIO

基于 [Combat-Algorithm-Team/z-localization](https://github.com/Combat-Algorithm-Team/z-localization/tree/main) 的双雷达激光惯性定位栈，由原 `tdt-duet` 的 **15 维固定外参前端 + 异步局部惯性滑窗** 整理而来。基线为 main 的 `76e126328b670adc92981d9b4900cc059a6f2343`，开发分支为 `dev/duet-liadr`。

两路雷达共享主 IMU 的 15 维导航误差状态：位置、姿态、速度、陀螺偏置和加速度偏置。每路点使用各自逐点时间和固定外参去畸变；滑窗冻结子图送入仓库内的原 Z-Localization 全局后端。副 IMU 不参与估计。

## 仓库结构

根目录与参考 main 保持相同层级，ROS 包名及 C++ `zlio` 接口沿用上游：

```text
z-lio/
├── .clang-format / .clang-tidy / .gitignore
├── LICENSE
├── README.md
├── cmake/
├── config/
│   ├── lio.yaml                   双雷达 15 维默认配置
│   └── backend.yaml               全局建图默认配置
├── docs/
└── src/
    ├── frontend/                  双雷达前端、局部滑窗及测试
    ├── backend/                   上游全局后端及地图工具
    ├── bringup/                   统一 launch 与组合测试
    ├── localization_interfaces/   前后端消息、会话和重置协议
    └── livox_ros_driver2/          上游随仓库提供的驱动
```

不依赖旧 `tdt_localization/install-mujoco` 或 `tdt_duet` 包。旧 Radar/MuJoCo 部署和 21 维对照入口仍在原工程，本次不修改远端部署。

## 构建

环境为 Ubuntu 22.04 / ROS 2 Humble、C++17、CMake ≥ 3.16。依赖为 Eigen、yaml-cpp、nanoflann、OpenMP、PCL、oneTBB、GTSAM **4.2.x**、Livox-SDK2 和 APR。ROS 依赖见各包 `package.xml`。

在已安装依赖的 Humble 环境中执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
```

整个仓库包含五个包；单独增量编译前端可使用 `--packages-select frontend bringup`，前提是其余包已构建。

## 双雷达运行

先修改 [config/lio.yaml](config/lio.yaml) 中两组安装外参：`sensor.body_from_lidar` 是主雷达→主 IMU，`duet.rotation_xyzw/translation` 是副雷达→主雷达。当前第二组单位变换仅为格式示例，必须替换成实际标定值。

两路输入必须是带逐点时间的 `PointCloud2`，与主 IMU 使用同一时钟。默认时间字段为 `offset_time`，相对消息头的纳秒偏移；通过 `point_time_field`、`point_time_scale`、`point_time_absolute` 配置。输入加速度若已是 m/s²，设 `imu_acceleration_scale:=1.0`；以 g 为单位时设 `9.81`。

```bash
ros2 launch bringup bringup.launch.py \
  frontend_config:="$PWD/config/lio.yaml" \
  backend_config:="$PWD/config/backend.yaml" \
  mode:=mapping driver:=false use_sim_time:=false \
  lidar_topic:=/lidar1/points secondary_lidar_topic:=/lidar2/points \
  imu_topic:=/livox/imu imu_acceleration_scale:=1.0
```

回放 bag 时设 `use_sim_time:=true`，另一个终端运行 `ros2 bag play /path/to/bag --clock`。每次重播前重启定位。两路点云中任一路中断、过度迟到或超出容量会显式中止，不自动降级为单雷达。

`driver:=false` 是双雷达默认设置，点云应由已有驱动或适配器发布。上游内置 `driver:=true` 入口仍输出单路 Livox CustomMsg，只适用于配合单雷达配置的上游兼容模式；它不会自动提供双路逐点 PointCloud2。

只运行前端可使用 `ros2 launch frontend lio.launch.py`，同样支持以上输入和时间参数。原单雷达回归配置在 [src/frontend/test/lio-single.yaml](src/frontend/test/lio-single.yaml)。

## 保存地图

停止输入，待尾部观测处理完成后顺序调用：

```bash
ros2 service call /stop std_srvs/srv/Trigger "{}"
ros2 service call /backend_node/save_map std_srvs/srv/Trigger "{}"
```

地图写入 `backend.yaml` 的 `trajectory.save_directory`；每次运行请指定新的目录。保存成功后再关闭节点。先验定位入口沿用上游的 `mode:=localization prior_map:=/absolute/map_bundle`。本分支的 15 维历史验证范围为纯建图，不将其外推为双雷达全模式验收。

## 验证

```bash
colcon test --base-paths src --event-handlers console_direct+
colcon test-result --test-result-base build --verbose
```

单雷达既有测试使用独立配置；`zlio_dual_test` 覆盖双源采样、固定外参更新、滑窗、子图和尾窗。结构调整的构建与测试记录见 [迁移说明](docs/repository-layout.md)。

## 文档与许可证

- [15 维前端与局部滑窗](docs/fixed-lag.md)
- [前端参数](src/frontend/docs/parameters.md) · [后端参数](src/backend/docs/parameters.md)
- [上游设计说明](docs/design.md) · [接口说明](src/localization_interfaces/README.md)
- [来源记录](docs/tdt-duet-provenance.json) · [保留的 21 维对照实现](src/frontend/docs/joint-eskf.md)

继承上游 [GPL-2.0-only](LICENSE)。Z-Localization 原作者为 mozihe；第三方驱动及组件保留各自版权与许可证。
