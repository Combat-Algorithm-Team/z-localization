# Z-LIO 双雷达无先验 SLAM

基于 [Combat-Algorithm-Team/z-localization](https://github.com/Combat-Algorithm-Team/z-localization/tree/main) 的双雷达激光惯性定位栈，由原 `tdt-duet` 的 **15 维固定外参前端 + 异步局部惯性滑窗** 整理而来。基线为 main 的 `76e126328b670adc92981d9b4900cc059a6f2343`，无先验开发分支 `dev/no-prior-slam` 从 `dev/duet-liadr` 的 `f73acbe` 派生。

两路雷达共享主 IMU 的 15 维导航误差状态：位置、姿态、速度、陀螺偏置和加速度偏置。每路点使用各自逐点时间和固定外参去畸变；滑窗冻结子图送入仓库内的原 Z-Localization 全局后端。副 IMU 不参与估计。

## 无先验建图与车体输出

在下方 Humble 构建完成后，用统一入口启动。示例按已转换的双路 PointCloud2、主 IMU 以 g 为单位填写。

```bash
source install/setup.bash
ros2 launch bringup bringup.launch.py dual_profile:=adaptive use_uwb:=false \
  lidar_topic:=/sensors/primary/points secondary_lidar_topic:=/sensors/secondary/points \
  imu_topic:=/livox/imu
```

- 自车过滤以 `base_link` 为中心，`x² + y² ≤ 0.30² m²` 的点在任意高度均被剔除。PointCloud2 与 Livox CustomMsg 共用此规则。主雷达用 `base_from_primary`，副雷达再组合 `duet` 外参。保留有效点的原始坐标及扫描时间边界，传感器量程限制独立生效。未配置机械外参的旧配置会告警并跳过这层过滤；要求车体输出时缺少外参会拒绝启动。
- 默认关闭 UWB。无先验 Adaptive 始终发布单位 `map → odom`，本地里程计和 TF 都是 `odom → base_link`。激光后验同戳输出 `/frontend/cloud_body` 与 `/frontend/cloud_odom`，子图及后端使用同一转轴中心。滤波仍在主 IMU 上进行。
- 改为 `use_uwb:=true` 后，本地运动和建图继续。通过运动可观性、留出段以及远端误差检查后，才会提供场地系定位。连续冲突暂停全局更新。场地就绪还需必访区和冻结图验证，查看 `/backend_node/adaptive_state`。
- 此档默认加载 [固定支架候选外参](config/lio_tmnt.yaml) 及 [无图配置](config/backend_rm_adaptive.yaml)。实际运行前核对刚性连接、车头方向、高度、时间戳及测量点。通用 `lio.yaml` 的车体位移仅供合成测试。详见[坐标与运行说明](src/backend/docs/adaptive.md)。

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

两路输入须同格式、同一时钟、不同话题。默认是带逐点时间的 `PointCloud2`，也可用 `input_type:=livox` 同时接收两路驱动 `CustomMsg`（`timebase + offset_time`，纳秒），与主 IMU 同步。默认时间字段为 `offset_time`，相对消息头的纳秒偏移；通过 `point_time_field`、`point_time_scale`、`point_time_absolute` 配置。输入加速度若已是 m/s²，设 `imu_acceleration_scale:=1.0`；以 g 为单位时设 `9.81`。

```bash
ros2 launch bringup bringup.launch.py \
  frontend_config:="$PWD/config/lio.yaml" \
  backend_config:="$PWD/config/backend.yaml" \
  mode:=mapping driver:=false use_sim_time:=false \
  lidar_topic:=/lidar1/points secondary_lidar_topic:=/lidar2/points \
  imu_topic:=/livox/imu imu_acceleration_scale:=1.0
```

回放 bag 时设 `use_sim_time:=true`，另一个终端运行 `ros2 bag play /path/to/bag --clock`。每次重播前重启定位。旧档两路点云中任一路中断、过度迟到或超出容量会显式中止。无先验 Adaptive 支持副雷达超时降级和几何复核恢复。

`driver:=false` 是双雷达默认设置，点云应由已有驱动或适配器发布。上游内置 `driver:=true` 入口仍输出单路 Livox CustomMsg，只适用于配合单雷达配置的上游兼容模式；它不会自动提供双路逐点 PointCloud2。

只运行前端可使用 `ros2 launch frontend lio.launch.py`，同样支持以上输入和时间参数。原单雷达回归配置在 [src/frontend/test/lio-single.yaml](src/frontend/test/lio-single.yaml)。

## 新增双雷达配置档

无图 Adaptive 使用本文开头的命令。其他配置档在统一入口选择下表参数。更新已有安装时需重新构建 `frontend backend bringup`，否则旧后端 launch 不认识新配置档。

| `dual_profile` | 前端 | 后端 |
|---|---|---|
| `legacy`（默认） | 保留原 YAML 分支；`fixed_lag=false` 且双雷达启用时是 21 维 | 保留原 `mode` |
| `mapping` | 主雷达完整包初始化，固定外参 15 维、9 节点异步滑窗，每短窗每雷达最多 256 点送滑窗 | 每 6 个退窗节点构成一个子图，回环开启、无先验；正常退出保存 |
| `adaptive` | 无图时滑窗建图，验证后停止滑窗、保留同一 15 维估计器和序号；有图直接用 Race | 无图先复访统计再验证冻结图，有图要求启动提示；详见[实操说明](src/backend/docs/adaptive.md) |
| `race` | 主雷达完整包初始化，固定外参 15 维，绕过局部滑窗，约 100 ms 新增去畸变点打包送后端，拒绝更新时清空不完整包 | 必须设置 `prior_map:=/绝对路径/map_bundle` 和 `startup_hint`，只读先验匹配，关闭回环和地图保存；`SUSPECT` 局部搜索 3 m，`LOST` 不自动全场重定位 |

三个新档均覆盖旧 `mode` / `duet.fixed_lag` 的选择，禁用持续 UWB 因子和后端图边缘化，只有无先验 Adaptive 可选一次性 UWB 对齐；需要 `duet.enabled=true`。图优化历史会增长，长时内存和重定位可靠性需另验。`race` 关闭的是局部多状态滑窗，仍保留前端采样历史和后端多帧匹配。前端保持 IMU 预测；`/odometry` 是快速输出，`/frontend/odometry` 是送往后端的局部输出，`/localization/odometry` 还受全局匹配和状态机影响。检查 `/backend_node/localization_state`，不能把持续的本地预测视作场地坐标可信。**当前 `race` 仅供仿真研究：2026-12-13 同包回放中先验重定位曾发生米级错配，`NORMAL` 也不能保证绝对定位正确，未通过比赛验收。** 没有使用 Livox SDK 流式输入。历史 Radar 仿真脚本单独归档。

## 保存地图

停止输入，待尾部观测处理完成后顺序调用：

```bash
ros2 service call /stop std_srvs/srv/Trigger "{}"
ros2 service call /backend_node/save_map std_srvs/srv/Trigger "{}"
```

地图写入 `backend.yaml` 的 `trajectory.save_directory`；每次运行请指定新的目录。保存成功后再关闭节点。先验定位入口沿用上游的 `mode:=localization prior_map:=/absolute/map_bundle`。离线处理、双源清理、导入外部优化和验证详见[自适应建图与离线地图](src/backend/docs/adaptive.md)。

## 验证

```bash
colcon test --base-paths src --event-handlers console_direct+
colcon test-result --test-result-base build --verbose
```

离线工具测试需要 SciPy 和 rosbag2_py。单雷达既有测试使用独立配置。`zlio_dual_test` 覆盖双源采样、固定外参更新、滑窗、子图和尾窗。结构调整的构建与测试记录见 [迁移说明](docs/repository-layout.md)。

## 文档与许可证

- [15 维前端与局部滑窗](docs/fixed-lag.md)
- [前端参数](src/frontend/docs/parameters.md) · [后端参数](src/backend/docs/parameters.md)
- [上游设计说明](docs/design.md) · [接口说明](src/localization_interfaces/README.md)
- [来源记录](docs/tdt-duet-provenance.json) · [保留的 21 维对照实现](src/frontend/docs/joint-eskf.md)

继承上游 [GPL-2.0-only](LICENSE)。Z-Localization 原作者为 mozihe；第三方驱动及组件保留各自版权与许可证。
