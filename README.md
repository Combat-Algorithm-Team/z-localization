# TMNT 双雷达无先验 SLAM

基于 [z-localization 的 dev/no-prior-slam](https://github.com/Combat-Algorithm-Team/z-localization/commit/3314450c2f5e24dea04e13b763c12b4ba7321a59)。前端、后端、消息和启动文件在同一个 ROS 2 包 `zlio` 中，前后端独立运行。双 MID-360 共用主 IMU，采用 15 维状态和局部惯性滑窗。驱动包 `livox_ros_driver2` 由父工作区提供。

## 在 TMNT_nav 工作区构建

放在 `src/perception/zlio`。使用工作区的 Ubuntu 22.04、ROS 2 Humble 和 GTSAM 4.2 环境，按工作区约定限制编译并发。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to zlio --executor sequential --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/local_setup.bash
colcon test --packages-select zlio --ctest-args -j1 --output-on-failure
colcon test-result --verbose
```

## 数据约定

组合入口为 `ros2 launch zlio bringup.launch.py dual_profile:=adaptive use_uwb:=false driver:=false`。默认接收 `/sensors/primary/points`、`/sensors/secondary/points` 和 `/livox/imu`。IMU 输入比力按 g 换算，自车点过滤半径 0.30 m。

- [lio_tmnt.yaml](config/lio_tmnt.yaml) 保存 2026-12-16 的主副雷达外参和主雷达到转轴的变换。配套 [静态 TF](config/extrinsics.json) 和 [标定记录](config/calibration-source.yaml) 必须一致。安装变化后需要重新标定。
- `/odometry` 为 odom → base_link。前端计算转轴位置和速度，后端应用单位车体外参。
- `/zlio/base_accel` 使用 `geometry_msgs/msg/AccelStamped`。按同一时间戳与里程计配对。线加速度在 base_link 表达，已去偏、补重力、补向心和切向项。角加速度采用前后各两帧陀螺中心差分，200 Hz 下延后约 10 ms 发布。固定外参输出的朝向随传感器支架转动。

## 选择输出话题

组合入口不传先验图且使用默认 Adaptive、不开 RViz 时，默认 `output_profile:=navigation`。该参数在启动时读取，独立启动前端和后端时须用同一档。独立入口、非 Adaptive、指定先验图或 `rviz:=true` 默认使用 `debug`。RViz 与其他档位同时指定会报错。

| 输出 | navigation | calibration | debug |
|---|---|---|---|
| 实时去畸变云 `/frontend/cloud_odom`、预测 `/odometry`、定位 `/localization/odometry`、TF、加速度、状态 | 保留 | 保留 | 保留 |
| 车体系 `/frontend/cloud_body`、同戳后验 `/lidar_odometry` | 关闭 | 开启 | 开启 |
| 累计地图、轨迹、回环连线和可视化标记 | 关闭 | 关闭 | 按 YAML |
| Adaptive 的 `/backend_node/causal_pose` 和 `/backend_node/graph_pose` | 关闭 | 关闭 | 开启 |
| 世界云 `/localization/lio_world_cloud` | 按 YAML | 按 YAML | 按 YAML |

表中为 TMNT 无先验组合入口。标定地面用 `ros2 launch zlio bringup.launch.py output_profile:=calibration`，排查内部图时用 `output_profile:=debug`。查看实际档位可执行 `ros2 param get /zlio output_profile` 和 `ros2 param get /backend_node output_profile`。HERO 中的 `/body/pose`、`/body/odometry` 由父工作区的兼容节点提供。

- 关闭输出不改变自车过滤、车体坐标、滑窗或回环。后端仍使用 `/frontend/frame`、`/frontend/odometry` 和会话信息。近期评分另用 `/frontend/recent_frame` 携带同戳后验和体坐标点，不依赖公开的车体系云。
- 默认保留 DOGMap 使用的 `/localization/lio_world_cloud`。这是退窗后的低频子图。只有将所有使用者迁至实时增强云之后，才可在后端配置中设置 `output.world_cloud.enabled: false`。关闭历史可视化不影响地图保存服务。
- 前端按订阅情况准备增强字段和独立的车体系输出。后端在有订阅时才转换世界云、合成累计地图或构造完整路径。调试档停车后首次订阅路径时，可等待一个地图发布周期。查看已缓存的静态图或路径请使用 transient local QoS。

### 实时增强云

`/frontend/cloud_odom` 为 `sensor_msgs/msg/PointCloud2`，默认坐标系 `odom`，三档格式相同。每点 32 字节，字段如下。

| 字节偏移 | 字段 | 类型 | 含义 |
|---|---|---|---|
| 0、4、8 | `x`、`y`、`z` | float32 | 保留回波的去畸变端点，m |
| 12、16、20 | `origin_x`、`origin_y`、`origin_z` | float32 | 同一雷达采样时的光心，m |
| 24 | `time_offset_ns` | int32 | 相对云头时间的偏移，ns，非正 |
| 28 | `source_id` | uint32 | 最高位为雷达编号（主 0，副 1），低 31 位为原输入包内从 0 开始的点序号 |

1. 每个输出体素保留实际回波，沿用逐点插值姿态和该雷达外参。光心和端点用同一个后验变换到 odom。射线清除应从光心指向端点，若换系须一起变换两者。
2. 使用整数计算 `sample_ns = header.stamp.sec * 1000000000 + header.stamp.nanosec + time_offset_ns`。在同一 `/frontend/session` 的 `(instance_id, epoch)` 内，按 `(sample_ns, source_id)` 去重。发生重置、换代或回放重启时清空缓存。序号来自原始 PointCloud2 行优先索引或 CustomMsg 过滤前的索引，单用序号会跨包重复。此约定要求同一雷达的源时间正常单调。
3. 读取 XYZ 时按字段名和 `point_step` 解码。Humble Python 可用 `p = sensor_msgs_py.point_cloud2.read_points(msg, field_names=['x', 'y', 'z'])`，再按 `p['x']` 等取值。旧版 `read_points_numpy` 可能拒绝含整数元数据的消息。增强云比旧版单路 XYZ 云大，减少发布者数量不保证带宽等比例下降。

## 无先验运行

```bash
ros2 launch zlio bringup.launch.py dual_profile:=adaptive use_uwb:=false driver:=false
ros2 topic echo /backend_node/adaptive_state --qos-durability transient_local
```

不传 `prior_map`。默认使用 [backend_rm_adaptive.yaml](config/backend_rm_adaptive.yaml)，由 [backend.launch.py](launch/backend.launch.py) 打开无先验回环。固定支架外参已在前端算到转轴中心，后端使用单位车体变换。UWB 关闭时，`map → odom` 在有效输出期间为单位阵，`/localization/odometry` 与同戳 `/odometry` 等价。回环只改变内部图及其诊断。提供已有地图时仍走原有先验定位入口。

| `adaptive.policy` | 行为 |
|---|---|
| `continuous`（默认） | 持续写入退窗子图并运行回环。复见率、新增率用于观测，不触发全图冻结。 |
| `read_only` | 明确设置所有必访区并启用评分后，先持续建图，再用独立的后续查询核对固定参考。通过后暂停写入图节点和回环，前端、滑窗与近期评分继续运行。 |
| `legacy_auto` | 仅供复现实验，沿用旧的自动冻结和 Race 接管流程。只有此策略有前端冻结发布者。 |

可在安装配置之外创建覆写文件，传入 `backend_config:=/绝对路径/override.yaml`。首行指向 `ros2 pkg prefix --share zlio` 目录下的实际配置文件。示例圆区只为说明单位和格式，部署时须改成实测范围。

```yaml
extends: /绝对路径/config/backend_rm_adaptive.yaml
adaptive:
  policy: read_only
  shadow_enabled: true
  regions: [2.0, 1.0, 1.5, 8.0, 3.0, 2.0]
```

每三个值为圆心 x、y、半径，单位 m。开启 UWB 时用场地系，关闭时用局部图系。各区内视点需间隔至少 5 s、水平移动至少 1 m。默认至少 20 幅可用历史参考，固定版本后还需在全部必访区取得新的有效观测，验证至少 10 s、3 m、3 次，成功率至少 95%，末次和 P95 修正量均不超过 0.10 m、2°。验证期间继续建图。候选版本超时或图坐标变化过大，放弃本次验证。只读期间连续 3 次失配、连续 5 次未重新确认或近期云超时 1.5 s，都会恢复扩图。单次失配后允许重新积累一致性。区域只代表指定必访点的复访与留出检查，不能证明整片场地已测全。

### 参考与诊断

- `/frontend/frame` 保持原退窗序号。独立的 `/frontend/recent_frame` 使用 `zlio/msg/FrontendFrame`、SensorDataQoS 和单独序号，打包同戳后验与车体系云，收集最近 100 ms，最多 32 帧。无订阅者时跳过额外点云发布。设 `adaptive.shadow_enabled: false` 可关闭持续模式的旁路。
- [参考索引](src/backend/src/reference_index.cpp) 将最近 6 幅子图与历史分开。历史候选默认先隔离 5 s，再按 0.25 m 细格检查跨时刻、跨视角复见。保留每 5 幅中的第 1 幅与合格尾部 6 幅并去重，不删原图节点。回环后重投影，未确认的新几何留在候选区。参考与回退记录只在当前内存会话内有效。
- [近期评分](src/backend/src/shadow_matcher.cpp) 默认每 0.4 s 至多一次，参考重建间隔 0.8 s，全图统计间隔 5 s。先按近邻选取至多 6 幅，支持不足时按新增覆盖重选。每次配准最多 16 步，同时检查点面残差、法向、水平弱约束和 3 个不重叠查询窗口的一致性。评分结果不写入里程计、位姿图或 TF。
- `/backend_node/adaptive_state` 是分号分隔的键值串。分开读取 `alignment`、`tracking`、`coverage`、`write_policy`。未配置必访区时覆盖为 `UNKNOWN`。UWB 关闭时 `global_ready=false`。用 `epoch` 和 `score_id` 去重，以 `score_stamp`、`score_received_ns` 对应实际查询，`effective_ns` 表示生成发布记录的时刻。统计刷新可能沿用上次评分。看 `reference_version`、`reference_graph`、`references`、`reason`、`weak_direction`、`ratio`、`queue` 和耗时定位问题。
- 在 `output_profile:=debug` 下，`/backend_node/causal_pose` 为 JSON 字符串，记录同一输出快照中的原始位姿、内部图位姿、锚点、版本、代次、源戳及接收和生效时间。位姿数组为 `[x,y,z,qx,qy,qz,qw]`。内部位姿按 `X_k * inverse(O_k) * O(t)` 复算。首个有效锚点之前没有该诊断。配套 `/backend_node/graph_pose` 的坐标系为 `zlio_graph`，不新增 TF。

### 恢复操作

```bash
ros2 service call /backend_node/rollback_reference std_srvs/srv/Trigger '{}'
ros2 service call /backend_node/realign std_srvs/srv/Trigger '{}'
```

第一项请求退回上一有效参考，下一维护周期观察 `write_policy=PROTECT`。它保留主图，撤销的新增格要在分离视角下重新确认。第二项只在启用启动 UWB 且 `alignment=SUSPECT` 时接受，清空旧对齐样本，保留同代局部图和参考版本，等待新数据重新对齐。等待及标疑期间暂停场地输出。前端重置换代会清掉旧代的近期云、参考和对齐证据。

### 可选同轴活动支架

`ros2 run zlio mount_compensation` 单独订阅 `/odometry` 与 `/zlio/mount_joint`，发布 `/zlio/chassis_odometry`，子帧为 `chassis_link`，不广播 TF。输入 `sensor_msgs/msg/JointState` 必须包含唯一的 `mount_yaw`，角度及相对角速度分别用 rad 和 rad/s。假设支架与底盘同转轴，外参标定姿态为相对零位，正方向绕 +Z。只接受同戳或两侧各不超过 `sync_tolerance`（默认 0.03 s）的插值，缺测不外推。角度和角速度方差参数 `angle_variance`、`rate_variance` 默认 0，实装时须用测量值。非同轴安装、零位变化及时间偏差需另行标定。此节点默认不随组合入口启动。

保留上游作者署名和 [GPL-2.0-only 许可证](LICENSE)。
