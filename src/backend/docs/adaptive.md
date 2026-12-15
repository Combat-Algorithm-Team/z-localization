# 双 MID360：无图自适应与离线先验

适用于独立 `z-lio` 的 ROS 2 Humble 模式，使用驱动发布的点云，不直接访问 SDK。`legacy` 保持原选择；明确使用 `dual_profile` 才会启用新档。所有双雷达实验都以左雷达为主，右雷达只补充几何，使用左 IMU。这里的地图是定位参考，**不替代**独立的近距障碍物感知。

## 无先验启动与输出坐标

在已构建的 Humble 工作区执行下列命令。示例输入是两路带 `offset_time` 的 PointCloud2，主 IMU 加速度单位为 g。驱动发布 m/s² 时加 `imu_acceleration_scale:=1.0`。两路分别为 Livox CustomMsg 时加 `input_type:=livox` 并改成对应的话题。

```bash
source install/setup.bash
ros2 launch bringup bringup.launch.py dual_profile:=adaptive use_uwb:=false \
  lidar_topic:=/sensors/primary/points secondary_lidar_topic:=/sensors/secondary/points \
  imu_topic:=/livox/imu
```

将 `use_uwb:=false` 改成 `use_uwb:=true` 即启用启动对齐。两者是启动选项，切换后重新启动。通用入口不传 `dual_profile` 时保持旧的 `legacy`。显式指定 `adaptive` 时，组合入口默认加载 [lio_tmnt.yaml](../../../config/lio_tmnt.yaml) 和 [backend_rm_adaptive.yaml](../../../config/backend_rm_adaptive.yaml)。自定义配置通过 `frontend_config` 和 `backend_config` 传绝对路径。只启动单包时应显式传对应的 `config` 或 `config_file`。通用 `lio.yaml` 中的示例变换仅供合成房间测试。

### 车体位姿与点云

`base_link` 取刚性安装的车体转轴中心，x 前、y 左、z 沿轴向上。导航只使用 `map → odom → base_link`。前端发布后半段，后端独占前半段。避免同时运行旧的车体转换节点、第二个 `map → base_link` 发布者或静态 `map → odom`。

用 `T_AB` 表示把 B 系的点变到 A 系，I 为主 IMU，P 为主雷达，B 为车体，W 为 LIO 内部重力系，O 为对外 odom。以下变换均在 [ROS 输出适配器](../../frontend/apps/ros.cpp) 中执行。

1. `sensor.body_from_lidar = T_IP`、`duet = T_PS` 仍提供去畸变和滤波所需的两套雷达外参。顶层 `base_from_primary = T_BP` 供输入自车过滤和车体输出使用，四元数顺序 xyzw，平移单位 m。输入端启动时缓存 `T_BP`、`T_BP · T_PS` 前两行，解码时按 `x²+y² ≤ 0.30²` 剔除所有高度的自车回波，保留扫描时间边界。输出端合成一次 `T_IB = T_IP · inverse(T_BP)`。滤波、重力估计、滑窗和局部匹配继续使用 IMU。
2. 以首个可信状态 P0 计算转轴起点和车头水平方向。`T_OW` 仅平移起点、绕重力竖直轴消去初始 yaw。坡上开机仍保留 roll 和 pitch。对外位姿 `T_OB(t) = T_OW · T_WI(t) · T_IB`。原地旋转时转轴中心应保持静止，线速度使用 `R_BI · (v_I + ω_I × t_IB)`，角速度和两组 6×6 协方差同步变换。
3. 后验去畸变点按 `p_B = inverse(T_IB) · p_I`，世界点按 `p_O = T_OB(t) · p_B`。每组点使用自身参考时刻的后验，退出滑窗子图和冻结后新点云也经过同一输出接口。后端 `common.body` 固定为单位变换，避免第二次补偿。

| 话题 | 内容与用途 |
|---|---|
| `/odometry`、`/frontend/odometry` | 高频预测 `odom → base_link`，后者附实例和代次 |
| `/lidar_odometry` | 激光后验 `odom → base_link`，与当前点云同戳 |
| `/frontend/cloud_body`、`/frontend/cloud_odom` | 同一批最新去畸变点，分别表达在 `base_link`、`odom`，有订阅者且有点时发布 |
| `/frontend/frame` | 后端原子帧，含同戳里程计和 `base_link` 局部云。建图期取退出滑窗的子图，切换后取近期去畸变点 |
| `/localization/odometry` | 后端投影 `map → base_link`。UWB 等待对齐或持续冲突时暂停 |
| `/backend_node/adaptive_state` | 对齐阶段、样本数、拟合与留出误差、覆盖与冻结状态、`global_ready` |
| `/backend_node/localization_state` | 定位质量和同步子图处理时间戳。最新高频 TF 可早于子图处理完成，不能用它判断保存水位 |

默认候选配置沿用 2026-12-12 的 .109 主、.123 副静态双雷达标定。车体旋转和位移来自同日 164720 运动记录的起点。旧 `common.body` 存储的是 `R_BI` 与 `R_BI · t_IB`，因此 `t_BP = R_BI · t_IP − offset`。转轴原点高度、车头方向和支架是否刚性仍需复测。若整套支架相对车体运动，本配置失效，需要同戳机构角及相对速度。历史 Radar 动态支架的原始雷达评分脚本仍按旧接口定义，不能直接用来评分本模式的车体输出。

### UWB、地图和异常

- **关闭**时不创建 UWB 订阅。每个有效预测时刻 `map → odom = I₄`，平移为零、四元数为 `(0,0,0,1)`。实时地图系车体位姿等于本地里程计。回环仍优化内部关键帧和保存的地图，无法通过此 TF 校正实时漂移。此时 map 代表本地坐标，`alignment=OFF`、`global_ready=false`。
- **开启**时仅接收 `/uwb_pose` 的 `geometry_msgs/PoseStamped`，默认 frame 为 `uwb`。根据实测填写 `uwb.zero_pose`（场地 ← UWB）、`time_offset_seconds`（物理时刻减消息戳）与 `antenna_position_body`。默认按已补偿到转轴中心的采样戳处理。只用 XY，`startup_uwb.height` 单独给定高度基准。旧 `uwb.enabled` 持续因子关闭。
- **WAITING** 时继续本地里程计和建图，暂不发布全局位姿、地图 TF 或导出地图。同一代次的预测须夹住物理测量时刻，默认两侧各不超过 30 ms。剔除乱序、重复位置与不合法输入。最多保留 120 对，在同一版优化轨迹下重建。默认至少 24 对，最后 5 对只评分，训练段两系跨度均至少 3 m，至少 80% 训练内点。拟合及留出 RMSE 均需 ≤0.35 m，距内点质心 15 m 处的二维 E95 预算 ≤0.20 m。半径须覆盖实际活动范围。观测数量达标仍可能继续等待。
- **ALIGNED** 时将图坐标到场地坐标的变换固定一次，历史地图、导出与最新位姿都左乘它。图、先验与缓存共用内部坐标。后续由回环或地图匹配修正实时 `map → odom`，不再引入 UWB 因子。报告的协方差以独立近似叠加平面拟合和航向误差。后续 UWB 只检查一致性。连续冲突达到配置门限或回环后启动锚点失配，锁存 **SUSPECT**，暂停全局更新，保留本地输出。核实时间和外参后再重置或重新启动，旧样本不跨代复用。
- 可设 `yaw_sigma_deg > 0` 辅助已标定的初始航向，或以 `cad_sigma_deg` 和人工配对的 `cad_lines_deg` 辅助方向。运动仍须可观。两组独立方向相差至少 15°，有矛盾则退出 CAD 辅助。通过 `control_point` 做独立平移检查。仅用同源 UWB 无法识别整场一致的平移偏差，`control_verified=0` 时绝对偏差未复核。
- 场地对齐与地图成熟分开判断。仅在已对齐、已配置并通过必访区、验证后冻结且跟踪正常时，`global_ready=true`。未配置区域时仍可做局部冻结实验。启动时显式给 `prior_map` 会走有先验 Race，沿用地图定位修正，不能同时打开启动 UWB。

### 副雷达断流

`secondary_timeout:=0.25` 按传感器采集时间计秒。超过门限释放待处理主云，丢弃过期副云，仅靠主雷达与主 IMU 推进。重连后每包最多取 256 点按历史轨迹复核，至少 16 点且 ≥20% 的点通过 8 cm 残差门限，连续 `secondary_recovery_packets:=3` 包合格后从新边界恢复。验证包不回灌。通过 `/tdt_duet/status` 的 `secondary_mode` 观察 `dual → primary_only → checking → dual`。主 IMU 中断仍按故障处理。

## 首次入场：录一次也能离场重建

1. 核对两路序列号、时钟、逐点时间字段和 IMU 单位。按本机标定填写上述三组变换。主雷达与车体间的变换仅在输出侧使用。
2. 预先实测磁盘写速和余量，开录后再启动前端，保存原包、有效配置、标定、机构 TF、两路未抽点云和 `/odometry`；如果还保存了去自车点的两路点云，离线输入优先选它们。不要只存已经合并的 `/frontend/frame` 或 `/map.pcd`：两者都无法还原每束光的起点。
3. 运动允许时，从有辨识度的固定结构出发，跨视角重复经过关键区域并返回，尽量留下独立检验段；若只能录一包，可保留后段不用来建图，但必须标注同包，不代表跨场次。结束前先停车、停止输入并等待读数落盘，再申请保存。下次进场前检查支架与场地是否发生变化。

```bash
# Ubuntu 22.04 / ROS 2 Humble；先构建 backend、frontend、bringup 并 source install/setup.bash
# 下列话题为示例，按实际改；驱动已有双话题时不要再拉起单雷达驱动。
ros2 bag record -o "$HOME/field-01" /lidar1/points /lidar2/points /livox/imu \
  /tf /tf_static /odometry /uwb_pose /backend_node/adaptive_state /backend_node/localization_state
# 另一终端，从仓库根运行。先改保存目录，勿指向旧地图。
ros2 launch bringup bringup.launch.py dual_profile:=adaptive use_uwb:=false driver:=false \
  frontend_config:="$PWD/config/lio_tmnt.yaml" backend_config:="$PWD/config/backend_rm_adaptive.yaml" \
  lidar_topic:=/lidar1/points secondary_lidar_topic:=/lidar2/points \
  imu_topic:=/livox/imu imu_acceleration_scale:=1.0
# 收尾。确认 /stop 成功且后端收到末帧后再 save_map。然后停止录包。
ros2 service call /stop std_srvs/srv/Trigger '{}'
ros2 service call /backend_node/save_map std_srvs/srv/Trigger '{}'
```

`imu_acceleration_scale:=1.0` 仅适用于 m/s²；输入为 g 时改为 9.81。`input_type:=livox` 适用于左右分别发布的 `livox_ros_driver2/msg/CustomMsg`，默认按 `timebase + offset_time`；内置单雷达 launch 不会配置两台设备。若支持跨机录制，保持原始传感器时间，不要按订阅回调到达时刻对齐。

## 热切换判据

- `adaptive` 没有 `prior_map`：左雷达完整包初始化，前端固定外参 15 维、异步滑窗，退窗子图的几何经过平滑，全程使用同一原始里程计坐标系。`mapping` 的平滑位姿发布策略与它不完全相同。
- 对回环优化后的关键帧快照统计复见；同一体素相隔 ≥5 s、观测位置相隔 ≥1 m 才算稳定。至少 20 帧、累计 ≥10 m、稳定体素占已见体素 ≥85%、最近 10 m 新确认的稳定体素占稳定总量 ≤2%。默认统计格 0.30 m，`backend_rm_adaptive.yaml` 为 0.50 m；不是前端点云降采样。同一参数 `minimum_distance` 控制最小行程与新颖度统计距离。改变格宽也会影响哪些点有资格进候选图。
- `adaptive.regions` 可指定必访圆区，要求每个区域内有两个满足上述时间和基线的观测位置。**未设区域时，不能把局部重复解释为全场覆盖。** 仅将稳定格内的原始子图点装入候选，不将点替换为统计格中心。
- `VERIFYING` 只使用截点之后的新退窗子图，影子配准不入图；验证 ≥10 s、≥3 m、≥3 次，至少 95% 满足有效、满秩和覆盖要求；修正量 P95 和末帧均需在 0.10 m / 2° 内。超时或失败继续测绘、重新评估。它验证短期匹配一致性，不是独立真值，也不能排除整张图一起漂移。
- 合格后重建先验描述子，关闭回环、冻结先验，向匹配的前端实例和 epoch 重发交接通知。前端停止滑窗，改用约 100 ms 的新增去畸变云，不重新初始化、不启动第二个 TF 发布者。此后 `/backend_node/save_map` 保存冻结先验。全局图仍保留运行轨迹，**不是固定内存**；每次重新统计也有随轨迹增长的成本。
- 看 `/backend_node/adaptive_state`、`/backend_node/localization_state` 和 `/tdt_duet/status`。`DEGRADED` 不向先验写新障碍；`SUSPECT`/`LOST` 的全局输出会冻结并增大协方差，不能将它当作当前测量。`/odometry` 是连续本地预测。切换后不自动解冻旧图，必要时保留原包、另建新版本。`LOST` 禁止自动全场搜索，人工确认环境和可用条件后才调用 `~/relocalize`，不能把重定位请求视为成功证明。

## 离场处理

`zlio_offline` 依赖 NumPy、SciPy、PyYAML、rosbag2_py、rclpy，安装在 backend 包中。输入为 SQLite3 ROS 2 包，或 Radar 采集目录（`rays.cdr`、`events.jsonl`、`lio.yaml`）；以下输出路径均须不存在。离线工具按里程计子系决定双光心外参。子系为 `base_link` 时必须提供录包时的 `base_from_primary`，历史 IMU 包继续用 `sensor.body_from_lidar`。包内必须有同一时基的原始 `/odometry`，缺失时先重放采集。单包禁止混跨重启、时间回退或标定更换。`PointCloud2` 的 `--field`、`--scale`、`--absolute` 与前端配置对应。两路 `CustomMsg` 由包类型识别。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=3
ros2 run backend zlio_offline deskew --bag "$HOME/field-01" --lio "$PWD/config/lio_tmnt.yaml" \
  --left /lidar1/points --right /lidar2/points --odom /odometry --out /tmp/session01
ros2 run backend zlio_offline build --input /tmp/session01/frames --out /tmp/atlas01 \
  --config "$PWD/config/backend.yaml"
(cd /tmp/atlas01 && sha256sum -c SHA256SUMS)
```

1. 对每个采样时刻插值位姿，把两路命中点和对应雷达光心一起变换到 0.30 s 窗口末端，另存来源 ID 和绝对时刻。轨迹覆盖外的点不用；不能用一个虚拟光心代替两个真实光心。
2. **A** 为去畸变、0.09 m 取样的里程计基线；**B** 为两级体素广义 ICP：局部每 12 窗一组，组间邻接和近邻候选，跨组回环要求双向闭合，稀疏鲁棒位姿图首节点固定；**C** 在 B 上进行射线清理、分层加权后再次优化，再按新位姿清理。图优化是独立 CPU 实现，并非对外部项目二进制的测试。
3. 0.15 m 三维 DDA 对同一 0.5 s 时间桶内的左右观测合并投票，截断终点、掠射和遮挡后方。`hits≤8 && free≥5 && free>4×hits` 才标为疑似动态，最终另去掉 `<2` 桶的弱证据。局部 0.45 m 水平格的最低保留点作为近似地面；低矮且弱支持点降权，反复出现的低墙不按高度硬删。坡面、多层地形、长期停放物体仍需人工检查。在线用复见与先验近邻、鲁棒核，不在高频线程重复整场 DDA。
4. `--landmarks` 接无表头的 `x,y,z,X,Y,Z` 对应点 CSV，至少三组非共线，刚体对齐最大残差不超过 0.15 m；`--exclude` 接目标地图系的 `xmin,ymin,zmin,xmax,ymax,zmax` 框，作用于最终导出而非优化。`--config` 指向完整后端配置或节点保存的参数文件（不要传仅有 `extends` 的覆盖文件）。A/B/C 都重写局部云、关键帧、全局 PCD 和 Scan Context，整目录交付，不能只换 PCD。

### 与 HWSentryNav26 的交换

核对的接口：[offline_mapping_optimizer](https://github.com/Polyacetone/HWSentryNav26/tree/f5f941288197e14c867d711a4c4cd85bfd7a3194/utils/cpp/offline_mapping_optimizer)。若已有独立的 GTSAM 4.3 / gtsam_points 环境，可选用原版做第一次位姿优化，避免与本后端 GTSAM 4.2 链接到同一进程。

```bash
ros2 run backend zlio_offline export-hw --input /tmp/session01/frames --out /tmp/exchange01
# 在外部环境对 /tmp/exchange01/hw 的 frame_N.pcd + poses.txt 运行原优化器。
# 保留 timestamps.csv，获得同序 optimized_poses.txt，不要改帧序、缩放或重复施加场地变换。
ros2 run backend zlio_offline build --input /tmp/session01/frames --out /tmp/ext01 \
  --config "$PWD/config/backend.yaml" --hw /tmp/exchange01/hw
```

只回读 `se3(x,y,z,qx,qy,qz,qw)` 优化位姿，核对数量、序号、时间和四元数，再回到双原点射线档案清理；不把外部单原点的过滤结果当作双雷达真值。

## 有先验时启动

在当前后端配置的 `startup_hint` 里填本次 `map ← odom` 的 `x,y,z,yaw_deg`，设 `odom_origin: true`、`enabled: true`。这是出发区粗变换，不是从验证轨迹拟合；若按旧接口给首帧车体提示，设 `odom_origin: false` 并核实 `common.body`。上面 launch 加 `prior_map:=/tmp/atlas01/C` 就直接走 Race。若明确指定 `dual_profile:=race`，缺图即报错。无已知出发区则用无图 Adaptive，不要编造零初值。仅研究盲启时允许显式设置 `recovery.require_hint: false`。

恢复使用 5–8 帧，至少两个不重叠窗口的 `map ← odom` 必须一致（0.25 m / 5°）；启动终值限制 1 m / 20°，运行中按同刻里程计预测限制 0.40 m / 8°，拒绝空间分离且残差接近的已验证候选。近邻检索半径不是校正幅度限制。未收敛但几何充分的跟踪只累计冲突、不加因子，连续冲突或严重模型失效进入恢复。对称位置即使多次得出相同结果也可能错误，故仍需验证起始区与地图版本。
