# TMNT 双雷达无先验 SLAM

基于 [z-localization 的 dev/no-prior-slam](https://github.com/Combat-Algorithm-Team/z-localization/commit/ce765286e3026f1baa8691db08373707e8a1b113)。前端、后端、消息和启动文件在同一个 ROS 2 包 `zlio` 中，前后端独立运行。双 MID-360 共用主 IMU，采用 15 维状态和局部惯性滑窗。驱动包 `livox_ros_driver2` 由父工作区提供。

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

保留上游作者署名和 [GPL-2.0-only 许可证](LICENSE)。
