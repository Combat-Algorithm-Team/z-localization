# Z-LIO 仓库整理记录

日期：2026-12-10。分支名按用户要求使用 `dev/duet-liadr`。

## 基线与范围

参考仓库为 https://github.com/Combat-Algorithm-Team/z-localization.git ，main 为 `76e126328b670adc92981d9b4900cc059a6f2343`。新仓库保留其完整 Git 历史，变更直接基于该 main；`git diff origin/main` 可审查完整派生差异。

双雷达与局部滑窗来源是本地 `04_工程工作区/tdt-duet/src/frontend`。该目录原本没有独立 Git 元数据，且同时承载 joint 与 fixed_lag 两种模式。本次提取 15 维模式为 Z-LIO 默认方案，原目录和远端 Radar 部署保留作兼容与历史对照。

## 文件组织

根目录的文件和目录名称集合与参考 main 一致。`src/` 下完整保留 `frontend`、`backend`、`bringup`、`localization_interfaces`、`livox_ros_driver2` 五包，没有再增加 `tdt_duet` 包。

| 原内容 | 新位置 / 处理 |
| --- | --- |
| `tdt-duet/src/frontend` | `src/frontend`，保留双源、固定外参、滑窗及 joint 对照代码 |
| 原独立安装的后端与接口 | 使用 main 随仓库提供的 `src/backend`、`src/localization_interfaces` |
| 启动入口 | 沿用 main 的 `src/bringup/launch/bringup.launch.py`，增加副雷达及逐点时间参数传递 |
| 配置生成脚本中的 15 维覆盖 | 显式写入 `config/lio.yaml`，无需依赖模拟器生成才能启用 |
| 旧 provenance | `docs/tdt-duet-provenance.json`，保留原基线文件哈希并补充迁移来源 |
| 算法说明 | `docs/fixed-lag.md`、`src/frontend/docs/joint-eskf.md` |
| 双雷达、滑窗单元测试 | `src/frontend/test/unit`，构建目标 `zlio_dual_test` |
| 上游单雷达回归输入 | `src/frontend/test/lio-single.yaml`，保持上游原配置内容 |
| 新组合回归 | `src/bringup/test/test_dual_pipeline.py`，检查两路点、15 维、子图、后端与尾窗保存 |
| 旧 `scripts/` 和 MuJoCo `qa/` | 留在原工程，不将模拟器私有包或宿主路径引入本仓库必需依赖 |

32 个 `frontend/src` 算法文件与本地来源逐字节相同。ROS 节点仅调整产品错误提示和默认副点云话题，算法及旧 topic/frame/config 名称保留。

## 默认行为

- `duet.enabled=true`、`duet.fixed_lag=true`，前端为固定外参 15 维；21 维 joint 仅为显式对照模式。
- 前端 20 ms 最小步长、60 ms 采样历史、450–750 目标点、最多两轮；初始化优化根体素 0.5 m。
- 启动使用 `pointcloud2`、冷重置、`mapping`；UWB 与先验图默认关闭，后端全局图 `fixed_lag_seconds=0`。
- 外参必须由使用者标定；默认副→主单位变换仅为可解析的格式示例。
- 上游驱动、后端和接口源码保持 main 内容。没有更新 Radar/NUC 的运行服务，也没有执行实体雷达或机器人控制。

## 迁移验证

验证环境：本机 Docker 中既有 `Combat_Sentry2026`，Ubuntu 22.04.5 / ROS 2 Humble / aarch64。独立副本位于 `/tmp/z-lio-20261210`；GTSAM 4.2.0（`4f66a491ffc83cf092d0d818b11dc35135521612`）和既有 Livox-SDK2 在 `/tmp/z-lio-deps` 构建，不覆盖系统库。

首次完整 Release 构建五包全部成功；上游后端出现 Boost ARM64 ABI 提示，驱动输出 APR 路径，均未阻止构建。`ros2 launch bringup bringup.launch.py --show-args` 成功，副雷达与逐点时间参数可见。

首轮测试保留了三个失败及其原因：

1. 地图权限回归以 root 运行，测试自身明确拒绝；改用非特权 UID 65534 运行，不改动后端测试。
2. `ExpiredHistoryDeclinesWarmResetWithoutMutation` 对 `q.inverse()*q` 的误差范数要求精确为零，ARM64 出现约 `1.39e-41` 的舍入。改成逐字段精确相等，直接检查全部状态和协方差未改变，没有增加容差或放宽断言。
3. 新双雷达集成测试中，默认 0.1 s 关键帧间隔不接纳最后 0.02 s 的短尾子图为独立关键帧。夹具显式设置 0.001 s 最大间隔，使每份子图均保存，再核对最终时间戳；不改变产品后端策略。

最终以 UID/GID 65534 完整回归：`colcon test-result` 报告 **308 tests, 0 errors, 0 failures, 0 skipped**。五个包测试均完成。该计数遵循 colcon 汇总口径，包含 CTest 包装测试及其内部测试项。

新双雷达组合测试通过，实收两路非零点数、前端 `state_dimension=15`、滑窗非空子图、全局里程计，调用 `/stop` 后等待同戳 `map → odom`，保存后从 `keyframes.txt` 读回最终 10.0 s 时间戳并确认 PCD 子图存在。测试使用合成静止房间点云和主 IMU，不是实物或全场精度评估。

同时通过：根目录名称集合与 main 完全一致、五包 XML 解析、全部 Python 语法、修改文档相对链接、`git diff --check`。后端、接口及驱动源码与 main 无差异，前端 `src/` 下全部 32 个算法文件与提取来源相同。

完整构建、首轮失败和最终通过日志保存在工作区 `测试数据/测试结果/z-lio/20261210_仓库整理/`，不将构建产物和采集数据提交到仓库。容器在本次验证前处于停止状态，验证收尾后恢复停止。
