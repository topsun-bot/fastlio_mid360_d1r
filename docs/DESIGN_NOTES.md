# 双雷达兼容架构与参数设计说明

本工程在同一套 ROS 2 源码下同时支持 **Livox MID-360**（360° 全向非重复扫描雷达）与 **Seyond Hummingbird D1-R**（140°×100° 前向固态雷达）。两款雷达的参数文件完全物理隔离，底层传感器专属逻辑均由 YAML 开关控制，互不干扰。

---

## 1. 配置文件映射关系

| 启动参数 | 前端配置（`fastlio2`） | 后端配置（`pgo`） | 默认话题与消息类型 |
| :--- | :--- | :--- | :--- |
| `sensor:=d1r`（默认） | `src/fastlio2/config/lio_d1r.yaml` | `src/pgo/config/pgo_d1r.yaml` | `/iv_points`（`PointCloud2`）+ `/iv_imu` |
| `sensor:=mid360` | `src/fastlio2/config/lio_mid360.yaml` | `src/pgo/config/pgo_mid360.yaml` | `/livox/lidar`（`CustomMsg`）+ `/livox/imu` |

---

## 2. 前端 LIO（`fastlio2`）差异化设计说明

| 模块 | `lio_mid360.yaml`（MID-360） | `lio_d1r.yaml`（D1-R） | 设计原因 |
| :--- | :--- | :--- | :--- |
| **点云解析与帧末时间** | `lidar_type: livox`（或 `livox_pcl2`），滤除 `line >= 4` 与异常回波 `tag`，抽稀前统计整帧真实 `full_end_ms` | `lidar_type: seyond`，校验逐点相对时间戳 | 剔除 MID-360 飞点/多路径噪点标签；在按 `lidar_filter_num` 抽稀前获取真实帧末时间，防止运动去畸变时间轴截断。 |
| **IMU 单位与静止重力自标定** | `imu_acc_scale: 9.81`，`imu_init_num: 100` | `imu_acc_scale: 1.0`，`imu_init_num: 100` | Livox 驱动输出加速度单位为 `g`，Seyond 为 `m/s²`；利用静止窗口实测加速度模长自动标定当地重力加速度常量，消除常值模长偏差引发的室外高程漂移，并采用无 `180°` 奇异正交基兼容正装与倒装 IMU。 |
| **外参矩阵（`r_il`, `t_il`）** | `r_il = I_3`，`t_il = [-0.011, -0.02329, 0.04412]` | `r_il = diag(1, -1, -1)`，`t_il = [0, 0, 0]` | 分别对应 Livox 官方内置 IMU 出厂外参与 D1-R 绕 X 轴翻转 `180°` 的安装坐标定义。 |
| **降采样与观测选择** | `filter_num: 6`, `scan_res: 0.15`, `map_res: 0.30`, `max_range: 30.0`, `sample_mode: all` | `filter_num: 3`, `scan_res: 0.12`, `map_res: 0.15`, `max_range: 50.0`, `sample_mode: normal (1500)` | D1-R 前向近处地面点极密，需 42 向法向桶均衡采样防止地面淹没立面墙体；MID-360 单帧点数适中且 360° 自然均匀分布，全量保留可完整保留远端走廊端墙的纵向约束。 |
| **过程噪声与水平退化抑制** | `na/ng: 0.01`, `ieskf_max_iter: 5`, `degen_enable: false` | `na/ng: 0.1`, `ieskf_max_iter: 4`, `degen_enable: true` | 前端将垂直面（`|n_z| >= 0.7`）与水平墙面分离统计，仅对水平弱轴做 Schur 降权而不削弱高程/坡道约束；MID-360 依靠 360° 前后视场保持完整端墙权重以防长走廊纵向滞后。 |

---

## 3. 后端 PGO（`pgo`）差异化设计说明

| 模块 | `pgo_mid360.yaml`（MID-360） | `pgo_d1r.yaml`（D1-R） | 设计原因 |
| :--- | :--- | :--- | :--- |
| **视场角候选门控** | `loop_view_gate_enabled: false` | `loop_view_gate_enabled: true`（`95°` 光轴夹角 + `140°×100°` 视锥重叠率 `>= 0.5`） | D1-R 仅前向可见，反向经过同一区域时点云不重叠，需视场门控拒止假匹配；MID-360 为 360° 全向视场，正反向与路口横穿重访均可闭环。 |
| **消息同步与检测间隔** | `ExactTime(1000)` + `min_loop_detect_duration: 1.5` | `ExactTime(1000)` + `min_loop_detect_duration: 5.0` | 大容量精确时间戳同步防止回环计算峰值期静默丢帧；MID-360 缩短检测间隔可在走廊重访段连续打上多帧回环，消除单点回环旋转铰接造成的走廊分岔。 |
| **重力锁死 4-DOF 闭环** | `loop_gravity_align: true`, `odom_rp_std: 0.0005` | `loop_gravity_align: false`, `odom_rp_std: -1.0` | 多层建筑窄走廊子图 GICP 易耦合微小俯仰/横滚伪旋转导致高层楼板翘曲；锁定 Roll/Pitch 仅在 `X, Y, Z, Yaw` 4-DOF 施加回环修正可保持各层楼板严格水平平行。 |
| **时间/里程与跨层高度隔离** | `loop_time_tresh: 25.0`, `loop_min_travel_dist: 25.0`, `loop_max_z_dist: 1.2` | `loop_time_tresh: 60.0`, `loop_min_travel_dist: 20.0`, `loop_max_z_dist: -1.0` | `25 s / 25 m` 支持室内 `"8"` 字局部环路及时闭合；`loop_max_z_dist: 1.2` 阻断上下多层同一楼梯井时的跨层假回环。 |
| **方向解耦协方差与粗搜门控** | `loop_coarse_min_inlier_ratio: 0.72` + 单向走廊转角纵向放行 | 默认 `0.50` 内点率门控 | 两阶段 GICP 收敛后独立评估水平双轴特征值与地面支撑点，单向走廊（`weak >= 1`）弱轴自动放大方差最高 `10,000` 倍防止走廊滑移，同时在拐入正交横走廊首次观测到端墙时放行纵向锁死修正。 |
