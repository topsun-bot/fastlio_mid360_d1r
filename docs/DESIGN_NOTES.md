# 双雷达兼容架构与参数设计说明

本工程在同一套 ROS 2 源码下同时支持 **Livox MID-360**（360° 全向非重复扫描雷达）与 **Seyond Hummingbird D1-R**（140°×100° 前向固态雷达）。两款雷达的参数文件完全物理隔离，底层传感器专属逻辑均由 YAML 开关控制，互不干扰。

---

## 1. 配置文件映射关系

| 启动参数 | 驱动配置（`sensor.launch.py`） | 前端配置（`fastlio2`） | 后端配置（`pgo`） | 定位配置（`localizer`） | 默认话题与消息类型 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `sensor:=d1r`（默认） | `src/pgo/config/seyond_d1r.yaml`（`seyond_node`） | `src/fastlio2/config/lio_d1r.yaml` | `src/pgo/config/pgo_d1r.yaml` | `src/localizer/config/localizer_d1r.yaml` | `/iv_points`（`PointCloud2`）+ `/iv_imu` |
| `sensor:=mid360` | `livox_ros_driver2` `MID360_config.json`（`livox_ros_driver2_node`） | `src/fastlio2/config/lio_mid360.yaml` | `src/pgo/config/pgo_mid360.yaml` | `src/localizer/config/localizer_mid360.yaml` | `/livox/lidar`（`CustomMsg`）+ `/livox/imu` |

---

## 2. 前端 LIO（`fastlio2`）差异化设计说明

| 模块 | `lio_mid360.yaml`（MID-360） | `lio_d1r.yaml`（D1-R） | 设计原因 |
| :--- | :--- | :--- | :--- |
| **点云解析与帧末时间** | `lidar_type: livox`（或 `livox_pcl2`），滤除 `line >= 4` 与异常回波 `tag`，抽稀前统计整帧真实 `full_end_ms` | `lidar_type: seyond`，校验逐点相对时间戳 | 剔除 MID-360 飞点/多路径噪点标签；在按 `lidar_filter_num` 抽稀前获取真实帧末时间，防止运动去畸变时间轴截断。 |
| **IMU 单位与静止重力自标定** | `imu_acc_scale: 9.81`，`imu_init_num: 100` | `imu_acc_scale: 1.0`，`imu_init_num: 100` | Livox 驱动输出加速度单位为 `g`，Seyond 为 `m/s²`；利用静止窗口实测加速度模长自动标定当地重力加速度常量，消除常值模长偏差引发的室外高程漂移，并采用无 `180°` 奇异正交基兼容正装与倒装 IMU。 |
| **外参矩阵（`r_il`, `t_il`）** | `r_il = I_3`，`t_il = [-0.011, -0.02329, 0.04412]` | 实机标定 `r_il`（名义 `diag(1, -1, -1)` 叠加 IMU-雷达实测装配角 `(-1.33°, -0.01°, +1.64°)`），`t_il = [0, 0, 0]` | Livox 采用官方内置 IMU 出厂外参；D1-R 当前值为本台实机 4 组独立 bag 无标定板标定结果（`lio_node` 启动时内置 SVD 正交化保护）。更换其他 D1-R 设备时请重新标定或先恢复名义阵 `diag(1, -1, -1)`。 |
| **陀螺仪独立时延补偿** | `imu_gyro_time_offset: 0.0`（关闭） | `imu_gyro_time_offset: 0.005`（`+5 ms`） | 当前实机测试发现 D1-R 陀螺仪信号相对加速度计与激光时间戳延后约 `5 ms`（`200 Hz` 下约 1 个采样周期），开启后仅对角速度做线性插值超前对齐而保持加速度计时间戳不变；该值为实机测试结果，不一定符合所有 D1-R 硬件批次/固件，换机时需重新核验（设为 `0.0` 即零开销关闭）。 |
| **降采样与观测选择** | `filter_num: 6`, `scan_res: 0.15`, `map_res: 0.30`, `max_range: 30.0`, `sample_mode: all` | `filter_num: 3`, `scan_res: 0.12`, `map_res: 0.15`, `max_range: 50.0`, `sample_mode: normal (1500)` | D1-R 前向近处地面点极密，需 42 向法向桶均衡采样防止地面淹没立面墙体；MID-360 单帧点数适中且 360° 自然均匀分布，全量保留可完整保留远端走廊端墙的纵向约束。 |
| **过程噪声与水平退化抑制** | `na/ng: 0.01`, `ieskf_max_iter: 5`, `degen_enable: false` | `na/ng: 0.1`, `ieskf_max_iter: 4`, `degen_enable: true` | 前端将垂直面（`|n_z| >= 0.7`）与水平墙面分离统计，仅对水平弱轴做 Schur 降权而不削弱高程/坡道约束；MID-360 依靠 360° 前后视场保持完整端墙权重以防长走廊纵向滞后。 |

---

## 3. 后端 PGO（`pgo`）差异化设计说明

| 模块 | `pgo_mid360.yaml`（MID-360） | `pgo_d1r.yaml`（D1-R） | 设计原因 |
| :--- | :--- | :--- | :--- |
| **视场角候选门控** | `loop_view_gate_enabled: false` | `loop_view_gate_enabled: true`（`95°` 光轴夹角 + `140°×100°` 视锥重叠率 `>= 0.5`，同向 `<= 45°` 重访支持居中去漂移兜底；`view_r_il` 与前端 `r_il` 保持一致） | D1-R 仅前向可见，反向经过同一区域时点云不重叠，需视场门控拒止假匹配；当大环路返回小房间出现沿光轴的米级平移漂移时，仅对同向重访（`<= 45°`）启用居中视锥重叠检测，既防止漏掉真回环，又避免近直角门口视角绕过门控；MID-360 为 360° 全向视场，正反向与路口横穿重访均可闭环。 |
| **消息同步与并发执行** | `MultiThreadedExecutor(2)` + 双 `MutuallyExclusive` 回调组 + `ExactTime(1000)` + `min_loop_detect_duration: 1.5` | `MultiThreadedExecutor(2)` + 双 `MutuallyExclusive` 回调组 + `ExactTime(1000)` + `min_loop_detect_duration: 5.0` | `m_io_group`（`syncCB`，点云反序列化 `pcl::fromROSMsg` 移出锁外）与 `m_pgo_group`（`timerCB` + `/pgo/save_maps`）分线程并发执行，避免 GICP/GTSAM 回环优化或存图阻塞高频消息入队，同时串行保护内部 `SimplePGO` 状态；大容量 `ExactTime(1000)` 防止峰值期丢帧；MID-360 缩短检测间隔可在走廊重访段连续打上多帧回环，消除单点回环旋转铰接造成的走廊分岔。 |
| **重力锁死 4-DOF 闭环** | `loop_gravity_align: true`, `odom_rp_std: 0.0005` | `loop_gravity_align: true`, `odom_rp_std: 0.0005` | 两款雷达统一启用重力锁定 4-DOF 闭环（仅在 `X, Y, Z, Yaw` 施加回环修正，并锁定相邻帧 Roll/Pitch 漂移方差），防止局部子图 6-DOF GICP 耦合 `1°~2°` 虚假俯仰/横滚角将整栋建筑拉斜翘曲。 |
| **时间/里程与跨层高度隔离** | `loop_time_tresh: 25.0`, `loop_min_travel_dist: 25.0`, `loop_max_z_dist: 1.2`, `loop_search_radius: 3.0` | `loop_time_tresh: 60.0`, `loop_min_travel_dist: 20.0`, `loop_max_z_dist: -1.0`, `loop_search_radius: 5.5` | MID-360 的 `25 s / 25 m` 支持室内 `"8"` 字局部环路及时闭合，`loop_max_z_dist: 1.2` 阻断跨层楼梯井假回环；D1-R 将搜索半径放宽至 `5.5 m` 以覆盖长距离单向环路累积的 `3~4 m` 终点漂移。 |
| **方向解耦协方差与粗搜门控** | `loop_coarse_max_shift: 1.8`, `loop_coarse_min_inlier_ratio: 0.72` + 单向走廊转角纵向放行 | `loop_coarse_max_shift: 4.5`, `loop_coarse_min_inlier_ratio: 0.60` | 两阶段 GICP 收敛后独立评估水平双轴特征值与地面支撑点，单向走廊（`weak >= 1`）弱轴自动放大方差最高 `10,000` 倍防止走廊滑移；粗搜平移兜底按内点率与双轴强约束门控，确保大偏移回环（如 `~4 m` 起点房间闭合）稳定且无假匹配。 |

---

## 4. 先验地图定位（`localizer`）差异化设计说明

| 模块 | `localizer_mid360.yaml`（MID-360） | `localizer_d1r.yaml`（D1-R） | 设计原因 |
| :--- | :--- | :--- | :--- |
| **滑窗点云累积** | `scan_accumulate_frames: 3` | `scan_accumulate_frames: 5` | 利用前端 `lio_odom` 将近 `0.3~0.5 s` 扫描变换到最新帧 `body` 系融合；D1-R 前向 `140°×100°` 视场相对较窄，累积 5 帧可显著丰富墙体与拐角约束。 |
| **倒装 IMU 正立初值映射** | `upright_initial_pose: true`, `sensor_r_il: I_3` | `upright_initial_pose: true`, `sensor_r_il` 与 `lio_d1r.yaml` 同步 | 剥离当前 `lio_odom` 偏航角、保留真实重力倾角与倒装外参，使 `/initialpose` 与 `/localizer/relocalize` 传入的 `(x, y, z, yaw)` 在两款雷达上均代表正立地图朝向，D1-R 无需手动加 `180°` 横滚偏置。 |
| **配准与跟踪保护** | 粗-精 GICP（`0.25/0.15 m`）、`inl >= 0.45`、`rmse <= 0.13 m`、`gravity_align_update: true` | 粗-精 GICP（`0.30/0.15 m`）、`inl >= 0.45`、`rmse <= 0.12 m`、`gravity_align_update: true` | 目标地图 KD-Tree 在载图时一次性构建；重定位支持 `±45°` 多偏航全局择优；持续跟踪开启 `1.5 m / 15°` 防跳变门控与连续拒止后高置信（`>= 75%`）漂移拉回，且锁定 Roll/Pitch 仅做 4-DOF 修正。 |
| **并发与话题输出** | 双线程执行器 + `ExactTime(200)` + `transient_local` `/localizer/map_cloud` | 同左 | 1 Hz GICP 耗时不阻塞 `10 Hz` `map -> odom` TF 与 `/localizer/odom`、`/localizer/path` 实时发布；地图点云仅在载图时发布一次，避免高带宽重发。 |
