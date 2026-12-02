# fastlio_mid360_d1r

基于 [`liangheming/FASTLIO2_ROS2`](https://github.com/liangheming/FASTLIO2_ROS2)（commit `7baa59f`）演进的 ROS 2 Humble 激光惯性里程计（LIO）、位姿图优化建图（PGO）与先验地图重定位/跟踪（Localizer）工程，通过独立配置档案同时兼容 **Livox MID-360**（360° 全向非重复扫描）与 **Seyond Hummingbird D1-R**（前向固态视场）。

## 核心特性

- **双雷达零改码切换**：通过启动参数 `sensor:=mid360` 或 `sensor:=d1r` 自动加载完全隔离的前端、建图与定位参数文件：
  - `sensor:=mid360` → `lio_mid360.yaml` + `pgo_mid360.yaml` / `localizer_mid360.yaml`
  - `sensor:=d1r` → `lio_d1r.yaml` + `pgo_d1r.yaml` / `localizer_d1r.yaml`
- **前端 LIO（`fastlio2`）**：
  - 同时支持 Livox `CustomMsg` / `PointCloud2` 与 Seyond `PointCloud2` 逐点去畸变，支持独立陀螺仪时延补偿（`imu_gyro_time_offset`）；
  - 静止窗口方差检验与重力模长自标定、无 `180°` 奇异水平世界系初始化；
  - 可选全量保留（`all`，适配 MID-360）或 42 向法向桶均衡采样（`normal`，适配 D1-R）及水平/垂直解耦退化抑制。
- **后端 PGO（`pgo`）**：
  - Z 向探针 + 两阶段子图 GICP（按需回退高质量 2D 粗搜种子）；
  - 水平墙面与地面高程解耦的回环协方差模型（`directional_covariance`），单向退化走廊自动释放延伸轴自由度防滑移；
  - 支持多层楼重力锁死 4-DOF 闭环（防楼板翘曲）、跨层高度门控（防楼梯井跨层误吸）及前向固态视场门控；
  - 支持同步录制原始 rosbag、定时或信号触发自动排空存图退出。
- **先验地图定位（`localizer`）**：
  - 启动一次性构建双分辨率地图 KD-Tree，双线程解耦 `10 Hz` 全局位姿/TF 发布与 `1 Hz` 粗-精两阶段 GICP 跟踪；
  - 支持启动自动加载地图与自动重定位、RViz `2D Pose Estimate`（`/initialpose`）点选重定位及 `/localizer/relocalize` / `/localizer/relocalize_check` 服务；
  - 自动结合前端重力姿态解析正立初值（D1-R 倒装 IMU 无需手动加 `180°` 横滚偏置），并内置重定位多偏航重试、跟踪防跳变保护、连续拒止后高置信漂移拉回及 4-DOF 重力锁定。

详细架构与参数设计依据见 [`docs/DESIGN_NOTES.md`](docs/DESIGN_NOTES.md)。

## 仓库结构

```text
fastlio_mid360_d1r/
├── docs/
│   └── DESIGN_NOTES.md          # 双雷达隔离设计与参数说明
├── scripts/
│   └── run_mapping.sh           # 按时间戳隔离日志的一键启动脚本
└── src/
    ├── interface/               # SaveMaps.srv / Relocalize.srv / IsValid.srv 服务定义
    ├── fastlio2/
    │   ├── config/
    │   │   ├── lio_d1r.yaml
    │   │   └── lio_mid360.yaml
    │   └── src/
    ├── localizer/
    │   ├── config/
    │   │   ├── localizer_d1r.yaml
    │   │   └── localizer_mid360.yaml
    │   ├── launch/
    │   │   └── localization.launch.py
    │   ├── rviz/localizer.rviz
    │   └── src/
    └── pgo/
        ├── config/
        │   ├── pgo_d1r.yaml
        │   ├── pgo_mid360.yaml
        │   └── seyond_d1r.yaml  # Seyond D1-R ROS 2 驱动默认配置
        ├── launch/
        │   ├── mapping.launch.py
        │   └── sensor.launch.py # 统一驱动入口（sensor:=d1r | mid360）
        ├── rviz/pgo.rviz
        ├── scripts/             # 自动存图与录包辅助节点
        └── src/
```

## 依赖与编译

### 依赖环境
- Ubuntu 22.04 + ROS 2 Humble
- C++17、PCL、Eigen3、yaml-cpp、OpenMP
- Sophus（`>= 1.22`）
- GTSAM（`>= 4.2`）
- `livox_ros_driver2`（可选，MID-360 驱动及 `CustomMsg` 模式依赖；未安装时仍可编译运行 `PointCloud2` 与 D1-R）
- `seyond`（可选，D1-R 实机驱动 `seyond_node` 运行时依赖；仅离线回放 bag 时无需安装）

### 编译步骤

```bash
source /opt/ros/humble/setup.bash
# 若 Sophus / GTSAM / livox_ros_driver2 安装在独立路径，先加入 CMAKE_PREFIX_PATH 或 source 对应 setup.bash
colcon build --symlink-install --packages-select interface fastlio2 pgo localizer --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 运行与使用

启动后请保持载体静止 1~2 秒完成 IMU 静止重力自标定，随后开始移动建图。

### 1. Livox MID-360 建图

```bash
# 终端 1：启动 MID-360 雷达驱动（若驱动已由系统服务拉起则跳过）
ros2 launch pgo sensor.launch.py sensor:=mid360

# 终端 2：启动 MID-360 LIO + PGO 建图（可选开启 RViz、同步录包、限时自动存图）
ros2 launch pgo mapping.launch.py sensor:=mid360
ros2 launch pgo mapping.launch.py sensor:=mid360 rviz:=true record_bag:=true max_duration:=600 map_name:=run01
```

### 2. Seyond D1-R 建图

> D1-R 实机运行前请先确保雷达网口已附加 `172.168.1.x/24` 地址并启动 PTP 主时钟（`ptp4l`）锁定时间。

```bash
# 终端 1：启动 D1-R 雷达驱动（默认加载 pgo/config/seyond_d1r.yaml，可用 d1r_config:=... 覆盖）
ros2 launch pgo sensor.launch.py sensor:=d1r

# 终端 2：启动 D1-R LIO + PGO 建图
ros2 launch pgo mapping.launch.py sensor:=d1r
ros2 launch pgo mapping.launch.py sensor:=d1r rviz:=true
```

也可使用日志分目录脚本启动：

```bash
SENSOR=mid360 RVIZ=false bash scripts/run_mapping.sh
SENSOR=d1r RVIZ=true bash scripts/run_mapping.sh
```

### 3. 保存地图

- **服务调用手动存图**（保存 `map.pcd`、优化位姿 `poses.txt`、前端位姿 `poses_raw.txt` 及关键帧 `patches/`）：
  ```bash
  ros2 service call /pgo/save_maps interface/srv/SaveMaps \
    "{file_path: '/path/to/save_dir', save_patches: true}"
  ```
- **开启 `max_duration` 时提前安全收尾存图并停止录包**：
  ```bash
  pkill -USR1 -f auto_save_timer.py
  ```

### 4. 离线回放 rosbag 建图

```bash
# 终端 1：按对应雷达型号启动建图节点
ros2 launch pgo mapping.launch.py sensor:=mid360   # 或 sensor:=d1r

# 终端 2：回放原始数据包，播放完毕等待数秒后调用 /pgo/save_maps 保存
ros2 bag play /path/to/bag --rate 1.0 --delay 2
```

### 5. 先验地图定位（`localizer`）

支持启动载图后在 RViz 中用 **2D Pose Estimate（`/initialpose`）** 点选初值，也支持服务调用或启动自动重定位（D1-R 与 MID-360 均直接输入正立地图系下的 `x, y, z, yaw`）：

```bash
# 交互模式：加载先验地图并打开 RViz，用 2D Pose Estimate 点选机器人位置
ros2 launch localizer localization.launch.py \
  sensor:=d1r map_path:=/path/to/map.pcd rviz:=true

# 自动重定位模式（已知起点/充电桩位姿，或离线回放验证）
ros2 launch localizer localization.launch.py \
  sensor:=mid360 map_path:=/path/to/map.pcd \
  auto_relocalize:=true init_x:=0.0 init_y:=0.0 init_z:=0.0 init_yaw:=0.0

# 服务触发重定位（pcd_path 留空可复用已加载地图）与状态查询
ros2 service call /localizer/relocalize interface/srv/Relocalize \
  "{pcd_path: '', x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, pitch: 0.0, roll: 0.0}"
ros2 service call /localizer/relocalize_check interface/srv/IsValid "{code: 0}"
```

定位节点直接输出 `map -> odom` TF、`/localizer/odom`（`10 Hz` 全局位姿）、`/localizer/path`（全局轨迹）与 `/localizer/map_cloud`（`transient_local` 单次发布）。

## 开源许可与来源说明

本项目基于 [`liangheming/FASTLIO2_ROS2`](https://github.com/liangheming/FASTLIO2_ROS2)（MIT License），详见根目录 [`LICENSE`](LICENSE) 与 [`NOTICE.md`](NOTICE.md)。
