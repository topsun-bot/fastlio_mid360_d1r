# fastlio_mid360_d1r

基于 [`liangheming/FASTLIO2_ROS2`](https://github.com/liangheming/FASTLIO2_ROS2)（commit `7baa59f`）演进的 ROS 2 Humble 激光惯性里程计（LIO）与位姿图优化（PGO）建图工程，通过独立配置档案同时兼容 **Livox MID-360**（360° 全向非重复扫描）与 **Seyond Hummingbird D1-R**（前向固态视场）。

## 核心特性

- **双雷达零改码切换**：通过启动参数 `sensor:=mid360` 或 `sensor:=d1r` 自动加载完全隔离的前后端参数文件：
  - `sensor:=mid360` → `lio_mid360.yaml` + `pgo_mid360.yaml`
  - `sensor:=d1r` → `lio_d1r.yaml` + `pgo_d1r.yaml`
- **前端 LIO（`fastlio2`）**：
  - 同时支持 Livox `CustomMsg` / `PointCloud2` 与 Seyond `PointCloud2` 逐点去畸变；
  - 静止窗口方差检验与重力模长自标定、无 `180°` 奇异水平世界系初始化；
  - 可选全量保留（`all`，适配 MID-360）或 42 向法向桶均衡采样（`normal`，适配 D1-R）及水平/垂直解耦退化抑制。
- **后端 PGO（`pgo`）**：
  - Z 向探针 + 两阶段子图 GICP（按需回退高质量 2D 粗搜种子）；
  - 水平墙面与地面高程解耦的回环协方差模型（`directional_covariance`），单向退化走廊自动释放延伸轴自由度防滑移；
  - 支持多层楼重力锁死 4-DOF 闭环（防楼板翘曲）、跨层高度门控（防楼梯井跨层误吸）及前向固态视场门控；
  - 支持同步录制原始 rosbag、定时或信号触发自动排空存图退出。

详细架构与参数设计依据见 [`docs/DESIGN_NOTES.md`](docs/DESIGN_NOTES.md)。

## 仓库结构

```text
fastlio_mid360_d1r/
├── docs/
│   └── DESIGN_NOTES.md          # 双雷达隔离设计与参数说明
├── scripts/
│   └── run_mapping.sh           # 按时间戳隔离日志的一键启动脚本
└── src/
    ├── interface/               # SaveMaps.srv 地图保存服务定义
    ├── fastlio2/
    │   ├── config/
    │   │   ├── lio_d1r.yaml
    │   │   └── lio_mid360.yaml
    │   └── src/
    └── pgo/
        ├── config/
        │   ├── pgo_d1r.yaml
        │   └── pgo_mid360.yaml
        ├── launch/
        │   ├── mapping.launch.py
        │   └── sensor.launch.py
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
- `livox_ros_driver2`（可选：编译时自动检测；若未安装，仍可编译并运行 `PointCloud2` 模式与 D1-R）

### 编译步骤

```bash
source /opt/ros/humble/setup.bash
# 若 Sophus / GTSAM / livox_ros_driver2 安装在独立路径，先加入 CMAKE_PREFIX_PATH 或 source 对应 setup.bash
colcon build --symlink-install --packages-select interface fastlio2 pgo --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 运行与使用

启动后请保持载体静止 1~2 秒完成 IMU 静止重力自标定，随后开始移动建图。

### 1. Livox MID-360 建图

```bash
# 终端 1：启动 MID-360 雷达驱动（若驱动已由系统服务拉起则跳过）
ros2 launch pgo sensor.launch.py

# 终端 2：启动 MID-360 LIO + PGO 建图（可选开启 RViz、同步录包、限时自动存图）
ros2 launch pgo mapping.launch.py sensor:=mid360
ros2 launch pgo mapping.launch.py sensor:=mid360 rviz:=true record_bag:=true max_duration:=600 map_name:=run01
```

### 2. Seyond D1-R 建图

```bash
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

## 开源许可与来源说明

本项目基于 [`liangheming/FASTLIO2_ROS2`](https://github.com/liangheming/FASTLIO2_ROS2)（MIT License），详见根目录 [`LICENSE`](LICENSE) 与 [`NOTICE.md`](NOTICE.md)。
