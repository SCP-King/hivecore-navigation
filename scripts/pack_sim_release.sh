#!/usr/bin/env bash
# Build a clean, self-contained ROS 2 source package for Hive2 simulation trials.
# Usage:
#   ./scripts/pack_sim_release.sh [version]
# Example:
#   ./scripts/pack_sim_release.sh v0.1
set -euo pipefail

VERSION="${1:-v0.1}"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
PKG_NAME="hivecore-nav-sim-${VERSION}"
OUT_DIR="${REPO_ROOT}/releases"
STAGE_ROOT="$(mktemp -d)"
STAGE="${STAGE_ROOT}/${PKG_NAME}"
trap 'rm -rf "${STAGE_ROOT}"' EXIT

mkdir -p "${OUT_DIR}" "${STAGE}/src" "${STAGE}/config"

copy_clean() {
  local src="$1"
  local dst="$2"
  mkdir -p "${dst}"
  tar -C "${src}" \
    --exclude='__pycache__' \
    --exclude='*.pyc' \
    --exclude='*.pyo' \
    --exclude='*.egg-info' \
    --exclude='.git' \
    --exclude='.pytest_cache' \
    --exclude='build' \
    --exclude='install' \
    --exclude='log' \
    -cf - . | tar -C "${dst}" -xf -
}

copy_clean "${REPO_ROOT}/src/scan_planner" "${STAGE}/src/scan_planner"
copy_clean "${REPO_ROOT}/src/n01_live_navigation" "${STAGE}/src/n01_live_navigation"
copy_clean "${REPO_ROOT}/src/n01_static_map" "${STAGE}/src/n01_static_map"
copy_clean "${REPO_ROOT}/src/n01_scan_dynacbf_bridge" "${STAGE}/src/n01_scan_dynacbf_bridge"
copy_clean "${REPO_ROOT}/src/n01_command_observer" "${STAGE}/src/n01_command_observer"
cp "${REPO_ROOT}/config/navigation.yaml" "${STAGE}/config/navigation.yaml"

cat > "${STAGE}/build.sh" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "[ERR] 未找到 /opt/ros/humble/setup.bash，请确认已安装 ROS 2 Humble。" >&2
  exit 1
fi

if [[ -z "${HIVE2_MOTION_PREFIX:-}" ]]; then
  if [[ -f /opt/hivecore/hive2-motion/1.0.0/install/lib/libmotion_controller.so ]]; then
    export HIVE2_MOTION_PREFIX="/opt/hivecore/hive2-motion/1.0.0/install"
  elif [[ -f /opt/hivecore/hive2-motion/current/install/lib/libmotion_controller.so ]]; then
    export HIVE2_MOTION_PREFIX="/opt/hivecore/hive2-motion/current/install"
  else
    echo "[ERR] 未找到 libmotion_controller.so；请先设置环境变量，例如：" >&2
    echo "      export HIVE2_MOTION_PREFIX=/path/to/hive2-motion/install" >&2
    exit 2
  fi
fi

echo "[INFO] HIVE2_MOTION_PREFIX=${HIVE2_MOTION_PREFIX}"
set +u
source /opt/ros/humble/setup.bash
set -u
cd "${WS}"
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
echo "[INFO] 编译完成！使用前请执行：source ${WS}/install/setup.bash"
EOF
chmod +x "${STAGE}/build.sh"

cat > "${STAGE}/README_SIM.md" <<'EOF'
# HiveCore Navigation — Simulation Baseline (`hivecore-nav-sim`)

本源码包提供 Hive2 四轮转向（4WS）自主导航核心闭环（全局 A* 规划 + 实时激光融合动态避障 B-spline + 4WS 轨迹筛查与 50 Hz 闭环控制 + 礼让/安全回退脱困），面向 **ROS 2 Humble（Ubuntu 22.04）仿真环境**（MuJoCo / Gazebo / Isaac Sim）开箱即用。

---

## 1. 包含的 ROS 2 Package

- `src/scan_planner/`（6 个子包）：`scan_planner_msgs`、`plan_env`、`path_searching`、`bspline_opt`、`traj_utils`、`plan_manage`（含规划节点 `scan_planner_node` 与统一控制器 `n01_navigation_controller`）
- `src/n01_live_navigation/`：运动补偿桥接、地面投影、动态障碍追踪、4WS 轨迹筛查（`n01_hive2_trajectory_monitor`）、目标门控与运行时监督
- `src/n01_static_map/`：静态 PCD 地图加载与体素化（离线先验地图模式可选）
- `config/navigation.yaml`：导航与控制器运行参数

---

## 2. 环境依赖与一键编译

### 前置依赖
- Ubuntu 22.04 + ROS 2 Humble（需 `eigen3`、`tf2`、`pcl`/`open3d`、`python3-numpy`、`python3-scipy`、`python3-yaml`）
- Hive2 运动学库 `libmotion_controller.so` 及头文件（默认自动查找 `/opt/hivecore/hive2-motion/1.0.0/install` 或 `/opt/hivecore/hive2-motion/current/install`，若在其他路径请通过 `HIVE2_MOTION_PREFIX` 指定）

### 编译
```bash
# 如 hive2-motion 不在默认 /opt/hivecore/hive2-motion 下，先指定路径：
# export HIVE2_MOTION_PREFIX=/your/path/to/hive2-motion/install

./build.sh
source install/setup.bash
```

---

## 3. 仿真对接话题与坐标系契约

### 仿真环境需提供的输入话题
| 话题 | 消息类型 | 坐标系 / 说明 |
| :--- | :--- | :--- |
| `/clock` | `rosgraph_msgs/Clock` | `use_sim_time:=true` 时由仿真发布 |
| `/odom` | `nav_msgs/Odometry` | `odom -> base_link` 高频里程计 |
| `/joint_states` | `sensor_msgs/JointState` | 4 个转向/驱动轮及腿关节状态 |
| `/robot_description` | `std_msgs/String` | Hive2 URDF（Transient Local） |
| `/n01/localization/pose` | `nav_msgs/Odometry` | `map -> base_link` 全局位姿（仿真可直接发真值） |
| `/n01/localization/status` | `diagnostic_msgs/DiagnosticArray` | 定位就绪状态（`tracking_ready`） |
| `/cloud_registered_body` | `sensor_msgs/PointCloud2` | 雷达系 `imu_link` 点云（由 `n01_live_scan_bridge` 转到 `map` 系发布 `/cloud`） |
| `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | `map` 系目标位姿 |

> 如果仿真直接发布 `map` 系的 `/cloud` 与 `/body_pose`，启动时可传 `start_scan_bridge:=false`。

### 导航输出话题
| 话题 | 消息类型 | 说明 |
| :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/Twist` | 控制器 50 Hz 速度指令（`linear.x`, `angular.z`） |
| `/n01/navigation/execution_status` | `std_msgs/String` (JSON) | 执行状态、阶段（`MOVING`/`ROTATING`/`REVERSING`/`FINAL_APPROACH`/`ARRIVED`）与阻断原因 |
| `/n01/navigation/rviz/global_path` | `nav_msgs/Path` | 全局绕行参考路径 |
| `/n01/navigation/rviz/execution_path` | `nav_msgs/Path` | 当前执行局部 B-spline 曲线 |

---

## 4. 仿真快速启动

### 4.1 启动导航规划与监控栈
```bash
source install/setup.bash

# 方式 A：纯实时雷达模式（无需先验 PCD，适合空地/动态仿真）
ros2 launch n01_live_navigation sim_navigation.launch.py \
  use_sim_time:=true \
  map_mode:=realtime \
  ground_z_map_m:=0.0 \
  navigation_speed_mps:=0.4

# 方式 B：带静态 PCD 先验地图模式
ros2 launch n01_live_navigation sim_navigation.launch.py \
  use_sim_time:=true \
  map_mode:=offline \
  pcd_path:=/abs/path/to/your_sim_map.pcd \
  pcd_map_frame_asserted:=true \
  ground_z_map_m:=0.0 \
  navigation_speed_mps:=0.4
```

### 4.2 启动闭环执行控制器并下发目标
```bash
# 终端 2：启动 4WS 执行控制器（enabled:=true 直接允许输出 /cmd_vel）
ros2 run scan_planner n01_navigation_controller --ros-args \
  --params-file config/navigation.yaml \
  -p use_sim_time:=true \
  -p enabled:=true \
  -p max_speed_mps:=0.4 \
  -p max_yaw_rate_radps:=0.35 \
  -p max_accel_mps2:=0.25 \
  -p require_final_yaw:=true \
  -p follow_goal_updates:=true

# 终端 3：向 /move_base_simple/goal 发一个测试目标点 (x=5.0, y=0.0)
ros2 topic pub --once /move_base_simple/goal geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 5.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"
```

### 运行日志目录
默认写入 `${N01_RUNTIME_DIR:-$HOME/n01_runtime}/`（含 `run_logs/`、`run_cmd/`、`local_attempts/`），可通过环境变量 `N01_RUNTIME_DIR` 自定义。
EOF

OUT_TAR="${OUT_DIR}/${PKG_NAME}.tar.gz"
tar -C "${STAGE_ROOT}" -czf "${OUT_TAR}" "${PKG_NAME}"
ls -lh "${OUT_TAR}"
echo "[OK] Source release created: ${OUT_TAR}"
