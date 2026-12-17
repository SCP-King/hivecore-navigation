#!/usr/bin/env bash
# Build a relocatable precompiled ROS 2 binary tarball (install/ only, no src/).
# Usage:
#   ./scripts/pack_sim_binary_release.sh [version]
# Example:
#   ./scripts/pack_sim_binary_release.sh v0.1
set -euo pipefail

VERSION="${1:-v0.1}"
ARCH="$(uname -m)"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
SRC_TAR="${REPO_ROOT}/releases/hivecore-nav-sim-${VERSION}.tar.gz"
OUT_DIR="${REPO_ROOT}/releases"
PKG_NAME="hivecore-nav-sim-bin-${VERSION}-${ARCH}"
OUT_TAR="${OUT_DIR}/${PKG_NAME}.tar.gz"

if [[ ! -f "${SRC_TAR}" ]]; then
  echo "[INFO] 未找到源码包 ${SRC_TAR}，先自动打包源码..."
  "${REPO_ROOT}/scripts/pack_sim_release.sh" "${VERSION}"
fi

if [[ -z "${HIVE2_MOTION_PREFIX:-}" ]]; then
  if [[ -f /opt/hivecore/hive2-motion/1.0.0/install/lib/libmotion_controller.so ]]; then
    export HIVE2_MOTION_PREFIX="/opt/hivecore/hive2-motion/1.0.0/install"
  elif [[ -f /opt/hivecore/hive2-motion/current/install/lib/libmotion_controller.so ]]; then
    export HIVE2_MOTION_PREFIX="/opt/hivecore/hive2-motion/current/install"
  else
    echo "[ERR] 未找到 libmotion_controller.so，请设置 HIVE2_MOTION_PREFIX" >&2
    exit 2
  fi
fi

WORK="$(mktemp -d)"
STAGE="${WORK}/${PKG_NAME}"
trap 'rm -rf "${WORK}"' EXIT

tar -C "${WORK}" -xzf "${SRC_TAR}"
BUILD_WS="${WORK}/hivecore-nav-sim-${VERSION}"

echo "[INFO] 干净环境无符号链接编译中 (${ARCH}, HIVE2_MOTION_PREFIX=${HIVE2_MOTION_PREFIX})..."
(
  cd "${BUILD_WS}"
  env -i HOME="${HOME}" USER="${USER:-$(id -un)}" \
    PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" \
    HIVE2_MOTION_PREFIX="${HIVE2_MOTION_PREFIX}" \
    bash -c 'set -euo pipefail; set +u; source /opt/ros/humble/setup.bash; set -u; colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release'
)

mkdir -p "${STAGE}/config"
# Copy real dereferenced install tree (zero broken symlinks, zero src/ exposure)
cp -aL "${BUILD_WS}/install" "${STAGE}/install"
cp "${BUILD_WS}/config/navigation.yaml" "${STAGE}/config/navigation.yaml"

# Remove colcon build-path metadata that embeds temporary build directory paths
find "${STAGE}/install" -type d -name "__pycache__" -exec rm -rf {} + 2>/dev/null || true

cat > "${STAGE}/setup_runtime.sh" <<'EOF'
#!/usr/bin/env bash
# Relocatable runtime environment loader for hivecore-nav-sim precompiled binary release.
# Usage:
#   source ./setup_runtime.sh
_N01_BIN_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
_N01_INSTALL="${_N01_BIN_ROOT}/install"

if [[ -f /opt/ros/humble/setup.bash ]]; then
  _n01_had_u=0
  [[ $- == *u* ]] && _n01_had_u=1 && set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  [[ "${_n01_had_u}" == "1" ]] && set -u
fi

if [[ -z "${HIVE2_MOTION_PREFIX:-}" ]]; then
  if [[ -f /opt/hivecore/hive2-motion/1.0.0/install/lib/libmotion_controller.so ]]; then
    export HIVE2_MOTION_PREFIX="/opt/hivecore/hive2-motion/1.0.0/install"
  elif [[ -f /opt/hivecore/hive2-motion/current/install/lib/libmotion_controller.so ]]; then
    export HIVE2_MOTION_PREFIX="/opt/hivecore/hive2-motion/current/install"
  fi
fi

_n01_py_site=""
for _cand in "${_N01_INSTALL}"/lib/python*/site-packages "${_N01_INSTALL}"/local/lib/python*/dist-packages; do
  if [[ -d "${_cand}" ]]; then
    _n01_py_site="${_n01_py_site:+${_n01_py_site}:}${_cand}"
  fi
done

export AMENT_PREFIX_PATH="${_N01_INSTALL}${AMENT_PREFIX_PATH:+:${AMENT_PREFIX_PATH}}"
export CMAKE_PREFIX_PATH="${_N01_INSTALL}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"
export PATH="${_N01_INSTALL}/bin${PATH:+:${PATH}}"
export LD_LIBRARY_PATH="${_N01_INSTALL}/lib${HIVE2_MOTION_PREFIX:+:${HIVE2_MOTION_PREFIX}/lib}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
if [[ -n "${_n01_py_site}" ]]; then
  export PYTHONPATH="${_n01_py_site}${PYTHONPATH:+:${PYTHONPATH}}"
fi
export N01_NAV_CONFIG="${_N01_BIN_ROOT}/config/navigation.yaml"

unset _N01_BIN_ROOT _N01_INSTALL _n01_py_site _cand _n01_had_u
EOF
chmod +x "${STAGE}/setup_runtime.sh"

cat > "${STAGE}/README_BIN.md" <<EOF
# HiveCore Navigation — Precompiled Binary Release (${PKG_NAME})

本包为 **预编译二进制版（仅含 \`install/\` 与配置，无需源码编译）**，支持任意目录解压运行。

## 1. 运行环境要求
- **系统与架构**：Ubuntu 22.04 LTS + ROS 2 Humble（\`${ARCH}\`）
- **Python 依赖**：\`numpy\`、\`scipy\`、\`pyyaml\`、\`open3d\`
- **底盘运动库**：需安装 Hive2 \`libmotion_controller.so\`（默认自动查找 \`/opt/hivecore/hive2-motion/1.0.0/install\` 或 \`/opt/hivecore/hive2-motion/current/install\`；若在其他目录，\`source\` 前请先 \`export HIVE2_MOTION_PREFIX=/你的/hive2-motion/install\`）

## 2. 快速启动（解压即用）

\`\`\`bash
tar -xzf ${PKG_NAME}.tar.gz
cd ${PKG_NAME}

# 如 hive2-motion 不在默认目录，先指定路径：
# export HIVE2_MOTION_PREFIX=/your/path/to/hive2-motion/install

# 加载可重定位运行环境（切勿只 source install/setup.bash，请用 setup_runtime.sh）
source ./setup_runtime.sh
\`\`\`

### 启动仿真导航规划栈（终端 1）
\`\`\`bash
# 纯实时雷达模式（无需先验 PCD）
ros2 launch n01_live_navigation sim_navigation.launch.py \\
  use_sim_time:=true \\
  map_mode:=realtime \\
  ground_z_map_m:=0.0 \\
  navigation_speed_mps:=0.4

# 若有静态 PCD 地图：
# ros2 launch n01_live_navigation sim_navigation.launch.py \\
#   use_sim_time:=true map_mode:=offline \\
#   pcd_path:=/abs/path/to/map.pcd pcd_map_frame_asserted:=true \\
#   ground_z_map_m:=0.0 navigation_speed_mps:=0.4
\`\`\`

### 启动 4WS 执行控制器（终端 2）
\`\`\`bash
source ./setup_runtime.sh
ros2 run scan_planner n01_navigation_controller --ros-args \\
  --params-file "\${N01_NAV_CONFIG}" \\
  -p use_sim_time:=true \\
  -p enabled:=true \\
  -p max_speed_mps:=0.4 \\
  -p max_yaw_rate_radps:=0.35 \\
  -p max_accel_mps2:=0.25 \\
  -p require_final_yaw:=true \\
  -p follow_goal_updates:=true
\`\`\`

### 下发测试目标点（终端 3）
\`\`\`bash
source ./setup_runtime.sh
ros2 topic pub --once /move_base_simple/goal geometry_msgs/msg/PoseStamped \\
  "{header: {frame_id: 'map'}, pose: {position: {x: 5.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"
\`\`\`

## 3. 仿真输入/输出话题契约
- **输入**：\`/clock\`（仿真时钟）、\`/odom\`（\`odom->base_link\`）、\`/joint_states\`、\`/robot_description\`、\`/n01/localization/pose\`（\`map->base_link\`）、\`/n01/localization/status\`（\`tracking_ready\`）、\`/cloud_registered_body\`（\`imu_link\` 点云；若仿真直接发 \`map\` 系 \`/cloud\` 与 \`/body_pose\`，启动加 \`start_scan_bridge:=false\`）、\`/move_base_simple/goal\`
- **输出**：\`/cmd_vel\`、\`/n01/navigation/execution_status\`、\`/n01/navigation/rviz/global_path\`、\`/n01/navigation/rviz/execution_path\`
EOF

mkdir -p "${OUT_DIR}"
tar -C "${WORK}" -czf "${OUT_TAR}" "${PKG_NAME}"
ls -lh "${OUT_TAR}"
echo "[OK] Binary release created: ${OUT_TAR}"
