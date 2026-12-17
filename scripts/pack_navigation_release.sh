#!/usr/bin/env bash
# Build and prove a relocatable, binary-only ROS 2 navigation client release.
# Usage: ./scripts/pack_navigation_release.sh [tag]
set -euo pipefail

TAG="${1:-$(date +%Y%m%d)}"
if [[ ! "${TAG}" =~ ^[A-Za-z0-9][A-Za-z0-9._-]*$ ]]; then
  echo "[ERR] tag 只能包含字母、数字、点、下划线和连字符。" >&2
  exit 2
fi

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
RELEASES_DIR="${REPO_ROOT}/releases"
RELEASE_NAME="n01_navigation_${TAG}"
OUT_DIR="${RELEASES_DIR}/${RELEASE_NAME}"
OUT_TAR="${RELEASES_DIR}/${RELEASE_NAME}.tar.gz"
WORK_ROOT="$(mktemp -d)"
BUILD_WS="${WORK_ROOT}/build_ws"
BUNDLE="${WORK_ROOT}/${RELEASE_NAME}"
PROOF_ROOT=""

cleanup() {
  rm -rf -- "${WORK_ROOT}"
  if [[ -n "${PROOF_ROOT}" ]]; then
    rm -rf -- "${PROOF_ROOT}"
  fi
}
trap cleanup EXIT

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "[ERR] 未找到 /opt/ros/humble/setup.bash。" >&2
  exit 3
fi

detect_hive2_motion() {
  local candidate
  if [[ -n "${HIVE2_MOTION_PREFIX:-}" ]]; then
    candidate="${HIVE2_MOTION_PREFIX}"
    if [[ -f "${candidate}/lib/libmotion_controller.so" ]]; then
      printf '%s\n' "$(cd "${candidate}" && pwd -P)"
      return 0
    fi
    echo "[ERR] HIVE2_MOTION_PREFIX 无效: ${candidate}" >&2
    return 1
  fi
  for candidate in \
    /opt/hivecore/hive2-motion/1.0.0/install \
    /opt/hivecore/hive2-motion/current/install; do
    if [[ -f "${candidate}/lib/libmotion_controller.so" ]]; then
      printf '%s\n' "$(cd "${candidate}" && pwd -P)"
      return 0
    fi
  done
  echo "[ERR] 未找到 Hive2 motion；请设置 HIVE2_MOTION_PREFIX。" >&2
  return 1
}

HIVE2_PREFIX="$(detect_hive2_motion)"

copy_clean() {
  local source_dir="$1"
  local target_dir="$2"
  [[ -d "${source_dir}" ]] || { echo "[ERR] 缺少源码目录: ${source_dir}" >&2; exit 4; }
  mkdir -p "${target_dir}"
  tar -C "${source_dir}" \
    --exclude='__pycache__' --exclude='*.py[co]' --exclude='*.egg-info' \
    --exclude='.git' --exclude='.pytest_cache' \
    --exclude='build' --exclude='install' --exclude='log' \
    -cf - . | tar -C "${target_dir}" -xf -
}

echo "[INFO] 创建临时干净工作区: ${BUILD_WS}"
mkdir -p "${BUILD_WS}/src" "${BUILD_WS}/config"
copy_clean "${REPO_ROOT}/src/scan_planner" "${BUILD_WS}/src/scan_planner"
copy_clean "${REPO_ROOT}/src/n01_live_navigation" "${BUILD_WS}/src/n01_live_navigation"
copy_clean "${REPO_ROOT}/src/n01_static_map" "${BUILD_WS}/src/n01_static_map"
copy_clean "${REPO_ROOT}/src/n01_scan_dynacbf_bridge" "${BUILD_WS}/src/n01_scan_dynacbf_bridge"
copy_clean "${REPO_ROOT}/src/n01_command_observer" "${BUILD_WS}/src/n01_command_observer"
cp "${REPO_ROOT}/config/navigation.yaml" "${BUILD_WS}/config/navigation.yaml"
if [[ -f "${REPO_ROOT}/config/n01_static_tf_params.yaml" ]]; then
  cp "${REPO_ROOT}/config/n01_static_tf_params.yaml" "${BUILD_WS}/config/"
fi

echo "[INFO] 在 env -i 中执行 Release merge-install 编译..."
env -i \
  HOME="${HOME}" USER="${USER:-$(id -un)}" \
  PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" \
  HIVE2_MOTION_PREFIX="${HIVE2_PREFIX}" \
  BUILD_WS="${BUILD_WS}" \
  bash -c 'set -euo pipefail
    set +u
    source /opt/ros/humble/setup.bash
    set -u
    cd "${BUILD_WS}"
    colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release'

mkdir -p "${BUNDLE}/config"
cp -aL "${BUILD_WS}/install" "${BUNDLE}/install"
cp "${BUILD_WS}/config/navigation.yaml" "${BUNDLE}/config/navigation.yaml"
if [[ -f "${BUILD_WS}/config/n01_static_tf_params.yaml" ]]; then
  cp "${BUILD_WS}/config/n01_static_tf_params.yaml" "${BUNDLE}/config/"
fi
# The frozen plan_manage source directory intentionally declares project(scan_planner).
# Publish a metadata-only compatibility package so the delivery contract can resolve
# both the source-component name and its historical runtime package name.
mkdir -p "${BUNDLE}/install/share/ament_index/resource_index/packages" \
  "${BUNDLE}/install/share/plan_manage"
: > "${BUNDLE}/install/share/ament_index/resource_index/packages/plan_manage"
cat > "${BUNDLE}/install/share/plan_manage/package.xml" <<'PLAN_MANAGE_EOF'
<?xml version="1.0"?>
<package format="3">
  <name>plan_manage</name>
  <version>0.0.0</version>
  <description>Compatibility metadata for the frozen plan_manage source component, built as scan_planner.</description>
  <maintainer email="noreply@example.invalid">N-01 release</maintainer>
  <license>Apache-2.0</license>
  <exec_depend>scan_planner</exec_depend>
</package>
PLAN_MANAGE_EOF
find "${BUNDLE}/install" -type d -name __pycache__ -prune -exec rm -rf -- {} +
find "${BUNDLE}/install" -type f \( -name '*.pyc' -o -name '*.pyo' \) -delete
if find "${BUNDLE}/install" -xtype l -print -quit | grep -q .; then
  echo "[ERR] install/ 中存在断裂符号链接。" >&2
  find "${BUNDLE}/install" -xtype l -print >&2
  exit 5
fi

cat > "${BUNDLE}/setup_runtime.sh" <<'RUNTIME_EOF'
#!/usr/bin/env bash
# 必须 source 本文件；可从任意解压目录加载。兼容调用方 set -u。
_n01_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
_n01_install="${_n01_root}/install"
_n01_restore_u=0
[[ $- == *u* ]] && _n01_restore_u=1 && set +u
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "[ERR] 未找到 ROS 2 Humble: /opt/ros/humble/setup.bash" >&2
  return 1 2>/dev/null || exit 1
fi
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

if [[ -z "${HIVE2_MOTION_PREFIX:-}" ]]; then
  if [[ -f /opt/hivecore/hive2-motion/1.0.0/install/lib/libmotion_controller.so ]]; then
    HIVE2_MOTION_PREFIX=/opt/hivecore/hive2-motion/1.0.0/install
  elif [[ -f /opt/hivecore/hive2-motion/current/install/lib/libmotion_controller.so ]]; then
    HIVE2_MOTION_PREFIX=/opt/hivecore/hive2-motion/current/install
  else
    echo "[ERR] 未找到 libmotion_controller.so；请先设置 HIVE2_MOTION_PREFIX。" >&2
    [[ "${_n01_restore_u}" == 1 ]] && set -u
    return 2 2>/dev/null || exit 2
  fi
fi
export HIVE2_MOTION_PREFIX

_n01_python_path=""
for _n01_candidate in \
  "${_n01_install}"/lib/python*/site-packages \
  "${_n01_install}"/local/lib/python*/dist-packages; do
  if [[ -d "${_n01_candidate}" ]]; then
    _n01_python_path="${_n01_python_path:+${_n01_python_path}:}${_n01_candidate}"
  fi
done

export AMENT_PREFIX_PATH="${_n01_install}${AMENT_PREFIX_PATH:+:${AMENT_PREFIX_PATH}}"
export CMAKE_PREFIX_PATH="${_n01_install}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"
export PATH="${_n01_install}/bin${PATH:+:${PATH}}"
export LD_LIBRARY_PATH="${_n01_install}/lib:${HIVE2_MOTION_PREFIX}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
if [[ -n "${_n01_python_path}" ]]; then
  export PYTHONPATH="${_n01_python_path}${PYTHONPATH:+:${PYTHONPATH}}"
fi
export N01_NAV_CONFIG="${_n01_root}/config/navigation.yaml"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

unset _n01_install _n01_python_path _n01_candidate
[[ "${_n01_restore_u}" == 1 ]] && set -u
unset _n01_restore_u _n01_root
RUNTIME_EOF
chmod +x "${BUNDLE}/setup_runtime.sh"

cat > "${BUNDLE}/verify_bundle.sh" <<'VERIFY_EOF'
#!/usr/bin/env bash
set -euo pipefail
BUNDLE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"

if [[ "${N01_VERIFY_IN_CLEAN_ENV:-0}" != 1 ]]; then
  exec env -i \
    HOME="$(mktemp -d /tmp/n01-nav-verify-home.XXXXXX)" \
    USER="${USER:-$(id -un)}" \
    PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" \
    PYTHONDONTWRITEBYTECODE=1 \
    N01_VERIFY_IN_CLEAN_ENV=1 BUNDLE_ROOT="${BUNDLE_ROOT}" \
    bash "${BUNDLE_ROOT}/verify_bundle.sh"
fi
trap 'if [[ -n "${monitor_pid:-}" ]]; then kill -TERM "${monitor_pid}" 2>/dev/null || true; wait "${monitor_pid}" 2>/dev/null || true; fi; rm -rf -- "${HOME}"' EXIT

# shellcheck disable=SC1091
source "${BUNDLE_ROOT}/setup_runtime.sh"

# Safety invariant: realtime startup must never guess the map ground plane.
fail_closed_log="${HOME}/start_navigation_fail_closed.log"
if env -u N01_NAV_GROUND_Z -u N01_NAV_GROUND_A -u N01_NAV_GROUND_B \
    bash "${BUNDLE_ROOT}/start_navigation.sh" realtime \
    >"${fail_closed_log}" 2>&1; then
  echo "[ERR] start_navigation.sh realtime 未提供地面高度却成功启动。" >&2
  cat "${fail_closed_log}" >&2
  exit 9
fi
if ! grep -Fq 'N01_NAV_GROUND_Z' "${fail_closed_log}"; then
  echo "[ERR] start_navigation.sh realtime 未给出明确的地面高度缺失提示。" >&2
  cat "${fail_closed_log}" >&2
  exit 9
fi
echo "[OK] realtime 缺少 N01_NAV_GROUND_Z 时按安全策略拒绝启动"

packages=(
  n01_live_navigation n01_scan_dynacbf_bridge n01_static_map n01_command_observer
  scan_planner scan_planner_msgs bspline_opt path_searching plan_env plan_manage traj_utils
)
for package in "${packages[@]}"; do
  prefix="$(ros2 pkg prefix "${package}")"
  prefix="$(cd "${prefix}" && pwd -P)"
  case "${prefix}/" in
    "${BUNDLE_ROOT}/"*) ;;
    *) echo "[ERR] ${package} 解析到包外: ${prefix}" >&2; exit 10 ;;
  esac
  echo "[OK] package ${package}: ${prefix}"
done

# bridge_smoke_feed intentionally refuses import outside its test-only domain.
# Keep the exhaustive entry-point import isolated without weakening that guard.
ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1 python3 - "${BUNDLE_ROOT}" <<'PY_EOF'
import importlib
import importlib.metadata
import pathlib
import sys

root = pathlib.Path(sys.argv[1]).resolve()

def assert_local(obj, label):
    module = importlib.import_module(obj.__module__) if not hasattr(obj, "__file__") else obj
    path = pathlib.Path(module.__file__).resolve()
    if root not in path.parents:
        raise AssertionError(f"{label} loaded outside bundle: {path}")
    print(f"[OK] import {label}: {path}")

required_modules = (
    "n01_live_navigation.trajectory_monitor",
    "n01_scan_dynacbf_bridge.curve",
)
for module_name in required_modules:
    assert_local(importlib.import_module(module_name), module_name)

for distribution_name in ("n01-live-navigation", "n01-scan-dynacbf-bridge"):
    distribution = importlib.metadata.distribution(distribution_name)
    entries = [ep for ep in distribution.entry_points if ep.group == "console_scripts"]
    if not entries:
        raise AssertionError(f"no console scripts found for {distribution_name}")
    for entry in entries:
        assert_local(entry.load(), f"{distribution_name}:{entry.name}")

# n01_command_observer is an ament_cmake C++ package: it intentionally has no
# Python distribution/console entry points. Verify its installed ROS executable.
observer = root / "install/lib/n01_command_observer/command_observer"
if not observer.is_file():
    raise AssertionError(f"missing command observer executable: {observer}")
print(f"[OK] native entry n01_command_observer: {observer}")
PY_EOF

while IFS= read -r -d '' candidate; do
  description="$(file -b "${candidate}")"
  if [[ "${description}" == ELF* ]] && \
     { [[ "${description}" == *executable* ]] || [[ "${description}" == *"shared object"* ]]; }; then
    ldd_output="$(ldd "${candidate}" 2>&1)" || {
      echo "[ERR] ldd 失败: ${candidate}" >&2
      echo "${ldd_output}" >&2
      exit 20
    }
    if grep -Fq 'not found' <<<"${ldd_output}"; then
      echo "[ERR] 缺少动态库: ${candidate}" >&2
      echo "${ldd_output}" >&2
      exit 21
    fi
  fi
done < <(find "${BUNDLE_ROOT}/install/lib" "${BUNDLE_ROOT}/install/bin" -type f -print0 2>/dev/null)
echo "[OK] install/lib 与 install/bin 的 ELF 动态库检查通过"

# This is a process/import health check, not a network-connectivity test. Use
# local shared memory so it also works in client CI sandboxes that deny sockets.
ROS_DOMAIN_ID=199 FASTDDS_BUILTIN_TRANSPORTS=SHM \
  ros2 run n01_live_navigation n01_hive2_trajectory_monitor \
  >"${HOME}/trajectory_monitor.log" 2>&1 &
monitor_pid=$!
sleep 2
if ! kill -0 "${monitor_pid}" 2>/dev/null; then
  wait "${monitor_pid}" || status=$?
  echo "[ERR] n01_hive2_trajectory_monitor 提前退出 (status=${status:-unknown})" >&2
  cat "${HOME}/trajectory_monitor.log" >&2
  monitor_pid=""
  exit 30
fi
kill -TERM "${monitor_pid}"
wait "${monitor_pid}" 2>/dev/null || true
monitor_pid=""
echo "[OK] trajectory monitor 2 秒存活测试通过"
echo "[OK] bundle verification passed: ${BUNDLE_ROOT}"
VERIFY_EOF
chmod +x "${BUNDLE}/verify_bundle.sh"

cat > "${BUNDLE}/start_navigation.sh" <<'START_EOF'
#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
# shellcheck disable=SC1091
source "${ROOT}/setup_runtime.sh"

MODE="${1:-}"
[[ $# -gt 0 ]] && shift
GROUND_Z="${N01_NAV_GROUND_Z:-}"
GROUND_A="${N01_NAV_GROUND_A:-}"
GROUND_B="${N01_NAV_GROUND_B:-}"
PCD_ARG=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --ground-z|--ground-a|--ground-b)
      [[ $# -ge 2 ]] || { echo "[ERR] $1 缺少数值。" >&2; exit 2; }
      case "$1" in
        --ground-z) GROUND_Z="$2" ;;
        --ground-a) GROUND_A="$2" ;;
        --ground-b) GROUND_B="$2" ;;
      esac
      shift 2
      ;;
    --ground-z=*) GROUND_Z="${1#*=}"; shift ;;
    --ground-a=*) GROUND_A="${1#*=}"; shift ;;
    --ground-b=*) GROUND_B="${1#*=}"; shift ;;
    --*) echo "[ERR] 未知参数: $1" >&2; exit 2 ;;
    *)
      if [[ "${MODE}" == live && -z "${PCD_ARG}" ]]; then
        PCD_ARG="$1"
        shift
      else
        echo "[ERR] 多余参数: $1" >&2
        exit 2
      fi
      ;;
  esac
done

case "${MODE}" in
  live)
    if [[ -z "${PCD_ARG}" ]]; then
      echo "[ERR] 离线模式必须指定 PCD：$0 live <pcd_path> [--ground-z 数值]。" >&2
      exit 2
    fi
    PCD_PATH="$(realpath "${PCD_ARG}")"
    SIDECAR="${PCD_PATH}.n01.json"
    if [[ -f "${SIDECAR}" && ( -z "${GROUND_Z}" || -z "${GROUND_A}" || -z "${GROUND_B}" ) ]]; then
      if ! SIDECAR_VALUES="$(python3 - "${SIDECAR}" <<'PY_EOF'
import json
import math
import pathlib
import sys

path = pathlib.Path(sys.argv[1])
try:
    ground = json.loads(path.read_text(encoding="utf-8"))["ground"]
    values = [float(ground[key]) for key in ("c", "a", "b")]
    if not all(math.isfinite(value) for value in values):
        raise ValueError("non-finite ground plane")
except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
    print(f"无法读取有效的 ground.c/ground.a/ground.b: {exc}", file=sys.stderr)
    raise SystemExit(1)
for value in values:
    print(value)
PY_EOF
)"; then
        echo "[ERR] 地面侧车文件无效: ${SIDECAR}" >&2
        exit 3
      fi
      mapfile -t SIDECAR_GROUND <<<"${SIDECAR_VALUES}"
      [[ -n "${GROUND_Z}" ]] || GROUND_Z="${SIDECAR_GROUND[0]}"
      [[ -n "${GROUND_A}" ]] || GROUND_A="${SIDECAR_GROUND[1]}"
      [[ -n "${GROUND_B}" ]] || GROUND_B="${SIDECAR_GROUND[2]}"
    fi
    ;;
  realtime) ;;
  controller)
    exec ros2 run scan_planner n01_navigation_controller --ros-args \
      --params-file "${N01_NAV_CONFIG}"
    ;;
  *)
    echo "用法: $0 live <pcd_path> [--ground-z Z] [--ground-a A] [--ground-b B] | realtime [地面参数] | controller" >&2
    exit 2
    ;;
esac

if [[ -z "${GROUND_Z}" ]]; then
  echo "[ERR] 无法确定安全的地面高度 ground_z_map_m；请设置 N01_NAV_GROUND_Z、传入 --ground-z，或在离线模式提供 <map>.pcd.n01.json（包含 ground.c/a/b）。拒绝以 0.0 猜测地面。" >&2
  exit 3
fi
GROUND_A="${GROUND_A:-0.0}"
GROUND_B="${GROUND_B:-0.0}"
if ! python3 - "${GROUND_Z}" "${GROUND_A}" "${GROUND_B}" <<'PY_EOF'
import math
import sys
try:
    values = [float(value) for value in sys.argv[1:]]
except ValueError:
    raise SystemExit(1)
raise SystemExit(0 if all(math.isfinite(value) for value in values) else 1)
PY_EOF
then
  echo "[ERR] 地面参数必须是有限数值：ground_z=${GROUND_Z}, ground_a=${GROUND_A}, ground_b=${GROUND_B}。" >&2
  exit 3
fi

if [[ "${MODE}" == live ]]; then
  exec ros2 launch n01_live_navigation live_scan.launch.py \
    map_mode:=offline pcd_path:="${PCD_PATH}" pcd_map_frame_asserted:=true \
    ground_z_map_m:="${GROUND_Z}" ground_slope_x:="${GROUND_A}" ground_slope_y:="${GROUND_B}"
fi
exec ros2 launch n01_live_navigation live_scan.launch.py \
  map_mode:=realtime ground_z_map_m:="${GROUND_Z}" \
  ground_slope_x:="${GROUND_A}" ground_slope_y:="${GROUND_B}"
START_EOF
chmod +x "${BUNDLE}/start_navigation.sh"

cat > "${BUNDLE}/PORT.md" <<PORT_EOF
# N01 导航二进制交付包

本目录是 **ROS 2 Humble / \$(uname -m)** 的客户端二进制交付，版本 \`${RELEASE_NAME}\`。
包内不含源码，可解压到任意路径；运行时必须使用本目录的 \`setup_runtime.sh\`。

## 客户端前置环境

- Ubuntu 22.04、ROS 2 Humble（\`/opt/ros/humble\`）。
- Hive2 motion 安装于 \`/opt/hivecore/hive2-motion/1.0.0/install\` 或
  \`/opt/hivecore/hive2-motion/current/install\`。其他位置请先设置
  \`HIVE2_MOTION_PREFIX=/实际路径/install\`。
- 系统需具备项目运行依赖（包括 numpy、scipy、PyYAML、Open3D 及 ROS/PCL 依赖）。

## 解压与验收

\`\`\`bash
tar -xzf ${RELEASE_NAME}.tar.gz
cd ${RELEASE_NAME}
./verify_bundle.sh
\`\`\`

验收脚本会在空环境中核对 11 个 ROS 包、全部 Python console entry point、所有
ELF 动态依赖，并让轨迹监控节点在隔离的 ROS domain 中运行 2 秒。全部显示
\`[OK]\` 才表示交付环境完整。

## 运行

每个终端可直接使用包装脚本：

\`\`\`bash
# 实时地图模式：必须明确给出地面高度（也可使用 --ground-z）
N01_NAV_GROUND_Z=-0.90 ./start_navigation.sh realtime

# 离线静态地图模式：自动读取 /data/maps/site.pcd.n01.json 的 ground.c/a/b
./start_navigation.sh live /data/maps/site.pcd

# 若没有侧车文件，必须明确给出地面参数；a、b 未指定时默认为 0.0
./start_navigation.sh live /data/maps/site.pcd --ground-z -0.90 --ground-a 0.0 --ground-b 0.0

# 另一终端启动控制器
./start_navigation.sh controller
\`\`\`

也可手动加载环境后运行 ROS 命令：

\`\`\`bash
source ./setup_runtime.sh
ros2 pkg prefix n01_live_navigation
echo "\${N01_NAV_CONFIG}"
\`\`\`

\`setup_runtime.sh\` 会自动设置本包的 AMENT/CMake/Python/动态库搜索路径，
并设置 \`FASTDDS_BUILTIN_TRANSPORTS=UDPv4\`。不要只 source
\`install/setup.bash\`，其中的构建期信息不适合作为可重定位入口。

## 配置与接口

- 主配置：\`config/navigation.yaml\`（环境变量 \`N01_NAV_CONFIG\`）。
- 静态 TF 配置（若项目提供）：\`config/n01_static_tf_params.yaml\`。
- **地面参数是启动必需的安全配置，绝不默认为 0.0。** 离线模式应提供与 PCD
  同名的 \`<map>.pcd.n01.json\`，其中包含有限数值 \`ground.c\`、\`ground.a\`、
  \`ground.b\`；也可设置 \`N01_NAV_GROUND_Z\`（以及可选的
  \`N01_NAV_GROUND_A\`、\`N01_NAV_GROUND_B\`），或传入对应的
  \`--ground-z/--ground-a/--ground-b\`。实时模式必须显式设置
  \`N01_NAV_GROUND_Z\` 或 \`--ground-z\`，缺失或非有限数值会拒绝启动。
- 实时模式需提供定位、TF、点云等机器人侧话题；离线模式还需提供已注册到当前
  map 坐标系的 PCD。控制器输出 \`/cmd_vel\`。
- 默认运行数据位于 \`\${N01_RUNTIME_DIR:-\$HOME/n01_runtime}\`；量产部署建议显式设置
  \`N01_RUNTIME_DIR\` 到可写的数据分区。

## 故障排查

- \`libmotion_controller.so: not found\`：检查或设置 \`HIVE2_MOTION_PREFIX\`。
- \`ros2 pkg prefix\` 指向其他工作区：关闭旧终端，重新 source 本包
  \`setup_runtime.sh\`，或直接运行 \`verify_bundle.sh\`。
- Python ImportError：运行 \`./verify_bundle.sh\`，不要从源码工作区叠加环境。
- 迁移到新目录后无需重编译；若验证失败，保留完整输出交给交付方定位。
PORT_EOF

echo "[INFO] 在临时构建位置先执行 bundle 自检..."
env -i HOME="${HOME}" USER="${USER:-$(id -un)}" \
  PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" \
  bash "${BUNDLE}/verify_bundle.sh"

# The client archive must never contain interpreter caches, including caches
# generated by a dependency that ignores PYTHONDONTWRITEBYTECODE.
find "${BUNDLE}/install" -type d -name __pycache__ -prune -exec rm -rf -- {} +
find "${BUNDLE}/install" -type f \( -name '*.pyc' -o -name '*.pyo' \) -delete

mkdir -p "${RELEASES_DIR}"
tar -C "${WORK_ROOT}" -czf "${OUT_TAR}.tmp" "${RELEASE_NAME}"
mv -f -- "${OUT_TAR}.tmp" "${OUT_TAR}"

# Keep a client-inspectable unpacked copy next to the archive.
OUT_TMP="${RELEASES_DIR}/.${RELEASE_NAME}.tmp.$$"
rm -rf -- "${OUT_TMP}"
cp -a "${BUNDLE}" "${OUT_TMP}"
rm -rf -- "${OUT_DIR}"
mv -- "${OUT_TMP}" "${OUT_DIR}"

echo "[INFO] 将 tarball 解压到独立 /tmp 目录并执行最终可重定位验证..."
PROOF_ROOT="$(mktemp -d /tmp/n01-navigation-relocation.XXXXXX)"
tar -C "${PROOF_ROOT}" -xzf "${OUT_TAR}"
env -i HOME="${HOME}" USER="${USER:-$(id -un)}" \
  PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" \
  bash "${PROOF_ROOT}/${RELEASE_NAME}/verify_bundle.sh"

echo "[OK] 客户端导航交付包创建并完成异路径验收:"
echo "     ${OUT_TAR}"
echo "     ${OUT_DIR}/"
