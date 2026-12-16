#!/usr/bin/env bash
# Internal GUI lifecycle helper for the repository-owned FAST-LIO2 backend.
set -eo pipefail
set +u

MODE="${1:-}"
shift || true

source /opt/ros/humble/setup.bash
N01_PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)"
source "$N01_PROJECT_ROOT/scripts/lib/ros_transport.sh"
n01_configure_project_transport
source "$N01_PROJECT_ROOT/scripts/lib/slam_runtime.sh"
n01_source_slam_runtime
source "$N01_PROJECT_ROOT/install/local_setup.bash"

if [[ ! -w "${HOME}/.ros/log" ]]; then
  export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/n01_ros_fast_lio_log}"
  export ROS_HOME="${ROS_HOME:-/tmp/n01_ros_fast_lio_home}"
  mkdir -p "${ROS_LOG_DIR}" "${ROS_HOME}"
fi

source "$N01_PROJECT_ROOT/scripts/lib/localization_cpu.sh"
case "${MODE}" in
  localization)
    exec "${N01_LOC_EXEC_PREFIX[@]}" ros2 launch n01_fast_lio fast_lio_nav_bridge.launch.py "$@"
    ;;
  mapping)
    # Keep pose/status and wheel visualization for the GUI, but omit the two
    # navigation-only point-cloud consumers during pure mapping.
    exec "${N01_LOC_EXEC_PREFIX[@]}" ros2 launch n01_fast_lio fast_lio_realtime_nav_bridge.launch.py \
      operation_mode:=mapping enable_nav_bridge:=false "$@"
    ;;
  realtime)
    exec "${N01_LOC_EXEC_PREFIX[@]}" ros2 launch n01_fast_lio fast_lio_realtime_nav_bridge.launch.py operation_mode:=realtime "$@"
    ;;
  *)
    echo "usage: $0 {localization|mapping|realtime} [launch arguments...]" >&2
    exit 2
    ;;
esac
