#!/usr/bin/env bash
set -eo pipefail
EXPERIMENT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
WS_ROOT="$(cd -- "$EXPERIMENT_ROOT/../.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ -f "$WS_ROOT/install/setup.bash" ]]; then
  source "$WS_ROOT/install/setup.bash"
elif [[ -f "$EXPERIMENT_ROOT/install/setup.bash" ]]; then
  source "$EXPERIMENT_ROOT/install/setup.bash"
else
  echo "尚未编译工作区，请先运行: bash $EXPERIMENT_ROOT/tools/setup_linux_workspace.sh" >&2
  exit 1
fi
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}"
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-198}"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI

headless=false
extra_args=()
for arg in "$@"; do
  case "$arg" in
    --headless) headless=true ;;
    --no-bag) extra_args+=("record_bag:=false") ;;
    --bag) extra_args+=("record_bag:=true") ;;
    *) extra_args+=("$arg") ;;
  esac
done

if "$headless"; then
  exec ros2 launch auto_aim_bringup experiment_test.launch.py "project_root:=$EXPERIMENT_ROOT" "${extra_args[@]}"
fi
exec /usr/bin/python3 "$EXPERIMENT_ROOT/auto_aim_bringup/scripts/experiment_console.py" --project-root "$EXPERIMENT_ROOT" "${extra_args[@]}"
