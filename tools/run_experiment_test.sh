#!/usr/bin/env bash
set -eo pipefail
EXPERIMENT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
EXPERIMENT_TEMPLATE="$EXPERIMENT_ROOT/../outputs/single_armor_test_20261113/rm_auto_aim/tools/single_armor_test"
EXPERIMENT_DEPENDENCY_ROOT="$(/usr/bin/python3 -B -c 'import json,sys; print(json.load(open(sys.argv[1]))["dependency_root"])' "$EXPERIMENT_TEMPLATE/runtime_paths.json")"
source /opt/ros/humble/setup.bash
source "$EXPERIMENT_ROOT/install/setup.bash"
# Match the command-line TF overlay and middleware.
source "$EXPERIMENT_DEPENDENCY_ROOT/work/tf_deadlock/install/local_setup.bash"
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-198}"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI
if [[ "${1:-}" == "--headless" ]]; then
    shift
    exec ros2 launch auto_aim_bringup experiment_test.launch.py "project_root:=$EXPERIMENT_ROOT" "$@"
fi
exec /usr/bin/python3 "$EXPERIMENT_ROOT/auto_aim_bringup/scripts/experiment_console.py" --project-root "$EXPERIMENT_ROOT" "$@"
