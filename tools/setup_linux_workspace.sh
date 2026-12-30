#!/usr/bin/env bash
set -euo pipefail

# One-click setup for Ubuntu 22.04 + ROS 2 Humble workspace containing rm_auto_aim (TXvision).
# Expected layout: <WS_ROOT>/src/rm_auto_aim (cloned from jo0625/TXvision)

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJ_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"
WS_ROOT="$(cd -- "$PROJ_ROOT/../.." && pwd)"

echo "=== [1/5] Checking ROS 2 Humble & Hikrobot MVS SDK ==="
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ERROR: ROS 2 Humble not found at /opt/ros/humble/setup.bash" >&2
  echo "Please install ROS 2 Humble Desktop first: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html" >&2
  exit 1
fi
if [[ ! -d /opt/MVS/include || ! -d /opt/MVS/lib/64 ]]; then
  echo "WARNING: Hikrobot MVS SDK not found in /opt/MVS." >&2
  echo "hik_camera requires /opt/MVS (install official MVS Linux x86_64 .deb before building hik_camera)." >&2
fi

echo "=== [2/5] Setting up Python venv ($WS_ROOT/.venv) ==="
if [[ ! -x "$WS_ROOT/.venv/bin/python" ]]; then
  python3 -m venv --system-site-packages "$WS_ROOT/.venv"
fi
"$WS_ROOT/.venv/bin/pip" install --upgrade pip
"$WS_ROOT/.venv/bin/pip" install -r "$PROJ_ROOT/requirements-yolo.txt"

echo "=== [3/5] Exporting OpenVINO 384x512 FP16 model ==="
MODEL_DIR="$PROJ_ROOT/deployment/yolo_v8_gray140_candidate_20260826"
OV_DIR="$MODEL_DIR/model_384x512_openvino_model"
if [[ ! -f "$OV_DIR/model.xml" ]]; then
  if [[ ! -f "$MODEL_DIR/model.pt" ]]; then
    echo "ERROR: Missing $MODEL_DIR/model.pt" >&2
    exit 1
  fi
  "$WS_ROOT/.venv/bin/python" - "$MODEL_DIR/model.pt" "$OV_DIR" <<'PYEOF'
import shutil, sys
from pathlib import Path
from ultralytics import YOLO

pt_path = Path(sys.argv[1])
target_dir = Path(sys.argv[2])
exported = Path(YOLO(str(pt_path)).export(format="openvino", imgsz=(384, 512), half=True))
if exported.resolve() != target_dir.resolve():
    if target_dir.exists():
        shutil.rmtree(target_dir)
    shutil.move(str(exported), str(target_dir))
print(f"Exported OpenVINO model to: {target_dir}")
PYEOF
else
  echo "OpenVINO model already exists: $OV_DIR"
fi

echo "=== [4/5] Building ROS 2 workspace ($WS_ROOT) ==="
set +u
source /opt/ros/humble/setup.bash
set -u
cd "$WS_ROOT"
colcon build --symlink-install --packages-up-to auto_aim_bringup

echo "=== [5/5] Post-install tips ==="
echo "1) Serial port permission (run once, then re-login):"
echo "     sudo usermod -aG dialout \$USER"
echo "2) Lock CPU governor to performance for 75+ FPS OpenVINO inference:"
echo "     echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor"
echo "3) Launch experiment console (GUI):"
echo "     bash $PROJ_ROOT/tools/run_experiment_test.sh"
echo "   Or headless (no GUI, higher FPS):"
echo "     bash $PROJ_ROOT/tools/run_experiment_test.sh --headless"
echo "4) Analyze recorded rosbag:"
echo "     source /opt/ros/humble/setup.bash && source $WS_ROOT/install/setup.bash"
echo "     python3 $PROJ_ROOT/tools/analyze_exp_bag.py $WS_ROOT/runs"
