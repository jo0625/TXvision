#!/usr/bin/env bash
set -euo pipefail

MAIN_REPO="/home/jo/Documents/Codex/rm_vision/rm_auto_aim"
TRACKER_REPO="/home/jo/Documents/Codex/rm_vision/outputs/single_armor_test_20261113/rm_auto_aim"

usage() {
  cat <<'EOF'
用法:
  bash switch_rotating_ab.sh a         # 切到 分支A：整车旋转-迟滞跟板
  bash switch_rotating_ab.sh b         # 切到 分支B：整车旋转-锁中心反陀螺
  bash switch_rotating_ab.sh baseline  # 切回 11/28 原始基线：整车旋转测试（需重编 tracker）
  bash switch_rotating_ab.sh status    # 查看当前分支状态
EOF
}

mode="${1:-status}"
case "$mode" in
  a|A|hysteresis|迟滞跟板)
    git -C "$MAIN_REPO" checkout 整车旋转-迟滞跟板
    git -C "$TRACKER_REPO" checkout 整车旋转-迟滞跟板-tracker
    ;;
  b|B|anti_spin|锁中心反陀螺)
    git -C "$MAIN_REPO" checkout 整车旋转-锁中心反陀螺
    git -C "$TRACKER_REPO" checkout 整车旋转-锁中心反陀螺-tracker
    ;;
  baseline|原始基线)
    git -C "$MAIN_REPO" checkout 整车旋转测试
    git -C "$TRACKER_REPO" checkout 整车旋转测试-tracker
    echo "注意：切回 11/28 原始基线后如需运行，请先重新编译一次 armor_tracker。"
    ;;
  status)
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac

echo "=== 当前检出分支 ==="
echo "主工作区: $(git -C "$MAIN_REPO" branch --show-current) ($(git -C "$MAIN_REPO" rev-parse --short HEAD))"
echo "测试树  : $(git -C "$TRACKER_REPO" branch --show-current) ($(git -C "$TRACKER_REPO" rev-parse --short HEAD))"
bash "$TRACKER_REPO/tools/single_armor_test/start_full_aim.sh" --check
