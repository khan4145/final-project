#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="/home/khan/F1Tenth-Repository"
BAGS_ROOT="${REPO_DIR}/final_exam/bags"

set +u
source /opt/ros/humble/setup.bash
source "${REPO_DIR}/install/setup.bash"
set -u

if [[ $# -ge 1 ]]; then
    BAG_PATH="$1"
else
    BAG_PATH="$(ls -dt "${BAGS_ROOT}"/catalunya_4cars_* 2>/dev/null | head -n 1 || true)"
fi

if [[ -z "${BAG_PATH}" || ! -d "${BAG_PATH}" ]]; then
    echo "No bag directory found under ${BAGS_ROOT}. Pass a bag path explicitly:"
    echo "  $0 /path/to/bag_dir"
    exit 1
fi

echo "Checking ROS 2 bag: ${BAG_PATH}"
ros2 bag info "${BAG_PATH}"
