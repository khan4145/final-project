#!/usr/bin/env bash
set -euo pipefail
REPO_DIR="/home/khan/F1Tenth-Repository"
FINAL_DIR="${REPO_DIR}/final_exam"
STAMP="$(date +%Y%m%d_%H%M%S)"
BAG_DIR="${FINAL_DIR}/bags/catalunya_4cars_${STAMP}"
LOG_DIR="${FINAL_DIR}/logs"
mkdir -p "${FINAL_DIR}/bags" "${LOG_DIR}"

set +u
source /opt/ros/humble/setup.bash
set -u
cd "${REPO_DIR}"
echo '[1/4] Building updated four-car packages...'
colcon build --packages-select f1tenth_gym_ros controllers
set +u
source "${REPO_DIR}/install/setup.bash"
set -u

LAUNCH_PID=''
BAG_PID=''
cleanup() {
  echo 'Stopping recording and simulation...'
  if [[ -n "${BAG_PID}" ]] && kill -0 "${BAG_PID}" 2>/dev/null; then
    kill -INT "${BAG_PID}" 2>/dev/null || true
    wait "${BAG_PID}" 2>/dev/null || true
  fi
  if [[ -n "${LAUNCH_PID}" ]] && kill -0 "${LAUNCH_PID}" 2>/dev/null; then
    kill -INT "${LAUNCH_PID}" 2>/dev/null || true
    wait "${LAUNCH_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

echo '[2/4] Launching 4 cars: primary fast + 3 normal secondary...'
ros2 launch f1tenth_gym_ros gym_bridge_launch.py >"${LOG_DIR}/four_car_sim.log" 2>&1 &
LAUNCH_PID=$!
sleep 12

# Fail early if bridge/launch exited (commonly due to unsupported num_agents in gym backend).
if ! kill -0 "${LAUNCH_PID}" 2>/dev/null; then
  echo 'Launch exited. See final_exam/logs/four_car_sim.log'
  tail -80 "${LOG_DIR}/four_car_sim.log"
  exit 1
fi

echo '[3/4] Recording all four-car ROS topics...'
ros2 bag record -a -o "${BAG_DIR}" >"${LOG_DIR}/four_car_bag.log" 2>&1 &
BAG_PID=$!
sleep 3

echo '[4/4] Simulation is running. Lap timer is inside launch.'
echo "Bag output: ${BAG_DIR}"
echo 'Waiting for 10 clean laps. Press Ctrl+C any time to stop safely.'
last_line=0
while kill -0 "${LAUNCH_PID}" 2>/dev/null; do
  current_line=$(wc -l < "${LOG_DIR}/four_car_sim.log")
  if (( current_line > last_line )); then
    sed -n "$((last_line + 1)),${current_line}p" "${LOG_DIR}/four_car_sim.log"
    last_line=${current_line}
  fi
  if grep -q 'SUCCESS:' "${LOG_DIR}/four_car_sim.log"; then
    echo '10 consecutive collision-free laps reported. Finalizing ROS bag...'
    sleep 5
    break
  fi
  sleep 2
done
