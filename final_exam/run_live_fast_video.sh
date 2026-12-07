#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="/home/khan/F1Tenth-Repository"
FINAL_DIR="${REPO_DIR}/final_exam"
LOG_DIR="${FINAL_DIR}/logs"
SPEEDUP="${1:-3.8}"
mkdir -p "${LOG_DIR}"

set +u
source /opt/ros/humble/setup.bash
source "${REPO_DIR}/install/setup.bash"
set -u

OPP_PERIOD=$(python3 -c "print(f'{max(0.004, 0.02 / ${SPEEDUP}):.4f}')")

PIDS=()
cleanup() {
    echo "Stopping live fast simulation..."
    for pid in "${PIDS[@]:-}"; do
        if kill -0 "${pid}" 2>/dev/null; then
            kill -INT "${pid}" 2>/dev/null || true
        fi
    done
    sleep 1
    for pid in "${PIDS[@]:-}"; do
        if kill -0 "${pid}" 2>/dev/null; then
            kill -TERM "${pid}" 2>/dev/null || true
        fi
    done
}
trap cleanup EXIT INT TERM

echo "Starting Catalunya 2-car simulation at ${SPEEDUP}x speed (~4.5-5 min for 10 laps)..."
ros2 launch f1tenth_gym_ros gym_bridge_launch.py sim_speedup:="${SPEEDUP}" >"${LOG_DIR}/fast_sim.log" 2>&1 &
PIDS+=($!)
sleep 4

ros2 run controllers opp_normal_driver_node --ros-args -p control_period:="${OPP_PERIOD}" >"${LOG_DIR}/fast_opp.log" 2>&1 &
PIDS+=($!)
sleep 1

ros2 run controllers ego_fast_gap_node >"${LOG_DIR}/fast_ego.log" 2>&1 &
PIDS+=($!)

: > "${LOG_DIR}/fast_lap_timer.log"
ros2 run controllers lap_timer_node --ros-args -p time_scale:="${SPEEDUP}" -p results_file:="${LOG_DIR}/fast_lap_results.txt" >"${LOG_DIR}/fast_lap_timer.log" 2>&1 &
TIMER_PID=$!
PIDS+=("${TIMER_PID}")

# Open a visible terminal window on screen showing the live Lap Timer output!
if [[ -n "${DISPLAY:-}" ]] && command -v gnome-terminal >/dev/null 2>&1; then
    gnome-terminal --title="F1TENTH Lap Recorder (10 Clean Laps)" --geometry=95x22+960+60 -- bash -c "
        echo '=== F1TENTH CATALUNYA 2-CAR LIVE LAP RECORDER (${SPEEDUP}x SPEED) ==='
        echo 'Main car: ego_fast_gap_node (high speed) | Secondary car: opp_normal_driver_node (normal speed)'
        echo ''
        tail -f '${LOG_DIR}/fast_lap_timer.log'
    " &
    PIDS+=($!)
fi

while kill -0 "${TIMER_PID}" 2>/dev/null; do
    if grep -q "SUCCESS:" "${LOG_DIR}/fast_lap_timer.log"; then
        echo ""
        cat "${LOG_DIR}/fast_lap_timer.log"
        echo "10 clean laps completed in fast live simulation!"
        sleep 3
        break
    fi
    sleep 1
done
