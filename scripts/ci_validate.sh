#!/usr/bin/env bash
# Run in the project's Humble/Fortress image, with /source and /evidence mounted.
set -eo pipefail
export ROS_DOMAIN_ID=173 ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2
export IGN_PARTITION=warehouse_ci
export COLCON_LOG_PATH=/workspace/log
cd /workspace
cp -a /source/src /source/scripts .
collect() {
    local status=$?
    trap - EXIT
    set +e
    if [[ -d log ]]; then cp -a log /evidence/colcon-log; fi
    # ament_python writes pytest.xml directly below each package build dir.
    # Fail an otherwise successful run if its required evidence is missing.
    for package in warehouse_planning warehouse_control; do
        report="build/$package/pytest.xml"
        if [[ -s "$report" ]]; then
            cp --parents "$report" /evidence/ || status=1
        elif (( status == 0 )); then
            echo "Missing test report: $report" >&2
            status=1
        fi
    done
    printf '%s\n' "$status" > /evidence/validation-exit.txt
    exit "$status"
}
trap collect EXIT
source /opt/ros/humble/setup.bash
colcon build --packages-up-to warehouse_control 2>&1 | tee /evidence/build.log
source install/setup.bash
# Always print the test-result summary, including on failure.
test_status=0
colcon test --packages-select warehouse_planning warehouse_control \
    --return-code-on-test-failure 2>&1 | tee /evidence/tests.log || test_status=$?
result_status=0
colcon test-result --verbose 2>&1 | tee /evidence/test-result.log || result_status=$?
if (( test_status || result_status )); then exit 1; fi
# Fail-closed checks include sensor loss both in travel and during recovery.
# The complete moving-obstacle mission is opt-in because it is longer.
cases=(unreachable scan_loss recovery_scan_loss)
if [[ ${1:-smoke} == full ]]; then cases=(normal detour unreachable mid_edge scan_loss recovery_scan_loss); fi
for scenario in "${cases[@]}"; do
    echo "Validating $scenario"
    timeout --kill-after=20s 900s xvfb-run -a -s '-screen 0 640x480x24 -nolisten tcp' \
        python3 -u scripts/validate_autonomous_obstacles.py \
        --case "$scenario" --output "/evidence/$scenario" 2>&1 |
        tee "/evidence/$scenario.log"
done
