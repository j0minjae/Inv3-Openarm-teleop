#!/usr/bin/env bash
#
# Launches the Inverse3 ROS2 bridge with debug.log_timing=true, captures its
# RCLCPP output for 30 seconds, and extracts the periodic
# "Serial Blocking Latency Report" sections into a summary file.
#
# Outputs (written next to this script):
#   latency_raw.txt     - full RCLCPP output for the run
#   latency_summary.txt - only the latency report blocks

set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RAW_LOG="${SCRIPT_DIR}/latency_raw.txt"
SUMMARY_LOG="${SCRIPT_DIR}/latency_summary.txt"
DURATION_SEC=30

# Source the workspace overlay if `inverse3` isn't already on the ROS path.
if ! ros2 pkg prefix inverse3 >/dev/null 2>&1; then
    WS_ROOT="$(cd "${SCRIPT_DIR}/../../../.." && pwd)"
    if [ -f "${WS_ROOT}/install/setup.bash" ]; then
        # shellcheck disable=SC1091
        source "${WS_ROOT}/install/setup.bash"
    fi
fi

echo "Launching inverse3_ros_bridge with debug.log_timing=true for ${DURATION_SEC}s..."
echo "Raw output     -> ${RAW_LOG}"
echo "Summary output -> ${SUMMARY_LOG}"

timeout "${DURATION_SEC}s" ros2 run inverse3 inverse3_ros_bridge \
    --ros-args -p debug.log_timing:=true \
    > "${RAW_LOG}" 2>&1
EXIT_CODE=$?
if [ "${EXIT_CODE}" -ne 0 ] && [ "${EXIT_CODE}" -ne 124 ]; then
    echo "Warning: inverse3_ros_bridge exited with code ${EXIT_CODE} (see ${RAW_LOG})"
fi

# Each report block is exactly 10 lines: a header line containing
# "Serial Blocking Latency Report", 8 stat lines, and a "===...===" footer.
awk '
/Serial Blocking Latency Report/ { remaining = 10 }
remaining > 0 { print; remaining-- }
' "${RAW_LOG}" > "${SUMMARY_LOG}"

REPORT_COUNT=$(grep -c "Serial Blocking Latency Report" "${SUMMARY_LOG}" || true)
echo "Done. Extracted ${REPORT_COUNT} report block(s) into ${SUMMARY_LOG}"
