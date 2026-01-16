#!/bin/bash
# 오류 발생 시 디버깅 정보를 저장하는 스크립트

TIMESTAMP=$(date +%Y%m%d_%H%M%S)
DEBUG_DIR="/home/jin/ros2_prj/sim_ws/src/svg_mppi_driver/config/debug_history"
ERROR_TYPE="${1:-unknown_error}"
TEST_NAME="${2:-test_${TIMESTAMP}}"

# 디렉토리 생성
mkdir -p "${DEBUG_DIR}/${TEST_NAME}"

# 디버깅 정보 저장
cat > "${DEBUG_DIR}/${TEST_NAME}/error_${ERROR_TYPE}_${TIMESTAMP}.txt" << EOF
Error Type: ${ERROR_TYPE}
Timestamp: ${TIMESTAMP}
Test Name: ${TEST_NAME}

Debug Information:
$(ros2 topic echo /mppi/debug/steering_angle --once 2>/dev/null || echo "Topic not available")
$(ros2 topic echo /mppi/debug/speed_cmd --once 2>/dev/null || echo "Topic not available")
$(ros2 topic echo /mppi/debug/path_following_cost --once 2>/dev/null || echo "Topic not available")
EOF

echo "Debug information saved to: ${DEBUG_DIR}/${TEST_NAME}/error_${ERROR_TYPE}_${TIMESTAMP}.txt"
