#!/bin/bash
# 파라미터 설정을 단계별로 저장하는 스크립트

TIMESTAMP=$(date +%Y%m%d_%H%M%S)
PARAM_DIR="/home/jin/ros2_prj/sim_ws/src/svg_mppi_driver/config/parameter_history"
TEST_NAME="${1:-test_${TIMESTAMP}}"
PARAM_FILE="/home/jin/ros2_prj/sim_ws/src/svg_mppi_driver/install/mppi_controller/config/mppi_controller.yaml"

# 디렉토리 생성
mkdir -p "${PARAM_DIR}/${TEST_NAME}"

# 파라미터 파일 복사
cp "${PARAM_FILE}" "${PARAM_DIR}/${TEST_NAME}/mppi_controller.yaml"

# 메타데이터 저장
cat > "${PARAM_DIR}/${TEST_NAME}/metadata.txt" << EOF
Test Name: ${TEST_NAME}
Timestamp: ${TIMESTAMP}
Parameter File: ${PARAM_FILE}
Description: ${2:-No description provided}
EOF

echo "Parameters saved to: ${PARAM_DIR}/${TEST_NAME}/"
ls -lh "${PARAM_DIR}/${TEST_NAME}/"
