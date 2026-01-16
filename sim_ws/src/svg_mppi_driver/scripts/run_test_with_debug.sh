#!/bin/bash
# 디버깅 정보 수집과 함께 테스트를 실행하는 스크립트

TEST_NAME="${1:-test_$(date +%Y%m%d_%H%M%S)}"
V_MAX="${2:-5.0}"
MAX_LAPS="${3:-3}"

echo "=========================================="
echo "Test: ${TEST_NAME}"
echo "v_max: ${V_MAX} m/s"
echo "Max Laps: ${MAX_LAPS}"
echo "=========================================="

# 파라미터 저장
cd /home/jin/ros2_prj/sim_ws/src/svg_mppi_driver
./scripts/save_parameters.sh "${TEST_NAME}" "v_max=${V_MAX} m/s, max_laps=${MAX_LAPS}"

# 파라미터 파일 업데이트
sed -i "s/common\/v_max:.*/common\/v_max: ${V_MAX}/" \
    /home/jin/ros2_prj/sim_ws/src/svg_mppi_driver/install/mppi_controller/config/mppi_controller.yaml

# 빌드
cd /home/jin/ros2_prj/sim_ws
colcon build --packages-select mppi_controller 2>&1 | tail -3

# 시뮬레이션 실행
echo "Starting simulation..."
cd /home/jin/ros2_prj/sim_ws
source install/setup.bash
timeout 600 ros2 launch f1tenth_driver_metrics evaluation_svg_mppi.launch.py \
    use_rviz:=false \
    use_realtime_visualizer:=false \
    max_laps:=${MAX_LAPS} \
    2>&1 | tee "/tmp/sim_${TEST_NAME}.log"

# 결과 확인
echo ""
echo "=========================================="
echo "Test Results:"
echo "=========================================="
cat /home/jin/ros2_prj/sim_ws/eval_results/svg_mppi/performance_report.txt | tail -20

# 오류 발생 시 디버깅 정보 저장
if grep -q "REVERSE_DRIVING\|OFFTRACK_IMMEDIATE\|TRACK_BOUNDARY_VIOLATION" \
    /home/jin/ros2_prj/sim_ws/eval_results/svg_mppi/performance_report.txt; then
    echo ""
    echo "Errors detected. Saving debug information..."
    ./scripts/save_debug_info.sh "error_detected" "${TEST_NAME}"
fi

echo ""
echo "Test completed: ${TEST_NAME}"
echo "Log file: /tmp/sim_${TEST_NAME}.log"
echo "Parameter history: /home/jin/ros2_prj/sim_ws/src/svg_mppi_driver/config/parameter_history/${TEST_NAME}/"
