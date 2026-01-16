#!/bin/bash

# Collision Layer Value 분포 분석 실행 스크립트

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
LOG_DIR="/tmp/mppi_test_logs"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)

mkdir -p "$LOG_DIR"

cd "$PROJECT_ROOT"
source install/setup.bash 2>/dev/null || true

echo "=========================================="
echo "=== Collision Layer Value 분포 분석 ==="
echo "=========================================="
echo "로그 디렉토리: $LOG_DIR"
echo ""

# 정리 함수
cleanup() {
    echo ""
    echo "정리 중..."
    pkill -f "ros2 launch" || true
    pkill -f "gym_bridge" || true
    pkill -f "mppi_controller" || true
    pkill -f "collect_collision_layer_values" || true
    sleep 2
}

trap cleanup EXIT INT TERM

# 충돌 감지 파일 초기화
rm -f /tmp/mppi_collision_detected

# 수집기 실행 (백그라운드)
echo "Collision Layer Value 수집기 시작..."
python3 "$SCRIPT_DIR/collect_collision_layer_values.py" > "$LOG_DIR/collector_${TIMESTAMP}.log" 2>&1 &
COLLECTOR_PID=$!

sleep 3

# 시뮬레이션 실행
echo "시뮬레이션 시작..."
timeout 30 ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py use_rviz:=false 2>&1 | tee "$LOG_DIR/simulation_${TIMESTAMP}.log" | grep -E "(collision_rate|Safety|Timing|ERROR|WARN|충돌)" &
LAUNCH_PID=$!

# 충돌 모니터링
echo "충돌 모니터링 시작..."
COLLISION_DETECTED=false

for i in {1..30}; do
    if [ -f /tmp/mppi_collision_detected ]; then
        COLLISION_RATE=$(cat /tmp/mppi_collision_detected)
        COLLISION_DETECTED=true
        echo ""
        echo "⚠️  충돌 감지! collision_rate: $COLLISION_RATE"
        echo "분석 계속 진행..."
        # 충돌이 있어도 분석은 계속
    fi
    sleep 1
done

wait $LAUNCH_PID 2>/dev/null || true
kill $COLLECTOR_PID 2>/dev/null || true
sleep 2

echo ""
echo "=========================================="
echo "=== 분석 완료 ==="
echo "=========================================="
echo "로그 파일:"
echo "  - 수집기 로그: $LOG_DIR/collector_${TIMESTAMP}.log"
echo "  - 시뮬레이션 로그: $LOG_DIR/simulation_${TIMESTAMP}.log"
echo ""

# 최신 히스토그램 및 데이터 파일 확인
LATEST_HIST=$(ls -t $LOG_DIR/collision_layer_value_histogram_*.png 2>/dev/null | head -1)
LATEST_DATA=$(ls -t $LOG_DIR/collision_layer_value_data_*.json 2>/dev/null | head -1)

if [ -n "$LATEST_HIST" ]; then
    echo "히스토그램: $LATEST_HIST"
fi
if [ -n "$LATEST_DATA" ]; then
    echo "데이터: $LATEST_DATA"
fi
