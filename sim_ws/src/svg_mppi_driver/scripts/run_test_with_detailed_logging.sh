#!/bin/bash

# 상세 로깅과 함께 테스트 실행

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
LOG_DIR="/tmp/mppi_test_logs"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)

mkdir -p "$LOG_DIR"

cd "$PROJECT_ROOT"
source install/setup.bash 2>/dev/null || true

echo "=========================================="
echo "=== 상세 로깅 테스트 시작 ==="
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
    pkill -f "detailed_collision_analyzer" || true
    pkill -f "collision_monitor" || true
    sleep 2
}

trap cleanup EXIT INT TERM

# 충돌 감지 파일 초기화
rm -f /tmp/mppi_collision_detected

# 상세 분석기 실행 (백그라운드)
echo "상세 충돌 분석기 시작..."
python3 "$SCRIPT_DIR/detailed_collision_analyzer.py" > "$LOG_DIR/detailed_analyzer_${TIMESTAMP}.log" 2>&1 &
ANALYZER_PID=$!

sleep 2

# 시뮬레이션 실행
echo "시뮬레이션 시작..."
timeout 60 ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py use_rviz:=false 2>&1 | tee "$LOG_DIR/simulation_${TIMESTAMP}.log" | grep -E "(collision_rate|Timing|Safety|ERROR|WARN|충돌)" &
LAUNCH_PID=$!

# 충돌 모니터링
echo "충돌 모니터링 시작..."
COLLISION_DETECTED=false

for i in {1..60}; do
    if [ -f /tmp/mppi_collision_detected ]; then
        COLLISION_RATE=$(cat /tmp/mppi_collision_detected)
        COLLISION_DETECTED=true
        echo ""
        echo "⚠️  충돌 감지! collision_rate: $COLLISION_RATE"
        echo "시뮬레이션 중지 중..."
        kill $LAUNCH_PID 2>/dev/null || true
        break
    fi
    sleep 1
done

wait $LAUNCH_PID 2>/dev/null || true
kill $ANALYZER_PID 2>/dev/null || true
sleep 2

echo ""
echo "=========================================="
echo "=== 결과 분석 ==="
echo "=========================================="

if [ "$COLLISION_DETECTED" = true ]; then
    echo "❌ 충돌이 감지되었습니다!"
    echo ""
    echo "상세 로그:"
    echo "  - 시뮬레이션 로그: $LOG_DIR/simulation_${TIMESTAMP}.log"
    echo "  - 상세 분석기 로그: $LOG_DIR/detailed_analyzer_${TIMESTAMP}.log"
    echo ""
    echo "최근 collision_rate 로그:"
    tail -20 "$LOG_DIR/detailed_analyzer_${TIMESTAMP}.log" | grep -E "(collision_rate|충돌)" || true
    exit 1
else
    echo "✅ 충돌 없음 (60초 동안)"
    echo ""
    echo "로그 파일: $LOG_DIR/"
    exit 0
fi
