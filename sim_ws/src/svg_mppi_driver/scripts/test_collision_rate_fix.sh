#!/bin/bash

# Collision Rate 수정 사항 테스트 스크립트

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
LOG_DIR="/tmp/mppi_test_logs"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)

mkdir -p "$LOG_DIR"

cd "$PROJECT_ROOT"
source install/setup.bash 2>/dev/null || true

echo "=========================================="
echo "=== Collision Rate 수정 사항 테스트 ==="
echo "=========================================="
echo ""

# 정리 함수
cleanup() {
    echo ""
    echo "정리 중..."
    pkill -f "ros2 launch" || true
    pkill -f "gym_bridge" || true
    pkill -f "mppi_controller" || true
    sleep 2
}

trap cleanup EXIT INT TERM

# 시뮬레이션 실행 및 로그 수집
echo "시뮬레이션 시작 (30초)..."
timeout 30 ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py use_rviz:=false 2>&1 | tee "$LOG_DIR/collision_rate_test_${TIMESTAMP}.log" | grep -E "(MPCBase|Collision params|Safety|hard_collision_rate|risk_rate|collision_rate|Timing Breakdown)" &
LAUNCH_PID=$!

sleep 27
kill $LAUNCH_PID 2>/dev/null || true
wait 2>/dev/null || true
sleep 2

echo ""
echo "=========================================="
echo "=== 결과 분석 ==="
echo "=========================================="

# 로그 분석
LOG_FILE="$LOG_DIR/collision_rate_test_${TIMESTAMP}.log"

if [ -f "$LOG_FILE" ]; then
    echo ""
    echo "📊 파라미터 로깅 확인:"
    grep -E "MPCBase.*Collision params" "$LOG_FILE" | head -1 || echo "  ⚠️  파라미터 로깅이 없습니다."
    
    echo ""
    echo "📊 Safety 로그 (hard_collision_rate, risk_rate):"
    grep -E "Safety.*hard_collision_rate" "$LOG_FILE" | tail -5 || echo "  ⚠️  Safety 로그가 없습니다."
    
    echo ""
    echo "📊 Collision Rate 통계:"
    if grep -q "hard_collision_rate" "$LOG_FILE"; then
        python3 << PYEOF
import sys
import re

log_file = sys.argv[1]
with open(log_file, 'r') as f:
    content = f.read()
    
# hard_collision_rate 추출
hard_rates = []
for line in content.split('\n'):
    if 'hard_collision_rate' in line:
        match = re.search(r'hard_collision_rate=([\d.]+)', line)
        if match:
            hard_rates.append(float(match.group(1)))

if hard_rates:
    import numpy as np
    arr = np.array(hard_rates)
    print(f"  총 측정: {len(hard_rates)}회")
    print(f"  평균 hard_collision_rate: {np.mean(arr):.3f}")
    print(f"  최대: {np.max(arr):.3f}")
    print(f"  최소: {np.min(arr):.3f}")
    print(f"  표준편차: {np.std(arr):.3f}")
    
    # 0.1 이하인 비율 확인
    low_rate = np.sum(arr <= 0.1)
    print(f"  hard_collision_rate <= 0.1: {low_rate}/{len(arr)} ({low_rate/len(arr)*100:.1f}%)")
    if np.mean(arr) < 0.2:
        print(f"  ✅ 수정 전(0.75) 대비 크게 감소했습니다!")
    else:
        print(f"  ⚠️  여전히 높습니다. lethal_value 증가 필요합니다.")
else:
    print("  ⚠️  hard_collision_rate 데이터를 찾을 수 없습니다.")
PYEOF
        "$LOG_FILE"
    else:
        echo "  ⚠️  hard_collision_rate 데이터가 없습니다."
    
    echo ""
    echo "로그 파일: $LOG_FILE"
else
    echo "⚠️  로그 파일을 찾을 수 없습니다."
fi
