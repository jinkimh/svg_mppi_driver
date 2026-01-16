#!/bin/bash

# SVG MPPI 시뮬레이션 실행 스크립트 (RViz2 포함)

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"

cd "$PROJECT_ROOT"

# 기존 프로세스 정리
echo "기존 프로세스 정리 중..."
pkill -f "ros2 launch" 2>/dev/null || true
pkill -f "gym_bridge" 2>/dev/null || true
pkill -f "mppi_controller" 2>/dev/null || true
pkill -f "rviz2" 2>/dev/null || true
sleep 2

# 워크스페이스 소스
if [ -f "install/setup.bash" ]; then
    source install/setup.bash
else
    echo "⚠️  install/setup.bash를 찾을 수 없습니다. 먼저 빌드하세요:"
    echo "   colcon build"
    exit 1
fi

# 시뮬레이션 실행
echo ""
echo "=========================================="
echo "=== SVG MPPI 시뮬레이션 시작 (RViz2) ==="
echo "=========================================="
echo ""
echo "RViz2가 자동으로 열립니다..."
echo "시뮬레이션을 중지하려면 Ctrl+C를 누르세요."
echo ""

ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py use_rviz:=true
