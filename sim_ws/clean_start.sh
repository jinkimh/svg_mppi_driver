#!/bin/bash
# SVG MPPI Driver 깨끗한 시작 스크립트
# 모든 불필요한 ROS2 노드를 종료하고 시뮬레이션을 시작합니다.

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

echo "=== SVG MPPI Driver 깨끗한 시작 ==="
echo ""

# 1. 모든 ROS2 관련 프로세스 종료
echo "1. 모든 ROS2 프로세스 종료 중..."
pkill -9 -f "ros2 launch" 2>/dev/null || true
pkill -9 -f "gym_bridge" 2>/dev/null || true
pkill -9 -f "mppi_controller" 2>/dev/null || true
pkill -9 -f "local_costmap" 2>/dev/null || true
pkill -9 -f "reference" 2>/dev/null || true
pkill -9 -f "rviz2" 2>/dev/null || true
pkill -9 -f "map_server" 2>/dev/null || true
pkill -9 -f "lifecycle" 2>/dev/null || true
pkill -9 -f "robot_state_publisher" 2>/dev/null || true
pkill -9 -f "python3.*monitor" 2>/dev/null || true
pkill -9 -f "python3.*track" 2>/dev/null || true
sleep 2
echo "   ✅ 프로세스 종료 완료"
echo ""

# 2. ROS2 데몬 재시작
echo "2. ROS2 데몬 재시작 중..."
ros2 daemon stop 2>/dev/null || true
sleep 1
ros2 daemon start 2>/dev/null || true
sleep 1
echo "   ✅ ROS2 데몬 재시작 완료"
echo ""

# 3. 남아있는 노드 확인
echo "3. 남아있는 노드 확인..."
source install/setup.bash 2>/dev/null || true
REMAINING_NODES=$(timeout 3 ros2 node list 2>&1 | wc -l)
if [ "$REMAINING_NODES" -gt "0" ]; then
    echo "   ⚠️  남아있는 노드: $REMAINING_NODES개"
    timeout 3 ros2 node list 2>&1 | head -5
else
    echo "   ✅ 노드 없음 (깨끗한 상태)"
fi
echo ""

# 4. 시뮬레이션 시작
echo "4. 시뮬레이션 시작..."
echo "   Launch 파일: svg_mppi_driver svg_mppi_budapest_launch.py"
echo ""

source install/setup.bash 2>/dev/null
ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py
