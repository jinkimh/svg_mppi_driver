#!/bin/bash
# =============================================================================
# ROS2 노드 종료 스크립트 (간단 버전)
# 모든 ROS2 관련 프로세스를 빠르게 종료합니다.
# =============================================================================

echo "=========================================="
echo "ROS2 노드 종료 중..."
echo "=========================================="

# 종료할 프로세스 패턴 목록 (더 포괄적으로)
PATTERNS=(
    "ros2 launch"
    "ros2 run"
    "ros2 daemon"
    "gym_bridge"
    "map_server"
    "local_costmap"
    "local_costmap_generator"
    "reference_waypoint"
    "reference_waypoint_loader"
    "reference_sdf"
    "reference_sdf_generator"
    "mppi_controller"
    "mppi"
    "robot_state_publisher"
    "ego_robot_state_publisher"
    "opp_robot_state_publisher"
    "rviz2"
    "rviz"
    "lifecycle_manager"
    "pure_pursuit"
    "pure_pursuit_driver"
    "metrics_collector"
    "metrics_collector_node"
    "f1tenth"
    "nav2"
)

# 1단계: SIGTERM으로 부드러운 종료 시도
echo "1단계: 부드러운 종료 시도..."
for pattern in "${PATTERNS[@]}"; do
    pkill -f "$pattern" 2>/dev/null || true
done

# 잠시 대기
sleep 2

# 2단계: 남은 프로세스 강제 종료 (SIGKILL)
echo "2단계: 강제 종료..."
for pattern in "${PATTERNS[@]}"; do
    pkill -9 -f "$pattern" 2>/dev/null || true
done

# 추가: Python 프로세스 중 ROS2 관련 프로세스 종료
echo "3단계: Python ROS2 프로세스 종료..."
pkill -9 -f "python.*ros2" 2>/dev/null || true
pkill -9 -f "python.*pure_pursuit" 2>/dev/null || true
pkill -9 -f "python.*metrics" 2>/dev/null || true
pkill -9 -f "python.*gym_bridge" 2>/dev/null || true

# 최종 대기
sleep 1

echo "✅ 종료 완료!"
echo ""
echo "남은 프로세스 확인:"
REMAINING=$(ps aux | grep -E "ros2|gym_bridge|map_server|mppi|reference|rviz2|pure_pursuit|metrics|lifecycle|robot_state" | grep -v grep | grep -v chrome | wc -l)
if [ "$REMAINING" -eq 0 ]; then
    echo "  ✅ 모든 프로세스 종료됨"
else
    echo "  ⚠️  $REMAINING 개 프로세스 남아있음:"
    ps aux | grep -E "ros2|gym_bridge|map_server|mppi|reference|rviz2|pure_pursuit|metrics|lifecycle|robot_state" | grep -v grep | grep -v chrome | head -5
fi
