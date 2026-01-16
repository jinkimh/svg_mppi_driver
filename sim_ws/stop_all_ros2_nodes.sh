#!/bin/bash
# =============================================================================
# ROS2 노드 종료 스크립트
# 모든 ROS2 관련 프로세스를 안전하게 종료합니다.
# =============================================================================

set -e

echo "=========================================="
echo "ROS2 노드 종료 스크립트"
echo "=========================================="
echo ""

# 색상 정의
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# 종료할 프로세스 패턴 목록 (더 포괄적으로)
PROCESS_PATTERNS=(
    "ros2 launch"
    "ros2 run"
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

# SIGTERM으로 종료 시도 (부드러운 종료)
echo -e "${YELLOW}1단계: 부드러운 종료 시도 (SIGTERM)...${NC}"
TERMINATED_COUNT=0
for pattern in "${PROCESS_PATTERNS[@]}"; do
    PIDS=$(pgrep -f "$pattern" 2>/dev/null || true)
    if [ -n "$PIDS" ]; then
        for pid in $PIDS; do
            echo "  종료 중: $pattern (PID: $pid)"
            kill -TERM "$pid" 2>/dev/null || true
            ((TERMINATED_COUNT++))
        done
    fi
done

if [ $TERMINATED_COUNT -gt 0 ]; then
    echo "  대기 중... (3초)"
    sleep 3
else
    echo "  종료할 프로세스 없음"
fi

# 남은 프로세스 강제 종료 (SIGKILL)
echo ""
echo -e "${YELLOW}2단계: 강제 종료 (SIGKILL)...${NC}"
KILLED_COUNT=0
for pattern in "${PROCESS_PATTERNS[@]}"; do
    PIDS=$(pgrep -f "$pattern" 2>/dev/null || true)
    if [ -n "$PIDS" ]; then
        for pid in $PIDS; do
            echo "  강제 종료: $pattern (PID: $pid)"
            kill -KILL "$pid" 2>/dev/null || true
            ((KILLED_COUNT++))
        done
    fi
done

# Python ROS2 프로세스 종료
echo ""
echo -e "${YELLOW}3단계: Python ROS2 프로세스 종료...${NC}"
PYTHON_COUNT=0
for pid in $(pgrep -f "python.*ros2" 2>/dev/null || true); do
    echo "  종료 중: Python ROS2 프로세스 (PID: $pid)"
    kill -TERM "$pid" 2>/dev/null || true
    ((PYTHON_COUNT++))
done
for pid in $(pgrep -f "python.*pure_pursuit" 2>/dev/null || true); do
    echo "  종료 중: Python Pure Pursuit 프로세스 (PID: $pid)"
    kill -TERM "$pid" 2>/dev/null || true
    ((PYTHON_COUNT++))
done
for pid in $(pgrep -f "python.*metrics" 2>/dev/null || true); do
    echo "  종료 중: Python Metrics 프로세스 (PID: $pid)"
    kill -TERM "$pid" 2>/dev/null || true
    ((PYTHON_COUNT++))
done
if [ $PYTHON_COUNT -gt 0 ]; then
    sleep 2
    # 강제 종료
    pkill -9 -f "python.*ros2" 2>/dev/null || true
    pkill -9 -f "python.*pure_pursuit" 2>/dev/null || true
    pkill -9 -f "python.*metrics" 2>/dev/null || true
    pkill -9 -f "python.*gym_bridge" 2>/dev/null || true
fi

# ROS2 데몬 프로세스도 확인
echo ""
echo -e "${YELLOW}4단계: ROS2 데몬 프로세스 확인...${NC}"
ROS2_DAEMON_PIDS=$(pgrep -f "ros2.*daemon" 2>/dev/null || true)
if [ -n "$ROS2_DAEMON_PIDS" ]; then
    echo "  ROS2 데몬은 유지됩니다 (정상 동작에 필요)"
    echo "  데몬을 종료하려면: pkill -9 -f 'ros2.*daemon'"
else
    echo "  ROS2 데몬 없음"
fi

# 최종 확인
echo ""
echo -e "${YELLOW}5단계: 최종 확인...${NC}"
REMAINING_COUNT=0
for pattern in "${PROCESS_PATTERNS[@]}"; do
    PIDS=$(pgrep -f "$pattern" 2>/dev/null || true)
    if [ -n "$PIDS" ]; then
        for pid in $PIDS; do
            echo -e "  ${RED}⚠️  남은 프로세스: $pattern (PID: $pid)${NC}"
            ((REMAINING_COUNT++))
        done
    fi
done

# 결과 출력
echo ""
echo "=========================================="
if [ $REMAINING_COUNT -eq 0 ]; then
    echo -e "${GREEN}✅ 모든 ROS2 노드가 종료되었습니다!${NC}"
    echo ""
    echo "종료된 프로세스:"
    echo "  - 부드러운 종료: $TERMINATED_COUNT개"
    echo "  - 강제 종료: $KILLED_COUNT개"
    if [ $PYTHON_COUNT -gt 0 ]; then
        echo "  - Python 프로세스: $PYTHON_COUNT개"
    fi
    exit 0
else
    echo -e "${RED}⚠️  일부 프로세스가 남아있습니다 ($REMAINING_COUNT개)${NC}"
    echo ""
    echo "수동으로 종료하려면:"
    echo "  pkill -9 -f '프로세스_이름'"
    exit 1
fi
