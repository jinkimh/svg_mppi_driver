#!/bin/bash
# =============================================================================
# ROS2 노드 목록 조회 스크립트
# 현재 실행 중인 모든 ROS2 노드와 관련 정보를 표시합니다.
# =============================================================================

set -e

# 색상 정의
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
CYAN='\033[0;36m'
NC='\033[0m' # No Color

echo "=========================================="
echo -e "${CYAN}ROS2 노드 목록 조회${NC}"
echo "=========================================="
echo ""

# ROS2 환경 설정 확인
if [ -z "$ROS_DISTRO" ]; then
    echo -e "${YELLOW}⚠️  ROS2 환경이 설정되지 않았습니다.${NC}"
    echo "   source /opt/ros/humble/setup.bash 또는"
    echo "   source install/setup.bash를 실행하세요."
    echo ""
fi

# ROS2 노드 목록 가져오기
echo -e "${BLUE}📋 실행 중인 ROS2 노드:${NC}"
echo "----------------------------------------"

NODE_LIST=$(ros2 node list 2>/dev/null || echo "")

if [ -z "$NODE_LIST" ]; then
    echo -e "${RED}  ❌ 실행 중인 ROS2 노드가 없습니다.${NC}"
    echo ""
    echo "  또는 ROS2 환경이 설정되지 않았을 수 있습니다."
    exit 1
fi

# 노드 개수 계산
NODE_COUNT=$(echo "$NODE_LIST" | grep -v "^$" | wc -l)
echo -e "${GREEN}  총 ${NODE_COUNT}개 노드 실행 중${NC}"
echo ""

# 노드 목록 출력
IFS=$'\n'
for node in $NODE_LIST; do
    if [ -n "$node" ]; then
        echo -e "  ${GREEN}✓${NC} $node"
    fi
done

echo ""
echo "----------------------------------------"
echo ""

# 주요 노드별 상세 정보
echo -e "${BLUE}📊 주요 노드 상세 정보:${NC}"
echo "----------------------------------------"

# 주요 노드 패턴
MAIN_NODES=(
    "gym_bridge"
    "mppi_controller"
    "map_server"
    "local_costmap"
    "reference_waypoint"
    "reference_sdf"
    "robot_state_publisher"
    "rviz2"
    "lifecycle_manager"
)

for pattern in "${MAIN_NODES[@]}"; do
    MATCHED_NODE=$(echo "$NODE_LIST" | grep -i "$pattern" | head -1)
    if [ -n "$MATCHED_NODE" ]; then
        echo -e "  ${CYAN}→${NC} $MATCHED_NODE"
        
        # 노드 정보 가져오기 (선택적)
        if command -v ros2 &> /dev/null; then
            NODE_INFO=$(timeout 1 ros2 node info "$MATCHED_NODE" 2>/dev/null | head -5 || echo "")
            if [ -n "$NODE_INFO" ]; then
                PUBLISHERS=$(echo "$NODE_INFO" | grep -c "Publishers:" || echo "0")
                SUBSCRIBERS=$(echo "$NODE_INFO" | grep -c "Subscribers:" || echo "0")
                echo "    Publishers: $PUBLISHERS, Subscribers: $SUBSCRIBERS"
            fi
        fi
    fi
done

echo ""
echo "----------------------------------------"
echo ""

# 토픽 정보 (선택적)
if [ "$1" == "--topics" ] || [ "$1" == "-t" ]; then
    echo -e "${BLUE}📡 발행 중인 주요 토픽:${NC}"
    echo "----------------------------------------"
    
    TOPIC_LIST=$(ros2 topic list 2>/dev/null || echo "")
    if [ -n "$TOPIC_LIST" ]; then
        TOPIC_COUNT=$(echo "$TOPIC_LIST" | grep -v "^$" | wc -l)
        echo -e "${GREEN}  총 ${TOPIC_COUNT}개 토픽${NC}"
        echo ""
        
        # 주요 토픽만 표시
        IMPORTANT_TOPICS=(
            "/map"
            "/odom"
            "/ego_racecar/odom"
            "/scan"
            "/drive"
            "/mppi"
            "/reference"
        )
        
        for topic_pattern in "${IMPORTANT_TOPICS[@]}"; do
            MATCHED_TOPICS=$(echo "$TOPIC_LIST" | grep "$topic_pattern" || echo "")
            if [ -n "$MATCHED_TOPICS" ]; then
                echo "$MATCHED_TOPICS" | while read -r topic; do
                    if [ -n "$topic" ]; then
                        echo -e "  ${GREEN}•${NC} $topic"
                    fi
                done
            fi
        done
    fi
    
    echo ""
    echo "----------------------------------------"
    echo ""
fi

# 프로세스 정보 (선택적)
if [ "$1" == "--processes" ] || [ "$1" == "-p" ]; then
    echo -e "${BLUE}🖥️  관련 프로세스:${NC}"
    echo "----------------------------------------"
    
    PROCESS_PATTERNS=(
        "ros2 launch"
        "ros2 run"
        "gym_bridge"
        "map_server"
        "mppi_controller"
        "rviz2"
    )
    
    for pattern in "${PROCESS_PATTERNS[@]}"; do
        PROCESSES=$(ps aux | grep -E "$pattern" | grep -v grep || echo "")
        if [ -n "$PROCESSES" ]; then
            echo "$PROCESSES" | while read -r proc; do
                PID=$(echo "$proc" | awk '{print $2}')
                CMD=$(echo "$proc" | awk '{for(i=11;i<=NF;i++) printf "%s ", $i; print ""}')
                echo -e "  ${YELLOW}[PID: $PID]${NC} ${CMD:0:80}..."
            done
        fi
    done
    
    echo ""
    echo "----------------------------------------"
    echo ""
fi

# 사용법 안내
if [ "$1" == "--help" ] || [ "$1" == "-h" ]; then
    echo -e "${CYAN}사용법:${NC}"
    echo "  ./list_ros2_nodes.sh              # 기본 노드 목록만"
    echo "  ./list_ros2_nodes.sh --topics     # 노드 목록 + 토픽 정보"
    echo "  ./list_ros2_nodes.sh --processes  # 노드 목록 + 프로세스 정보"
    echo "  ./list_ros2_nodes.sh --all        # 모든 정보 표시"
    echo ""
    exit 0
fi

# --all 옵션
if [ "$1" == "--all" ] || [ "$1" == "-a" ]; then
    "$0" --topics
    "$0" --processes
fi

echo -e "${GREEN}✅ 조회 완료!${NC}"
echo ""
