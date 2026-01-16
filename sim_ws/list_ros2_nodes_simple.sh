#!/bin/bash
# =============================================================================
# ROS2 노드 목록 조회 스크립트 (간단 버전)
# 현재 실행 중인 모든 ROS2 노드를 간단하게 표시합니다.
# =============================================================================

echo "=========================================="
echo "ROS2 노드 목록"
echo "=========================================="
echo ""

# ROS2 노드 목록
NODE_LIST=$(ros2 node list 2>/dev/null || echo "")

if [ -z "$NODE_LIST" ]; then
    echo "❌ 실행 중인 ROS2 노드가 없습니다."
    echo ""
    echo "ROS2 환경 설정:"
    echo "  source /opt/ros/humble/setup.bash"
    echo "  source install/setup.bash"
    exit 1
fi

# 노드 개수
NODE_COUNT=$(echo "$NODE_LIST" | grep -v "^$" | wc -l)
echo "총 ${NODE_COUNT}개 노드 실행 중"
echo ""
echo "----------------------------------------"

# 노드 목록 출력
echo "$NODE_LIST" | while read -r node; do
    if [ -n "$node" ]; then
        echo "  ✓ $node"
    fi
done

echo ""
echo "----------------------------------------"
echo ""
echo "토픽 목록 보기: ros2 topic list"
echo "노드 정보 보기: ros2 node info <노드명>"
echo ""
