#!/bin/bash
# 모든 디버그 토픽을 동시에 모니터링하는 스크립트

source /home/jin/ros2_prj/sim_ws/install/setup.bash

echo "=========================================="
echo "MPPI 디버그 토픽 통합 모니터링"
echo "=========================================="
echo ""

# 색상 정의
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

echo "모니터링 시작... (Ctrl+C로 종료)"
echo ""

# 주기적으로 모든 토픽을 한 번에 출력
while true; do
    echo "--- $(date +%H:%M:%S) ---"
    
    # 최대 충돌 레이어 값
    val=$(timeout 1 ros2 topic echo /mppi/debug/max_collision_layer_value --once 2>/dev/null | grep "data:" | awk '{print $2}')
    if [ -n "$val" ]; then
        if (( $(echo "$val > 95.0" | bc -l 2>/dev/null || echo 0) )); then
            echo -e "${RED}🔴 Max Collision Layer: $val (LETHAL)${NC}"
        elif (( $(echo "$val > 20.0" | bc -l 2>/dev/null || echo 0) )); then
            echo -e "${YELLOW}🟡 Max Collision Layer: $val (RISK)${NC}"
        else
            echo -e "${GREEN}🟢 Max Collision Layer: $val (SAFE)${NC}"
        fi
    else
        echo "  Max Collision Layer: (토픽 없음)"
    fi
    
    # 충돌률
    val=$(timeout 1 ros2 topic echo /mppi/collision_rate --once 2>/dev/null | grep "data:" | awk '{print $2}')
    if [ -n "$val" ]; then
        if (( $(echo "$val > 0.5" | bc -l 2>/dev/null || echo 0) )); then
            echo -e "${RED}🔴 Collision Rate: $val (매우 높음)${NC}"
        elif (( $(echo "$val > 0.1" | bc -l 2>/dev/null || echo 0) )); then
            echo -e "${YELLOW}🟡 Collision Rate: $val (높음)${NC}"
        else
            echo -e "${GREEN}🟢 Collision Rate: $val (낮음)${NC}"
        fi
    else
        echo "  Collision Rate: (토픽 없음)"
    fi
    
    # 최소 거리
    val=$(timeout 1 ros2 topic echo /mppi/debug/min_distance_to_ref --once 2>/dev/null | grep "data:" | awk '{print $2}')
    if [ -n "$val" ] && [ "$val" != "-1.0" ]; then
        if (( $(echo "$val > 2.0" | bc -l 2>/dev/null || echo 0) )); then
            echo -e "${RED}🔴 Min Distance to Ref: ${val}m (트랙 이탈 위험)${NC}"
        elif (( $(echo "$val > 1.0" | bc -l 2>/dev/null || echo 0) )); then
            echo -e "${YELLOW}🟡 Min Distance to Ref: ${val}m (경계 근접)${NC}"
        else
            echo -e "${GREEN}🟢 Min Distance to Ref: ${val}m (안전)${NC}"
        fi
    else
        echo "  Min Distance to Ref: (토픽 없음 또는 유효하지 않음)"
    fi
    
    # 경로 추종 비용
    val=$(timeout 1 ros2 topic echo /mppi/debug/path_following_cost --once 2>/dev/null | grep "data:" | awk '{print $2}')
    if [ -n "$val" ]; then
        echo -e "${BLUE}💰 Path Following Cost: $val${NC}"
    else
        echo "  Path Following Cost: (토픽 없음)"
    fi
    
    # 조향각
    val=$(timeout 1 ros2 topic echo /mppi/debug/steering_angle --once 2>/dev/null | grep "data:" | awk '{print $2}')
    if [ -n "$val" ]; then
        deg=$(echo "$val * 180 / 3.14159" | bc -l 2>/dev/null | awk '{printf "%.1f", $1}')
        echo -e "${BLUE}🔄 Steering Angle: ${val} rad (${deg} deg)${NC}"
    else
        echo "  Steering Angle: (토픽 없음)"
    fi
    
    # 속도 명령
    val=$(timeout 1 ros2 topic echo /mppi/debug/speed_cmd --once 2>/dev/null | grep "data:" | awk '{print $2}')
    if [ -n "$val" ]; then
        if (( $(echo "$val > 5.0" | bc -l 2>/dev/null || echo 0) )); then
            echo -e "${YELLOW}🟡 Speed Cmd: ${val} m/s (높음)${NC}"
        else
            echo -e "${GREEN}🟢 Speed Cmd: ${val} m/s${NC}"
        fi
    else
        echo "  Speed Cmd: (토픽 없음)"
    fi
    
    echo ""
    sleep 2
done
