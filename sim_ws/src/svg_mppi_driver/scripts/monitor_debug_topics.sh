#!/bin/bash
# MPPI 디버그 토픽 모니터링 스크립트

source /home/jin/ros2_prj/sim_ws/install/setup.bash

echo "=========================================="
echo "MPPI 디버그 토픽 모니터링"
echo "=========================================="
echo ""

# 색상 정의
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# 모니터링할 토픽들
TOPICS=(
    "/mppi/debug/max_collision_layer_value"
    "/mppi/debug/min_distance_to_ref"
    "/mppi/debug/path_following_cost"
    "/mppi/collision_rate"
    "/mppi/debug/steering_angle"
    "/mppi/debug/speed_cmd"
)

echo "모니터링 시작... (Ctrl+C로 종료)"
echo ""

# 각 토픽을 백그라운드로 모니터링
for topic in "${TOPICS[@]}"; do
    {
        ros2 topic echo "$topic" --once 2>/dev/null | while IFS= read -r line; do
            if [[ "$line" =~ data: ]]; then
                value=$(echo "$line" | grep -oP 'data: \K[0-9.-]+')
                topic_name=$(basename "$topic")
                
                # 값에 따른 색상 표시
                if [[ "$topic_name" == "max_collision_layer_value" ]]; then
                    if (( $(echo "$value > 95.0" | bc -l) )); then
                        echo -e "${RED}[$topic_name] $value${NC}"
                    elif (( $(echo "$value > 20.0" | bc -l) )); then
                        echo -e "${YELLOW}[$topic_name] $value${NC}"
                    else
                        echo -e "${GREEN}[$topic_name] $value${NC}"
                    fi
                elif [[ "$topic_name" == "collision_rate" ]]; then
                    if (( $(echo "$value > 0.5" | bc -l) )); then
                        echo -e "${RED}[$topic_name] $value${NC}"
                    elif (( $(echo "$value > 0.1" | bc -l) )); then
                        echo -e "${YELLOW}[$topic_name] $value${NC}"
                    else
                        echo -e "${GREEN}[$topic_name] $value${NC}"
                    fi
                else
                    echo "[$topic_name] $value"
                fi
            fi
        done
    } &
done

wait
