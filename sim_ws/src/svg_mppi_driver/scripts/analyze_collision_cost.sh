#!/bin/bash
# =============================================================================
# collision_cost 계산 로직 확인
# =============================================================================

echo "=========================================="
echo "collision_cost 계산 로직 분석"
echo "=========================================="
echo ""

cd /home/jin/ros2_prj/sim_ws/src/svg_mppi_driver

echo "1. collision_cost 계산 위치 확인:"
grep -r "collision_cost" install/mppi_controller/src/ --include="*.cpp" -A 5 | head -30

echo ""
echo "2. collision_weight 사용 위치 확인:"
grep -r "collision_weight" install/mppi_controller/src/ --include="*.cpp" -A 3 | head -20

echo ""
echo "3. costmap 사용 확인:"
grep -r "costmap\|obstacle\|collision" install/mppi_controller/src/ --include="*.cpp" | grep -i "cost\|threshold" | head -15
