#!/bin/bash
# 5.0 m/s 시뮬레이션 테스트 스크립트

cd /home/jin/ros2_prj/sim_ws
source install/setup.bash

# 기존 프로세스 종료
pkill -f "ros2 launch" 2>/dev/null
pkill -f "timeout" 2>/dev/null
sleep 2

# 시뮬레이션 실행
echo "Starting 5.0 m/s simulation test..."
timeout 400 ros2 launch f1tenth_driver_metrics evaluation_svg_mppi.launch.py use_rviz:=false max_laps:=3 min_laps:=2 2>&1 | tee /tmp/simulation_speed5_test.log

# 결과 확인
echo ""
echo "=== Test Results ==="
echo "Completed Laps:"
grep "Lap.*completed" /tmp/simulation_speed5_test.log | tail -5

echo ""
echo "Errors:"
grep "ERROR" /tmp/simulation_speed5_test.log | tail -5

echo ""
echo "Final Position:"
grep "Position.*s:" /tmp/simulation_speed5_test.log | tail -3
