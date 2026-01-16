#!/bin/bash

# 시간 분해 계측 테스트 스크립트

cd /home/jin/ros2_prj/sim_ws || exit 1
source install/setup.bash 2>/dev/null || exit 1

echo "=========================================="
echo "  MPPI 컨트롤러 시간 분해 계측 테스트"
echo "=========================================="
echo ""
echo "설정:"
echo "  - SVGD: OFF (num_svgd_iteration = 0)"
echo "  - Sample batch: 1024"
echo "  - Prediction step: 15"
echo "  - Collision cost: Barrier 형태 + 충돌 궤적 탈락"
echo ""
echo "로그에서 다음 형식을 확인하세요:"
echo "  [Timing Breakdown] Total: XXX.Xms | Solve: XXX.Xms | Rollout: XXX.Xms | Cost: XXX.Xms | Collision: XXX.Xms | Ref: X.Xms"
echo ""
echo "시뮬레이션 시작 (RViz 없이)..."
echo ""

timeout 60 ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py use_rviz:=false 2>&1 | grep -E "(Timing|collision_rate|calculation_time|ERROR|WARN)" | head -50

echo ""
echo "=========================================="
echo "  테스트 완료"
echo "=========================================="
