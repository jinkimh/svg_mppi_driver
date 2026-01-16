#!/bin/bash
# =============================================================================
# 원인 A 체크: collision_rate 범위 및 정의 확인
# =============================================================================

set -e

echo "=========================================="
echo "원인 A 체크: collision_rate 범위 확인"
echo "=========================================="
echo ""

cd /home/jin/ros2_prj/sim_ws
source install/setup.bash 2>/dev/null

# 기존 프로세스 종료
./stop_all_ros2_nodes.sh > /dev/null 2>&1 || true
sleep 2

# 시뮬레이션 시작
echo "시뮬레이션 시작..."
ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py use_rviz:=false > /tmp/collision_rate_check.log 2>&1 &
LAUNCH_PID=$!
sleep 15

# collision_rate 수집 (30초)
echo "collision_rate 수집 중 (30초)..."
python3 << 'EOF'
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import time
import numpy as np

class CollisionRateChecker(Node):
    def __init__(self):
        super().__init__('collision_rate_checker')
        self.collision_rates = []
        self.collision_sub = self.create_subscription(
            Float32, '/mppi/collision_rate', self.collision_callback, 10)
        
    def collision_callback(self, msg):
        self.collision_rates.append(msg.data)

rclpy.init()
checker = CollisionRateChecker()

start_time = time.time()
while time.time() - start_time < 30:
    rclpy.spin_once(checker, timeout_sec=1.0)

if len(checker.collision_rates) > 0:
    rates = np.array(checker.collision_rates)
    print("\n=== collision_rate 통계 ===")
    print(f"샘플 수: {len(rates)}")
    print(f"최소값: {np.min(rates):.6f}")
    print(f"평균값: {np.mean(rates):.6f}")
    print(f"최대값: {np.max(rates):.6f}")
    print(f"표준편차: {np.std(rates):.6f}")
    print(f"중앙값: {np.median(rates):.6f}")
    
    # 범위 확인
    print("\n=== 범위 분석 ===")
    if np.max(rates) > 1.0:
        print("⚠️  경고: collision_rate가 1.0 초과!")
        print("   → collision_rate 정의가 확률이 아닐 수 있음")
    elif np.max(rates) <= 1.0 and np.min(rates) >= 0.0:
        print("✅ collision_rate는 [0, 1] 범위 (확률로 보임)")
    
    if np.mean(rates) < 0.01:
        print("⚠️  경고: collision_rate 평균이 거의 0")
        print("   → 충돌 항이 미작동하거나 threshold가 잘못 설정됨")
    
    # 현재 threshold와 비교
    threshold = 0.08  # 현재 설정값
    over_threshold = np.sum(rates > threshold)
    print(f"\n=== threshold={threshold} 분석 ===")
    print(f"threshold 초과 횟수: {over_threshold}/{len(rates)} ({100*over_threshold/len(rates):.1f}%)")
    print(f"threshold 초과 시 평균: {np.mean(rates[rates > threshold]):.3f}" if over_threshold > 0 else "threshold 초과 없음")
    
    # 권장 threshold 계산
    if np.max(rates) <= 1.0:
        mean_plus_2std = np.mean(rates) + 2 * np.std(rates)
        percentile_95 = np.percentile(rates, 95)
        print(f"\n=== 권장 threshold ===")
        print(f"평균 + 2σ: {mean_plus_2std:.3f}")
        print(f"95 백분위수: {percentile_95:.3f}")
        print(f"현재 threshold: {threshold:.3f}")
        if threshold > percentile_95:
            print("⚠️  현재 threshold가 너무 높음 (충돌 감지 안 됨)")
        elif threshold < np.mean(rates):
            print("⚠️  현재 threshold가 너무 낮음 (과도한 감속)")
else:
    print("❌ collision_rate 데이터 수신 실패")

rclpy.shutdown()
EOF

# 정리
echo ""
echo "정리 중..."
./stop_all_ros2_nodes.sh > /dev/null 2>&1 || true

echo ""
echo "완료! 로그: /tmp/collision_rate_check.log"
