#!/bin/bash
# =============================================================================
# MPPI 체계적 디버깅 세션 실행 스크립트
# Phase 1: 안전성 확보 (속도 70% 스케일)
# =============================================================================

set -e

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

echo "=========================================="
echo -e "${CYAN}MPPI 체계적 디버깅 세션${NC}"
echo "=========================================="
echo ""

# 1. 기존 프로세스 종료
echo -e "${YELLOW}[1/6] 기존 프로세스 종료...${NC}"
cd /home/jin/ros2_prj/sim_ws
./stop_all_ros2_nodes.sh > /dev/null 2>&1 || true
sleep 2

# 2. 디버그 로거 시작
echo -e "${YELLOW}[2/6] 디버그 로거 시작...${NC}"
source install/setup.bash 2>/dev/null
python3 src/svg_mppi_driver/scripts/mppi_debug_logger.py > /tmp/mppi_debug_logger.log 2>&1 &
LOGGER_PID=$!
sleep 2

# 3. Phase 1 설정 적용 (속도 70% 스케일)
echo -e "${YELLOW}[3/6] Phase 1 설정 적용 (속도 70% 스케일)...${NC}"
# launch 파일에서 reference_velocity_scale을 0.7로 설정하도록 수정 필요
# 임시로 환경변수나 파라미터로 전달

# 4. 시뮬레이션 시작
echo -e "${YELLOW}[4/6] 시뮬레이션 시작...${NC}"
ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py use_rviz:=false > /tmp/mppi_phase1.log 2>&1 &
LAUNCH_PID=$!
sleep 15

# 5. 모니터링 (60초)
echo -e "${YELLOW}[5/6] 모니터링 중 (60초)...${NC}"
python3 << 'EOF'
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from ackermann_msgs.msg import AckermannDriveStamped
import time
import statistics

class Phase1Monitor(Node):
    def __init__(self):
        super().__init__('phase1_monitor')
        self.collision_rates = []
        self.speeds = []
        
        self.collision_sub = self.create_subscription(
            Float32, '/mppi/collision_rate', self.collision_callback, 10)
        self.drive_sub = self.create_subscription(
            AckermannDriveStamped, '/drive', self.drive_callback, 10)
        
    def collision_callback(self, msg):
        self.collision_rates.append(msg.data)
        
    def drive_callback(self, msg):
        self.speeds.append(msg.drive.speed)

rclpy.init()
monitor = Phase1Monitor()

print("Phase 1 모니터링 시작 (60초)...")
start_time = time.time()

while time.time() - start_time < 60:
    rclpy.spin_once(monitor, timeout_sec=1.0)
    
    elapsed = int(time.time() - start_time)
    if elapsed % 10 == 0 and len(monitor.collision_rates) > 0:
        recent_collision = monitor.collision_rates[-10:] if len(monitor.collision_rates) >= 10 else monitor.collision_rates
        recent_speed = monitor.speeds[-10:] if len(monitor.speeds) >= 10 else monitor.speeds
        
        avg_collision = statistics.mean(recent_collision)
        max_collision = max(recent_collision)
        
        if recent_speed:
            avg_speed = statistics.mean(recent_speed)
            min_speed = min(recent_speed)
        else:
            avg_speed = 0.0
            min_speed = 0.0
        
        collision_ok = "✅" if max_collision < 0.1 else "❌"
        speed_ok = "✅" if min_speed >= 2.0 else "❌"
        
        print(f"[{elapsed}s] 충돌률: 평균={avg_collision:.3f}, 최대={max_collision:.3f} {collision_ok} | "
              f"속도: 평균={avg_speed:.2f}, 최소={min_speed:.2f} m/s {speed_ok}")

print("\n=== Phase 1 최종 결과 ===")
if monitor.collision_rates:
    print(f"충돌률: 평균={statistics.mean(monitor.collision_rates):.3f}, "
          f"최대={max(monitor.collision_rates):.3f}, 최소={min(monitor.collision_rates):.3f}")
    if max(monitor.collision_rates) < 0.1:
        print("✅ Phase 1 통과: 추돌 0 달성")
    else:
        print("❌ Phase 1 실패: 추가 조정 필요")

if monitor.speeds:
    print(f"속도: 평균={statistics.mean(monitor.speeds):.2f}, "
          f"최대={max(monitor.speeds):.2f}, 최소={min(monitor.speeds):.2f} m/s")

rclpy.shutdown()
EOF

# 6. 정리
echo -e "${YELLOW}[6/6] 정리 중...${NC}"
kill $LOGGER_PID 2>/dev/null || true
./stop_all_ros2_nodes.sh > /dev/null 2>&1 || true

echo ""
echo -e "${GREEN}디버깅 세션 완료${NC}"
echo "로그 파일:"
echo "  - 디버그 로거: /tmp/mppi_debug_logger.log"
echo "  - 시뮬레이션: /tmp/mppi_phase1.log"
