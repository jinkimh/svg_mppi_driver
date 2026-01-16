#!/bin/bash

# 자동 테스트 스크립트: 충돌 감지 시 즉시 중지 및 분석

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
LOG_DIR="/tmp/mppi_test_logs"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
LOG_FILE="$LOG_DIR/test_${TIMESTAMP}.log"
COLLISION_LOG="$LOG_DIR/collision_${TIMESTAMP}.log"
ANALYSIS_LOG="$LOG_DIR/analysis_${TIMESTAMP}.log"

mkdir -p "$LOG_DIR"

echo "=========================================="
echo "=== MPPI 자동 테스트 시작 ==="
echo "=========================================="
echo "로그 디렉토리: $LOG_DIR"
echo "테스트 로그: $LOG_FILE"
echo "충돌 로그: $COLLISION_LOG"
echo "분석 로그: $ANALYSIS_LOG"
echo ""

# ROS2 노드 종료 함수
cleanup() {
    echo ""
    echo "=========================================="
    echo "=== 정리 중... ==="
    echo "=========================================="
    
    # 모든 ROS2 노드 종료
    pkill -f "ros2 launch" || true
    pkill -f "gym_bridge" || true
    pkill -f "mppi_controller_node" || true
    pkill -f "local_costmap_generator" || true
    pkill -f "reference_waypoint_loader" || true
    pkill -f "reference_sdf_generator" || true
    pkill -f "map_server" || true
    pkill -f "lifecycle_manager" || true
    
    sleep 2
    echo "정리 완료"
}

# 시그널 핸들러
trap cleanup EXIT INT TERM

# 충돌 감지 함수
detect_collision() {
    # collision_rate 토픽 모니터링
    local collision_rate=$(timeout 2 ros2 topic echo /mppi/collision_rate --once 2>/dev/null | grep "data:" | awk '{print $2}' || echo "0.0")
    
    # collision_rate > 0.01이면 충돌로 간주 (0.01은 노이즈 제거용)
    if (( $(echo "$collision_rate > 0.01" | bc -l) )); then
        return 0  # 충돌 감지
    else
        return 1  # 충돌 없음
    fi
}

# 빌드
echo "=========================================="
echo "=== 1단계: 빌드 ==="
echo "=========================================="
cd "$PROJECT_ROOT"
colcon build --packages-select mppi_controller --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1 | tee -a "$LOG_FILE"

if [ ${PIPESTATUS[0]} -ne 0 ]; then
    echo "❌ 빌드 실패!"
    exit 1
fi

echo "✅ 빌드 완료"
echo ""

# 환경 설정
source install/setup.bash

echo "=========================================="
echo "=== 2단계: 시뮬레이션 실행 및 모니터링 ==="
echo "=========================================="

# 충돌 모니터링 스크립트 (백그라운드)
python3 << 'PYTHON_SCRIPT' &
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import sys
import time

class CollisionMonitor(Node):
    def __init__(self, log_file):
        super().__init__('collision_monitor')
        self.subscription = self.create_subscription(
            Float32,
            '/mppi/collision_rate',
            self.collision_callback,
            10)
        self.log_file = log_file
        self.collision_detected = False
        self.max_collision_rate = 0.0
        self.collision_history = []
        
    def collision_callback(self, msg):
        collision_rate = msg.data
        self.collision_history.append((time.time(), collision_rate))
        if collision_rate > self.max_collision_rate:
            self.max_collision_rate = collision_rate
            
        with open(self.log_file, 'a') as f:
            f.write(f"{time.time():.3f},collision_rate,{collision_rate:.6f}\n")
        
        if collision_rate > 0.01:  # 충돌 감지
            self.get_logger().error(f'⚠️  충돌 감지! collision_rate: {collision_rate:.6f}')
            self.collision_detected = True
            # 충돌 감지 파일 생성
            with open('/tmp/mppi_collision_detected', 'w') as f:
                f.write(f'{collision_rate:.6f}\n')

def main():
    log_file = '$COLLISION_LOG'
    rclpy.init()
    node = CollisionMonitor(log_file)
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
PYTHON_SCRIPT
MONITOR_PID=$!

# 충돌 감지 파일 초기화
rm -f /tmp/mppi_collision_detected

# 시뮬레이션 실행 (백그라운드)
echo "시뮬레이션 시작 중..."
ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py use_rviz:=false 2>&1 | tee -a "$LOG_FILE" &
LAUNCH_PID=$!

sleep 5  # 초기화 대기

echo "모니터링 시작..."
echo ""

# 모니터링 루프 (최대 120초)
MAX_DURATION=120
START_TIME=$(date +%s)
COLLISION_DETECTED=false

while true; do
    CURRENT_TIME=$(date +%s)
    ELAPSED=$((CURRENT_TIME - START_TIME))
    
    # 충돌 감지 확인
    if [ -f /tmp/mppi_collision_detected ]; then
        COLLISION_RATE=$(cat /tmp/mppi_collision_detected)
        COLLISION_DETECTED=true
        echo ""
        echo "=========================================="
        echo "⚠️  충돌 감지! (collision_rate: $COLLISION_RATE)"
        echo "=========================================="
        break
    fi
    
    # 타임아웃 확인
    if [ $ELAPSED -ge $MAX_DURATION ]; then
        echo ""
        echo "=========================================="
        echo "✅ 타임아웃 (${MAX_DURATION}초) - 충돌 없음"
        echo "=========================================="
        break
    fi
    
    # 진행 상황 출력 (10초마다)
    if [ $((ELAPSED % 10)) -eq 0 ]; then
        echo "진행 중... ${ELAPSED}초 경과 (최대 ${MAX_DURATION}초)"
    fi
    
    sleep 1
done

# 종료
echo ""
echo "시뮬레이션 종료 중..."
kill $LAUNCH_PID 2>/dev/null || true
kill $MONITOR_PID 2>/dev/null || true
sleep 3

# 분석 수행
echo ""
echo "=========================================="
echo "=== 3단계: 결과 분석 ==="
echo "=========================================="

if [ "$COLLISION_DETECTED" = true ]; then
    echo "충돌이 감지되었습니다. 상세 분석을 수행합니다..."
    
    # 최근 로그 분석
    python3 << 'ANALYSIS_SCRIPT' > "$ANALYSIS_LOG"
import sys
import os

log_file = '$LOG_FILE'
collision_log = '$COLLISION_LOG'

print("=" * 50)
print("충돌 분석 보고서")
print("=" * 50)

# 충돌 로그 분석
if os.path.exists(collision_log):
    print("\n[충돌 로그 분석]")
    with open(collision_log, 'r') as f:
        lines = f.readlines()
        collision_rates = []
        for line in lines:
            if 'collision_rate' in line:
                try:
                    rate = float(line.split(',')[2])
                    collision_rates.append(rate)
                except:
                    pass
        
        if collision_rates:
            print(f"  총 측정 횟수: {len(collision_rates)}")
            print(f"  평균 collision_rate: {sum(collision_rates)/len(collision_rates):.6f}")
            print(f"  최대 collision_rate: {max(collision_rates):.6f}")
            print(f"  최소 collision_rate: {min(collision_rates):.6f}")
            
            # 충돌이 발생한 시점 찾기
            for i, rate in enumerate(collision_rates):
                if rate > 0.01:
                    print(f"  ⚠️  충돌 감지 시점: {i+1}번째 측정 (rate: {rate:.6f})")
                    break

# 메인 로그에서 에러 및 경고 검색
print("\n[로그 에러/경고 분석]")
if os.path.exists(log_file):
    with open(log_file, 'r') as f:
        content = f.read()
        
        errors = [line for line in content.split('\n') if 'ERROR' in line or 'error' in line]
        warnings = [line for line in content.split('\n') if 'WARN' in line or 'warn' in line]
        
        if errors:
            print(f"\n  에러 발견: {len(errors)}개")
            for err in errors[:10]:  # 최대 10개만
                print(f"    - {err}")
        
        if warnings:
            print(f"\n  경고 발견: {len(warnings)}개")
            for warn in warnings[:10]:  # 최대 10개만
                print(f"    - {warn}")

print("\n" + "=" * 50)
ANALYSIS_SCRIPT

    cat "$ANALYSIS_LOG"
    
    echo ""
    echo "=========================================="
    echo "❌ 테스트 실패: 충돌 감지"
    echo "=========================================="
    echo "로그 파일들:"
    echo "  - 전체 로그: $LOG_FILE"
    echo "  - 충돌 로그: $COLLISION_LOG"
    echo "  - 분석 로그: $ANALYSIS_LOG"
    echo ""
    exit 1
else
    echo "✅ 충돌 없음! 테스트 성공"
    echo ""
    echo "로그 파일들:"
    echo "  - 전체 로그: $LOG_FILE"
    echo "  - 충돌 로그: $COLLISION_LOG"
    echo ""
    exit 0
fi
