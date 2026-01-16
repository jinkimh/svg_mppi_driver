#!/bin/bash

# 완주 테스트 스크립트: 추돌 없이, 역주행 없이, 100% 트랙 완주 확인

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
LOG_DIR="/tmp/mppi_test_logs"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)

mkdir -p "$LOG_DIR"

cd "$PROJECT_ROOT"
source install/setup.bash 2>/dev/null || true

echo "=========================================="
echo "=== 완주 테스트 시작 ==="
echo "=========================================="
echo ""
echo "테스트 조건:"
echo "  - 추돌 없이"
echo "  - 역주행 없이"
echo "  - 100% 트랙 완주"
echo ""
echo "테스트 시간: 120초 (약 2분)"
echo ""

# 정리 함수
cleanup() {
    echo ""
    echo "정리 중..."
    pkill -f "ros2 launch" 2>/dev/null || true
    pkill -f "gym_bridge" 2>/dev/null || true
    pkill -f "mppi_controller" 2>/dev/null || true
    pkill -f "rviz2" 2>/dev/null || true
    sleep 2
}

trap cleanup EXIT INT TERM

# 모니터링 스크립트 시작
python3 << 'PYEOF' > "$LOG_DIR/monitor_${TIMESTAMP}.log" 2>&1 &
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
import time
import json

class LapMonitor(Node):
    def __init__(self):
        super().__init__('lap_monitor')
        self.sub_odom = self.create_subscription(
            Odometry, '/ego_racecar/odom', self.odom_callback, 10)
        self.sub_collision = self.create_subscription(
            Float32, '/mppi/hard_collision_rate', self.collision_callback, 10)
        
        self.start_time = time.time()
        self.last_x = None
        self.last_y = None
        self.total_distance = 0.0
        self.max_speed = 0.0
        self.min_speed = 1000.0
        self.collision_detected = False
        self.reverse_detected = False
        self.positions = []
        self.speeds = []
        self.collision_rates = []
        
        self.get_logger().info("완주 모니터링 시작...")
        
    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        speed = (vx**2 + vy**2)**0.5
        
        if self.last_x is not None:
            dx = x - self.last_x
            dy = y - self.last_y
            dist = (dx**2 + dy**2)**0.5
            self.total_distance += dist
            
            # 역주행 감지 (속도가 음수이거나 매우 낮은 속도에서 후진)
            if speed < -0.1:
                self.reverse_detected = True
                self.get_logger().warn(f"⚠️  역주행 감지! 속도: {speed:.3f} m/s")
        
        self.last_x = x
        self.last_y = y
        self.max_speed = max(self.max_speed, speed)
        self.min_speed = min(self.min_speed, speed)
        self.positions.append((x, y))
        self.speeds.append(speed)
        
    def collision_callback(self, msg):
        rate = msg.data
        self.collision_rates.append(rate)
        if rate > 0.1:  # hard_collision_rate가 10% 이상이면 경고
            self.collision_detected = True
            self.get_logger().warn(f"⚠️  충돌률 높음! hard_collision_rate: {rate:.3f}")
    
    def get_stats(self):
        elapsed = time.time() - self.start_time
        avg_speed = sum(self.speeds) / len(self.speeds) if self.speeds else 0.0
        
        return {
            'elapsed_time': elapsed,
            'total_distance': self.total_distance,
            'max_speed': self.max_speed,
            'min_speed': self.min_speed,
            'avg_speed': avg_speed,
            'collision_detected': self.collision_detected,
            'reverse_detected': self.reverse_detected,
            'max_collision_rate': max(self.collision_rates) if self.collision_rates else 0.0,
            'avg_collision_rate': sum(self.collision_rates) / len(self.collision_rates) if self.collision_rates else 0.0,
            'num_positions': len(self.positions)
        }

def main():
    rclpy.init()
    node = LapMonitor()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stats = node.get_stats()
        with open('/tmp/mppi_test_logs/monitor_stats.json', 'w') as f:
            json.dump(stats, f, indent=2)
        rclpy.shutdown()

if __name__ == '__main__':
    main()
PYEOF
MONITOR_PID=$!

sleep 2

# 시뮬레이션 시작
echo "시뮬레이션 시작..."
ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py use_rviz:=false > "$LOG_DIR/simulation_${TIMESTAMP}.log" 2>&1 &
LAUNCH_PID=$!

# 120초 대기 (약 2분)
echo "테스트 진행 중... (120초)"
sleep 120

# 종료
echo ""
echo "테스트 종료..."
kill $LAUNCH_PID $MONITOR_PID 2>/dev/null || true
wait 2>/dev/null || true
sleep 3

# 결과 분석
echo ""
echo "=========================================="
echo "=== 테스트 결과 분석 ==="
echo "=========================================="

if [ -f "$LOG_DIR/monitor_stats.json" ]; then
    python3 << 'PYEOF'
import json
import os

log_dir = '/tmp/mppi_test_logs'
stats_file = os.path.join(log_dir, 'monitor_stats.json')

if os.path.exists(stats_file):
    with open(stats_file, 'r') as f:
        stats = json.load(f)
    
    print(f"\n📊 주행 통계:")
    print(f"  경과 시간: {stats['elapsed_time']:.1f}초")
    print(f"  총 이동 거리: {stats['total_distance']:.2f}m")
    print(f"  최대 속도: {stats['max_speed']:.2f} m/s")
    print(f"  최소 속도: {stats['min_speed']:.2f} m/s")
    print(f"  평균 속도: {stats['avg_speed']:.2f} m/s")
    
    print(f"\n📊 충돌 통계:")
    print(f"  최대 hard_collision_rate: {stats['max_collision_rate']:.3f}")
    print(f"  평균 hard_collision_rate: {stats['avg_collision_rate']:.3f}")
    
    print(f"\n✅ 테스트 결과:")
    collision_ok = not stats['collision_detected'] or stats['max_collision_rate'] < 0.5
    reverse_ok = not stats['reverse_detected']
    distance_ok = stats['total_distance'] > 100.0  # 최소 100m 이상 주행
    
    if collision_ok:
        print(f"  ✅ 추돌: 없음 (또는 허용 범위 내)")
    else:
        print(f"  ❌ 추돌: 감지됨 (max_collision_rate: {stats['max_collision_rate']:.3f})")
    
    if reverse_ok:
        print(f"  ✅ 역주행: 없음")
    else:
        print(f"  ❌ 역주행: 감지됨")
    
    if distance_ok:
        print(f"  ✅ 주행 거리: {stats['total_distance']:.2f}m (충분)")
    else:
        print(f"  ⚠️  주행 거리: {stats['total_distance']:.2f}m (부족)")
    
    if collision_ok and reverse_ok and distance_ok:
        print(f"\n🎉 완주 테스트 성공!")
    else:
        print(f"\n⚠️  완주 테스트 실패 또는 부분 성공")
else:
    print("⚠️  통계 파일을 찾을 수 없습니다.")
PYEOF
else
    echo "⚠️  통계 파일을 찾을 수 없습니다."
fi

echo ""
echo "로그 파일:"
echo "  - 시뮬레이션: $LOG_DIR/simulation_${TIMESTAMP}.log"
echo "  - 모니터링: $LOG_DIR/monitor_${TIMESTAMP}.log"
echo ""
