#!/usr/bin/env python3
"""
MPPI 컨트롤러 계산 시간 계측 스크립트
시간 분해 계측 결과를 실시간으로 모니터링하고 통계를 출력합니다.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import time
import statistics

class CalculationTimeMonitor(Node):
    def __init__(self):
        super().__init__('calculation_time_monitor')
        
        # 시간 분해 계측 데이터 저장
        self.calculation_times = []
        self.collision_rates = []
        
        # 구독자 생성
        self.sub_calculation_time = self.create_subscription(
            Float32,
            '/mppi/calculation_time',
            self.calculation_time_callback,
            10
        )
        
        self.sub_collision_rate = self.create_subscription(
            Float32,
            '/mppi/collision_rate',
            self.collision_rate_callback,
            10
        )
        
        # 통계 출력 타이머 (5초마다)
        self.timer = self.create_timer(5.0, self.print_statistics)
        
        self.start_time = time.time()
        self.get_logger().info('🔍 계산 시간 계측 시작...')
        self.get_logger().info('   - /mppi/calculation_time 모니터링')
        self.get_logger().info('   - /mppi/collision_rate 모니터링')
        self.get_logger().info('   - 5초마다 통계 출력')
    
    def calculation_time_callback(self, msg):
        """계산 시간 콜백"""
        self.calculation_times.append(msg.data)
        
        # 실시간 피드백 (매 10개마다)
        if len(self.calculation_times) % 10 == 0:
            recent_times = self.calculation_times[-10:]
            avg = statistics.mean(recent_times)
            max_val = max(recent_times)
            self.get_logger().info(f'📊 최근 10회 평균: {avg:.2f}ms, 최대: {max_val:.2f}ms')
    
    def collision_rate_callback(self, msg):
        """충돌률 콜백"""
        self.collision_rates.append(msg.data)
        
        # 충돌 감지 시 경고
        if msg.data > 0.0:
            self.get_logger().warn(f'⚠️  충돌 감지! collision_rate: {msg.data:.3f}')
    
    def print_statistics(self):
        """통계 출력"""
        if len(self.calculation_times) == 0:
            self.get_logger().warn('⏳ 아직 데이터가 수집되지 않았습니다...')
            return
        
        elapsed = time.time() - self.start_time
        
        # 계산 시간 통계
        avg_time = statistics.mean(self.calculation_times)
        median_time = statistics.median(self.calculation_times)
        min_time = min(self.calculation_times)
        max_time = max(self.calculation_times)
        stdev_time = statistics.stdev(self.calculation_times) if len(self.calculation_times) > 1 else 0.0
        
        # 충돌률 통계
        avg_collision = statistics.mean(self.collision_rates) if len(self.collision_rates) > 0 else 0.0
        max_collision = max(self.collision_rates) if len(self.collision_rates) > 0 else 0.0
        
        # 제어 주기 위반률 계산 (control_sampling_time = 0.1초 = 100ms)
        control_sampling_time_ms = 100.0
        violations = sum(1 for t in self.calculation_times if t > control_sampling_time_ms)
        violation_rate = (violations / len(self.calculation_times)) * 100.0
        
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'📈 계산 시간 통계 (총 {len(self.calculation_times)}회, 경과 시간: {elapsed:.1f}초)')
        self.get_logger().info(f'   평균: {avg_time:.2f}ms')
        self.get_logger().info(f'   중앙값: {median_time:.2f}ms')
        self.get_logger().info(f'   최소: {min_time:.2f}ms')
        self.get_logger().info(f'   최대: {max_time:.2f}ms')
        self.get_logger().info(f'   표준편차: {stdev_time:.2f}ms')
        self.get_logger().info(f'   제어 주기 위반률: {violation_rate:.1f}% ({violations}/{len(self.calculation_times)})')
        self.get_logger().info('')
        self.get_logger().info(f'💥 충돌률 통계 (총 {len(self.collision_rates)}회)')
        self.get_logger().info(f'   평균: {avg_collision:.3f}')
        self.get_logger().info(f'   최대: {max_collision:.3f}')
        self.get_logger().info('=' * 60)
        
        # 목표 달성 여부 확인
        if avg_time < 500.0:
            self.get_logger().info('✅ 목표 달성: 평균 계산 시간 < 500ms')
        else:
            self.get_logger().warn(f'❌ 목표 미달성: 평균 계산 시간 {avg_time:.2f}ms >= 500ms')
        
        if avg_collision == 0.0:
            self.get_logger().info('✅ 목표 달성: 충돌률 = 0')
        else:
            self.get_logger().warn(f'❌ 목표 미달성: 평균 충돌률 {avg_collision:.3f} > 0')

def main(args=None):
    rclpy.init(args=args)
    monitor = CalculationTimeMonitor()
    
    try:
        rclpy.spin(monitor)
    except KeyboardInterrupt:
        monitor.get_logger().info('계측 중단.')
    finally:
        # 최종 통계 출력
        monitor.print_statistics()
        monitor.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
