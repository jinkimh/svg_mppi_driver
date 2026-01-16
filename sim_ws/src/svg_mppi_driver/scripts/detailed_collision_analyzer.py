#!/usr/bin/env python3

"""
상세 충돌 분석 스크립트
충돌 발생 시 자세한 분석을 수행하여 원인 파악
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from mppi_metrics_msgs.msg import MPPIMetrics
import numpy as np
import time
import json
from collections import deque

class DetailedCollisionAnalyzer(Node):
    def __init__(self):
        super().__init__('detailed_collision_analyzer')
        
        # 데이터 저장
        self.collision_rates = deque(maxlen=1000)
        self.calculation_times = deque(maxlen=1000)
        self.state_costs = deque(maxlen=1000)
        self.collision_costs = deque(maxlen=1000)
        self.speeds = deque(maxlen=1000)
        self.timestamps = deque(maxlen=1000)
        
        # 충돌 이벤트
        self.collision_events = []
        
        # 구독
        self.sub_collision_rate = self.create_subscription(
            Float32,
            '/mppi/collision_rate',
            self.collision_rate_callback,
            10)
        
        self.sub_speed = self.create_subscription(
            Float32,
            '/mppi/speed',
            self.speed_callback,
            10)
        
        self.sub_metrics = self.create_subscription(
            MPPIMetrics,
            '/mppi/eval_metrics',
            self.metrics_callback,
            10)
        
        self.get_logger().info('📊 상세 충돌 분석기 시작')
        self.get_logger().info('   - /mppi/collision_rate 모니터링')
        self.get_logger().info('   - /mppi/speed 모니터링')
        self.get_logger().info('   - /mppi/eval_metrics 모니터링')
        
        # 주기적 리포트
        self.create_timer(5.0, self.print_report)
        
        # 충돌 감지 임계값
        self.collision_threshold = 0.01
        
    def collision_rate_callback(self, msg):
        timestamp = time.time()
        rate = msg.data
        
        self.timestamps.append(timestamp)
        self.collision_rates.append(rate)
        
        if rate > self.collision_threshold:
            self.get_logger().error(f'⚠️  충돌 감지! collision_rate: {rate:.6f}')
            self.collision_events.append({
                'timestamp': timestamp,
                'collision_rate': rate,
                'event_type': 'collision_detected'
            })
            # 즉시 중지 플래그
            with open('/tmp/mppi_collision_detected', 'w') as f:
                f.write(f'{rate:.6f}\n')
    
    def speed_callback(self, msg):
        self.speeds.append(msg.data)
    
    def metrics_callback(self, msg):
        self.calculation_times.append(msg.calculation_time)
        self.state_costs.append(msg.state_cost)
        self.collision_costs.append(msg.collision_cost)
    
    def print_report(self):
        if len(self.collision_rates) == 0:
            return
        
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'📊 통계 리포트 (총 {len(self.collision_rates)}회 측정)')
        self.get_logger().info('=' * 60)
        
        # Collision Rate 통계
        if len(self.collision_rates) > 0:
            rates = np.array(self.collision_rates)
            self.get_logger().info(f'💥 Collision Rate:')
            self.get_logger().info(f'   평균: {np.mean(rates):.6f}')
            self.get_logger().info(f'   최대: {np.max(rates):.6f}')
            self.get_logger().info(f'   최소: {np.min(rates):.6f}')
            self.get_logger().info(f'   표준편차: {np.std(rates):.6f}')
            
            # 충돌 발생 횟수
            collision_count = np.sum(rates > self.collision_threshold)
            self.get_logger().info(f'   충돌 발생 횟수: {collision_count}/{len(rates)} ({collision_count/len(rates)*100:.2f}%)')
        
        # Calculation Time 통계
        if len(self.calculation_times) > 0:
            times = np.array(self.calculation_times)
            self.get_logger().info(f'⏱️  Calculation Time:')
            self.get_logger().info(f'   평균: {np.mean(times):.3f}ms')
            self.get_logger().info(f'   최대: {np.max(times):.3f}ms')
            self.get_logger().info(f'   최소: {np.min(times):.3f}ms')
        
        # Speed 통계
        if len(self.speeds) > 0:
            speeds = np.array(self.speeds)
            self.get_logger().info(f'🚗 Speed:')
            self.get_logger().info(f'   평균: {np.mean(speeds):.3f}m/s')
            self.get_logger().info(f'   최대: {np.max(speeds):.3f}m/s')
            self.get_logger().info(f'   최소: {np.min(speeds):.3f}m/s')
            
            # v_max 위반 확인
            v_max = 3.0
            violation_count = np.sum(speeds > v_max)
            if violation_count > 0:
                self.get_logger().warn(f'   ⚠️  v_max({v_max}m/s) 위반: {violation_count}회')
        
        # Collision Cost 통계
        if len(self.collision_costs) > 0:
            costs = np.array(self.collision_costs)
            self.get_logger().info(f'💰 Collision Cost:')
            self.get_logger().info(f'   평균: {np.mean(costs):.3f}')
            self.get_logger().info(f'   최대: {np.max(costs):.3f}')
            self.get_logger().info(f'   최소: {np.min(costs):.3f}')
        
        # 충돌 이벤트
        if len(self.collision_events) > 0:
            self.get_logger().error(f'⚠️  충돌 이벤트: {len(self.collision_events)}회')
            for i, event in enumerate(self.collision_events[-5:]):  # 최근 5개만
                self.get_logger().error(f'   [{i+1}] rate: {event["collision_rate"]:.6f}')
        
        self.get_logger().info('=' * 60)
        
    def save_analysis(self, filename):
        """분석 결과를 JSON 파일로 저장"""
        analysis = {
            'timestamp': time.time(),
            'collision_rates': list(self.collision_rates),
            'calculation_times': list(self.calculation_times),
            'speeds': list(self.speeds),
            'collision_costs': list(self.collision_costs),
            'collision_events': self.collision_events,
            'statistics': {
                'collision_rate': {
                    'mean': float(np.mean(self.collision_rates)) if len(self.collision_rates) > 0 else 0.0,
                    'max': float(np.max(self.collision_rates)) if len(self.collision_rates) > 0 else 0.0,
                    'min': float(np.min(self.collision_rates)) if len(self.collision_rates) > 0 else 0.0,
                    'std': float(np.std(self.collision_rates)) if len(self.collision_rates) > 0 else 0.0,
                }
            }
        }
        
        with open(filename, 'w') as f:
            json.dump(analysis, f, indent=2)
        
        self.get_logger().info(f'분석 결과 저장: {filename}')

def main():
    rclpy.init()
    node = DetailedCollisionAnalyzer()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 분석 결과 저장
        import os
        log_dir = '/tmp/mppi_test_logs'
        os.makedirs(log_dir, exist_ok=True)
        timestamp = time.strftime('%Y%m%d_%H%M%S')
        analysis_file = f'{log_dir}/detailed_analysis_{timestamp}.json'
        node.save_analysis(analysis_file)
        
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
