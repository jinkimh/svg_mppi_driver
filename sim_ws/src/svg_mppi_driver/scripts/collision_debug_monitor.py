#!/usr/bin/env python3

"""
충돌 디버깅 모니터
- collision_rate와 collision_cost의 불일치 원인 파악
- 실제 collision_costs 값 분포 확인
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from mppi_metrics_msgs.msg import MPPIMetrics
import numpy as np
import time
from collections import deque

class CollisionDebugMonitor(Node):
    def __init__(self):
        super().__init__('collision_debug_monitor')
        
        self.collision_rates = deque(maxlen=500)
        self.collision_costs = deque(maxlen=500)
        self.calculation_times = deque(maxlen=500)
        self.speeds = deque(maxlen=500)
        self.timestamps = deque(maxlen=500)
        
        self.sub_collision_rate = self.create_subscription(
            Float32, '/mppi/collision_rate', self.collision_rate_callback, 10)
        self.sub_metrics = self.create_subscription(
            MPPIMetrics, '/mppi/eval_metrics', self.metrics_callback, 10)
        self.sub_speed = self.create_subscription(
            Float32, '/mppi/speed', self.speed_callback, 10)
        
        self.collision_detected = False
        self.collision_count = 0
        
        self.get_logger().info('🔍 충돌 디버깅 모니터 시작')
        
        # 주기적 리포트
        self.create_timer(5.0, self.print_report)
        
    def collision_rate_callback(self, msg):
        rate = msg.data
        self.collision_rates.append(rate)
        self.timestamps.append(time.time())
        
        if rate > 0.01:
            self.collision_detected = True
            self.collision_count += 1
            self.get_logger().error(f'⚠️  충돌 감지! collision_rate: {rate:.6f}')
            # 즉시 중지 플래그
            with open('/tmp/mppi_collision_detected', 'w') as f:
                f.write(f'{rate:.6f}\n')
    
    def metrics_callback(self, msg):
        self.collision_costs.append(msg.collision_cost)
        self.calculation_times.append(msg.calculation_time)
    
    def speed_callback(self, msg):
        self.speeds.append(msg.data)
    
    def print_report(self):
        if len(self.collision_rates) == 0:
            return
        
        self.get_logger().info('=' * 70)
        self.get_logger().info(f'📊 충돌 디버깅 리포트 (총 {len(self.collision_rates)}회 측정)')
        self.get_logger().info('=' * 70)
        
        # Collision Rate 분석
        rates = np.array(self.collision_rates)
        self.get_logger().info(f'💥 Collision Rate:')
        self.get_logger().info(f'   평균: {np.mean(rates):.6f}')
        self.get_logger().info(f'   최대: {np.max(rates):.6f}')
        self.get_logger().info(f'   최소: {np.min(rates):.6f}')
        self.get_logger().info(f'   표준편차: {np.std(rates):.6f}')
        collision_count = np.sum(rates > 0.01)
        self.get_logger().info(f'   충돌 감지 횟수: {collision_count}/{len(rates)} ({collision_count/len(rates)*100:.2f}%)')
        
        # Collision Cost 분석
        if len(self.collision_costs) > 0:
            costs = np.array(self.collision_costs)
            self.get_logger().info(f'💰 Collision Cost (MPPIMetrics):')
            self.get_logger().info(f'   평균: {np.mean(costs):.3f}')
            self.get_logger().info(f'   최대: {np.max(costs):.3f}')
            self.get_logger().info(f'   최소: {np.min(costs):.3f}')
            
            # Cost 분포 분석
            zero_count = np.sum(costs == 0.0)
            risk_count = np.sum((costs > 0.0) & (costs < 500000.0))
            hard_count = np.sum(costs >= 500000.0)
            self.get_logger().info(f'   분포: 0={zero_count} ({zero_count/len(costs)*100:.1f}%), risk={risk_count} ({risk_count/len(costs)*100:.1f}%), hard={hard_count} ({hard_count/len(costs)*100:.1f}%)')
        
        # 불일치 분석
        if len(self.collision_rates) > 0 and len(self.collision_costs) > 0:
            # 같은 인덱스의 collision_rate와 collision_cost 비교
            min_len = min(len(self.collision_rates), len(self.collision_costs))
            if min_len > 0:
                mismatches = []
                for i in range(min_len):
                    rate = self.collision_rates[i]
                    cost = self.collision_costs[i] if i < len(self.collision_costs) else 0.0
                    # collision_rate > 0.01인데 collision_cost == 0이면 불일치
                    if rate > 0.01 and cost < 1.0:
                        mismatches.append((i, rate, cost))
                
                if mismatches:
                    self.get_logger().warn(f'⚠️  불일치 발견: {len(mismatches)}개')
                    self.get_logger().warn(f'   collision_rate > 0.01인데 collision_cost < 1.0')
                    for idx, rate, cost in mismatches[:5]:  # 최대 5개만
                        self.get_logger().warn(f'   [{idx}] rate: {rate:.6f}, cost: {cost:.3f}')
        
        # Speed 분석
        if len(self.speeds) > 0:
            speeds = np.array(self.speeds)
            self.get_logger().info(f'🚗 Speed:')
            self.get_logger().info(f'   평균: {np.mean(speeds):.3f}m/s')
            self.get_logger().info(f'   최대: {np.max(speeds):.3f}m/s')
            v_max = 3.0
            violation = np.sum(speeds > v_max)
            if violation > 0:
                self.get_logger().warn(f'   ⚠️  v_max({v_max}m/s) 위반: {violation}회')
        
        self.get_logger().info('=' * 70)
        
        # 충돌 감지 시 상세 분석
        if self.collision_detected:
            self.get_logger().error(f'⚠️  총 충돌 감지 횟수: {self.collision_count}회')
            if len(self.collision_costs) > 0:
                costs = np.array(self.collision_costs)
                non_zero_costs = costs[costs > 0.0]
                if len(non_zero_costs) > 0:
                    self.get_logger().info(f'   Non-zero collision_cost 샘플: {len(non_zero_costs)}개')
                    self.get_logger().info(f'   평균: {np.mean(non_zero_costs):.3f}')
                    self.get_logger().info(f'   최대: {np.max(non_zero_costs):.3f}')
                else:
                    self.get_logger().error(f'   ⚠️  모든 collision_cost가 0! (불일치 가능성)')

def main():
    rclpy.init()
    node = CollisionDebugMonitor()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
