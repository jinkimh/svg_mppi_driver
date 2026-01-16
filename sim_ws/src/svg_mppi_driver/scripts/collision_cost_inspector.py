#!/usr/bin/env python3

"""
Collision Cost 실제 값 확인 스크립트
- 각 샘플의 collision_cost 값 분포 확인
- collision_rate 계산과 실제 collision_cost 불일치 원인 파악
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import numpy as np
import time

class CollisionCostInspector(Node):
    def __init__(self):
        super().__init__('collision_cost_inspector')
        
        self.collision_rates = []
        self.collision_costs_samples = []  # 모든 샘플의 collision_cost (가능하면)
        self.timestamps = []
        
        self.sub_collision_rate = self.create_subscription(
            Float32, '/mppi/collision_rate', self.collision_rate_callback, 10)
        
        self.get_logger().info('🔍 Collision Cost Inspector 시작')
        self.get_logger().info('   - /mppi/collision_rate 모니터링')
        
        # 충돌 감지 플래그
        self.collision_detected = False
        
    def collision_rate_callback(self, msg):
        rate = msg.data
        timestamp = time.time()
        
        self.collision_rates.append(rate)
        self.timestamps.append(timestamp)
        
        if rate > 0.01:
            self.collision_detected = True
            self.get_logger().error(f'⚠️  충돌 감지! collision_rate: {rate:.6f}')
            
            # 충돌 발생 시 즉시 중지
            with open('/tmp/mppi_collision_detected', 'w') as f:
                f.write(f'{rate:.6f}\n')
            
            # 상세 분석 출력
            self.get_logger().error(f'   📊 현재까지 통계:')
            if len(self.collision_rates) > 0:
                rates = np.array(self.collision_rates)
                self.get_logger().error(f'      평균: {np.mean(rates):.6f}')
                self.get_logger().error(f'      최대: {np.max(rates):.6f}')
                self.get_logger().error(f'      최소: {np.min(rates):.6f}')
                self.get_logger().error(f'      충돌 발생 비율: {np.sum(rates > 0.01) / len(rates) * 100:.1f}%')

def main():
    rclpy.init()
    node = CollisionCostInspector()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 최종 리포트
        if len(node.collision_rates) > 0:
            rates = np.array(node.collision_rates)
            print("\n" + "=" * 70)
            print("최종 통계 리포트")
            print("=" * 70)
            print(f"총 측정 횟수: {len(rates)}")
            print(f"평균 collision_rate: {np.mean(rates):.6f}")
            print(f"최대 collision_rate: {np.max(rates):.6f}")
            print(f"최소 collision_rate: {np.min(rates):.6f}")
            print(f"표준편차: {np.std(rates):.6f}")
            collision_count = np.sum(rates > 0.01)
            print(f"충돌 감지 횟수: {collision_count}/{len(rates)} ({collision_count/len(rates)*100:.2f}%)")
            print("=" * 70)
            
            if node.collision_detected:
                print("❌ 충돌이 감지되었습니다!")
                print("원인 분석이 필요합니다.")
        
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
