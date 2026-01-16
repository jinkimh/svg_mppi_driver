#!/usr/bin/env python3
"""
Collision cost 값 분포 분석 스크립트
collision_cost가 어떻게 분포되어 있는지 확인하여 collision_rate가 높은 원인을 파악합니다.
"""

import rclpy
from rclpy.node import Node
from mppi_metrics_msgs.msg import MPPIMetrics
import numpy as np
import time

class CollisionCostAnalyzer(Node):
    def __init__(self):
        super().__init__('collision_cost_analyzer')
        
        self.collision_costs = []
        self.collision_rates = []
        self.start_time = time.time()
        
        self.sub = self.create_subscription(
            MPPIMetrics,
            '/mppi/mppi_metrics',
            self.metrics_callback,
            10
        )
        
        self.timer = self.create_timer(5.0, self.print_statistics)
        
        self.get_logger().info('🔍 Collision cost 분포 분석 시작...')
        self.get_logger().info('   - /mppi/mppi_metrics 모니터링')
        self.get_logger().info('   - 5초마다 통계 출력')
    
    def metrics_callback(self, msg):
        """MPPI metrics 콜백"""
        self.collision_costs.append(msg.collision_cost)
        self.collision_rates.append(msg.collision_rate)
    
    def print_statistics(self):
        """통계 출력"""
        if len(self.collision_costs) == 0:
            self.get_logger().warn('⏳ 아직 데이터가 수집되지 않았습니다...')
            return
        
        elapsed = time.time() - self.start_time
        
        # Collision cost 통계
        costs_array = np.array(self.collision_costs)
        
        # 0인 값과 0이 아닌 값 분리
        zero_costs = costs_array[costs_array == 0.0]
        non_zero_costs = costs_array[costs_array > 0.0]
        
        # Collision rate 통계
        rates_array = np.array(self.collision_rates)
        
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'📊 Collision Cost 분포 분석 (총 {len(self.collision_costs)}회, 경과 시간: {elapsed:.1f}초)')
        self.get_logger().info('')
        self.get_logger().info(f'💰 Collision Cost 통계:')
        self.get_logger().info(f'   평균: {np.mean(costs_array):.2f}')
        self.get_logger().info(f'   중앙값: {np.median(costs_array):.2f}')
        self.get_logger().info(f'   최소: {np.min(costs_array):.2f}')
        self.get_logger().info(f'   최대: {np.max(costs_array):.2e}')
        self.get_logger().info(f'   표준편차: {np.std(costs_array):.2e}')
        self.get_logger().info('')
        self.get_logger().info(f'📈 Collision Cost 분포:')
        self.get_logger().info(f'   = 0.0: {len(zero_costs)}회 ({len(zero_costs)/len(costs_array)*100:.1f}%)')
        self.get_logger().info(f'   > 0.0: {len(non_zero_costs)}회 ({len(non_zero_costs)/len(costs_array)*100:.1f}%)')
        if len(non_zero_costs) > 0:
            self.get_logger().info(f'   > 0.0인 경우 평균: {np.mean(non_zero_costs):.2e}')
            self.get_logger().info(f'   > 0.0인 경우 최소: {np.min(non_zero_costs):.2e}')
            self.get_logger().info(f'   > 0.0인 경우 최대: {np.max(non_zero_costs):.2e}')
        self.get_logger().info('')
        self.get_logger().info(f'💥 Collision Rate 통계:')
        self.get_logger().info(f'   평균: {np.mean(rates_array):.3f}')
        self.get_logger().info(f'   최소: {np.min(rates_array):.3f}')
        self.get_logger().info(f'   최대: {np.max(rates_array):.3f}')
        self.get_logger().info('=' * 60)
        
        # 분석 결과
        if len(zero_costs) == len(costs_array):
            self.get_logger().info('✅ 모든 collision_cost가 0입니다. (이상적)')
        elif len(zero_costs) / len(costs_array) > 0.5:
            self.get_logger().warn(f'⚠️  {len(zero_costs)/len(costs_array)*100:.1f}%만 collision_cost = 0입니다.')
        else:
            self.get_logger().warn(f'❌ 대부분의 collision_cost가 > 0입니다. ({len(non_zero_costs)/len(costs_array)*100:.1f}%)')

def main(args=None):
    rclpy.init(args=args)
    analyzer = CollisionCostAnalyzer()
    
    try:
        rclpy.spin(analyzer)
    except KeyboardInterrupt:
        analyzer.get_logger().info('분석 중단.')
    finally:
        analyzer.print_statistics()
        analyzer.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
