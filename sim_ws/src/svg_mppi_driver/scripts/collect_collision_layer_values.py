#!/usr/bin/env python3

"""
Collision Layer Value 수집 스크립트
- MPPI 컨트롤러에서 collision_layer_value를 직접 수집
- 실제 주행 중 값 분포 확인
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Float32
import numpy as np
import time
import json
from collections import deque
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

class CollisionLayerValueCollector(Node):
    def __init__(self):
        super().__init__('collision_layer_value_collector')
        
        # 파라미터
        self.risk_start_value = 20.0
        self.lethal_value = 90.0
        
        # 데이터 저장
        self.all_values = deque(maxlen=100000)
        self.collision_rates = deque(maxlen=1000)
        self.timestamps = deque(maxlen=1000)
        
        # 구독
        self.sub_values = self.create_subscription(
            Float32MultiArray, '/mppi/collision_layer_values', self.values_callback, 10)
        self.sub_collision_rate = self.create_subscription(
            Float32, '/mppi/collision_rate', self.collision_rate_callback, 10)
        
        self.get_logger().info('📊 Collision Layer Value 수집기 시작')
        self.get_logger().info(f'   - risk_start_value (r0): {self.risk_start_value}')
        self.get_logger().info(f'   - lethal_value: {self.lethal_value}')
        
        # 주기적 리포트
        self.create_timer(5.0, self.print_report)
        
    def values_callback(self, msg):
        """collision_layer_value 배열 수신"""
        values = list(msg.data)
        self.all_values.extend(values)
        self.timestamps.append(time.time())
        
    def collision_rate_callback(self, msg):
        rate = msg.data
        self.collision_rates.append(rate)
        
        if rate > 0.01:
            self.get_logger().error(f'⚠️  충돌 감지! collision_rate: {rate:.6f}')
            with open('/tmp/mppi_collision_detected', 'w') as f:
                f.write(f'{rate:.6f}\n')
    
    def print_report(self):
        if len(self.all_values) == 0:
            self.get_logger().warn('아직 데이터가 수집되지 않았습니다.')
            return
        
        values = np.array(self.all_values)
        
        self.get_logger().info('=' * 70)
        self.get_logger().info(f'📊 Collision Layer Value 분포 (총 {len(values)}개)')
        self.get_logger().info('=' * 70)
        
        # 기본 통계
        self.get_logger().info(f'📈 기본 통계:')
        self.get_logger().info(f'   평균: {np.mean(values):.3f}')
        self.get_logger().info(f'   중앙값: {np.median(values):.3f}')
        self.get_logger().info(f'   최대: {np.max(values):.3f}')
        self.get_logger().info(f'   최소: {np.min(values):.3f}')
        self.get_logger().info(f'   표준편차: {np.std(values):.3f}')
        
        # 분위수
        percentiles = [10, 25, 50, 75, 90, 95, 99]
        self.get_logger().info(f'📊 분위수:')
        for p in percentiles:
            val = np.percentile(values, p)
            self.get_logger().info(f'   {p}%: {val:.3f}')
        
        # 구간별 비율
        free_count = np.sum(values < self.risk_start_value)
        risk_count = np.sum((values >= self.risk_start_value) & (values < self.lethal_value))
        lethal_count = np.sum(values >= self.lethal_value)
        total = len(values)
        
        self.get_logger().info(f'📊 구간별 분포:')
        self.get_logger().info(f'   Free (< {r0}): {free_count}개 ({free_count/total*100:.2f}%)')
        self.get_logger().info(f'   Risk ({r0} ~ {lethal}): {risk_count}개 ({risk_count/total*100:.2f}%)')
        self.get_logger().info(f'   Lethal (>= {lethal}): {lethal_count}개 ({lethal_count/total*100:.2f}%)')
        
        self.get_logger().info('=' * 70)
    
    def save_histogram(self, filename):
        """히스토그램 저장"""
        if len(self.all_values) == 0:
            return
        
        values = np.array(self.all_values)
        
        fig, axes = plt.subplots(2, 1, figsize=(12, 10))
        
        # 파라미터를 float로 변환
        r0 = float(self.risk_start_value) if not isinstance(self.risk_start_value, (int, float)) else self.risk_start_value
        lethal = float(self.lethal_value) if not isinstance(self.lethal_value, (int, float)) else self.lethal_value
        
        # 히스토그램 1: 전체 분포
        ax1 = axes[0]
        ax1.hist(values, bins=100, edgecolor='black', alpha=0.7)
        ax1.axvline(r0, color='orange', linestyle='--', linewidth=2, label=f'risk_start (r0={r0})')
        ax1.axvline(lethal, color='red', linestyle='--', linewidth=2, label=f'lethal ({lethal})')
        ax1.set_xlabel('Collision Layer Value')
        ax1.set_ylabel('Frequency')
        ax1.set_title(f'Collision Layer Value Distribution (Total: {len(values)} samples)')
        ax1.legend()
        ax1.grid(True, alpha=0.3)
        
        # 히스토그램 2: 0~100 범위 확대
        ax2 = axes[1]
        filtered_values = values[values <= 100]
        ax2.hist(filtered_values, bins=50, edgecolor='black', alpha=0.7)
        ax2.axvline(r0, color='orange', linestyle='--', linewidth=2, label=f'risk_start (r0={r0})')
        ax2.axvline(lethal, color='red', linestyle='--', linewidth=2, label=f'lethal ({lethal})')
        ax2.set_xlabel('Collision Layer Value')
        ax2.set_ylabel('Frequency')
        ax2.set_title(f'Collision Layer Value Distribution (0~100, {len(filtered_values)} samples)')
        ax2.legend()
        ax2.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(filename, dpi=150, bbox_inches='tight')
        plt.close()
        
        self.get_logger().info(f'히스토그램 저장: {filename}')
    
    def save_data(self, filename):
        """데이터 저장"""
        # 파라미터를 float로 변환
        r0 = float(self.risk_start_value) if not isinstance(self.risk_start_value, (int, float)) else self.risk_start_value
        lethal = float(self.lethal_value) if not isinstance(self.lethal_value, (int, float)) else self.lethal_value
        
        data = {
            'timestamp': time.time(),
            'risk_start_value': r0,
            'lethal_value': lethal,
            'collision_layer_values': list(self.all_values),
            'statistics': {
                'total_samples': len(self.all_values),
                'mean': float(np.mean(self.all_values)) if len(self.all_values) > 0 else 0.0,
                'median': float(np.median(self.all_values)) if len(self.all_values) > 0 else 0.0,
                'max': float(np.max(self.all_values)) if len(self.all_values) > 0 else 0.0,
                'min': float(np.min(self.all_values)) if len(self.all_values) > 0 else 0.0,
                'std': float(np.std(self.all_values)) if len(self.all_values) > 0 else 0.0,
            }
        }
        
        with open(filename, 'w') as f:
            json.dump(data, f, indent=2)
        
        self.get_logger().info(f'데이터 저장: {filename}')

def main():
    rclpy.init()
    node = CollisionLayerValueCollector()
    
    # 파라미터 읽기 (ROS2 Humble 방식)
    node.declare_parameter('risk_start_value', 20.0)
    node.declare_parameter('lethal_value', 90.0)
    node.risk_start_value = node.get_parameter('risk_start_value').get_parameter_value().double_value
    node.lethal_value = node.get_parameter('lethal_value').get_parameter_value().double_value
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if len(node.all_values) > 0:
            import os
            log_dir = '/tmp/mppi_test_logs'
            os.makedirs(log_dir, exist_ok=True)
            timestamp = time.strftime('%Y%m%d_%H%M%S')
            
            node.print_report()
            hist_file = f'{log_dir}/collision_layer_value_histogram_{timestamp}.png'
            node.save_histogram(hist_file)
            data_file = f'{log_dir}/collision_layer_value_data_{timestamp}.json'
            node.save_data(data_file)
            
            print(f"\n✅ 분석 완료!")
            print(f"   히스토그램: {hist_file}")
            print(f"   데이터: {data_file}")
        
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
