#!/usr/bin/env python3

"""
Collision Layer Value 분포 분석 스크립트
- 실제 주행 중 collision_layer_value의 분포를 히스토그램으로 확인
- free(<r0), risk(r0~lethal), lethal(>=lethal) 비율 확인
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import numpy as np
import time
import json
from collections import deque
import matplotlib
matplotlib.use('Agg')  # GUI 없이 사용
import matplotlib.pyplot as plt

class CollisionLayerValueAnalyzer(Node):
    def __init__(self):
        super().__init__('collision_layer_value_analyzer')
        
        # 파라미터 (YAML에서 읽거나 기본값 사용)
        self.risk_start_value = 20.0  # r0
        self.lethal_value = 90.0      # lethal
        
        # 데이터 저장
        self.collision_layer_values = deque(maxlen=100000)  # 충분히 큰 버퍼
        self.collision_rates = deque(maxlen=1000)
        self.timestamps = deque(maxlen=1000)
        
        # 통계
        self.sample_count = 0
        self.collision_detected = False
        
        # 구독
        self.sub_collision_rate = self.create_subscription(
            Float32, '/mppi/collision_rate', self.collision_rate_callback, 10)
        
        self.get_logger().info('📊 Collision Layer Value 분포 분석기 시작')
        self.get_logger().info(f'   - risk_start_value (r0): {self.risk_start_value}')
        self.get_logger().info(f'   - lethal_value: {self.lethal_value}')
        
        # 주기적 리포트
        self.create_timer(5.0, self.print_report)
        
        # 충돌 감지 플래그
        self.collision_detected_flag = False
        
    def collision_rate_callback(self, msg):
        rate = msg.data
        self.collision_rates.append(rate)
        self.timestamps.append(time.time())
        
        if rate > 0.01:
            self.collision_detected = True
            self.collision_detected_flag = True
            self.get_logger().error(f'⚠️  충돌 감지! collision_rate: {rate:.6f}')
            # 충돌 감지 파일 생성
            with open('/tmp/mppi_collision_detected', 'w') as f:
                f.write(f'{rate:.6f}\n')
    
    def print_report(self):
        if len(self.collision_layer_values) == 0:
            self.get_logger().warn('아직 collision_layer_value 데이터가 수집되지 않았습니다.')
            return
        
        values = np.array(self.collision_layer_values)
        
        self.get_logger().info('=' * 70)
        self.get_logger().info(f'📊 Collision Layer Value 분포 리포트 (총 {len(values)}개 샘플)')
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
        self.get_logger().info(f'   Free (< {self.risk_start_value}): {free_count}개 ({free_count/total*100:.2f}%)')
        self.get_logger().info(f'   Risk ({self.risk_start_value} ~ {self.lethal_value}): {risk_count}개 ({risk_count/total*100:.2f}%)')
        self.get_logger().info(f'   Lethal (>= {self.lethal_value}): {lethal_count}개 ({lethal_count/total*100:.2f}%)')
        
        # Collision Rate 통계
        if len(self.collision_rates) > 0:
            rates = np.array(self.collision_rates)
            self.get_logger().info(f'💥 Collision Rate:')
            self.get_logger().info(f'   평균: {np.mean(rates):.6f}')
            self.get_logger().info(f'   최대: {np.max(rates):.6f}')
            collision_count = np.sum(rates > 0.01)
            self.get_logger().info(f'   충돌 감지 횟수: {collision_count}/{len(rates)} ({collision_count/len(rates)*100:.2f}%)')
        
        self.get_logger().info('=' * 70)
    
    def save_histogram(self, filename):
        """히스토그램 저장"""
        if len(self.collision_layer_values) == 0:
            self.get_logger().warn('히스토그램을 생성할 데이터가 없습니다.')
            return
        
        values = np.array(self.collision_layer_values)
        
        fig, axes = plt.subplots(2, 1, figsize=(12, 10))
        
        # 히스토그램 1: 전체 분포
        ax1 = axes[0]
        ax1.hist(values, bins=100, edgecolor='black', alpha=0.7)
        ax1.axvline(self.risk_start_value, color='orange', linestyle='--', linewidth=2, label=f'risk_start (r0={self.risk_start_value})')
        ax1.axvline(self.lethal_value, color='red', linestyle='--', linewidth=2, label=f'lethal ({self.lethal_value})')
        ax1.set_xlabel('Collision Layer Value')
        ax1.set_ylabel('Frequency')
        ax1.set_title(f'Collision Layer Value Distribution (Total: {len(values)} samples)')
        ax1.legend()
        ax1.grid(True, alpha=0.3)
        
        # 히스토그램 2: 0~100 범위 확대
        ax2 = axes[1]
        filtered_values = values[values <= 100]
        ax2.hist(filtered_values, bins=50, edgecolor='black', alpha=0.7)
        ax2.axvline(self.risk_start_value, color='orange', linestyle='--', linewidth=2, label=f'risk_start (r0={self.risk_start_value})')
        ax2.axvline(self.lethal_value, color='red', linestyle='--', linewidth=2, label=f'lethal ({self.lethal_value})')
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
        """데이터를 JSON으로 저장"""
        data = {
            'timestamp': time.time(),
            'risk_start_value': self.risk_start_value,
            'lethal_value': self.lethal_value,
            'collision_layer_values': list(self.collision_layer_values),
            'collision_rates': list(self.collision_rates),
            'statistics': {
                'total_samples': len(self.collision_layer_values),
                'mean': float(np.mean(self.collision_layer_values)) if len(self.collision_layer_values) > 0 else 0.0,
                'median': float(np.median(self.collision_layer_values)) if len(self.collision_layer_values) > 0 else 0.0,
                'max': float(np.max(self.collision_layer_values)) if len(self.collision_layer_values) > 0 else 0.0,
                'min': float(np.min(self.collision_layer_values)) if len(self.collision_layer_values) > 0 else 0.0,
                'std': float(np.std(self.collision_layer_values)) if len(self.collision_layer_values) > 0 else 0.0,
            }
        }
        
        with open(filename, 'w') as f:
            json.dump(data, f, indent=2)
        
        self.get_logger().info(f'데이터 저장: {filename}')

# 실제 collision_layer_value를 수집하려면 MPPI 컨트롤러에서 직접 접근해야 함
# 여기서는 collision_rate를 기반으로 간접적으로 추정하거나,
# MPPI 컨트롤러에 collision_layer_value를 publish하는 기능을 추가해야 함

def main():
    rclpy.init()
    node = CollisionLayerValueAnalyzer()
    
    # 파라미터 읽기 (선택적)
    node.declare_parameter('risk_start_value', 20.0)
    node.declare_parameter('lethal_value', 90.0)
    node.get_parameter('risk_start_value', node.risk_start_value)
    node.get_parameter('lethal_value', node.lethal_value)
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 최종 리포트 및 저장
        if len(node.collision_layer_values) > 0:
            import os
            log_dir = '/tmp/mppi_test_logs'
            os.makedirs(log_dir, exist_ok=True)
            timestamp = time.strftime('%Y%m%d_%H%M%S')
            
            # 리포트 출력
            node.print_report()
            
            # 히스토그램 저장
            hist_file = f'{log_dir}/collision_layer_value_histogram_{timestamp}.png'
            node.save_histogram(hist_file)
            
            # 데이터 저장
            data_file = f'{log_dir}/collision_layer_value_data_{timestamp}.json'
            node.save_data(data_file)
            
            print(f"\n✅ 분석 완료!")
            print(f"   히스토그램: {hist_file}")
            print(f"   데이터: {data_file}")
        else:
            node.get_logger().warn('수집된 데이터가 없습니다. MPPI 컨트롤러에서 collision_layer_value를 publish해야 합니다.')
        
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
