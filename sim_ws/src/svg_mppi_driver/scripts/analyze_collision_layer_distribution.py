#!/usr/bin/env python3
"""
collision_layer 값 분포 분석
실제로 차량이 벽에 가까이 가고 있는지 확인
"""

import rclpy
from rclpy.node import Node
from grid_map_msgs.msg import GridMap
import numpy as np
import time
from collections import deque

class CollisionLayerAnalyzer(Node):
    def __init__(self):
        super().__init__('collision_layer_analyzer')
        
        self.collision_values = deque(maxlen=10000)
        self.collision_sub = self.create_subscription(
            GridMap, '/local_costmap', self.collision_callback, 10)
        
        self.get_logger().info("collision_layer 분포 분석 시작...")
        
    def collision_callback(self, msg):
        try:
            # GridMap에서 collision_layer 찾기
            layer_names = msg.layers
            if 'collision_layer' not in layer_names:
                return
                
            layer_idx = layer_names.index('collision_layer')
            data = np.array(msg.data[layer_idx].data).reshape(
                msg.data[layer_idx].layout.dim[0].size,
                msg.data[layer_idx].layout.dim[1].size
            )
            
            # NaN이 아닌 값만 수집
            valid_values = data[~np.isnan(data)]
            if len(valid_values) > 0:
                self.collision_values.extend(valid_values.tolist())
                
        except Exception as e:
            self.get_logger().warn(f"Error processing grid map: {e}")

def main():
    rclpy.init()
    analyzer = CollisionLayerAnalyzer()
    
    print("collision_layer 분포 수집 중 (30초)...")
    start_time = time.time()
    
    while time.time() - start_time < 30:
        rclpy.spin_once(analyzer, timeout_sec=1.0)
    
    if len(analyzer.collision_values) > 0:
        values = np.array(list(analyzer.collision_values))
        
        print("\n=== collision_layer 값 분포 ===")
        print(f"총 샘플 수: {len(values)}")
        print(f"최소값: {np.min(values):.2f}")
        print(f"최대값: {np.max(values):.2f}")
        print(f"평균값: {np.mean(values):.2f}")
        print(f"중앙값: {np.median(values):.2f}")
        print(f"표준편차: {np.std(values):.2f}")
        
        # 구간별 분포
        print("\n=== 구간별 분포 ===")
        bins = [0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100]
        hist, _ = np.histogram(values, bins=bins)
        for i in range(len(bins)-1):
            count = hist[i]
            pct = (count / len(values)) * 100
            print(f"[{bins[i]:3d}~{bins[i+1]:3d}]: {count:6d} ({pct:5.2f}%)")
        
        # threshold 80 이상 비율
        above_80 = np.sum(values > 80.0)
        pct_above_80 = (above_80 / len(values)) * 100
        print(f"\nthreshold 80 이상: {above_80} ({pct_above_80:.2f}%)")
        
        # threshold 50 이상 비율
        above_50 = np.sum(values > 50.0)
        pct_above_50 = (above_50 / len(values)) * 100
        print(f"threshold 50 이상: {above_50} ({pct_above_50:.2f}%)")
        
    else:
        print("❌ collision_layer 데이터를 수집하지 못했습니다.")
    
    rclpy.shutdown()

if __name__ == '__main__':
    main()
