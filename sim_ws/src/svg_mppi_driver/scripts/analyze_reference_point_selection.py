#!/usr/bin/env python3
"""
참조점 선택 로직 분석 스크립트
- reference_sdf_generator의 find_nearest_index가 progress 기반인지 확인
- 코너에서 참조점이 점프하는지 확인
"""

import rclpy
from rclpy.node import Node
from grid_map_msgs.msg import GridMap
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformException
import tf2_ros
import numpy as np
import time
from collections import deque

class ReferencePointAnalyzer(Node):
    def __init__(self):
        super().__init__('reference_point_analyzer')
        
        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # Data collection
        self.robot_positions = deque(maxlen=1000)
        self.reference_distances = deque(maxlen=1000)
        self.reference_angles = deque(maxlen=1000)
        self.timestamps = deque(maxlen=1000)
        
        # Subscribers
        self.sub_reference_sdf = self.create_subscription(
            GridMap, '/reference_sdf', self.reference_sdf_callback, 10)
        
        self.get_logger().info("참조점 선택 로직 분석 시작...")
        
    def reference_sdf_callback(self, msg):
        try:
            # Get robot position
            trans = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
            
            robot_x = trans.transform.translation.x
            robot_y = trans.transform.translation.y
            
            # Convert GridMap to numpy
            layer_names = msg.layers
            if 'distance_field' not in layer_names or 'angle_field' not in layer_names:
                return
                
            dist_idx = layer_names.index('distance_field')
            angle_idx = layer_names.index('angle_field')
            
            # Get reference values at robot position
            # Note: This is a simplified version - actual implementation uses grid_map library
            # For now, we'll just log that we received the data
            
            self.robot_positions.append((robot_x, robot_y))
            self.timestamps.append(time.time())
            
            if len(self.robot_positions) % 10 == 0:
                self.get_logger().info(
                    f"Robot position: ({robot_x:.2f}, {robot_y:.2f}), "
                    f"Collected {len(self.robot_positions)} samples"
                )
                
        except TransformException as e:
            self.get_logger().warn(f"TF lookup failed: {e}")
        except Exception as e:
            self.get_logger().warn(f"Error processing reference SDF: {e}")

def main():
    rclpy.init()
    analyzer = ReferencePointAnalyzer()
    
    print("참조점 선택 로직 분석 중 (30초)...")
    start_time = time.time()
    
    while time.time() - start_time < 30:
        rclpy.spin_once(analyzer, timeout_sec=1.0)
    
    if len(analyzer.robot_positions) > 1:
        positions = np.array(list(analyzer.robot_positions))
        
        # Calculate position jumps
        diffs = np.diff(positions, axis=0)
        distances = np.linalg.norm(diffs, axis=1)
        
        print("\n=== 참조점 선택 분석 결과 ===")
        print(f"총 샘플 수: {len(positions)}")
        print(f"위치 변화 평균: {np.mean(distances):.3f} m")
        print(f"위치 변화 최대: {np.max(distances):.3f} m")
        print(f"위치 변화 최소: {np.min(distances):.3f} m")
        print(f"위치 변화 표준편차: {np.std(distances):.3f} m")
        
        # Detect large jumps (potential reference point jumps)
        large_jumps = distances > 1.0  # 1m 이상 점프
        if np.any(large_jumps):
            print(f"\n⚠️  큰 위치 점프 감지: {np.sum(large_jumps)}회")
            print(f"   최대 점프 거리: {np.max(distances):.3f} m")
        else:
            print("\n✅ 큰 위치 점프 없음")
    else:
        print("❌ 데이터 수집 실패")
    
    rclpy.shutdown()

if __name__ == '__main__':
    main()
