#!/usr/bin/env python3
"""
모델 스위칭 연속성 분석 스크립트
- MPPI가 kinematic 모델만 사용하는지 확인
- 시뮬레이터와의 불일치 확인
- 속도 변화 시 불연속성 확인
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
import numpy as np
import time
from collections import deque

class ModelSwitchingAnalyzer(Node):
    def __init__(self):
        super().__init__('model_switching_analyzer')
        
        # Data collection
        self.velocities = deque(maxlen=1000)
        self.steering_angles = deque(maxlen=1000)
        self.velocities_cmd = deque(maxlen=1000)
        self.steering_angles_cmd = deque(maxlen=1000)
        self.timestamps = deque(maxlen=1000)
        
        # Subscribers
        self.sub_odom = self.create_subscription(
            Odometry, '/ego_racecar/odom', self.odom_callback, 10)
        self.sub_drive = self.create_subscription(
            AckermannDriveStamped, '/drive', self.drive_callback, 10)
        
        self.get_logger().info("모델 스위칭 연속성 분석 시작...")
        
    def odom_callback(self, msg):
        vx = msg.twist.twist.linear.x
        self.velocities.append(vx)
        self.timestamps.append(time.time())
        
    def drive_callback(self, msg):
        self.velocities_cmd.append(msg.drive.speed)
        self.steering_angles_cmd.append(msg.drive.steering_angle)

def main():
    rclpy.init()
    analyzer = ModelSwitchingAnalyzer()
    
    print("모델 스위칭 연속성 분석 중 (30초)...")
    start_time = time.time()
    
    while time.time() - start_time < 30:
        rclpy.spin_once(analyzer, timeout_sec=1.0)
    
    if len(analyzer.velocities) > 1:
        velocities = np.array(list(analyzer.velocities))
        velocities_cmd = np.array(list(analyzer.velocities_cmd)) if analyzer.velocities_cmd else np.array([])
        
        print("\n=== 모델 스위칭 분석 결과 ===")
        print(f"총 샘플 수: {len(velocities)}")
        print(f"속도 범위: {np.min(velocities):.3f} ~ {np.max(velocities):.3f} m/s")
        print(f"속도 평균: {np.mean(velocities):.3f} m/s")
        print(f"속도 표준편차: {np.std(velocities):.3f} m/s")
        
        # 저속 구간 확인 (0.5 m/s 이하 - kinematic/dynamic 전환 임계값)
        low_speed_mask = np.abs(velocities) < 0.5
        low_speed_count = np.sum(low_speed_mask)
        low_speed_ratio = low_speed_count / len(velocities) * 100
        
        print(f"\n저속 구간 (< 0.5 m/s): {low_speed_count}회 ({low_speed_ratio:.2f}%)")
        
        # 속도 변화율 확인 (불연속성 감지)
        if len(velocities) > 1:
            velocity_changes = np.diff(velocities)
            large_changes = np.abs(velocity_changes) > 2.0  # 2 m/s 이상 변화
            
            print(f"\n속도 변화 분석:")
            print(f"  평균 변화: {np.mean(np.abs(velocity_changes)):.3f} m/s")
            print(f"  최대 변화: {np.max(np.abs(velocity_changes)):.3f} m/s")
            print(f"  큰 변화 (> 2 m/s): {np.sum(large_changes)}회")
            
            if np.any(large_changes):
                print(f"  ⚠️  큰 속도 변화 감지: 모델 스위칭 불연속성 가능")
            else:
                print(f"  ✅ 속도 변화 연속적")
        
        # 명령과 실제 속도 비교
        if len(velocities_cmd) > 0:
            min_len = min(len(velocities), len(velocities_cmd))
            if min_len > 0:
                v_actual = velocities[:min_len]
                v_cmd = velocities_cmd[:min_len]
                
                errors = np.abs(v_actual - v_cmd)
                print(f"\n명령-실제 속도 오차:")
                print(f"  평균 오차: {np.mean(errors):.3f} m/s")
                print(f"  최대 오차: {np.max(errors):.3f} m/s")
                
                if np.max(errors) > 3.0:
                    print(f"  ⚠️  큰 속도 오차: 모델 불일치 가능")
                else:
                    print(f"  ✅ 속도 추종 정상")
    else:
        print("❌ 데이터 수집 실패")
    
    rclpy.shutdown()

if __name__ == '__main__':
    main()
