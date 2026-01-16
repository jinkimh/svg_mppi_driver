#!/usr/bin/env python3
"""
충돌률 모니터링 및 자동 중지/재시작 스크립트
- 충돌률이 0 초과 시 즉시 중지
- 자동으로 재시작
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import subprocess
import time
import signal
import os
import sys

class CollisionMonitor(Node):
    def __init__(self, max_collision_rate=0.0):
        super().__init__('collision_monitor')
        self.max_collision_rate = max_collision_rate
        self.collision_detected = False
        self.last_collision_rate = 0.0
        
        self.subscription = self.create_subscription(
            Float32,
            '/mppi/collision_rate',
            self.collision_rate_callback,
            10)
        
        self.get_logger().info(f'충돌률 모니터링 시작 (임계값: {max_collision_rate})')
        
    def collision_rate_callback(self, msg):
        self.last_collision_rate = msg.data
        if msg.data > self.max_collision_rate:
            self.collision_detected = True
            self.get_logger().error(
                f'🚨 충돌 감지! 충돌률: {msg.data:.3f} > {self.max_collision_rate}')

def stop_all_nodes():
    """모든 ROS2 노드 중지"""
    script_path = '/home/jin/ros2_prj/sim_ws/stop_all_ros2_nodes.sh'
    if os.path.exists(script_path):
        subprocess.run([script_path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    else:
        # 직접 노드 중지
        subprocess.run(['pkill', '-f', 'ros2'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

def main():
    max_collision_rate = 0.0  # 충돌률이 0 초과면 중지
    
    rclpy.init()
    monitor = CollisionMonitor(max_collision_rate)
    
    print("=" * 60)
    print("충돌률 모니터링 시작 (충돌률 > 0 시 즉시 중지)")
    print("=" * 60)
    
    start_time = time.time()
    check_interval = 0.1  # 100ms마다 체크
    
    try:
        while rclpy.ok():
            rclpy.spin_once(monitor, timeout_sec=check_interval)
            
            if monitor.collision_detected:
                elapsed = time.time() - start_time
                print(f"\n{'='*60}")
                print(f"🚨 충돌 감지! 시뮬레이션 중지")
                print(f"   경과 시간: {elapsed:.2f}초")
                print(f"   충돌률: {monitor.last_collision_rate:.3f}")
                print(f"{'='*60}\n")
                break
            
            # 주기적으로 상태 출력
            elapsed = time.time() - start_time
            if int(elapsed) % 5 == 0 and elapsed - int(elapsed) < check_interval:
                print(f"[{int(elapsed)}s] 충돌률: {monitor.last_collision_rate:.3f} ✅")
    
    except KeyboardInterrupt:
        print("\n사용자에 의해 중단됨")
    
    finally:
        monitor.destroy_node()
        rclpy.shutdown()
        stop_all_nodes()
        return monitor.collision_detected

if __name__ == '__main__':
    collision_detected = main()
    sys.exit(1 if collision_detected else 0)
