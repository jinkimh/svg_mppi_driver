#!/usr/bin/env python3
"""
MPPI 디버그 토픽 데이터 분석 스크립트
실시간으로 디버그 토픽을 수집하고 분석하여 문제점을 파악합니다.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import time
import statistics
from collections import deque

class DebugAnalyzer(Node):
    def __init__(self):
        super().__init__('debug_analyzer')
        
        # 데이터 버퍼 (최근 100개 샘플)
        self.max_collision_values = deque(maxlen=100)
        self.collision_rates = deque(maxlen=100)
        self.min_distances = deque(maxlen=100)
        self.path_costs = deque(maxlen=100)
        self.steering_angles = deque(maxlen=100)
        self.speed_cmds = deque(maxlen=100)
        
        # 구독자 생성
        self.sub_max_collision = self.create_subscription(
            Float32, '/mppi/debug/max_collision_layer_value', 
            self.max_collision_callback, 10)
        self.sub_collision_rate = self.create_subscription(
            Float32, '/mppi/collision_rate', 
            self.collision_rate_callback, 10)
        self.sub_min_distance = self.create_subscription(
            Float32, '/mppi/debug/min_distance_to_ref', 
            self.min_distance_callback, 10)
        self.sub_path_cost = self.create_subscription(
            Float32, '/mppi/debug/path_following_cost', 
            self.path_cost_callback, 10)
        self.sub_steering = self.create_subscription(
            Float32, '/mppi/debug/steering_angle', 
            self.steering_callback, 10)
        self.sub_speed = self.create_subscription(
            Float32, '/mppi/debug/speed_cmd', 
            self.speed_callback, 10)
        
        # 주기적 분석 (5초마다)
        self.timer = self.create_timer(5.0, self.analyze_data)
        
        self.get_logger().info("디버그 분석기 시작...")
    
    def max_collision_callback(self, msg):
        self.max_collision_values.append(msg.data)
    
    def collision_rate_callback(self, msg):
        self.collision_rates.append(msg.data)
    
    def min_distance_callback(self, msg):
        if msg.data >= 0:  # 유효한 값만 저장
            self.min_distances.append(msg.data)
    
    def path_cost_callback(self, msg):
        self.path_costs.append(msg.data)
    
    def steering_callback(self, msg):
        self.steering_angles.append(msg.data)
    
    def speed_callback(self, msg):
        self.speed_cmds.append(msg.data)
    
    def analyze_data(self):
        if len(self.max_collision_values) == 0:
            return
        
        self.get_logger().info("=" * 70)
        self.get_logger().info("📊 디버그 데이터 분석 (최근 샘플 수: %d)" % len(self.max_collision_values))
        self.get_logger().info("=" * 70)
        
        # 최대 충돌 레이어 값 분석
        if self.max_collision_values:
            max_val = max(self.max_collision_values)
            avg_val = statistics.mean(self.max_collision_values)
            recent_val = list(self.max_collision_values)[-1]
            
            self.get_logger().info("🔴 최대 충돌 레이어 값:")
            self.get_logger().info("   최근: %.2f | 평균: %.2f | 최대: %.2f" % (recent_val, avg_val, max_val))
            if max_val >= 95.0:
                self.get_logger().warn("   ⚠️  LETHAL 영역 (≥95.0) 감지!")
            elif max_val >= 20.0:
                self.get_logger().warn("   ⚠️  RISK 영역 (≥20.0) 감지!")
            else:
                self.get_logger().info("   ✓ 안전 영역")
        
        # 충돌률 분석
        if self.collision_rates:
            max_rate = max(self.collision_rates)
            avg_rate = statistics.mean(self.collision_rates)
            recent_rate = list(self.collision_rates)[-1]
            
            self.get_logger().info("📈 충돌률:")
            self.get_logger().info("   최근: %.3f | 평균: %.3f | 최대: %.3f" % (recent_rate, avg_rate, max_rate))
            if max_rate > 0.5:
                self.get_logger().error("   🚨 매우 높은 충돌률! (50%% 이상)")
            elif max_rate > 0.1:
                self.get_logger().warn("   ⚠️  높은 충돌률 (10%% 이상)")
            else:
                self.get_logger().info("   ✓ 낮은 충돌률")
        
        # 최소 거리 분석
        if self.min_distances:
            min_dist = min(self.min_distances)
            avg_dist = statistics.mean(self.min_distances)
            recent_dist = list(self.min_distances)[-1] if self.min_distances else -1
            
            self.get_logger().info("📏 참조 경로까지 최소 거리:")
            self.get_logger().info("   최근: %.3fm | 평균: %.3fm | 최소: %.3fm" % (recent_dist, avg_dist, min_dist))
            if min_dist > 2.0:
                self.get_logger().warn("   ⚠️  트랙 이탈 위험! (거리 > 2.0m)")
            elif min_dist > 1.0:
                self.get_logger().warn("   ⚠️  트랙 경계 근접 (거리 > 1.0m)")
            else:
                self.get_logger().info("   ✓ 안전한 거리")
        
        # 경로 추종 비용 분석
        if self.path_costs:
            max_cost = max(self.path_costs)
            avg_cost = statistics.mean(self.path_costs)
            recent_cost = list(self.path_costs)[-1]
            
            self.get_logger().info("💰 경로 추종 비용:")
            self.get_logger().info("   최근: %.3f | 평균: %.3f | 최대: %.3f" % (recent_cost, avg_cost, max_cost))
        
        # 조향각 분석
        if self.steering_angles:
            max_steer = max(self.steering_angles)
            min_steer = min(self.steering_angles)
            avg_steer = statistics.mean(self.steering_angles)
            recent_steer = list(self.steering_angles)[-1]
            
            self.get_logger().info("🔄 조향각:")
            self.get_logger().info("   최근: %.3f rad | 평균: %.3f rad | 범위: [%.3f, %.3f]" % 
                                 (recent_steer, avg_steer, min_steer, max_steer))
            if abs(max_steer) > 0.4 or abs(min_steer) > 0.4:
                self.get_logger().warn("   ⚠️  큰 조향각 감지! (±24도 이상)")
        
        # 속도 명령 분석
        if self.speed_cmds:
            max_speed = max(self.speed_cmds)
            avg_speed = statistics.mean(self.speed_cmds)
            recent_speed = list(self.speed_cmds)[-1]
            
            self.get_logger().info("🚗 속도 명령:")
            self.get_logger().info("   최근: %.2f m/s | 평균: %.2f m/s | 최대: %.2f m/s" % 
                                 (recent_speed, avg_speed, max_speed))
            if max_speed > 5.0:
                self.get_logger().warn("   ⚠️  높은 속도! (5.0 m/s 이상)")
        
        self.get_logger().info("=" * 70)
        self.get_logger().info("")

def main():
    rclpy.init()
    analyzer = DebugAnalyzer()
    
    try:
        rclpy.spin(analyzer)
    except KeyboardInterrupt:
        pass
    finally:
        analyzer.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
