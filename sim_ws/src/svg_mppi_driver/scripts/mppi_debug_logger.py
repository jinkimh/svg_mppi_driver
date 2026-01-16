#!/usr/bin/env python3
"""
MPPI 디버깅용 상세 로거
- 비용 분해 (dist/angle/collision/control)
- ESS 계산
- 제어 지연 측정
- 참조점 정보
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
import numpy as np
import json
import time
from collections import deque
from datetime import datetime

class MPPIDebugLogger(Node):
    def __init__(self):
        super().__init__('mppi_debug_logger')
        
        # 로그 저장
        self.log_data = []
        self.start_time = time.time()
        
        # 실시간 통계
        self.collision_rates = deque(maxlen=1000)
        self.update_times = deque(maxlen=100)
        self.control_delays = deque(maxlen=100)
        
        # 구독
        self.collision_sub = self.create_subscription(
            Float32, '/mppi/collision_rate', self.collision_callback, 10)
        
        self.drive_sub = self.create_subscription(
            AckermannDriveStamped, '/drive', self.drive_callback, 10)
        
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        
        # MPPI 내부 정보 (토픽이 있다면)
        self.cost_sub = self.create_subscription(
            Float32MultiArray, '/mppi/cost_breakdown', self.cost_callback, 10)
        
        # 타이머: 주기적 통계 출력
        self.create_timer(5.0, self.print_statistics)
        
        # 마지막 제어 시간
        self.last_control_time = None
        self.last_odom_time = None
        
        self.get_logger().info("MPPI 디버깅 로거 시작")
        
    def collision_callback(self, msg):
        """충돌률 수집"""
        self.collision_rates.append(msg.data)
        
    def drive_callback(self, msg):
        """제어 입력 수집 및 지연 측정"""
        current_time = time.time()
        
        if self.last_control_time is not None:
            delay = current_time - self.last_control_time
            self.control_delays.append(delay)
        
        self.last_control_time = current_time
        
        # 로그에 제어 입력 저장
        if len(self.log_data) > 0:
            self.log_data[-1]['control'] = {
                'speed': msg.drive.speed,
                'steering_angle': msg.drive.steering_angle,
                'acceleration': msg.drive.acceleration
            }
    
    def odom_callback(self, msg):
        """오도메트리 수집"""
        current_time = time.time()
        
        if self.last_odom_time is not None:
            dt = current_time - self.last_odom_time
            if dt > 0:
                # 속도 계산
                vx = msg.twist.twist.linear.x
                vy = msg.twist.twist.linear.y
                speed = np.sqrt(vx**2 + vy**2)
                
                # 로그에 상태 저장
                if len(self.log_data) > 0:
                    self.log_data[-1]['state'] = {
                        'speed': speed,
                        'x': msg.pose.pose.position.x,
                        'y': msg.pose.pose.position.y,
                        'yaw': self.quaternion_to_yaw(msg.pose.pose.orientation)
                    }
        
        self.last_odom_time = current_time
    
    def cost_callback(self, msg):
        """비용 분해 정보 수집"""
        if len(msg.data) >= 4:
            if len(self.log_data) > 0:
                self.log_data[-1]['cost_breakdown'] = {
                    'total': msg.data[0],
                    'dist': msg.data[1],
                    'angle': msg.data[2],
                    'collision': msg.data[3],
                    'control': msg.data[4] if len(msg.data) > 4 else 0.0
                }
    
    def quaternion_to_yaw(self, q):
        """쿼터니언을 yaw 각도로 변환"""
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return np.arctan2(siny_cosp, cosy_cosp)
    
    def print_statistics(self):
        """주기적 통계 출력"""
        if len(self.collision_rates) == 0:
            return
        
        collision_array = np.array(self.collision_rates)
        
        stats = {
            'time': time.time() - self.start_time,
            'collision_rate': {
                'min': float(np.min(collision_array)),
                'mean': float(np.mean(collision_array)),
                'max': float(np.max(collision_array)),
                'std': float(np.std(collision_array))
            }
        }
        
        if len(self.control_delays) > 0:
            delay_array = np.array(self.control_delays)
            stats['control_delay'] = {
                'min': float(np.min(delay_array)) * 1000,  # ms
                'mean': float(np.mean(delay_array)) * 1000,
                'max': float(np.max(delay_array)) * 1000,
                'frequency': 1.0 / np.mean(delay_array) if np.mean(delay_array) > 0 else 0.0
            }
        
        self.get_logger().info(f"\n=== MPPI 디버깅 통계 ===")
        self.get_logger().info(f"충돌률: min={stats['collision_rate']['min']:.3f}, "
                              f"mean={stats['collision_rate']['mean']:.3f}, "
                              f"max={stats['collision_rate']['max']:.3f}, "
                              f"std={stats['collision_rate']['std']:.3f}")
        
        if 'control_delay' in stats:
            self.get_logger().info(f"제어 지연: mean={stats['control_delay']['mean']:.2f}ms, "
                                  f"freq={stats['control_delay']['frequency']:.1f}Hz")
        
        # 원인 판별
        self.diagnose_issues(stats)
    
    def diagnose_issues(self, stats):
        """통계 기반 원인 진단"""
        issues = []
        
        # 원인 A: collision_rate 범위 확인
        if stats['collision_rate']['max'] > 1.0:
            issues.append("⚠️  원인 A 가능: collision_rate가 1.0 초과 (정의 확인 필요)")
        elif stats['collision_rate']['mean'] < 0.01:
            issues.append("⚠️  원인 A 가능: collision_rate가 거의 0 (충돌 항 미작동 가능)")
        
        # 원인 E: 실시간성 문제
        if 'control_delay' in stats:
            if stats['control_delay']['mean'] > 50:  # 50ms 이상
                issues.append(f"⚠️  원인 E 가능: 제어 지연 {stats['control_delay']['mean']:.1f}ms (목표: <20ms)")
            if stats['control_delay']['frequency'] < 10:  # 10Hz 미만
                issues.append(f"⚠️  원인 E 가능: 제어 주기 {stats['control_delay']['frequency']:.1f}Hz (목표: >20Hz)")
        
        if issues:
            self.get_logger().warn("진단 결과:")
            for issue in issues:
                self.get_logger().warn(issue)
    
    def save_log(self, filename=None):
        """로그를 파일로 저장"""
        if filename is None:
            filename = f"/tmp/mppi_debug_{datetime.now().strftime('%Y%m%d_%H%M%S')}.json"
        
        with open(filename, 'w') as f:
            json.dump({
                'start_time': self.start_time,
                'log_data': self.log_data,
                'summary': {
                    'collision_rates': list(self.collision_rates),
                    'control_delays': list(self.control_delays)
                }
            }, f, indent=2)
        
        self.get_logger().info(f"로그 저장: {filename}")
        return filename

def main(args=None):
    rclpy.init(args=args)
    logger = MPPIDebugLogger()
    
    try:
        rclpy.spin(logger)
    except KeyboardInterrupt:
        logger.get_logger().info("로그 저장 중...")
        logger.save_log()
    finally:
        logger.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
