#!/usr/bin/env python3
# 속도 체인 확인 스크립트

import rclpy
from rclpy.node import Node
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
import numpy as np
import sys

class SpeedChainChecker(Node):
    def __init__(self):
        super().__init__('speed_chain_checker')
        
        # waypoint_msgs가 없을 수 있으므로 주석 처리
        # self.sub_waypoint = self.create_subscription(
        #     Waypoint, '/reference_waypoint', self.waypoint_callback, 10)
        self.sub_sdf = self.create_subscription(
            GridMap, '/reference_sdf', self.sdf_callback, 10)
        self.sub_odom = self.create_subscription(
            Odometry, '/ego_racecar/odom', self.odom_callback, 10)
        self.sub_drive = self.create_subscription(
            AckermannDriveStamped, '/drive', self.drive_callback, 10)
        
        self.waypoint_speeds = []
        self.sdf_speeds = []
        self.actual_speeds = []
        self.command_speeds = []
        
        self.get_logger().info("속도 체인 확인 시작... (10초)")
        
        # 10초 후 결과 출력
        self.timer = self.create_timer(10.0, self.print_results)
        
    # def waypoint_callback(self, msg):
    #     if msg.twists:
    #         speeds = [twist.twist.linear.x for twist in msg.twists]
    #         self.waypoint_speeds.extend(speeds)
            
    def sdf_callback(self, msg):
        # speed_field 레이어 찾기
        for i, layer in enumerate(msg.layers):
            if 'speed' in layer.lower():
                data = np.array(msg.data[i].data).reshape(msg.data[i].layout.dim[0].size, 
                                                          msg.data[i].layout.dim[1].size)
                # NaN이 아닌 값만 추출
                valid_speeds = data[~np.isnan(data)]
                if len(valid_speeds) > 0:
                    self.sdf_speeds.extend(valid_speeds.tolist())
                    
    def odom_callback(self, msg):
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        speed = (vx**2 + vy**2)**0.5
        self.actual_speeds.append(speed)
        
    def drive_callback(self, msg):
        self.command_speeds.append(msg.drive.speed)
        
    def print_results(self):
        self.get_logger().info("=" * 70)
        self.get_logger().info("속도 체인 분석 결과")
        self.get_logger().info("=" * 70)
        
        if self.waypoint_speeds:
            arr = np.array(self.waypoint_speeds)
            self.get_logger().info(f"📊 reference_waypoint:")
            self.get_logger().info(f"   평균: {np.mean(arr):.2f} m/s")
            self.get_logger().info(f"   최대: {np.max(arr):.2f} m/s")
            self.get_logger().info(f"   최소: {np.min(arr):.2f} m/s")
            self.get_logger().info(f"   샘플 수: {len(arr)}")
        
        if self.sdf_speeds:
            arr = np.array(self.sdf_speeds)
            self.get_logger().info(f"📊 reference_sdf (speed_field):")
            self.get_logger().info(f"   평균: {np.mean(arr):.2f} m/s")
            self.get_logger().info(f"   최대: {np.max(arr):.2f} m/s")
            self.get_logger().info(f"   최소: {np.min(arr):.2f} m/s")
            self.get_logger().info(f"   샘플 수: {len(arr)}")
        
        if self.command_speeds:
            arr = np.array(self.command_speeds)
            self.get_logger().info(f"📊 /drive (명령 속도):")
            self.get_logger().info(f"   평균: {np.mean(arr):.2f} m/s")
            self.get_logger().info(f"   최대: {np.max(arr):.2f} m/s")
            self.get_logger().info(f"   최소: {np.min(arr):.2f} m/s")
            self.get_logger().info(f"   샘플 수: {len(arr)}")
        
        if self.actual_speeds:
            arr = np.array(self.actual_speeds)
            self.get_logger().info(f"📊 /ego_racecar/odom (실제 속도):")
            self.get_logger().info(f"   평균: {np.mean(arr):.2f} m/s")
            self.get_logger().info(f"   최대: {np.max(arr):.2f} m/s")
            self.get_logger().info(f"   최소: {np.min(arr):.2f} m/s")
            self.get_logger().info(f"   샘플 수: {len(arr)}")
        
        self.get_logger().info("=" * 70)
        rclpy.shutdown()

def main():
    rclpy.init()
    node = SpeedChainChecker()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
