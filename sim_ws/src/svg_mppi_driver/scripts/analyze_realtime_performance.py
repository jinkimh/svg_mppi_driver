#!/usr/bin/env python3
"""
실시간 성능 분석 스크립트
- MPPI 계산 시간 측정
- 제어 주기와 계산 시간 비교
- 실시간 요구사항 위반 확인
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from ackermann_msgs.msg import AckermannDriveStamped
import numpy as np
import time
from collections import deque
import statistics

class RealtimePerformanceAnalyzer(Node):
    def __init__(self):
        super().__init__('realtime_performance_analyzer')
        
        # Data collection
        self.calculation_times = deque(maxlen=1000)
        self.control_timestamps = deque(maxlen=1000)
        self.control_intervals = deque(maxlen=1000)
        self.last_control_time = None
        
        # Subscribers
        self.sub_calc_time = self.create_subscription(
            Float32, '/mppi/calculation_time', self.calc_time_callback, 10)
        self.sub_drive = self.create_subscription(
            AckermannDriveStamped, '/drive', self.drive_callback, 10)
        
        self.get_logger().info("실시간 성능 분석 시작...")
        
    def calc_time_callback(self, msg):
        self.calculation_times.append(msg.data)
        
    def drive_callback(self, msg):
        current_time = time.time()
        if self.last_control_time is not None:
            interval = current_time - self.last_control_time
            self.control_intervals.append(interval)
        self.last_control_time = current_time
        self.control_timestamps.append(current_time)

def main():
    rclpy.init()
    analyzer = RealtimePerformanceAnalyzer()
    
    print("실시간 성능 분석 중 (60초)...")
    start_time = time.time()
    
    while time.time() - start_time < 60:
        rclpy.spin_once(analyzer, timeout_sec=1.0)
    
    print("\n=== 실시간 성능 분석 결과 ===")
    
    if len(analyzer.calculation_times) > 0:
        calc_times = np.array(list(analyzer.calculation_times))
        
        print(f"\n계산 시간 통계:")
        print(f"  샘플 수: {len(calc_times)}")
        print(f"  평균: {np.mean(calc_times)*1000:.2f} ms")
        print(f"  중앙값: {np.median(calc_times)*1000:.2f} ms")
        print(f"  최대: {np.max(calc_times)*1000:.2f} ms")
        print(f"  최소: {np.min(calc_times)*1000:.2f} ms")
        print(f"  표준편차: {np.std(calc_times)*1000:.2f} ms")
        
        # 제어 주기 확인 (기본 0.1초 = 100ms)
        control_period = 0.1  # 10 Hz
        control_period_ms = control_period * 1000
        
        print(f"\n제어 주기: {control_period_ms:.1f} ms (10 Hz)")
        
        # 실시간 요구사항 위반 확인
        violations = calc_times > control_period
        violation_count = np.sum(violations)
        violation_ratio = violation_count / len(calc_times) * 100
        
        print(f"\n실시간 요구사항 위반:")
        print(f"  위반 횟수: {violation_count}/{len(calc_times)} ({violation_ratio:.2f}%)")
        
        if violation_count > 0:
            print(f"  ⚠️  계산 시간이 제어 주기를 초과하는 경우 발생!")
            print(f"  최대 초과 시간: {(np.max(calc_times) - control_period)*1000:.2f} ms")
            
            # 위반 구간 분석
            violation_times = calc_times[violations]
            print(f"  위반 시 평균 계산 시간: {np.mean(violation_times)*1000:.2f} ms")
        else:
            print(f"  ✅ 모든 계산이 제어 주기 내에 완료됨")
        
        # 계산 시간 분포
        print(f"\n계산 시간 분포:")
        bins = [0, 20, 40, 60, 80, 100, 150, 200, 300, 500, 1000]
        hist, bin_edges = np.histogram(calc_times * 1000, bins=bins)
        for i in range(len(hist)):
            if hist[i] > 0:
                count = hist[i]
                percentage = (count / len(calc_times)) * 100
                print(f"  [{int(bin_edges[i]):3d}~{int(bin_edges[i+1]):3d} ms]: {count:4d} ({percentage:5.2f}%)")
    else:
        print("❌ 계산 시간 데이터 수집 실패")
    
    if len(analyzer.control_intervals) > 0:
        intervals = np.array(list(analyzer.control_intervals))
        
        print(f"\n제어 간격 통계:")
        print(f"  샘플 수: {len(intervals)}")
        print(f"  평균: {np.mean(intervals)*1000:.2f} ms")
        print(f"  중앙값: {np.median(intervals)*1000:.2f} ms")
        print(f"  최대: {np.max(intervals)*1000:.2f} ms")
        print(f"  최소: {np.min(intervals)*1000:.2f} ms")
        print(f"  표준편차: {np.std(intervals)*1000:.2f} ms")
        
        # 제어 주기 일관성 확인
        expected_interval = 0.1  # 10 Hz
        interval_errors = np.abs(intervals - expected_interval)
        print(f"\n제어 주기 일관성:")
        print(f"  평균 오차: {np.mean(interval_errors)*1000:.2f} ms")
        print(f"  최대 오차: {np.max(interval_errors)*1000:.2f} ms")
        
        if np.max(interval_errors) > 0.05:  # 50ms 이상 오차
            print(f"  ⚠️  제어 주기가 불안정함")
        else:
            print(f"  ✅ 제어 주기 안정적")
    
    # 계산 시간과 제어 간격의 상관관계
    if len(analyzer.calculation_times) > 0 and len(analyzer.control_intervals) > 0:
        min_len = min(len(analyzer.calculation_times), len(analyzer.control_intervals))
        if min_len > 10:
            calc_times_aligned = list(analyzer.calculation_times)[-min_len:]
            intervals_aligned = list(analyzer.control_intervals)[-min_len:]
            
            # 계산 시간이 제어 간격에 미치는 영향
            calc_times_array = np.array(calc_times_aligned)
            intervals_array = np.array(intervals_aligned)
            
            # 계산 시간이 길면 다음 제어 간격도 길어지는지 확인
            correlation = np.corrcoef(calc_times_array, intervals_array)[0, 1]
            print(f"\n계산 시간-제어 간격 상관관계: {correlation:.3f}")
            
            if correlation > 0.5:
                print(f"  ⚠️  계산 시간이 제어 간격에 영향을 미침 (지연 누적 가능)")
            else:
                print(f"  ✅ 계산 시간이 제어 간격에 큰 영향 없음")
    
    rclpy.shutdown()

if __name__ == '__main__':
    main()
