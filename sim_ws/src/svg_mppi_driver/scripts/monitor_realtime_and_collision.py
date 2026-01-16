#!/usr/bin/env python3
"""
실시간 성능 및 충돌률 통합 모니터링
- 계산 시간 측정
- 제어 주기 위반률 확인
- 충돌률 변화 모니터링
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from ackermann_msgs.msg import AckermannDriveStamped
import numpy as np
import time
from collections import deque
import statistics

class RealtimeCollisionMonitor(Node):
    def __init__(self):
        super().__init__('realtime_collision_monitor')
        
        # Data collection
        self.calculation_times = deque(maxlen=1000)
        self.collision_rates = deque(maxlen=1000)
        self.control_timestamps = deque(maxlen=1000)
        self.control_intervals = deque(maxlen=1000)
        self.speeds = deque(maxlen=1000)
        self.last_control_time = None
        
        # Subscribers
        self.sub_calc_time = self.create_subscription(
            Float32, '/mppi/calculation_time', self.calc_time_callback, 10)
        self.sub_collision_rate = self.create_subscription(
            Float32, '/mppi/collision_rate', self.collision_rate_callback, 10)
        self.sub_drive = self.create_subscription(
            AckermannDriveStamped, '/drive', self.drive_callback, 10)
        
        self.get_logger().info("실시간 성능 및 충돌률 모니터링 시작...")
        
    def calc_time_callback(self, msg):
        self.calculation_times.append(msg.data)
        
    def collision_rate_callback(self, msg):
        self.collision_rates.append(msg.data)
        
    def drive_callback(self, msg):
        current_time = time.time()
        if self.last_control_time is not None:
            interval = current_time - self.last_control_time
            self.control_intervals.append(interval)
        self.last_control_time = current_time
        self.control_timestamps.append(current_time)
        self.speeds.append(msg.drive.speed)

def main():
    rclpy.init()
    monitor = RealtimeCollisionMonitor()
    
    print("=" * 60)
    print("실시간 성능 및 충돌률 통합 모니터링 (120초)")
    print("=" * 60)
    start_time = time.time()
    
    while time.time() - start_time < 120:
        rclpy.spin_once(monitor, timeout_sec=1.0)
        
        elapsed = int(time.time() - start_time)
        if elapsed % 20 == 0 and len(monitor.calculation_times) > 0:
            recent_calc = list(monitor.calculation_times)[-20:] if len(monitor.calculation_times) >= 20 else list(monitor.calculation_times)
            recent_collision = list(monitor.collision_rates)[-20:] if len(monitor.collision_rates) >= 20 else list(monitor.collision_rates)
            
            avg_calc = statistics.mean(recent_calc) * 1000
            max_calc = max(recent_calc) * 1000
            avg_collision = statistics.mean(recent_collision) if recent_collision else 0.0
            max_collision = max(recent_collision) if recent_collision else 0.0
            
            calc_ok = "✅" if max_calc < 100 else ("⚠️" if max_calc < 200 else "❌")
            collision_ok = "✅" if max_collision < 0.1 else ("⚠️" if max_collision < 0.5 else "❌")
            
            print(f"[{elapsed}s] 계산시간: 평균={avg_calc:.1f}ms, 최대={max_calc:.1f}ms {calc_ok} | "
                  f"충돌률: 평균={avg_collision:.3f}, 최대={max_collision:.3f} {collision_ok}")
    
    print("\n" + "=" * 60)
    print("최종 결과")
    print("=" * 60)
    
    # 계산 시간 분석
    if len(monitor.calculation_times) > 0:
        calc_times = np.array(list(monitor.calculation_times))
        control_period = 0.1  # 10 Hz = 100ms
        
        print(f"\n📊 계산 시간 통계:")
        print(f"  샘플 수: {len(calc_times)}")
        print(f"  평균: {np.mean(calc_times)*1000:.2f} ms")
        print(f"  중앙값: {np.median(calc_times)*1000:.2f} ms")
        print(f"  최대: {np.max(calc_times)*1000:.2f} ms")
        print(f"  최소: {np.min(calc_times)*1000:.2f} ms")
        print(f"  표준편차: {np.std(calc_times)*1000:.2f} ms")
        
        print(f"\n⏱️  제어 주기: {control_period*1000:.1f} ms (10 Hz)")
        
        violations = calc_times > control_period
        violation_count = np.sum(violations)
        violation_ratio = violation_count / len(calc_times) * 100
        
        print(f"\n🚨 실시간 요구사항 위반:")
        print(f"  위반 횟수: {violation_count}/{len(calc_times)} ({violation_ratio:.2f}%)")
        
        if violation_count == 0:
            print(f"  ✅✅✅ 모든 계산이 제어 주기 내에 완료됨!")
        elif violation_ratio < 5.0:
            print(f"  ✅ 대부분의 계산이 제어 주기 내에 완료됨 (개선됨)")
        elif violation_ratio < 50.0:
            print(f"  ⚠️  일부 계산이 제어 주기를 초과함 (추가 최적화 필요)")
        else:
            print(f"  ❌ 대부분의 계산이 제어 주기를 초과함 (심각)")
            if violation_count > 0:
                violation_times = calc_times[violations]
                print(f"  최대 초과 시간: {(np.max(violation_times) - control_period)*1000:.2f} ms")
        
        # 계산 시간 분포
        print(f"\n📈 계산 시간 분포:")
        bins = [0, 20, 40, 60, 80, 100, 150, 200, 300, 500, 1000, 2000, 5000]
        hist, bin_edges = np.histogram(calc_times * 1000, bins=bins)
        for i in range(len(hist)):
            if hist[i] > 0:
                count = hist[i]
                percentage = (count / len(calc_times)) * 100
                print(f"  [{int(bin_edges[i]):4d}~{int(bin_edges[i+1]):4d} ms]: {count:4d} ({percentage:5.2f}%)")
    else:
        print("❌ 계산 시간 데이터 수집 실패")
    
    # 충돌률 분석
    if len(monitor.collision_rates) > 0:
        collision_rates = np.array(list(monitor.collision_rates))
        
        print(f"\n💥 충돌률 통계:")
        print(f"  샘플 수: {len(collision_rates)}")
        print(f"  평균: {np.mean(collision_rates):.3f}")
        print(f"  중앙값: {np.median(collision_rates):.3f}")
        print(f"  최대: {np.max(collision_rates):.3f}")
        print(f"  최소: {np.min(collision_rates):.3f}")
        print(f"  표준편차: {np.std(collision_rates):.3f}")
        
        if np.max(collision_rates) < 0.1:
            print(f"  ✅✅✅ Phase 1 통과: 추돌 0 달성!")
        elif np.max(collision_rates) < 0.5:
            print(f"  ⚠️  Phase 1 부분 성공: 충돌률 개선됨")
        else:
            print(f"  ❌ Phase 1 실패: 추가 조정 필요")
    else:
        print("❌ 충돌률 데이터 수집 실패")
    
    # 속도 분석
    if len(monitor.speeds) > 0:
        speeds = np.array(list(monitor.speeds))
        
        print(f"\n🚗 속도 통계:")
        print(f"  평균: {np.mean(speeds):.2f} m/s")
        print(f"  최대: {np.max(speeds):.2f} m/s")
        print(f"  최소: {np.min(speeds):.2f} m/s")
        
        if np.min(speeds) >= 1.0:
            print(f"  ✅ 속도 조건 만족 (1.0 m/s 이상)")
        else:
            print(f"  ⚠️  속도 조건 미만족")
    
    # 제어 간격 분석
    if len(monitor.control_intervals) > 0:
        intervals = np.array(list(monitor.control_intervals))
        expected_interval = 0.1  # 10 Hz
        
        print(f"\n⏰ 제어 간격 통계:")
        print(f"  평균: {np.mean(intervals)*1000:.2f} ms")
        print(f"  중앙값: {np.median(intervals)*1000:.2f} ms")
        print(f"  최대: {np.max(intervals)*1000:.2f} ms")
        print(f"  최소: {np.min(intervals)*1000:.2f} ms")
        
        interval_errors = np.abs(intervals - expected_interval)
        if np.max(interval_errors) < 0.01:  # 10ms 이하 오차
            print(f"  ✅ 제어 주기 안정적")
        else:
            print(f"  ⚠️  제어 주기 불안정 (최대 오차: {np.max(interval_errors)*1000:.2f} ms)")
    
    print("\n" + "=" * 60)
    
    rclpy.shutdown()

if __name__ == '__main__':
    main()
