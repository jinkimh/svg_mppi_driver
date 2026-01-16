# SVG MPPI Driver 실행 시간 분석

## 📊 현재 설정 분석

### 제어 루프 설정

```yaml
control_sampling_time: 0.025  # 40Hz 목표 (25ms 주기)
```

**목표 제어 주기**: 40Hz (25ms)

### SVG-MPPI 파라미터 (현재 사용 중)

```yaml
svg_mppi:
  sample_batch_num: 8000              # Prior 샘플 수
  num_svgd_iteration: 10              # SVGD 반복 횟수
  sample_num_for_grad_estimation: 100 # 그라디언트 추정 샘플 수
  guide_sample_num: 1                 # 가이드 샘플 수
  svgd_step_size: 0.005               # SVGD 스텝 크기
```

### 공통 파라미터

```yaml
common:
  thread_num: 12                      # 병렬 처리 스레드 수
  prediction_step_size: 15            # 예측 스텝 수
  prediction_interval: 0.05            # 예측 간격 [s]
```

---

## ⏱️ 계산 복잡도 상세 분석

### SVG-MPPI 알고리즘 단계별 계산

#### 1. SVGD 반복 (10회)
```
각 반복마다:
  - approx_grad_posterior_batch() 호출
    - guide_samples (1개) × approx_grad_log_likelihood()
      - 각 approx_grad_log_likelihood()마다:
        - sample_num_for_grad_estimation (100개) 샘플 비용 계산
  - guide_samples (1개) 비용 계산 (업데이트 후)
  
총 샘플 비용 계산: 10회 × (1 × 100 + 1) = 1,010개
```

#### 2. 가이드 샘플에서 최적 샘플 선택
```
- guide_samples (1개) 비용 계산
```

#### 3. Prior 샘플 생성 및 비용 계산
```
- sample_batch_num (8000개) 샘플 생성
- 8000개 샘플 비용 계산 (병렬 처리, 12 스레드)
```

#### 4. 가중치 계산 및 제어 시퀀스 업데이트
```
- 8000개 샘플에 대한 가중치 계산 (softmax)
- 가중 합산
```

### 총 샘플 비용 계산 횟수

**총 샘플 비용 계산**: 1,010 (SVGD) + 1 (Guide 선택) + 8,000 (Prior) = **9,011개**

### 예상 계산 시간 (추정)

**각 샘플 비용 계산 시간**:
- 예측 스텝: 15
- 각 스텝마다: 상태 전파 + 비용 계산 (거리, 각도, 충돌 체크)
- 예상: **0.1-0.5ms/샘플** (하드웨어 및 맵 복잡도에 따라 다름)

**SVGD 반복 (10회)**:
- 1,010개 샘플 비용 계산
- 예상: **101-505ms**

**Prior 샘플 (8000개)**:
- 8000개 샘플 비용 계산 (12 스레드 병렬)
- 예상: **67-333ms** (8000/12 = 667개/스레드)

**총 예상 계산 시간**: **168-838ms**

---

## ⚠️ 성능 문제 분석

### 문제점

1. **제어 주기 목표**: 25ms (40Hz)
2. **예상 계산 시간**: 168-838ms
3. **문제**: 계산 시간이 제어 주기보다 **6.7-33.5배** 느림

### 영향

- **제어 지연**: 제어 명령이 168-838ms 지연
- **제어 불안정**: 제어 주기가 불규칙하게 변동
- **실시간성 저하**: 실시간 제어에 부적절
- **CPU 부하**: 높은 계산 부하로 인한 시스템 지연

---

## 🔧 최적화 방안

### 방안 1: 샘플 수 감소 (즉시 적용 가능, 권장)

```yaml
svg_mppi:
  sample_batch_num: 4000  # 8000 → 4000 (50% 감소)
```

**예상 효과**: 
- Prior 샘플 계산 시간 **50% 감소**
- 총 계산 시간: **84-419ms** (여전히 목표보다 느림)

### 방안 2: SVGD 반복 횟수 감소 (권장)

```yaml
svg_mppi:
  num_svgd_iteration: 5  # 10 → 5 (50% 감소)
```

**예상 효과**: 
- SVGD 계산 시간 **50% 감소**
- 총 계산 시간: **84-419ms**

### 방안 3: 그라디언트 추정 샘플 수 감소 (권장)

```yaml
svg_mppi:
  sample_num_for_grad_estimation: 50  # 100 → 50 (50% 감소)
```

**예상 효과**: 
- SVGD 계산 시간 **50% 감소**
- 총 계산 시간: **84-419ms**

### 방안 4: 제어 주기 증가 (임시 조치)

```yaml
control_sampling_time: 0.05  # 25ms → 50ms (20Hz)
```

**주의**: 제어 성능 저하 가능하지만, 계산 시간 여유 확보

### 방안 5: 스레드 수 증가 (하드웨어 허용 시)

```yaml
common:
  thread_num: 16  # 12 → 16
```

**예상 효과**: 병렬 처리 효율 **33% 증가**

### 방안 6: 시각화 비활성화 (성능 향상)

```yaml
is_visualize_mppi: false  # true → false
```

**예상 효과**: 시각화 관련 계산 제거로 **10-20ms 절약**

---

## 📈 권장 설정 (빠른 제어용)

```yaml
control_sampling_time: 0.025  # 40Hz 유지

svg_mppi:
  sample_batch_num: 3000              # 8000 → 3000 (62.5% 감소)
  num_svgd_iteration: 5               # 10 → 5 (50% 감소)
  sample_num_for_grad_estimation: 50  # 100 → 50 (50% 감소)
  guide_sample_num: 1                 # 유지

common:
  thread_num: 16                      # 12 → 16 (가능한 경우)
  prediction_step_size: 15            # 유지

is_visualize_mppi: false              # 성능 우선
```

**예상 계산 시간**: **42-210ms** (여전히 목표보다 느릴 수 있음)

---

## 📈 권장 설정 (안정적인 제어용 - 권장)

```yaml
control_sampling_time: 0.05  # 20Hz로 변경 (안정성 우선)

svg_mppi:
  sample_batch_num: 5000              # 8000 → 5000 (37.5% 감소)
  num_svgd_iteration: 7               # 10 → 7 (30% 감소)
  sample_num_for_grad_estimation: 70  # 100 → 70 (30% 감소)
  guide_sample_num: 1                 # 유지

common:
  thread_num: 12                       # 유지
  prediction_step_size: 15             # 유지

is_visualize_mppi: true                # 시각화 유지 가능
```

**예상 계산 시간**: **75-375ms** (목표 50ms보다 여전히 느릴 수 있음)

---

## 📈 권장 설정 (최소 성능 - 테스트용)

```yaml
control_sampling_time: 0.1  # 10Hz로 변경

svg_mppi:
  sample_batch_num: 2000              # 8000 → 2000 (75% 감소)
  num_svgd_iteration: 3               # 10 → 3 (70% 감소)
  sample_num_for_grad_estimation: 30  # 100 → 30 (70% 감소)
  guide_sample_num: 1                 # 유지

common:
  thread_num: 12                       # 유지
  prediction_step_size: 15             # 유지

is_visualize_mppi: false              # 성능 우선
```

**예상 계산 시간**: **21-105ms** (목표 100ms 내 가능)

---

## 🔍 실제 측정 방법

### 1. 계산 시간 토픽 모니터링

```bash
# 계산 시간 실시간 모니터링
ros2 topic echo /mppi/calculation_time

# 계산 시간 통계 (평균, 최소, 최대)
ros2 topic hz /mppi/calculation_time
```

### 2. 제어 주기 확인

```bash
# 제어 명령 발행 주기 확인
ros2 topic hz /drive
```

### 3. 성능 로그 분석

```bash
# MPPI 메트릭스 확인 (계산 시간 포함)
ros2 topic echo /mppi/eval_metrics
```

### 4. Python 스크립트로 통계 분석

```python
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import statistics

class CalculationTimeMonitor(Node):
    def __init__(self):
        super().__init__('calc_time_monitor')
        self.times = []
        self.sub = self.create_subscription(
            Float32, '/mppi/calculation_time', 
            self.callback, 10)
        
    def callback(self, msg):
        self.times.append(msg.data)
        if len(self.times) >= 100:
            avg = statistics.mean(self.times)
            min_t = min(self.times)
            max_t = max(self.times)
            print(f"Avg: {avg:.2f}ms, Min: {min_t:.2f}ms, Max: {max_t:.2f}ms")
            self.times = []

if __name__ == '__main__':
    rclpy.init()
    node = CalculationTimeMonitor()
    rclpy.spin(node)
```

---

## ⚠️ 경고 및 권장사항

### 현재 설정의 문제

1. **계산 시간 >> 제어 주기**: 제어 명령이 지연됨
2. **불규칙한 제어 주기**: 제어 성능 저하
3. **CPU 부하**: 높은 계산 부하로 인한 시스템 지연

### 즉시 조치 권장

1. **제어 주기 증가**: `control_sampling_time: 0.05` (20Hz)
2. **샘플 수 감소**: `sample_batch_num: 4000-5000`
3. **SVGD 반복 감소**: `num_svgd_iteration: 5-7`
4. **시각화 비활성화**: `is_visualize_mppi: false` (성능 테스트 시)

### 장기 조치

1. **하드웨어 업그레이드**: 더 많은 CPU 코어
2. **알고리즘 최적화**: 계산 효율성 개선
3. **GPU 가속**: 샘플 비용 계산을 GPU로 이전

---

## 📝 성능 비교표

| 설정 | 샘플 수 | SVGD 반복 | 제어 주기 | 예상 계산 시간 | 비율 |
|------|---------|-----------|-----------|----------------|------|
| **현재** | 8000 | 10 | 25ms | 168-838ms | **6.7-33.5배** |
| 빠른 제어 | 3000 | 5 | 25ms | 42-210ms | **1.7-8.4배** |
| 안정적 제어 | 5000 | 7 | 50ms | 75-375ms | **1.5-7.5배** |
| 최소 성능 | 2000 | 3 | 100ms | 21-105ms | **0.2-1.05배** ✅ |

---

## 🎯 결론

**현재 설정은 실시간 제어에 부적절합니다.**

- 계산 시간이 제어 주기보다 **6.7-33.5배** 느림
- 제어 지연 및 불안정 가능성 높음
- **즉시 파라미터 조정 필요**

**권장 조치**:
1. 제어 주기를 50ms (20Hz)로 증가
2. 샘플 수를 4000-5000으로 감소
3. SVGD 반복을 5-7로 감소
4. 실제 계산 시간 측정 후 추가 조정

---

**작성일**: 2026-01-16  
**분석 대상**: svg_mppi_driver  
**버전**: 1.0.0
