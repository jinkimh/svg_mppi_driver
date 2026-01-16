# 좌우 흔들림 최소화 개선 사항

## 개선 목표
MPPI 컨트롤러의 좌우 흔들림(oscillation)을 최소화하여 더 부드러운 주행을 달성합니다.

## 구현된 개선 사항

### 1. 조향각 변화율 비용 추가 (`q_steer_rate`)
- **위치**: `mpc_base.cpp`의 `state_cost` 함수
- **목적**: 조향각 변화율이 큰 제어 입력에 페널티를 부여하여 부드러운 조향을 유도
- **구현**:
  ```cpp
  double steer_rate = (current_steer - prev_steer) / prediction_interval_;
  sum_steer_rate_cost += q_steer_rate_ * steer_rate * steer_rate;
  ```
- **파라미터**: `common/q_steer_rate: 5.0` (YAML)

### 2. 조향각 스무딩 필터
- **위치**: `mppi_controller_ros.cpp`의 `timer_callback`
- **목적**: 조향각의 급격한 변화를 완화하여 부드러운 제어 명령 생성
- **구현**:
  - 이동 평균 필터 (윈도우 크기: 5)
  - 조향각 변화율 제한 후 적용
  - 스무딩 후에도 조향각 변화율 제한 재확인

### 3. 조향각 변화율 제한 강화
- **기존**: `max_steer_rate_ = 3.2 rad/s`
- **개선**: 스무딩 필터 적용 후에도 변화율 제한 재확인

## 변경된 파일

1. **`include/mppi_controller/common.hpp`**
   - `q_steer_rate` 파라미터 추가

2. **`include/mppi_controller/mpc_base.hpp`**
   - `q_steer_rate_` 멤버 변수 추가

3. **`include/mppi_controller/mppi_controller_ros.hpp`**
   - `steering_history_` deque 추가
   - `steering_history_size_` 추가

4. **`src/mpc_base.cpp`**
   - `state_cost` 함수에 조향각 변화율 비용 계산 추가
   - 총 비용에 `sum_steer_rate_cost` 포함

5. **`src/mppi_controller_ros.cpp`**
   - 조향각 스무딩 필터 구현
   - 파라미터 로드 추가

6. **`config/mppi_controller.yaml`**
   - `common/q_steer_rate: 5.0` 추가

## 예상 효과

1. **조향각 변화율 비용**
   - 조향각 변화가 큰 제어 입력에 페널티 부여
   - MPPI 알고리즘이 더 부드러운 조향을 선택하도록 유도

2. **조향각 스무딩 필터**
   - 급격한 조향각 변화 완화
   - 부드러운 제어 명령 생성

3. **결합 효과**
   - 좌우 흔들림 감소
   - 더 안정적인 주행
   - 승객 편안함 향상

## 튜닝 가이드

### `q_steer_rate` 파라미터
- **낮은 값 (0.0 ~ 2.0)**: 조향각 변화율 비용이 낮아 빠른 반응 가능, 하지만 흔들림 증가 가능
- **중간 값 (2.0 ~ 5.0)**: 균형잡힌 반응과 부드러움
- **높은 값 (5.0 ~ 10.0)**: 매우 부드러운 조향, 하지만 반응 속도 저하 가능

### `steering_history_size_`
- **작은 값 (3 ~ 5)**: 빠른 반응, 적은 스무딩
- **큰 값 (7 ~ 10)**: 강한 스무딩, 느린 반응

## 다음 단계

1. 시뮬레이션 테스트 실행
2. 조향각 변화율 모니터링
3. 파라미터 튜닝 (필요 시)
4. 실제 주행 테스트
