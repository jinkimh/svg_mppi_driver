# MPPI 디버그 토픽 모니터링 가이드

## 개요
MPPI 컨트롤러의 디버그 토픽을 모니터링하여 실시간으로 문제점을 파악할 수 있습니다.

## 디버그 토픽 목록

### 1. `/mppi/debug/max_collision_layer_value`
- **설명**: 최선 경로 상 최대 충돌 레이어 값
- **범위**: 0.0 ~ 100.0
- **해석**:
  - `≥ 95.0`: LETHAL 영역 (즉시 탈락)
  - `≥ 20.0`: RISK 영역 (위험)
  - `< 20.0`: 안전 영역

### 2. `/mppi/debug/min_distance_to_ref`
- **설명**: 참조 경로까지의 최소 거리
- **범위**: 0.0 ~ (트랙 폭)
- **해석**:
  - `> 2.0m`: 트랙 이탈 위험
  - `> 1.0m`: 트랙 경계 근접
  - `< 1.0m`: 안전한 거리

### 3. `/mppi/debug/path_following_cost`
- **설명**: 경로 추종 비용 (state_cost - collision_cost)
- **범위**: 0.0 ~ (무제한)
- **해석**: 값이 낮을수록 경로 추종이 좋음

### 4. `/mppi/debug/steering_angle`
- **설명**: 조향각 명령 (라디안)
- **범위**: 약 -0.4 ~ 0.4 rad (±24도)
- **해석**: 큰 값은 급격한 조향을 의미

### 5. `/mppi/debug/speed_cmd`
- **설명**: 속도 명령 (m/s)
- **범위**: 0.0 ~ v_max
- **해석**: 현재 설정된 v_max와 비교

### 6. `/mppi/debug/ref_speed`
- **설명**: 참조 속도 (m/s)
- **범위**: 0.0 ~ (무제한)
- **해석**: 목표 속도

## 기존 토픽

### `/mppi/collision_rate`
- **설명**: 샘플 경로 중 하드 충돌 비율
- **범위**: 0.0 ~ 1.0
- **해석**:
  - `> 0.5`: 매우 높음 (50% 이상)
  - `> 0.1`: 높음 (10% 이상)
  - `< 0.1`: 낮음

### `/mppi/cost`
- **설명**: 총 비용 (경로 추종 + 충돌)
- **범위**: 0.0 ~ (무제한)

### `/mppi/speed`
- **설명**: 현재 속도 (m/s)

### `/mppi/calculation_time`
- **설명**: 계산 시간 (ms)

## 모니터링 방법

### 1. 개별 토픽 모니터링
```bash
# 최대 충돌 레이어 값
ros2 topic echo /mppi/debug/max_collision_layer_value

# 충돌률
ros2 topic echo /mppi/collision_rate

# 최소 거리
ros2 topic echo /mppi/debug/min_distance_to_ref
```

### 2. 통합 모니터링 스크립트
```bash
# 모든 디버그 토픽을 한 번에 모니터링
bash src/svg_mppi_driver/scripts/monitor_all_debug.sh
```

### 3. Python 분석 스크립트
```bash
# 통계 분석 및 주기적 리포트
python3 src/svg_mppi_driver/scripts/analyze_debug_data.py
```

## 문제 진단 가이드

### 높은 충돌률 (> 0.5)
- **증상**: `collision_rate > 0.5`
- **원인**: 
  - 속도가 너무 높음 (v_max 조정 필요)
  - 충돌 비용 가중치가 낮음 (collision_weight 증가 필요)
  - Barrier 파라미터가 부족함 (barrier_weight 증가 필요)
- **조치**: v_max를 낮추고, collision_weight와 barrier_weight를 증가

### 트랙 이탈
- **증상**: `min_distance_to_ref > 2.0m`
- **원인**:
  - 속도가 너무 높음
  - 경로 추종 비용 가중치 부족 (q_dist 증가 필요)
- **조치**: v_max를 낮추고, q_dist를 증가

### 높은 경로 추종 비용
- **증상**: `path_following_cost`가 지속적으로 높음
- **원인**:
  - 참조 경로와의 거리가 큼
  - 각도 오차가 큼
- **조치**: q_dist, q_angle 조정

### 큰 조향각
- **증상**: `steering_angle > 0.3 rad` (약 ±17도)
- **원인**:
  - 급격한 곡선 구간
  - 속도가 너무 높아 급격한 조향 필요
- **조치**: 속도 감소 또는 lookahead 거리 조정

## 권장 모니터링 순서

1. 시뮬레이션 시작 후 60초 대기 (MPPI 노드 시작)
2. `monitor_all_debug.sh` 실행하여 전체 상태 확인
3. 문제가 감지되면 개별 토픽을 상세 모니터링
4. `analyze_debug_data.py`로 통계 분석
