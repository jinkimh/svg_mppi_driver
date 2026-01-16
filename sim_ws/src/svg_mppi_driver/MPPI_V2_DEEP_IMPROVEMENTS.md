# MPPI v2 심층 개선 작업

## 1. 물리 시뮬레이션 레벨 제약 확인 및 적용

### 현재 상황
- **F1TENTH Gym**: `v_min = -5.0 m/s`, `v_max = 20.0 m/s` 지원
- **문제**: 시뮬레이터가 후진을 허용함
- **해결**: `gym_bridge.py`에서 제어 명령 수신 시 `speed >= 0` 강제

### 구현 방안
```python
# gym_bridge.py의 drive 콜백에서
if enable_forward_only and speed < 0.0:
    speed = 0.0
    self.get_logger().warn(f"Forward-only: Negative speed {speed} clamped to 0.0")
```

---

## 2. Progress 계산 추가 개선 (Arc length 기반)

### 현재 상황
- **현재**: 전진 거리 근사 사용
- **문제**: 정확한 진행도 계산 불가
- **해결**: Reference map에 `arc_length` 필드 추가

### 구현 방안
1. `reference_sdf_generator`에 arc_length 계산 추가
2. 경로를 따라 누적 거리 계산
3. Progress 계산 시 arc_length 사용

---

## 3. 오류 발생 구간 분석

### REVERSE_DRIVING 오류
- **위치**: (-4.19, 2.40)
- **특징**: 시작 위치 근처, yaw=0.0
- **원인 추정**: 초기화 시 차량 방향 문제

### OFFTRACK_IMMEDIATE 오류
- **위치**: (-1.20, 31.19)
- **특징**: Lateral error = -2.21 m (트랙 경계 밖)
- **원인 추정**: 특정 구간에서 경로 추종 실패

### 분석 방안
1. 오류 발생 시점의 상태 로깅 강화
2. 해당 구간의 경로 품질 확인
3. Barrier 계산 값 검증

---

## 4. 파라미터 추가 튜닝

### 현재 파라미터
```yaml
w_progress: 1.0
w_reverse: 500.0
w_barrier: 25.0
barrier_margin: 0.25
```

### 튜닝 계획
1. **w_progress 증가**: 1.0 → 3.0 (진행도 보상 강화)
2. **w_barrier 조정**: 25.0 → 20.0 (약간 완화)
3. **초기화 기간 연장**: 5초 → 7초
