# MPPI v2 튜닝 분석 및 개선 방안

## 테스트 결과 요약

### 초기 테스트 (w_progress=2.0)
- 완주: 1 Lap
- 오류: REVERSE_DRIVING, OFFTRACK_IMMEDIATE, TRACK_BOUNDARY_VIOLATION

### 튜닝 테스트 (w_progress=5.0, w_barrier=15.0)
- 완주: 1 Lap (변화 없음)
- 오류: 동일한 오류 발생

## 문제 분석

### 1. REVERSE_DRIVING 오류
- **위치**: (-3.22, 2.60) - 시작 위치 근처
- **원인 추정**:
  - Forward-only 제약이 예측 단계에서만 적용되고 실제 제어 명령에는 미적용
  - Progress 계산이 부정확하거나 역방향으로 계산될 수 있음
  - 초기화 시 차량 방향 문제

### 2. OFFTRACK_IMMEDIATE 오류
- **위치**: (-1.20, 31.19)
- **원인 추정**:
  - 특정 구간에서 경로 추종 실패
  - Barrier margin이 부족하거나 계산 오류
  - Progress reward가 과도하게 공격적인 경로 선택

### 3. Progress Reward 효과 미미
- **현상**: w_progress 증가에도 1 Lap만 완주
- **원인 추정**:
  - Progress 계산이 정확하지 않음 (전진 거리 근사)
  - Progress 비용이 다른 비용에 비해 상대적으로 작음
  - Arc length 기반 계산 필요

## 개선 방안

### 1. Progress 계산 개선
현재는 전진 거리 기반 근사만 사용. 더 정확한 계산 필요:

```cpp
// 현재: 전진 거리 근사
double forward_progress = ds * cos(angle_diff);

// 개선: Arc length 기반 (reference map에 s 필드 필요)
// 또는: 경로 방향으로의 투영 거리 정확히 계산
```

### 2. Reverse Penalty 강화
w_reverse를 더 크게 하거나, 실제 제어 명령에도 적용:

```yaml
common/w_reverse: 500.0  # 100.0 → 500.0
```

### 3. Barrier 계산 검증
Barrier가 실제로 작동하는지 확인 필요. distance_field 값이 정확한지 확인.

### 4. 초기화 개선
시작 위치에서 REVERSE_DRIVING 발생 → 초기화 로직 강화 필요

### 5. Progress 비용 스케일 조정
다른 비용과의 스케일 불일치 해결:

```yaml
# 현재 비용 스케일 (예상)
Track cost: ~0.25 (0.5m 오차)
Progress cost: ~-10.0 (5.0 * 2.0m 진행)
Barrier cost: ~0-20.0
Reverse cost: 0 (v >= 0이면)

# Progress가 다른 비용보다 훨씬 큼 → 조정 필요
```

## 다음 튜닝 단계

### 옵션 A: Progress 스케일 조정
```yaml
common/w_progress: 1.0  # 5.0 → 1.0 (다른 비용과 균형)
common/w_barrier: 25.0  # 15.0 → 25.0 (안전성 강화)
```

### 옵션 B: Reverse Penalty 강화
```yaml
common/w_reverse: 500.0  # 100.0 → 500.0
common/enable_forward_only: true  # 유지
```

### 옵션 C: Progress 계산 개선
- Reference map에 arc length 필드 추가
- 또는 경로 방향 투영 정확도 향상

## 권장 사항

1. **즉시 적용**: w_reverse 증가 (500.0)
2. **단기**: Progress 계산 검증 및 개선
3. **중기**: Arc length 기반 progress 계산 구현
