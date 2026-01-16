# Iteration 3: Raceline 방향 추종 강화

## 발견된 문제

### Raceline 방향 추종 비용 항목 존재
- **위치**: `mpc_base.cpp` line 416-432
- **형태**: 비용 항목 (제약이 아님)
- **계산**: `q_angle_effective * diff_angle²`
- **문제**: 초기 속도가 0일 때 `q_angle_effective = 0.1`로 매우 작음

### 현재 설정
- `q_angle_base: 0.1`
- `q_angle_speed_gain: 0.05`
- `q_angle_effective = q_angle_base + q_angle_speed_gain * vel²`

### 문제점
1. **초기 속도 0일 때**: `q_angle_effective = 0.1` (매우 작음)
2. **Raceline 방향 추종이 약함**: 작은 가중치로 인해 방향 정렬이 느림
3. **출발 즉시 회전 가능**: MPPI가 다른 최적해를 선택할 수 있음

## 적용된 수정 사항

### 초기 속도가 낮을 때 각도 추종 강화
```cpp
if (vel < 1.0) {
    // 초기 속도가 낮을 때는 각도 추종을 10배 강화
    q_angle_effective = q_angle_base_ * 10.0;  // 0.1 → 1.0
} else if (q_angle_speed_gain_ > 0.0) {
    q_angle_effective += q_angle_speed_gain_ * vel * vel;
}
```

## 예상 효과

1. ✅ **초기 속도에서 raceline 방향 추종 강화**: 가중치 10배 증가 (0.1 → 1.0)
2. ✅ **출발 즉시 회전 방지**: MPPI가 raceline 방향을 더 강하게 추종
3. ✅ **속도 증가 후 정상 동작**: 1.0 m/s 이상에서는 기존 로직 유지

## 결론

**Raceline 방향 추종 제약 조건은 없지만, 비용 항목이 존재합니다.**

- **제약 조건**: 없음 (하드 제약 없음)
- **비용 항목**: 있음 (`q_angle_effective * diff_angle²`)
- **문제**: 초기 속도에서 가중치가 너무 작음
- **해결**: 초기 속도에서 가중치를 10배 증가
