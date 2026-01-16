# Raceline 방향 추종 제약 조건 분석

## 발견 사항

### ✅ Raceline 방향 추종 비용 항목 존재

**위치**: `mpc_base.cpp` line 416-432

```cpp
// 차량 yaw와 raceline angle_field의 차이 계산
diff_angle = global_state(STATE_SPACE::yaw) - 
             ref_path_map.atPosition(angle_field_layer_name_, ...);
diff_angle = std::atan2(sin(diff_angle), cos(diff_angle));

// 비용 계산 (제약이 아닌 비용)
sum_ref_cost += q_angle_effective * diff_angle * diff_angle;
```

### 현재 설정

**YAML 파라미터**:
- `q_angle_base: 0.1` (기본 각도 추종 가중치)
- `q_angle_speed_gain: 0.05` (속도 연동 가중치)
- `q_angle_effective = q_angle_base + q_angle_speed_gain * vel²`

### 문제점 분석

1. **초기 속도가 0일 때**: `q_angle_effective = 0.1` (매우 작음)
2. **비용 항목이므로 제약이 아님**: MPPI가 다른 최적해를 선택할 수 있음
3. **초기 단계에서 raceline 방향 추종이 약함**: 작은 가중치로 인해 방향 정렬이 느림

## 해결 방안

### 옵션 1: 초기 단계에서 각도 추종 가중치 증가
- 초기 속도가 낮을 때 `q_angle_effective`를 더 크게 설정
- 예: `q_angle_effective = q_angle_base * (1.0 + 5.0 / (vel + 0.1))`

### 옵션 2: 하드 제약 추가 (권장하지 않음)
- MPPI는 샘플링 기반이므로 하드 제약 추가가 어려움
- 비용 가중치 증가가 더 효과적

### 옵션 3: 초기 단계에서 각도 추종 가중치 강화
- `q_angle_base`를 증가시키거나
- 초기 속도에 반비례하는 가중치 적용

## 권장 수정

초기 속도가 낮을 때 raceline 방향 추종을 강화하기 위해 `q_angle_effective` 계산을 수정:

```cpp
// 초기 속도가 낮을 때 각도 추종 강화
double q_angle_effective = q_angle_base_;
if (vel < 1.0) {
    // 초기 속도가 낮을 때는 각도 추종을 5배 강화
    q_angle_effective = q_angle_base_ * 5.0;
} else if (q_angle_speed_gain_ > 0.0) {
    q_angle_effective += q_angle_speed_gain_ * vel * vel;
} else {
    q_angle_effective = q_angle_;
}
```
