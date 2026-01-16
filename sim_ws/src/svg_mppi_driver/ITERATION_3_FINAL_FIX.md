# Iteration 3 최종 수정: 초기화 전 MPPI solve 차단

## 발견된 문제

로그 분석 결과:
- Controller initialized 발생 (line 2236)
- 초기화 직후 조향각이 0.236 rad로 계산되어 0.100 rad로 클램핑됨 (line 2237)
- 초기화 직후 4초 동안 조향각을 0으로 강제 설정하는 코드가 작동하지 않음

## 근본 원인

초기화 전에도 MPPI solve가 호출되어 조향각이 계산되고 있었음. 초기화 전에는 MPPI solve를 호출하지 않도록 수정 필요.

## 적용된 수정 사항

### 1. 초기화 전 MPPI solve 차단
```cpp
if (!is_initialized_) {
    // 초기화 전에는 제어 명령을 0으로 설정하고 MPPI solve를 호출하지 않음
    steering_angle = 0.0;
    speed_cmd = 0.0;
} else {
    // Solve MPC
    const auto [updated_control_seq, collision_rate] = mpc_solver_ptr_->solve(initial_state);
    // ... (나머지 로직)
}
```

### 2. 초기 속도에서 raceline 방향 추종 강화 (이전 수정 유지)
- `vel < 1.0`일 때: `q_angle_effective = q_angle_base_ * 10.0` (0.1 → 1.0)

### 3. 초기화 직후 4초 동안 조향각 0 강제 설정 (이전 수정 유지)
- `elapsed < 4.0`일 때: `normalized_steer = 0.0`

## 예상 효과

1. ✅ 초기화 전에는 MPPI solve를 호출하지 않아 조향각이 계산되지 않음
2. ✅ 초기화 직후 4초 동안 완전 직진
3. ✅ 초기 속도에서 raceline 방향 추종 강화

## 테스트 실행

빌드 후 시뮬레이션 실행하여 결과 확인.
