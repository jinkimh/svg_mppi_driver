# Iteration 4: 초기화 직후 4초 동안 조향각 0 강제 설정 수정

## 발견된 문제

로그 분석 결과:
- Controller initialized 발생
- 초기화 직후 조향각이 -0.255 rad로 계산되어 -0.100 rad로 클램핑됨
- 초기화 직후 4초 동안 조향각을 0으로 강제 설정하는 로직이 작동하지 않음

## 근본 원인

초기화 직후 4초 동안 조향각을 0으로 설정한 후 (line 606), 이후에 조향각 클램핑 로직이 실행되어서 (line 619 이후) 다시 조향각이 변경되고 있었음.

## 적용된 수정 사항

### 1. 초기 4초 동안 조향각 클램핑 로직 스킵
```cpp
// 초기 4초 동안은 이미 0으로 설정되어 있으므로 클램핑 스킵
double start_delay = (v_max_ <= 7.0) ? 4.0 : 0.0;
if (elapsed >= start_delay && std::abs(normalized_steer) > max_steer_abs) {
    normalized_steer = std::copysign(max_steer_abs, normalized_steer);
    // ...
}
```

### 2. 초기 4초 동안 조향각 0 강제 설정 강화
```cpp
if (elapsed < start_delay) {
    // 처음 4초는 조향각을 무조건 0으로 강제 설정 (모든 로직보다 우선)
    normalized_steer = 0.0;
    max_steer_abs = 0.0;  // 클램핑도 0으로 설정
    RCLCPP_INFO_THROTTLE(...);  // 로깅 추가
}
```

## 예상 효과

1. ✅ 초기화 직후 4초 동안 조향각이 무조건 0으로 유지됨
2. ✅ 조향각 클램핑 로직이 초기 4초 동안 실행되지 않음
3. ✅ 출발 즉시 회전 방지

## 테스트 실행

빌드 후 시뮬레이션 실행하여 결과 확인.
