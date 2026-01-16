# Iteration 5: 초기 4초 동안 yaw correction 로직 비활성화

## 발견된 문제

로그 분석 결과:
- Controller initialized 발생
- 초기화 직후 조향각이 0.109 rad로 계산되어 0.100 rad로 클램핑됨
- "Initial 4s: Steering forced to 0.0" 로그가 보이지 않음
- 초기 4초 동안 조향각을 0으로 강제 설정하는 로직이 작동하지 않음

## 근본 원인

초기 4초 동안 조향각을 0으로 강제 설정한 후, 이후에 yaw correction 로직이 실행되어서 조향각이 다시 변경되고 있었음.

## 적용된 수정 사항

### 초기 4초 동안 yaw correction 로직 비활성화
```cpp
// 초기 4초 동안은 yaw correction 로직을 실행하지 않음 (조향각 0 유지)
if (elapsed >= start_delay) {
    // 초기 yaw와의 차이 확인 (REVERSE_DRIVING 방지) - 강화
    // ... yaw correction 로직 ...
}
```

## 예상 효과

1. ✅ 초기화 직후 4초 동안 조향각이 무조건 0으로 유지됨
2. ✅ yaw correction 로직이 초기 4초 동안 실행되지 않음
3. ✅ 출발 즉시 회전 방지

## 테스트 실행

빌드 후 시뮬레이션 실행하여 결과 확인.
