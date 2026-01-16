# Iteration 5 시뮬레이션 테스트 실행

## 적용된 수정 사항

1. ✅ **초기 4초 동안 yaw correction 로직 비활성화**
   - `if (elapsed >= start_delay)` 조건으로 초기 4초 동안 yaw correction 로직을 실행하지 않음

2. ✅ **초기 4초 동안 조향각 0 강제 설정 강화** (이전 수정 유지)
   - `normalized_steer = 0.0` 직접 할당
   - `max_steer_abs = 0.0` 설정
   - 로깅 추가: "Initial 4s: Steering forced to 0.0"

## 테스트 실행 중

로그 파일: `/tmp/simulation_iteration_5.log`

## 예상 결과

- 초기화 직후 4초 동안 조향각이 무조건 0으로 유지됨
- "Initial 4s: Steering forced to 0.0" 로그 확인 가능
- yaw correction 로직이 초기 4초 동안 실행되지 않음
- 출발 즉시 회전 방지
