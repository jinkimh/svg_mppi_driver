# Iteration 3: Raceline 방향 추종 강화 테스트

## 적용된 수정 사항

### 1. 초기화 직후 조향각 0 강제 설정
- 초기화 직후 4초 동안 조향각 0.0으로 강제 설정
- `normalized_steer = 0.0` 직접 할당

### 2. 초기 속도에서 raceline 방향 추종 강화
- `vel < 1.0`일 때: `q_angle_effective = q_angle_base_ * 10.0` (0.1 → 1.0)
- Raceline 방향 추종 비용 10배 증가

### 3. 초기화 전 제어 명령 차단
- 초기화 전에는 제어 명령 발행하지 않음
- 초기화 전 조향각 0.0으로 강제 설정

## 예상 효과

1. ✅ 초기화 직후 4초 동안 완전 직진
2. ✅ 초기 속도에서 raceline 방향 추종 강화
3. ✅ 출발 즉시 회전 방지

## 테스트 실행 중

로그 파일: `/tmp/simulation_iteration_3_final.log`
