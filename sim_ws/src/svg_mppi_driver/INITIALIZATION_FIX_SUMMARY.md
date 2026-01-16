# 초기화 문제 해결 요약

## 발견된 문제

1. **REVERSE_DRIVING 오류**: 차량이 출발하면서 한 자리에서 맴돌다가 트랙을 벗어남
2. **초기 조향각 과다**: 초기 단계에서 조향각이 0.61~0.95 rad로 너무 큼
3. **Progress reward 역효과**: 초기 속도가 낮을 때 progress reward가 이상한 행동 유도
4. **경로 추종 품질 낮음**: Path following quality가 0.46으로 낮음

## 적용된 개선 사항

### 1. 초기화 로직 단순화
- 복잡한 검증 로직 제거
- 참조 경로 내부 확인 시 즉시 초기화
- 초기화 전에도 최소 속도 보장 (20%)

### 2. Progress Reward 초기 단계 비활성화
- **변경**: 1.5 m/s 미만에서는 progress reward 완전 비활성화
- **효과**: 초기 단계에서 이상한 행동 방지, 안정성 확보

### 3. 경로 추종 파라미터 강화
- `q_dist`: 1.0 → **2.0** (경로 추종 강화)
- `q_angle`: 0.1 → **0.2** (각도 추종 강화)

### 4. 초기 단계 조향각 제한
- 초기 30% 구간: 최대 조향각 **0.2 rad** (~11도)
- 다음 30% 구간: 최대 조향각 **0.3 rad** (~17도)
- 마지막 40% 구간: 최대 조향각 **0.45 rad** (기본값)

### 5. 부드러운 시작 개선
- 초기 1.0초 대기 (안정성 확보)
- 최소 속도 보장: 20% 속도
- 조향각 변화율 제한: 30% → 100% 점진적 완화

## 수정된 파일

1. `install/mppi_controller/src/mpc_base.cpp`
   - Progress reward 조건부 활성화 (1.5 m/s 이상)

2. `install/mppi_controller/src/mppi_controller_ros.cpp`
   - 초기화 로직 단순화
   - 조향각 절대값 제한
   - 부드러운 시작 로직 개선

3. `install/mppi_controller/config/mppi_controller.yaml`
   - `q_dist`: 2.0
   - `q_angle`: 0.2

## 다음 단계

1. 시뮬레이션 테스트 실행
2. REVERSE_DRIVING 오류 발생 여부 확인
3. 최소 2랩 완주 달성
