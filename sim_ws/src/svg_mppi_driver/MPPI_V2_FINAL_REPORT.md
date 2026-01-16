# MPPI v2 최종 테스트 보고서

## 테스트 개요

MPPI v2 (Racing-aligned objectives) 구현 후 3회 테스트 수행:
1. 초기 테스트 (w_progress=2.0)
2. 튜닝 테스트 (w_progress=5.0, w_barrier=15.0)
3. Reverse 강화 테스트 (w_reverse=500.0, w_progress=1.0, w_barrier=25.0)

## 테스트 결과

### 공통 결과
- ✅ **Off-track 비율**: 0.00% (모든 테스트에서 우수)
- ✅ **RMS Steering Rate**: 2.7905 rad/s (안정적)
- ⚠️ **완주 Lap**: 1 Lap (목표: 3 Lap) - **변화 없음**
- ❌ **오류 발생**: 모든 테스트에서 동일
  - REVERSE_DRIVING (코드: 2001) - 위치: (-3.22, 2.60) 근처
  - OFFTRACK_IMMEDIATE (코드: 3001) - 위치: (-1.20, 31.19)
  - TRACK_BOUNDARY_VIOLATION (코드: 1001)

### 파라미터별 결과

| 테스트 | w_progress | w_reverse | w_barrier | 결과 |
|--------|-----------|-----------|-----------|------|
| 초기 | 2.0 | 100.0 | 20.0 | 1 Lap, 오류 발생 |
| 튜닝 | 5.0 | 100.0 | 15.0 | 1 Lap, 오류 발생 |
| Reverse 강화 | 1.0 | 500.0 | 25.0 | 1 Lap, 오류 발생 |

**결론**: 파라미터 튜닝만으로는 문제 해결 불가. 근본 원인 분석 필요.

---

## 문제 분석

### 1. REVERSE_DRIVING 오류
- **위치**: 시작 위치 근처 (-3.22, 2.60)
- **특징**: Forward-only 제약과 w_reverse 증가에도 발생
- **원인 추정**:
  1. Forward-only 제약이 예측 단계에만 적용되고 실제 제어 명령에는 미적용
  2. 초기화 시 차량 방향 문제
  3. Progress 계산이 역방향으로 해석될 수 있음

### 2. OFFTRACK_IMMEDIATE 오류
- **위치**: 특정 구간 (-1.20, 31.19)
- **특징**: 1 Lap 완주 후 발생
- **원인 추정**:
  1. 랩 경계 처리 문제
  2. 특정 구간에서 경로 추종 실패
  3. Barrier 계산 오류

### 3. Progress Reward 효과 미미
- **현상**: w_progress 변화에도 1 Lap만 완주
- **원인 추정**:
  1. Progress 계산이 정확하지 않음 (전진 거리 근사)
  2. Progress 비용이 다른 비용에 비해 상대적으로 작음
  3. Arc length 기반 계산 필요

---

## 구현된 기능 검증

### ✅ 작동 확인
1. **Forward-only 제약**: 예측 단계에서 `v >= 0` 적용
2. **Barrier safety cost**: 거리 기반 barrier 계산
3. **Reverse penalty**: `v < 0` 페널티 추가
4. **Progress reward**: 전진 거리 기반 progress 계산

### ⚠️ 검증 필요
1. **Forward-only 제약**: 실제 제어 명령 발행 시에도 적용되는지 확인
2. **Progress 계산**: Arc length 기반으로 개선 필요
3. **Barrier 계산**: distance_field 값의 정확성 확인

---

## 개선 방안

### 즉시 적용 가능

1. **제어 명령 발행 시 Forward-only 적용**
   ```cpp
   // mppi_controller_ros.cpp의 제어 명령 발행 부분
   if (enable_forward_only_ && speed_cmd < 0.0) {
       speed_cmd = 0.0;
   }
   ```

2. **초기화 로직 강화**
   - 시작 위치 검증
   - 초기 속도/방향 확인

3. **Progress 계산 개선**
   - Reference map에 arc length 필드 추가
   - 또는 경로 방향 투영 정확도 향상

### 중기 개선

1. **Arc length 기반 Progress**
   - Reference map에 `arc_length` 필드 추가
   - 정확한 진행도 계산

2. **Barrier 계산 검증**
   - distance_field 값 검증
   - 실제 경계까지 거리와 비교

3. **디버깅 강화**
   - Progress 값 로깅
   - Barrier 값 로깅
   - Reverse penalty 발생 시 로깅

---

## 다음 단계

### 1. 코드 수정 (우선순위 높음)
- [ ] 제어 명령 발행 시 Forward-only 적용
- [ ] 초기화 로직 강화
- [ ] Progress 계산 개선

### 2. 디버깅 (우선순위 중간)
- [ ] Progress 값 로깅 추가
- [ ] Barrier 값 로깅 추가
- [ ] 오류 발생 시 상태 로깅

### 3. 테스트 (우선순위 낮음)
- [ ] 수정된 코드로 재테스트
- [ ] 파라미터 재튜닝
- [ ] 3 Lap 완주 검증

---

## 결론

MPPI v2 구현은 완료되었으나, 파라미터 튜닝만으로는 문제 해결이 어렵습니다. 

**핵심 이슈**:
1. Forward-only 제약이 예측 단계에만 적용
2. Progress 계산이 정확하지 않음
3. 초기화/랩 경계 처리 문제

**권장 사항**: 코드 수정을 통한 근본 원인 해결이 필요합니다.
