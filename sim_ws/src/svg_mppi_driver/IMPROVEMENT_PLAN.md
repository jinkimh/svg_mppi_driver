# 3 Lap 완주 개선 플랜 (최고 속도 10 m/s)

## 📊 현재 상황 분석

### 성과
- ✅ 조향 제약 강화: RMS Steering Rate 8.0965 → 2.7~2.8 rad/s
- ✅ 속도 단계적 증가: 2.0 → 3.0 → 4.0 → 5.0 m/s 테스트 완료
- ✅ 모든 속도 단계에서 RMS Steering Rate < 3.0 rad/s 달성
- ✅ Off-track 비율 0.00% 유지

### 문제점
- ❌ 3 Lap 완주 실패: 모든 테스트에서 1 Lap만 완주
- ❌ 오류 지속 발생:
  - REVERSE_DRIVING (코드: 2001) - 위치: (-3.22, 2.60)
  - OFFTRACK_IMMEDIATE (코드: 3001) - 위치: (-1.20, 31.19)
  - TRACK_BOUNDARY_VIOLATION (코드: 1001) - 초기화 단계

---

## 🔍 오류 원인 분석 (디버깅 변수 활용)

### 1. REVERSE_DRIVING 오류
**발생 위치**: (-3.22, 2.60) - 시작 위치 근처
**가능한 원인**:
- 초기화 시 차량 방향 문제
- 급격한 조향각 변화로 인한 불안정성
- 참조 경로와 실제 차량 위치 불일치

**디버깅 변수 확인 필요**:
- `debug_state_.yaw` vs 실제 이동 방향
- `debug_state_.steering_rate` (급격한 변화 확인)
- `debug_state_.is_inside_reference_sdf` (참조 경로 내부 여부)

### 2. OFFTRACK_IMMEDIATE 오류
**발생 위치**: (-1.20, 31.19)
**Lateral Error**: -2.21 m (허용 범위 ±2.2 m 초과)
**가능한 원인**:
- 경로 추종 실패
- 급격한 회피 동작
- 참조 경로 품질 문제

**디버깅 변수 확인 필요**:
- `debug_state_.min_distance_to_ref` (참조 경로로부터 거리)
- `debug_state_.path_following_cost` (경로 추종 비용)
- `debug_state_.max_collision_layer_value` (충돌 위험도)

---

## 🛠️ 개선 전략

### Phase 1: 디버깅 및 원인 분석 (현재)
1. ✅ 디버깅 변수 추가 완료
2. ⏳ 파라미터 저장 시스템 구축
3. ⏳ 오류 발생 시 디버깅 정보 수집
4. ⏳ 오류 발생 패턴 분석

### Phase 2: 초기화 개선
1. **시작 위치 검증**
   - 차량이 참조 경로 시작점에 정확히 위치하는지 확인
   - 초기 yaw 각도가 참조 경로 방향과 일치하는지 확인

2. **부드러운 시작 강화**
   - 현재 2초 점진적 가속 → 3~5초로 확장
   - 초기 조향각 변화율 추가 제한

3. **초기 제어 명령 검증**
   - 첫 제어 명령이 참조 경로 방향과 일치하는지 확인
   - 초기 속도 제한 (0.5 m/s → 점진적 증가)

### Phase 3: 경로 추종 개선
1. **참조 경로 검증**
   - 참조 경로가 트랙 경계 내에 있는지 확인
   - 경로 품질 검증 로직 추가

2. **경로 추종 가중치 조정**
   - `q_dist`, `q_terminal_dist` 동적 조정
   - 속도에 따른 가중치 조정

3. **충돌 회피 개선**
   - `collision_weight` 동적 조정
   - `max_collision_layer_value` 임계값 조정

### Phase 4: 속도 확장 (최고 속도 10 m/s)
1. **단계적 속도 증가**
   - 5.0 → 6.0 → 7.0 → 8.0 → 9.0 → 10.0 m/s
   - 각 단계에서 오류 수정 및 파라미터 튜닝

2. **속도별 파라미터 최적화**
   - 저속 (2-4 m/s): 경로 추종 강화
   - 중속 (4-7 m/s): 균형 유지
   - 고속 (7-10 m/s): 안정성 우선

3. **동적 파라미터 조정**
   - 속도에 따른 `q_dist`, `collision_weight` 조정
   - 곡률에 따른 속도 제한

---

## 📝 파라미터 저장 시스템

### 사용법
```bash
# 테스트 전 파라미터 저장
./scripts/save_parameters.sh test_name "Description"

# 예시
./scripts/save_parameters.sh speed_5.0_test "Speed 5.0 m/s test with improved steering constraints"
```

### 저장 위치
- `/home/jin/ros2_prj/sim_ws/src/svg_mppi_driver/config/parameter_history/{test_name}/`
  - `mppi_controller.yaml`: 파라미터 파일
  - `metadata.txt`: 테스트 메타데이터

### 디버깅 정보 수집
- 오류 발생 시 `debug_history_`에서 최근 100개 상태 확인
- 각 상태의 디버깅 변수 분석

---

## 🎯 단계별 실행 계획

### Step 1: 디버깅 시스템 완성 (1일)
- [x] 디버깅 변수 추가
- [x] 파라미터 저장 스크립트 작성
- [ ] 오류 발생 시 디버깅 정보 자동 저장
- [ ] 디버깅 정보 분석 도구 작성

### Step 2: 초기화 개선 (1일)
- [ ] 시작 위치 검증 로직 추가
- [ ] 부드러운 시작 기간 확장 (2초 → 5초)
- [ ] 초기 조향각 변화율 제한 강화

### Step 3: 경로 추종 개선 (2일)
- [ ] 참조 경로 검증 로직 추가
- [ ] 경로 추종 가중치 동적 조정
- [ ] 충돌 회피 개선

### Step 4: 속도 확장 (3일)
- [ ] 5.0 → 6.0 m/s 테스트
- [ ] 6.0 → 7.0 m/s 테스트
- [ ] 7.0 → 8.0 m/s 테스트
- [ ] 8.0 → 9.0 m/s 테스트
- [ ] 9.0 → 10.0 m/s 테스트

### Step 5: 3 Lap 완주 검증 (1일)
- [ ] 최적 파라미터로 3 Lap 완주 테스트
- [ ] 성능 리포트 생성
- [ ] 최종 검증

---

## 📈 목표 성능 지표

### 최종 목표
- **완주 Lap**: 3 Lap
- **최고 속도**: 10.0 m/s
- **평균 속도**: 8.0+ m/s
- **RMS Steering Rate**: < 3.0 rad/s
- **RMS Lateral Error**: < 0.2 m
- **Off-track 비율**: < 1%
- **Lap 시간**: < 50 s (400m 트랙 기준)

---

## 🔧 주요 파라미터 튜닝 방향

### 속도별 권장 파라미터

| 속도 | v_max | q_dist | collision_weight | max_steer_rate |
|------|-------|--------|------------------|----------------|
| 2-4 m/s | 4.0 | 1.0 | 1.0 | 3.2 |
| 4-7 m/s | 7.0 | 1.2 | 1.2 | 3.0 |
| 7-10 m/s | 10.0 | 1.5 | 1.5 | 2.8 |

### 동적 조정 파라미터
- `q_dist`: 속도 증가 시 증가 (경로 추종 강화)
- `collision_weight`: 속도 증가 시 증가 (안전성 강화)
- `max_steer_rate`: 속도 증가 시 감소 (안정성 강화)

---

## 📚 참고 문서
- `ERROR_LOCATION_ANALYSIS.md`: 오류 발생 위치 분석
- `PARAMETER_COMPARISON.md`: 파라미터 비교 분석
- `SPEED_TEST_PROGRESS.md`: 속도 테스트 진행 상황
