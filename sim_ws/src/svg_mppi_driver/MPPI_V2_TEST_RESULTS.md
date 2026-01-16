# MPPI v2 테스트 결과 및 튜닝 계획

## 초기 테스트 결과 (mppi_v2_initial)

### 파라미터
- `w_progress: 2.0`
- `w_reverse: 100.0`
- `w_barrier: 20.0`
- `barrier_margin: 0.30`
- `enable_forward_only: true`
- `v_max: 5.0 m/s`

### 결과
- ✅ **Off-track 비율**: 0.00% (우수)
- ✅ **RMS Steering Rate**: 2.7905 rad/s (안정적)
- ⚠️ **완주 Lap**: 1 Lap (목표: 3 Lap)
- ❌ **오류 발생**:
  - REVERSE_DRIVING (코드: 2001)
  - OFFTRACK_IMMEDIATE (코드: 3001)
  - TRACK_BOUNDARY_VIOLATION (코드: 1001)

### 분석
1. **Forward-only 제약이 작동**: Off-track 비율이 0.00%로 유지됨
2. **Progress reward가 부족**: 1 Lap만 완주 (진행도 보상이 충분하지 않음)
3. **Barrier가 과도할 수 있음**: 안전 마진이 너무 크거나 가중치가 높을 수 있음

---

## 튜닝 계획

### 1단계: Progress Reward 증가
**목적**: 랩타임 최소화를 더 강하게 유도

```yaml
common/w_progress: 5.0  # 2.0 → 5.0 (2.5배 증가)
```

**예상 효과**: 더 공격적인 주행, 진행도 최대화

### 2단계: Barrier 조정
**목적**: 안전성과 속도의 균형

```yaml
common/w_barrier: 15.0  # 20.0 → 15.0 (약간 완화)
common/barrier_margin: 0.25  # 0.30 → 0.25 (마진 감소)
```

**예상 효과**: 더 공격적인 코너링, 속도 향상

### 3단계: 각도 가중치 속도 연동 활성화
**목적**: 고속에서 각도 정렬 강화

```yaml
common/q_angle_speed_gain: 0.05  # 0.02 → 0.05 (증가)
```

**예상 효과**: 고속 구간에서 각도 추종 정확도 향상

---

## 튜닝 순서

1. ✅ 초기 테스트 완료
2. ⏳ Progress 증가 테스트 (w_progress: 5.0)
3. ⏳ Barrier 조정 테스트 (w_barrier: 15.0, margin: 0.25)
4. ⏳ 통합 튜닝 테스트
5. ⏳ 3 Lap 완주 검증
