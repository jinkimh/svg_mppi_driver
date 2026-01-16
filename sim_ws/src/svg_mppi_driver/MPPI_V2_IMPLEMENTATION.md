# MPPI 제어 명세 v2 구현 완료

## ✅ 구현 완료 사항

### 1. 파라미터 구조체 확장
- **파일**: `include/mppi_controller/common.hpp`
- **추가된 필드**:
  - `w_progress`: Progress reward weight
  - `w_reverse`: Reverse penalty weight
  - `w_barrier`: Barrier safety cost weight
  - `barrier_margin`: Barrier safety margin [m]
  - `barrier_speed_gain`: Barrier margin speed scaling gain
  - `q_angle_base`: Base heading weight
  - `q_angle_speed_gain`: Heading weight speed scaling gain
  - `enable_forward_only`: Forward-only constraint flag

### 2. 비용 함수 확장
- **파일**: `src/mpc_base.cpp`
- **추가된 비용항**:
  1. **Progress Reward (J_progress)**
     - 전진 거리 기반 progress 계산
     - `-w_progress * forward_progress` (비용 감소 = 보상)
     - 레이싱 핵심: 랩타임 최소화 직접 최적화

  2. **Barrier Safety Cost (J_barrier)**
     - 거리 기반 barrier (기존 collision_layer 대체)
     - `w_barrier * max(0, margin - dist)^2`
     - 속도 연동 margin 지원

  3. **Reverse Penalty (J_reverse)**
     - `w_reverse * max(0, -v)^2`
     - 후진/역방향 금지

  4. **Speed-dependent Angle Weight**
     - `q_angle(v) = q_angle_base + q_angle_speed_gain * v^2`
     - 고속에서 각도 정렬 강화

### 3. Forward-only 제약
- **파일**: `src/mpc_base.cpp`
- **위치**: `predict_state_seq()` 함수들
- **구현**: `v = max(0.0, v)` (v >= 0 강제)

### 4. 호라이즌 증가
- **YAML**: `prediction_step_size: 20` (15 → 20)
- **예측 시간**: 0.75s → 1.0s
- **고속 레이싱 대응**: 10 m/s에서 10 m 앞까지 예측

### 5. YAML 파라미터 추가
- **파일**: `config/mppi_controller.yaml`
- **추가된 파라미터**:
  ```yaml
  common/w_progress: 2.0
  common/w_reverse: 100.0
  common/w_barrier: 20.0
  common/barrier_margin: 0.30
  common/barrier_speed_gain: 0.0
  common/q_angle_base: 0.1
  common/q_angle_speed_gain: 0.02
  common/enable_forward_only: true
  common/reference_speed: 10.0  # 1.5 → 10.0
  ```

### 6. ROS 파라미터 로드
- **파일**: `src/mppi_controller_ros.cpp`
- **추가**: 모든 신규 파라미터의 declare/get 로직

---

## 📊 목표함수 구조 (v2)

```
J = Σ [J_track + J_progress + J_barrier + J_reverse] + J_control + J_terminal

J_track = q_dist * e_y² + q_angle(v) * e_ψ²
J_progress = -w_progress * Δs  (비용 감소 = 보상)
J_barrier = w_barrier * max(0, margin - d(x))²
J_reverse = w_reverse * max(0, -v)²
```

---

## 🎯 핵심 개선 사항

### 1. 레이싱 목표 정렬
- **이전**: 경로 추종 (거리/각도 중심)
- **이후**: 랩타임 최소화 (progress 최대화)

### 2. 안전성 개선
- **이전**: collision_layer 값 × weight (스케일 불일치)
- **이후**: 거리 기반 barrier (명확한 안전 여유)

### 3. 역방향 금지
- **이전**: 제약 없음 (reverse_mppi 가능)
- **이후**: Forward-only 제약 + Reverse penalty

### 4. 고속 대응
- **이전**: 0.75s 예측 (7.5 m @ 10 m/s)
- **이후**: 1.0s 예측 (10 m @ 10 m/s)

---

## 🔧 튜닝 가이드

### 1단계: 기본 동작 확인
```yaml
common/w_progress: 2.0
common/w_reverse: 100.0
common/w_barrier: 20.0
common/enable_forward_only: true
```

### 2단계: Progress 튜닝
- Lap time이 줄어드는지 확인
- `w_progress` 증가 → 더 공격적
- 충돌 증가 시 `w_barrier` 증가

### 3단계: 고속 안정화
- `q_angle_speed_gain` 조정
- `barrier_speed_gain` 조정 (속도 연동)

---

## 📝 다음 단계

1. ✅ 코드 구현 완료
2. ⏳ 빌드 및 컴파일 확인
3. ⏳ 시뮬레이션 테스트
4. ⏳ 파라미터 튜닝
5. ⏳ 3 Lap 완주 검증

---

## ⚠️ 주의사항

1. **Progress 계산**: 현재는 전진 거리 기반 근사. 정확한 arc length가 필요하면 reference map에 추가 필드 필요.

2. **Barrier 계산**: `distance_field`를 사용. 실제 경계까지 거리가 아닐 수 있으므로 튜닝 필요.

3. **속도 연동**: `q_angle_speed_gain`, `barrier_speed_gain`은 0으로 시작하고 점진적으로 증가.

4. **기존 collision_weight**: 여전히 작동하지만, barrier와 중복될 수 있음. 점진적으로 barrier로 전환 권장.
