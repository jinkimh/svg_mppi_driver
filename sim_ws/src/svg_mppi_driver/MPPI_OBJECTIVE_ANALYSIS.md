# MPPI 목표함수 및 제약사항 분석

## 📊 MPPI 목표함수 (Objective Function)

### 전체 비용 함수 구조

MPPI는 다음 형태의 목표함수를 최소화합니다:

```
J = State Cost + Collision Cost + Control Cost
```

### 1. State Cost (경로 추종 비용)

#### Running Cost (각 예측 단계)
```cpp
// 경로 거리 비용
ref_cost = q_dist * (distance_to_ref_path)^2

// 각도 차이 비용
ref_cost += q_angle * (angle_diff)^2

// angle_diff는 정규화됨: atan2(sin(diff), cos(diff))
```

**현재 파라미터**:
- `q_dist = 1.0` (경로 거리 가중치)
- `q_angle = 0.01` (각도 차이 가중치)

**문제점**:
- `q_angle = 0.01`이 매우 작아서 각도 추종이 약함
- 경로 거리만 강조되어 각도 불일치 시 문제 발생 가능

#### Terminal Cost (최종 상태 비용)
```cpp
// 터미널 경로 거리 비용
terminal_cost = q_terminal_dist * (terminal_distance_to_ref)^2

// 터미널 각도 차이 비용
terminal_cost += q_terminal_angle * (terminal_angle_diff)^2
```

**현재 파라미터**:
- `q_terminal_dist = 1.0`
- `q_terminal_angle = 0.01`

**문제점**:
- 터미널 각도 가중치가 매우 작아서 최종 각도 정확도가 낮음

### 2. Collision Cost (충돌 비용)

#### Running Cost
```cpp
// 충돌 레이어 값 (0-100)
collision_cost = obstacle_map.atPosition("collision_layer", position)

// 가중치 적용
sum_collision_cost += collision_cost * collision_weight
```

**현재 파라미터**:
- `collision_weight = 1.0`

**기본값 (참조 경로 외부)**:
- Running: `collision_cost = 100.0` (매우 높은 비용)
- Terminal: `collision_cost = 10.0` (높은 비용)

**문제점**:
- 참조 경로 외부에서 기본 충돌 비용이 매우 높음
- `collision_weight = 1.0`이 충분하지 않을 수 있음

### 3. Control Cost (제어 입력 비용)

MPPI의 제어 비용은 **가중치 계산 시** 포함됩니다:

```cpp
// MPPI 가중치 계산 시
cost_with_control = state_cost + collision_cost + 
                    lambda * (1 - alpha) * (control_diff)^T * inv_cov * control_diff
```

**파라미터**:
- `lambda = 3.0` (온도 파라미터)
- `alpha = 0.1` (이전 제어 입력 가중치)

**의미**:
- `lambda`가 작을수록: State cost 우선 (공격적 제어)
- `lambda`가 클수록: Control cost 우선 (부드러운 제어)

---

## 🔒 제약사항 (Constraints)

### 1. 조향각 제약
```cpp
min_steer_angle ≤ steering_angle ≤ max_steer_angle
```

**현재 파라미터**:
- `max_steer_angle = 0.45 rad` (약 25.8도)
- `min_steer_angle = -0.45 rad`

**제약 적용 위치**:
- 샘플링 시: `std::clamp(steering_angle, min_steer, max_steer)`
- 제어 명령 발행 시: 정규화 후 제한

### 2. 가속도 제약
```cpp
min_accel ≤ acceleration ≤ max_accel
```

**현재 파라미터**:
- `max_accel = 5.0 m/s²`
- `min_accel = -3.0 m/s²`

**사용 위치**:
- 속도 예측 시에만 사용 (제어 입력이 아님)
- `speed_prediction_mode = "reference"`일 때 참조 속도 사용

### 3. 조향각 변화율 제약 (추가됨)
```cpp
|steering_rate| ≤ max_steer_rate
```

**현재 파라미터**:
- `max_steer_rate = 3.2 rad/s` (F1TENTH 기본값)

**제약 적용 위치**:
- 제어 명령 발행 시 (우리가 추가한 로직)

---

## 🔍 근본적인 문제 분석

### 문제 1: 각도 추종 가중치가 너무 작음

**현재 설정**:
- `q_angle = 0.01`
- `q_terminal_angle = 0.01`

**영향**:
- 경로 거리는 추종하지만 각도는 무시됨
- REVERSE_DRIVING 오류 발생 가능성:
  - 차량이 경로에 있지만 반대 방향을 향할 수 있음
  - 각도 비용이 작아서 각도 불일치가 허용됨

**해결 방안**:
- `q_angle` 증가: 0.01 → 0.1 또는 0.5
- `q_terminal_angle` 증가: 0.01 → 0.1 또는 0.5

### 문제 2: 충돌 비용 기본값이 불균형

**현재 설정**:
- 참조 경로 외부: `collision_cost = 100.0` (running), `10.0` (terminal)
- 참조 경로 내부: `collision_cost = obstacle_layer_value` (0-100)

**영향**:
- 참조 경로 외부로 나가면 즉시 매우 높은 비용
- 하지만 경로 추종 비용과의 균형이 맞지 않을 수 있음

**해결 방안**:
- `collision_weight` 조정: 1.0 → 2.0 또는 3.0
- 참조 경로 외부 기본값 조정

### 문제 3: 터미널 비용이 충분하지 않음

**현재 설정**:
- `q_terminal_dist = 1.0`
- `q_terminal_angle = 0.01`

**영향**:
- 최종 상태가 참조 경로에서 멀어질 수 있음
- 각도 불일치가 누적됨

**해결 방안**:
- `q_terminal_dist` 증가: 1.0 → 2.0 또는 5.0
- `q_terminal_angle` 증가: 0.01 → 0.1 또는 1.0

### 문제 4: 경로 추종 비용과 충돌 비용의 스케일 불일치

**비용 스케일 비교**:
- 경로 거리 비용: `q_dist * (0.5m)^2 = 1.0 * 0.25 = 0.25`
- 각도 비용: `q_angle * (1.0rad)^2 = 0.01 * 1.0 = 0.01`
- 충돌 비용: `collision_weight * 50.0 = 1.0 * 50.0 = 50.0`

**영향**:
- 충돌 비용이 경로 추종 비용보다 훨씬 큼
- 경로 추종보다 충돌 회피가 우선시됨
- 균형이 맞지 않아 트랙 경계를 벗어날 수 있음

**해결 방안**:
- 비용 스케일 정규화
- 가중치 재조정

### 문제 5: 제어 입력 제약만 있고 상태 제약이 없음

**현재 제약**:
- 조향각 범위 제약만 있음
- 상태 제약 (속도, 위치)이 없음

**영향**:
- 예측된 경로가 물리적으로 불가능할 수 있음
- 속도 제약이 없어서 고속에서 불안정

**해결 방안**:
- 상태 제약 추가 (속도, 위치)
- 동역학 제약 강화

---

## 💡 개선 제안

### 즉시 적용 가능한 개선

1. **각도 추종 가중치 증가**
   ```yaml
   common/q_angle: 0.1  # 0.01 → 0.1 (10배 증가)
   common/q_terminal_angle: 0.1  # 0.01 → 0.1 (10배 증가)
   ```

2. **터미널 비용 강화**
   ```yaml
   common/q_terminal_dist: 2.0  # 1.0 → 2.0 (2배 증가)
   common/q_terminal_angle: 0.5  # 0.01 → 0.5 (50배 증가)
   ```

3. **충돌 비용 가중치 조정**
   ```yaml
   common/collision_weight: 2.0  # 1.0 → 2.0 (2배 증가)
   ```

### 중기 개선

1. **비용 스케일 정규화**
   - 경로 추종 비용과 충돌 비용의 스케일 맞추기
   - 동적 가중치 조정

2. **상태 제약 추가**
   - 속도 제약
   - 위치 제약
   - 동역학 제약

---

## 📈 예상 효과

### 각도 추종 가중치 증가
- REVERSE_DRIVING 오류 감소
- 경로 추종 정확도 향상
- 각도 불일치 감소

### 터미널 비용 강화
- 최종 상태 정확도 향상
- 경로 추종 안정성 향상

### 충돌 비용 가중치 조정
- 트랙 경계 이탈 감소
- 안전성 향상
