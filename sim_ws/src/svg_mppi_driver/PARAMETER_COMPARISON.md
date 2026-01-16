# MPPI Controller 파라미터 비교 분석

## 📊 개요

`proj-svg_mppi` 프로젝트에서 완벽한 주행을 보이는 파라미터와 현재 `sim_ws/src/svg_mppi_driver`의 파라미터를 비교하여 개선 단서를 찾습니다.

---

## 🔍 주요 파라미터 비교

### 1. 속도 제한 파라미터

| 파라미터 | proj-svg_mppi | sim_ws (현재) | 차이점 |
|---------|---------------|---------------|--------|
| `reference_speed` | **1.5 m/s** | 1.5 m/s | ✅ 동일 |
| `common/v_max` | **없음** | 2.0 m/s | ⚠️ **중요 차이** |
| `common/max_accel` | 5.0 m/s² | 5.0 m/s² | ✅ 동일 |
| `common/min_accel` | -3.0 m/s² | -3.0 m/s² | ✅ 동일 |

**분석:**
- `proj-svg_mppi`는 `v_max` 파라미터가 **없습니다**
- 속도 제한은 `reference_speed` (1.5 m/s)만 사용
- 현재 `sim_ws`는 `reference_speed` (1.5) → `v_max` (2.0)로 이중 제한
- **결론**: `v_max`를 제거하거나 `reference_speed`와 동일하게 설정하는 것이 좋을 수 있음

### 2. 경로 추종 가중치 (Path Following Weights)

| 파라미터 | proj-svg_mppi | sim_ws (현재) | 차이점 |
|---------|---------------|---------------|--------|
| `common/q_dist` | **1.0** | 2.0 | ⚠️ **2배 차이** |
| `common/q_angle` | 0.01 | 0.01 | ✅ 동일 |
| `common/q_terminal_dist` | **1.0** | 2.0 | ⚠️ **2배 차이** |
| `common/q_terminal_angle` | 0.01 | 0.01 | ✅ 동일 |

**분석:**
- `proj-svg_mppi`는 더 **낮은** 경로 추종 가중치 사용
- 높은 가중치는 경로 추종을 강화하지만, **과도한 제어**로 인한 불안정성 유발 가능
- **결론**: 가중치를 1.0으로 낮추면 더 부드러운 주행 가능

### 3. 충돌 회피 가중치 (Collision Avoidance)

| 파라미터 | proj-svg_mppi | sim_ws (현재) | 차이점 |
|---------|---------------|---------------|--------|
| `common/collision_weight` | **1.0** | 2.0 | ⚠️ **2배 차이** |

**분석:**
- `proj-svg_mppi`는 더 **낮은** 충돌 가중치 사용
- 높은 충돌 가중치는 안전하지만, **과도한 회피 동작**으로 인한 경로 이탈 가능
- **결론**: 충돌 가중치를 1.0으로 낮추면 더 자연스러운 주행 가능

### 4. SVG-MPPI 특화 파라미터

| 파라미터 | proj-svg_mppi | sim_ws (현재) | 차이점 |
|---------|---------------|---------------|--------|
| `svg_mppi/sample_batch_num` | 8000 | 8000 | ✅ 동일 |
| `svg_mppi/lambda` | 3.0 | 3.0 | ✅ 동일 |
| `svg_mppi/steer_cov` | **0.01** | 0.01 | ✅ 동일 |
| `svg_mppi/num_svgd_iteration` | 10 | 10 | ✅ 동일 |
| `svg_mppi/svgd_step_size` | 0.005 | 0.005 | ✅ 동일 |
| `svg_mppi/is_use_nominal_solution` | true | true | ✅ 동일 |
| `svg_mppi/is_covariance_adaptation` | true | true | ✅ 동일 |

**분석:**
- SVG-MPPI 핵심 파라미터는 **동일**함
- 문제는 가중치 파라미터에 있음

### 5. 예측 파라미터

| 파라미터 | proj-svg_mppi | sim_ws (현재) | 차이점 |
|---------|---------------|---------------|--------|
| `common/prediction_step_size` | 15 | 15 | ✅ 동일 |
| `common/prediction_interval` | 0.05 | 0.05 | ✅ 동일 |
| `common/steer_delay` | 0.025 | 0.025 | ✅ 동일 |
| `common/max_steer_angle` | 0.45 | 0.45 | ✅ 동일 |

**분석:**
- 예측 파라미터는 모두 동일함

---

## 🎯 핵심 발견 사항

### 1. **v_max 파라미터 부재**
- `proj-svg_mppi`는 `v_max` 파라미터가 **없음**
- 속도 제한은 `reference_speed` (1.5 m/s)만 사용
- 현재 `sim_ws`는 `v_max=2.0`으로 설정되어 있어, 실제로는 `reference_speed` (1.5)가 더 제한적
- **권장**: `v_max`를 제거하거나 `reference_speed`와 동일하게 설정

### 2. **낮은 가중치 값**
- `proj-svg_mppi`는 모든 가중치가 **1.0** (기본값)
- 현재 `sim_ws`는 `q_dist=2.0`, `q_terminal_dist=2.0`, `collision_weight=2.0`으로 **2배 높음**
- 높은 가중치는 과도한 제어로 인한 불안정성 유발 가능
- **권장**: 가중치를 1.0으로 낮춤

### 3. **과도한 튜닝의 부작용**
- 이전 튜닝에서 가중치를 높였지만, 오히려 **불안정성 증가** 가능
- `proj-svg_mppi`의 성공은 **기본값 사용**에 있음
- **권장**: 기본값으로 복귀 후 점진적 튜닝

---

## 💡 개선 제안

### 제안 1: v_max 제거 또는 조정
```yaml
# 옵션 A: v_max 제거 (proj-svg_mppi 방식)
# common/v_max 파라미터 제거

# 옵션 B: v_max를 reference_speed와 동일하게 설정
common/v_max: 1.5  # reference_speed와 동일
```

### 제안 2: 가중치를 기본값으로 복귀
```yaml
common/collision_weight: 1.0  # 2.0 → 1.0
common/q_dist: 1.0            # 2.0 → 1.0
common/q_terminal_dist: 1.0    # 2.0 → 1.0
```

### 제안 3: 점진적 튜닝 접근
1. 먼저 기본값으로 복귀
2. 시뮬레이션 실행 및 성능 확인
3. 문제가 발생하는 경우에만 선택적 튜닝

---

## 📝 권장 파라미터 설정

```yaml
/**:
  ros__parameters:
    # ... 기타 파라미터 ...
    reference_speed: 1.5
    # v_max 제거 또는 reference_speed와 동일하게 설정
    # common/v_max: 1.5  # 또는 제거
    
    common:
      # ... 기타 common 파라미터 ...
      collision_weight: 1.0  # proj-svg_mppi와 동일
      q_dist: 1.0            # proj-svg_mppi와 동일
      q_angle: 0.01
      q_terminal_dist: 1.0    # proj-svg_mppi와 동일
      q_terminal_angle: 0.01
```

---

## 🔬 검증 계획

1. **파라미터 적용**: 위 권장 설정으로 변경
2. **시뮬레이션 실행**: 3 Lap 완주 목표
3. **성능 비교**:
   - Lap 시간
   - Lateral Error
   - Off-track 비율
   - 오류 발생 횟수
4. **필요시 미세 조정**: 문제 발생 시 선택적 튜닝

---

## 📚 참고 사항

- `proj-svg_mppi`는 검증된 성능을 보이는 파라미터 사용
- 과도한 튜닝은 오히려 성능 저하를 유발할 수 있음
- 기본값이 최적일 수 있음
