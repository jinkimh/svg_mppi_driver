# MPPI 목표함수 개선 요약

## 🔍 근본 원인 분석 결과

### 핵심 문제 발견

1. **각도 추종 가중치가 너무 작음** ⚠️
   - `q_angle = 0.01` → 각도 추종이 거의 무시됨
   - `q_terminal_angle = 0.01` → 터미널 각도 정확도 낮음
   - **결과**: REVERSE_DRIVING 오류 발생 (경로에 있지만 반대 방향)

2. **비용 스케일 불일치**
   - 경로 거리 비용: ~0.25 (0.5m 오차 시)
   - 각도 비용: ~0.01 (1.0rad 오차 시)
   - 충돌 비용: ~50.0 (중간 위험도 시)
   - **결과**: 충돌 회피가 경로 추종보다 과도하게 우선시됨

3. **터미널 비용 부족**
   - 터미널 상태 정확도가 낮아서 누적 오차 발생

## ✅ 적용된 개선 사항

### 파라미터 변경

| 파라미터 | 이전 값 | 개선 값 | 변화 | 목적 |
|---------|--------|--------|------|------|
| `q_angle` | 0.01 | **0.1** | 10배 증가 | 각도 추종 강화, REVERSE_DRIVING 방지 |
| `q_terminal_angle` | 0.01 | **0.5** | 50배 증가 | 터미널 각도 정확도 향상 |
| `q_terminal_dist` | 1.0 | **2.0** | 2배 증가 | 터미널 거리 정확도 향상 |
| `collision_weight` | 1.0 | **2.0** | 2배 증가 | 안전성 강화 |

### 예상 효과

1. **REVERSE_DRIVING 오류 감소**
   - 각도 추종 가중치 증가로 경로 방향과 차량 방향 일치
   - 각도 불일치 시 높은 비용으로 인한 보정

2. **경로 추종 정확도 향상**
   - 각도와 거리 모두 추종
   - 터미널 상태 정확도 향상

3. **안전성 향상**
   - 충돌 비용 가중치 증가로 트랙 경계 이탈 감소

## 📊 비용 스케일 비교 (개선 후)

### 개선 전
- 경로 거리 비용: `1.0 * (0.5m)^2 = 0.25`
- 각도 비용: `0.01 * (1.0rad)^2 = 0.01` ⚠️
- 충돌 비용: `1.0 * 50.0 = 50.0`

### 개선 후
- 경로 거리 비용: `1.0 * (0.5m)^2 = 0.25`
- 각도 비용: `0.1 * (1.0rad)^2 = 0.1` ✅ (10배 증가)
- 충돌 비용: `2.0 * 50.0 = 100.0` ✅ (2배 증가)

**균형 개선**: 각도 비용이 경로 거리 비용과 비슷한 스케일로 조정됨

## 🧪 테스트 계획

### 1. 기본 테스트 (5.0 m/s)
```bash
cd /home/jin/ros2_prj/sim_ws/src/svg_mppi_driver
./scripts/run_test_with_debug.sh objective_improved_test 5.0 3
```

### 2. 확인 사항
- REVERSE_DRIVING 오류 감소 여부
- 각도 추종 정확도 향상 여부
- 경로 추종 안정성 향상 여부

### 3. 속도 확장 테스트
- 개선된 파라미터로 속도 확장 테스트 재실행

## 📝 참고 사항

### 목표함수 구조 (요약)

```
Total Cost = State Cost + Collision Cost + Control Cost

State Cost = Running Cost + Terminal Cost
  Running Cost = q_dist * (distance)^2 + q_angle * (angle_diff)^2
  Terminal Cost = q_terminal_dist * (terminal_distance)^2 + 
                  q_terminal_angle * (terminal_angle_diff)^2

Collision Cost = collision_weight * collision_layer_value

Control Cost = lambda * (1 - alpha) * (control_diff)^T * inv_cov * control_diff
```

### 제약사항

1. **조향각**: `-0.45 rad ≤ steering_angle ≤ 0.45 rad`
2. **조향각 변화율**: `|steering_rate| ≤ 3.2 rad/s` (추가됨)
3. **가속도**: `-3.0 m/s² ≤ acceleration ≤ 5.0 m/s²` (속도 예측에만 사용)

## 🔄 다음 단계

1. ✅ 목표함수 개선 완료
2. ⏳ 개선된 파라미터로 테스트 실행
3. ⏳ 결과 분석 및 추가 튜닝
4. ⏳ 3 Lap 완주 검증
