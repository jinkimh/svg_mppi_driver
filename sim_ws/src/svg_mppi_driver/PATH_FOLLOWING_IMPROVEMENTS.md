# 경로 추종 개선 사항

## 개선 내용

### 1. 참조 경로 검증
- **현재 위치에서 참조 경로까지의 거리 계산**
  - `current_lateral_error_`: 현재 횡방향 오차
  - 참조 SDF 내부 여부 확인
- **횡방향 오차 히스토리 저장**
  - 최근 20개 상태 저장
  - 경로 추종 품질 추적

### 2. 경로 추종 품질 모니터링
- **경로 추종 품질 계산** (0.0-1.0, 1.0=최고)
  ```cpp
  if (current_lateral_error_ < lateral_error_threshold_) {
      path_following_quality_ = 1.0 - (current_lateral_error_ / lateral_error_threshold_);
  } else {
      path_following_quality_ = 0.0;
  }
  ```
- **임계값**: `lateral_error_threshold_ = 0.5 m`
- **효과**: 경로 추종 품질 실시간 모니터링

### 3. 충돌 위험도 계산
- **충돌 위험도 계산** (0.0-1.0, 1.0=최고 위험)
  ```cpp
  collision_risk_level_ = std::min(1.0, max_collision_layer_value / collision_risk_threshold_);
  ```
- **임계값**: `collision_risk_threshold_ = 50.0`
- **효과**: 충돌 위험도 실시간 모니터링

### 4. 동적 속도 조정
- **경로 추종 품질이 낮거나 충돌 위험이 높을 때 속도 자동 감소**
  ```cpp
  if (path_following_quality_ < 0.5 || collision_risk_level_ > 0.5) {
      double safety_scale = std::min(1.0, path_following_quality_ * 2.0);
      safety_scale = std::min(safety_scale, 1.0 - collision_risk_level_);
      speed_cmd *= std::max(0.3, safety_scale);  // 최소 30% 속도 유지
  }
  ```
- **조건**:
  - 경로 추종 품질 < 0.5 또는
  - 충돌 위험도 > 0.5
- **효과**: 안전성 우선, OFFTRACK_IMMEDIATE 오류 감소

### 5. 디버깅 정보 확장
- **추가된 디버깅 변수**:
  - `lateral_error`: 현재 횡방향 오차
  - `path_following_quality_`: 경로 추종 품질
  - `collision_risk_level_`: 충돌 위험도
  - `lateral_error_history_`: 횡방향 오차 히스토리

## 예상 효과

### OFFTRACK_IMMEDIATE 오류 감소
- 경로 추종 품질 모니터링으로 사전 감지
- 동적 속도 조정으로 트랙 이탈 방지
- 횡방향 오차 히스토리로 추세 분석

### 전반적 안정성 향상
- 경로 추종 품질이 낮을 때 자동 감속
- 충돌 위험이 높을 때 자동 감속
- 안전성 우선 제어

### 디버깅 능력 향상
- 실시간 경로 추종 품질 확인
- 충돌 위험도 모니터링
- 횡방향 오차 히스토리 분석

## 모니터링 포인트

### 경로 추종 품질
- `path_following_quality_ < 0.5`: 경고 상태
- `current_lateral_error_ > 0.5 m`: 경로 추종 실패 가능성

### 충돌 위험도
- `collision_risk_level_ > 0.5`: 경고 상태
- `max_collision_layer_value > 50.0`: 충돌 위험 높음

### 속도 조정
- 경로 추종 품질이 낮을 때 속도 자동 감소
- 충돌 위험이 높을 때 속도 자동 감소
- 최소 30% 속도 유지 (완전 정지 방지)

## 테스트 방법

### 기본 테스트
```bash
cd /home/jin/ros2_prj/sim_ws/src/svg_mppi_driver
./scripts/run_test_with_debug.sh path_following_improved_test 5.0 3
```

### 디버깅 변수 확인
```bash
# 경로 추종 품질 확인 (간접적으로 lateral_error 확인)
ros2 topic echo /mppi/debug/min_distance_to_ref

# 충돌 위험도 확인
ros2 topic echo /mppi/debug/max_collision_layer_value

# 경로 추종 비용 확인
ros2 topic echo /mppi/debug/path_following_cost
```

## 다음 단계

1. ✅ 경로 추종 개선 완료
2. ⏳ 테스트 및 결과 분석
3. ⏳ 속도 확장 (5.0 → 10.0 m/s)
4. ⏳ 3 Lap 완주 검증

## 참고 사항

- 경로 추종 품질과 충돌 위험도는 실시간으로 계산됩니다
- 속도 조정은 안전성을 우선시하지만, 최소 30% 속도는 유지합니다
- 디버깅 히스토리를 통해 오류 발생 전 상태를 분석할 수 있습니다
