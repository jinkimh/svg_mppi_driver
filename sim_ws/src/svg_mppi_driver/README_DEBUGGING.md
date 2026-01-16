# 디버깅 가이드

## 개요
3 Lap 완주를 목표로 디버깅 변수와 파라미터 저장 시스템을 구축했습니다.

## 디버깅 변수

### 추가된 디버깅 변수
MPPI 컨트롤러에 다음 디버깅 변수가 추가되었습니다:

```cpp
struct DebugState {
    double timestamp;              // 타임스탬프
    double x, y, yaw, vel;         // 차량 상태
    double steering_angle;          // 조향각
    double steering_rate;           // 조향각 변화율
    double speed_cmd;               // 속도 명령
    double reference_speed;         // 참조 속도
    double lateral_error;           // 횡방향 오차
    double path_following_cost;     // 경로 추종 비용
    double collision_cost;          // 충돌 비용
    double max_collision_layer_value; // 최대 충돌 레이어 값
    double min_distance_to_ref;     // 참조 경로로부터 최소 거리
    bool is_inside_reference_sdf;   // 참조 SDF 내부 여부
    double collision_rate;          // 충돌률
};
```

### 디버깅 히스토리
- 최근 100개의 상태가 `debug_history_`에 저장됩니다
- 오류 발생 시 이전 상태를 분석할 수 있습니다

## 파라미터 저장 시스템

### 사용법

#### 1. 수동 파라미터 저장
```bash
cd /home/jin/ros2_prj/sim_ws/src/svg_mppi_driver
./scripts/save_parameters.sh test_name "Description"
```

#### 2. 자동 테스트 실행 (파라미터 저장 포함)
```bash
cd /home/jin/ros2_prj/sim_ws/src/svg_mppi_driver
./scripts/run_test_with_debug.sh test_name v_max max_laps

# 예시
./scripts/run_test_with_debug.sh speed_6.0_test 6.0 3
```

### 저장 위치
- **파라미터**: `/home/jin/ros2_prj/sim_ws/src/svg_mppi_driver/config/parameter_history/{test_name}/`
- **디버깅 정보**: `/home/jin/ros2_prj/sim_ws/src/svg_mppi_driver/config/debug_history/{test_name}/`

### 저장 파일
- `mppi_controller.yaml`: 파라미터 파일
- `metadata.txt`: 테스트 메타데이터
- `error_{error_type}_{timestamp}.txt`: 오류 발생 시 디버깅 정보

## 오류 분석

### REVERSE_DRIVING 오류 분석
```bash
# 디버깅 변수 확인
ros2 topic echo /mppi/debug/steering_angle
ros2 topic echo /mppi/debug/speed_cmd

# 확인 사항:
# 1. steering_rate가 급격히 변화하는지
# 2. yaw와 실제 이동 방향이 반대인지
# 3. is_inside_reference_sdf가 false인지
```

### OFFTRACK_IMMEDIATE 오류 분석
```bash
# 디버깅 변수 확인
ros2 topic echo /mppi/debug/min_distance_to_ref
ros2 topic echo /mppi/debug/max_collision_layer_value
ros2 topic echo /mppi/debug/path_following_cost

# 확인 사항:
# 1. min_distance_to_ref가 큰 값인지
# 2. max_collision_layer_value가 높은지
# 3. path_following_cost가 급격히 증가하는지
```

## 단계별 테스트 계획

### 속도별 테스트
```bash
# 5.0 m/s 테스트
./scripts/run_test_with_debug.sh speed_5.0_test 5.0 3

# 6.0 m/s 테스트
./scripts/run_test_with_debug.sh speed_6.0_test 6.0 3

# 7.0 m/s 테스트
./scripts/run_test_with_debug.sh speed_7.0_test 7.0 3

# 8.0 m/s 테스트
./scripts/run_test_with_debug.sh speed_8.0_test 8.0 3

# 9.0 m/s 테스트
./scripts/run_test_with_debug.sh speed_9.0_test 9.0 3

# 10.0 m/s 테스트 (최종 목표)
./scripts/run_test_with_debug.sh speed_10.0_test 10.0 3
```

### 파라미터 튜닝 테스트
```bash
# q_dist 조정 테스트
# 1. 파라미터 파일 수정
# 2. 파라미터 저장
./scripts/save_parameters.sh q_dist_1.2_test "q_dist=1.2 test"
# 3. 테스트 실행
./scripts/run_test_with_debug.sh q_dist_1.2_test 5.0 3
```

## 결과 분석

### 성능 리포트 확인
```bash
cat /home/jin/ros2_prj/sim_ws/eval_results/svg_mppi/performance_report.txt
```

### 로그 파일 확인
```bash
# 테스트 로그 확인
cat /tmp/sim_{test_name}.log

# 오류 발생 구간 확인
grep -A 10 -B 10 "ERROR\|오류" /tmp/sim_{test_name}.log
```

### 파라미터 비교
```bash
# 이전 테스트와 비교
diff config/parameter_history/test1/mppi_controller.yaml \
     config/parameter_history/test2/mppi_controller.yaml
```

## 개선 플랜

자세한 개선 플랜은 `IMPROVEMENT_PLAN.md`를 참조하세요.

### 주요 단계
1. ✅ 디버깅 변수 추가
2. ✅ 파라미터 저장 시스템 구축
3. ⏳ 초기화 개선
4. ⏳ 경로 추종 개선
5. ⏳ 속도 확장 (5.0 → 10.0 m/s)
6. ⏳ 3 Lap 완주 검증

## 참고 문서
- `IMPROVEMENT_PLAN.md`: 개선 플랜 상세
- `ERROR_LOCATION_ANALYSIS.md`: 오류 발생 위치 분석
- `PARAMETER_COMPARISON.md`: 파라미터 비교 분석
- `SPEED_TEST_PROGRESS.md`: 속도 테스트 진행 상황
