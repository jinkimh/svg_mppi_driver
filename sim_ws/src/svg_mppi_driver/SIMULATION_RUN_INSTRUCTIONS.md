# 시뮬레이션 실행 안내

## 현재 상태

5.0 m/s 테스트를 위한 수정이 완료되었습니다:
- 초기 속도 증가 점진화 (start_delay: 2.5초, min_scale: 8%)
- yaw 보정 강화 (15도 임계값, 90% 보정 속도)

## 시뮬레이션 실행 방법

### 방법 1: 스크립트 사용 (권장)

```bash
cd /home/jin/ros2_prj/sim_ws/src/svg_mppi_driver
./scripts/run_speed_test.sh
```

### 방법 2: 직접 실행

```bash
cd /home/jin/ros2_prj/sim_ws
source install/setup.bash
pkill -f "ros2 launch" 2>/dev/null
timeout 400 ros2 launch f1tenth_driver_metrics evaluation_svg_mppi.launch.py use_rviz:=false max_laps:=3 min_laps:=2
```

## 결과 확인

### 성공 시 (최소 2 Lap 완주)
- 다음 단계: 5.5 m/s로 속도 증가 후 테스트

### 실패 시 (REVERSE_DRIVING 오류)
- 로그 확인: `/tmp/simulation_speed5_test.log`
- 추가 분석 및 수정 필요

## 로그 파일 위치

- 시뮬레이션 로그: `/tmp/simulation_speed5_test.log`
- 오류 요약: `/home/jin/ros2_prj/sim_ws/eval_results/svg_mppi/error_reverse_driving.json`
