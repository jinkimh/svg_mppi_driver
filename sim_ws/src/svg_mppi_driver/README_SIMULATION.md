# SVG MPPI 시뮬레이션 실행 가이드

## 🚀 빠른 시작

### 기본 명령어 (RViz2 포함)

```bash
cd /home/jin/ros2_prj/sim_ws
source install/setup.bash
ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py use_rviz:=true
```

또는 스크립트 사용:

```bash
cd /home/jin/ros2_prj/sim_ws
./src/svg_mppi_driver/scripts/run_simulation_with_rviz.sh
```

## 📋 명령어 옵션

### 1. RViz2 포함 실행 (기본)

```bash
ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py use_rviz:=true
```

또는 (기본값이 true이므로 생략 가능):

```bash
ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py
```

### 2. RViz2 없이 실행

```bash
ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py use_rviz:=false
```

### 3. 커스텀 웨이포인트 파일 사용

```bash
ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py \
    use_rviz:=true \
    reference_waypoint_csv:=/path/to/your/waypoint.csv
```

## 🛑 시뮬레이션 중지

### 방법 1: 터미널에서 Ctrl+C

### 방법 2: 프로세스 종료

```bash
pkill -f "ros2 launch"
```

또는 모든 관련 프로세스 종료:

```bash
pkill -f "ros2\|gym_bridge\|mppi_controller\|rviz2"
```

## 📊 RViz2에서 확인할 수 있는 내용

- **차량 위치 및 궤적**: `/ego_racecar/odom`
- **로컬 코스트맵**: `/local_costmap`
- **참조 경로**: `/reference_path`
- **MPPI 샘플 궤적**: 시각화 활성화 시
- **참조 웨이포인트**: `/rviz_reference_marker`

## 🔍 시뮬레이션 상태 확인

### 노드 목록 확인

```bash
ros2 node list
```

### 토픽 목록 확인

```bash
ros2 topic list
```

### 특정 토픽 모니터링

```bash
# 차량 위치/속도
ros2 topic echo /ego_racecar/odom

# 제어 명령
ros2 topic echo /drive

# 충돌률 (MPPI)
ros2 topic echo /mppi/hard_collision_rate
ros2 topic echo /mppi/risk_rate
```

## ⚙️ 설정 파일 위치

- **MPPI 컨트롤러 설정**: `sim_ws/src/svg_mppi_driver/install/mppi_controller/config/mppi_controller.yaml`
- **로컬 코스트맵 설정**: `sim_ws/src/svg_mppi_driver/local_costmap_generator/config/local_costmap_generator_simulation.yaml`
- **참조 SDF 설정**: `sim_ws/src/svg_mppi_driver/reference_sdf_generator/config/reference_sdf_generator.yaml`

## 🐛 문제 해결

### RViz2가 열리지 않는 경우

1. 디스플레이 환경 변수 확인:
   ```bash
   echo $DISPLAY
   ```

2. X11 포워딩 확인 (SSH 사용 시)

3. 수동으로 RViz2 실행:
   ```bash
   rviz2
   ```

### 시뮬레이션이 시작되지 않는 경우

1. 빌드 확인:
   ```bash
   cd /home/jin/ros2_prj/sim_ws
   colcon build
   source install/setup.bash
   ```

2. 포트 충돌 확인:
   ```bash
   pkill -f "ros2\|gym_bridge"
   ```

3. 로그 확인:
   ```bash
   ros2 topic echo /rosout
   ```

---

**작성일**: 2026-01-14  
**버전**: 1.0
