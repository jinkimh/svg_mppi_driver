# ROS2 노드 종료 스크립트 사용 가이드

## 📋 개요

모든 ROS2 노드를 안전하게 종료하는 스크립트입니다.

## 🚀 사용 방법

### 방법 1: 상세 버전 (권장)

```bash
cd /home/jin/ros2_prj/sim_ws
./stop_all_ros2_nodes.sh
```

**특징**:
- 부드러운 종료(SIGTERM) 후 강제 종료(SIGKILL)
- 단계별 진행 상황 표시
- 종료 결과 요약

### 방법 2: 간단 버전 (빠른 종료)

```bash
cd /home/jin/ros2_prj/sim_ws
./stop_all_ros2_nodes_simple.sh
```

**특징**:
- 빠른 종료
- 간단한 출력

## 📝 종료되는 프로세스

다음 프로세스들이 종료됩니다:

- `ros2 launch` - Launch 파일 실행 프로세스
- `ros2 run` - 개별 노드 실행 프로세스
- `gym_bridge` - F1TENTH Gym 시뮬레이터
- `map_server` - 맵 서버
- `local_costmap` - 로컬 코스트맵 생성기
- `reference_waypoint` - 참조 웨이포인트 로더
- `reference_sdf` - 참조 SDF 생성기
- `mppi_controller` - MPPI 컨트롤러
- `robot_state_publisher` - 로봇 상태 발행기
- `rviz2` - RViz2 시각화 도구
- `lifecycle_manager` - 생명주기 관리자

## ⚠️ 주의 사항

1. **ROS2 데몬은 유지됩니다**
   - ROS2 데몬(`ros2 daemon`)은 정상 동작에 필요하므로 종료되지 않습니다.

2. **강제 종료**
   - 일부 프로세스는 강제 종료(SIGKILL)될 수 있습니다.
   - 저장되지 않은 데이터가 손실될 수 있습니다.

3. **수동 확인**
   - 스크립트 실행 후 남은 프로세스가 있는지 확인하세요:
   ```bash
   ps aux | grep -E "ros2|gym_bridge|map_server|mppi"
   ```

## 🔧 수동 종료

스크립트가 작동하지 않는 경우 수동으로 종료:

```bash
# 특정 프로세스 종료
pkill -9 -f "프로세스_이름"

# 예시
pkill -9 -f "gym_bridge"
pkill -9 -f "mppi_controller"
pkill -9 -f "rviz2"
```

## 📊 스크립트 위치

- 상세 버전: `/home/jin/ros2_prj/sim_ws/stop_all_ros2_nodes.sh`
- 간단 버전: `/home/jin/ros2_prj/sim_ws/stop_all_ros2_nodes_simple.sh`

## ✅ 실행 권한

스크립트는 실행 권한이 부여되어 있습니다. 실행 권한이 없는 경우:

```bash
chmod +x stop_all_ros2_nodes.sh
chmod +x stop_all_ros2_nodes_simple.sh
```
