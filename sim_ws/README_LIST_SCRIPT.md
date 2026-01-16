# ROS2 노드 목록 조회 스크립트 사용 가이드

## 📋 개요

현재 실행 중인 ROS2 노드 목록을 조회하는 스크립트입니다.

## 🚀 사용 방법

### 방법 1: 상세 버전 (권장)

```bash
cd /home/jin/ros2_prj/sim_ws
source install/setup.bash
./list_ros2_nodes.sh
```

**옵션**:
- `./list_ros2_nodes.sh` - 기본 노드 목록만
- `./list_ros2_nodes.sh --topics` 또는 `-t` - 노드 목록 + 토픽 정보
- `./list_ros2_nodes.sh --processes` 또는 `-p` - 노드 목록 + 프로세스 정보
- `./list_ros2_nodes.sh --all` 또는 `-a` - 모든 정보 표시
- `./list_ros2_nodes.sh --help` 또는 `-h` - 사용법 안내

### 방법 2: 간단 버전

```bash
cd /home/jin/ros2_prj/sim_ws
source install/setup.bash
./list_ros2_nodes_simple.sh
```

## 📊 출력 예시

### 기본 출력
```
==========================================
ROS2 노드 목록 조회
==========================================

📋 실행 중인 ROS2 노드:
----------------------------------------
  총 12개 노드 실행 중

  ✓ /gym_bridge
  ✓ /mppi_controller
  ✓ /map_server
  ✓ /local_costmap_generator
  ...
```

### 토픽 정보 포함
```bash
./list_ros2_nodes.sh --topics
```

### 프로세스 정보 포함
```bash
./list_ros2_nodes.sh --processes
```

## 🔍 주요 기능

1. **노드 목록 표시**
   - 실행 중인 모든 ROS2 노드 목록
   - 노드 개수 표시

2. **주요 노드 상세 정보**
   - 주요 노드의 Publishers/Subscribers 개수
   - 노드별 상세 정보

3. **토픽 정보** (--topics 옵션)
   - 발행 중인 주요 토픽 목록
   - 토픽 개수 표시

4. **프로세스 정보** (--processes 옵션)
   - 관련 프로세스의 PID와 명령어
   - 프로세스 상태 확인

## 📝 스크립트 위치

- 상세 버전: `/home/jin/ros2_prj/sim_ws/list_ros2_nodes.sh`
- 간단 버전: `/home/jin/ros2_prj/sim_ws/list_ros2_nodes_simple.sh`

## ⚠️ 주의 사항

1. **ROS2 환경 설정 필요**
   - 스크립트 실행 전 ROS2 환경을 설정해야 합니다:
   ```bash
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ```

2. **노드가 없는 경우**
   - 실행 중인 노드가 없으면 오류 메시지가 표시됩니다.

## 🔧 관련 명령어

스크립트와 함께 사용할 수 있는 유용한 명령어:

```bash
# 특정 노드 정보 보기
ros2 node info /노드명

# 토픽 목록 보기
ros2 topic list

# 특정 토픽 정보 보기
ros2 topic info /토픽명

# 토픽 데이터 확인
ros2 topic echo /토픽명
```

## ✅ 실행 권한

스크립트는 실행 권한이 부여되어 있습니다. 실행 권한이 없는 경우:

```bash
chmod +x list_ros2_nodes.sh
chmod +x list_ros2_nodes_simple.sh
```
