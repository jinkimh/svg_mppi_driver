# 📊 ROS2_PRJ 프로젝트 종합 분석 보고서

## 🎯 프로젝트 개요

**ROS2_PRJ**는 **F1TENTH 자율주행 레이싱 시뮬레이션 환경**으로, Python 기반 OpenAI Gym 환경과 ROS2를 통합하여 자율주행 알고리즘 개발 및 테스트를 지원하는 종합 플랫폼입니다.

### 핵심 목적
- 자율주행 레이싱 알고리즘 연구 및 개발
- 강화학습(Reinforcement Learning) 에이전트 훈련
- 다중 에이전트 경쟁 시나리오 시뮬레이션
- 실물 F1TENTH 차량 배포 전 검증

---

## 📁 프로젝트 구조

```
$HOME/ros2_prj/
├── f1tenth_gym/          # Python 기반 시뮬레이션 엔진 (OpenAI Gym)
└── sim_ws/               # ROS2 워크스페이스 (ROS2 ↔ Gym 브릿지)
    ├── src/
    │   └── f1tenth_gym_ros/  # ROS2 패키지
    ├── build/            # 빌드 아티팩트
    ├── install/          # 설치된 파일
    └── log/              # 빌드 로그
```

---

## 🔧 1. f1tenth_gym 폴더 상세 분석

### 목적
OpenAI Gym 표준을 따르는 F1TENTH 자율주행 레이싱 시뮬레이터로, 강화학습 및 제어 알고리즘 연구용 환경을 제공합니다.

### 핵심 기능
- ✅ **단일/다중 에이전트 레이싱 시뮬레이션** (최대 2대)
- ✅ **고정밀 차량 동역학 모델** (Single-track model + Pacejka 타이어 모델)
- ✅ **2D LiDAR 시뮬레이션** (1080 빔, 270도 FOV, 4.7 라디안)
- ✅ **GJK 알고리즘 기반 충돌 감지**
- ✅ **Pyglet/OpenGL 실시간 렌더링**
- ✅ **결정론적 시뮬레이션** (재현 가능한 실험)
- ✅ **실시간보다 최대 30배 빠른 실행 속도**

### 주요 파일 구조

```
f1tenth_gym/
├── gym/f110_gym/
│   ├── __init__.py                    # Gym 환경 등록 (id='f110-v0')
│   └── envs/
│       ├── f110_env.py                # 메인 Gym 환경 클래스 (418줄)
│       ├── base_classes.py            # RaceCar & Simulator (630줄)
│       ├── dynamic_models.py          # 차량 동역학 (425줄)
│       ├── collision_models.py        # 충돌 감지 (338줄)
│       ├── laser_models.py            # LiDAR 시뮬레이션 (649줄)
│       ├── rendering.py               # 시각화 엔진 (335줄)
│       └── maps/                      # 6개 레이싱 트랙
│           ├── berlin.yaml/.png       # 베를린 트랙
│           ├── vegas.yaml/.png        # 베가스 트랙 (IROS 2020)
│           ├── levine.yaml/.pgm       # 레빈 트랙
│           ├── skirk.yaml/.png        # 스커크 트랙
│           ├── stata_basement.yaml/.png  # MIT 실내 맵
│           └── ...
├── examples/
│   ├── waypoint_follow.py             # 웨이포인트 추종 데모 (10.3K)
│   ├── config_example_map.yaml        # 맵 설정 예제
│   └── example_waypoints.csv          # 웨이포인트 데이터
├── docs/                              # Sphinx 문서 (HTML 포함)
├── setup.py                           # 패키지 설정
└── Dockerfile                         # GPU 렌더링 지원
```

### 핵심 의존성

```python
gym>=0.21.0,<0.26.0      # OpenAI Gym 표준
numpy<=1.22.0,>=1.18.0   # 수치 연산
numba>=0.55.2            # JIT 컴파일 최적화
Pillow>=9.0.1            # 이미지 처리
scipy>=1.7.3             # 과학 계산
pyglet<1.5               # 렌더링 엔진
pyopengl                 # OpenGL 바인딩
pyyaml>=5.3.1            # 설정 파일 파싱
```

### 차량 동역학 모델 파라미터

기본 차량 파라미터 (F1TENTH 1/10 스케일 레이싱카):
- **무게 (m)**: 3.74 kg
- **관성 모멘트 (I)**: 0.04712 kg·m²
- **전륜-중심거리 (lf)**: 0.15875 m
- **후륜-중심거리 (lr)**: 0.17145 m
- **차량 크기**: 0.58m × 0.31m
- **최대 속도**: 20.0 m/s
- **최대 가속도**: 9.51 m/s²
- **조향각 범위**: -0.4189 ~ 0.4189 라디안 (±24°)

---

## 🤖 2. sim_ws 폴더 상세 분석

### 목적
ROS2 Foxy 기반 Gym-ROS2 브릿지로, F1TENTH Gym을 ROS2 생태계에 통합하여 실제 로봇 개발 워크플로우와 호환되도록 합니다.

### ROS2 워크스페이스 구조

```
sim_ws/
├── src/f1tenth_gym_ros/               # 단일 ROS2 패키지
│   ├── f1tenth_gym_ros/
│   │   └── gym_bridge.py              # 메인 브릿지 노드 (415줄)
│   ├── config/
│   │   └── sim.yaml                   # 시뮬레이션 설정
│   ├── launch/
│   │   ├── gym_bridge_launch.py       # 런치 파일 (94줄)
│   │   ├── gym_bridge.rviz            # RViz 시각화 설정
│   │   ├── ego_racecar.xacro          # Ego 차량 URDF (129줄)
│   │   └── opp_racecar.xacro          # 상대 차량 URDF (129줄)
│   ├── maps/
│   │   ├── levine.yaml/.png
│   │   └── Spielberg_map.yaml/.png
│   ├── package.xml                    # ROS2 패키지 메타데이터
│   ├── setup.py                       # Python 패키지 설정
│   ├── Dockerfile                     # ROS2 Foxy 컨테이너
│   └── docker-compose.yml             # noVNC 지원
├── build/                             # 빌드 아티팩트
├── install/                           # 설치된 파일
└── log/                               # 빌드 로그
```

### 핵심 ROS2 의존성

```xml
<exec_depend>rclpy</exec_depend>                    # ROS2 Python 클라이언트
<exec_depend>geometry_msgs</exec_depend>            # 기하학 메시지
<exec_depend>nav_msgs</exec_depend>                 # 내비게이션 메시지
<exec_depend>sensor_msgs</exec_depend>              # 센서 메시지
<exec_depend>ackermann_msgs</exec_depend>           # 차량 제어 메시지
<exec_depend>tf2_ros</exec_depend>                  # 좌표계 변환
<exec_depend>nav2_map_server</exec_depend>          # 맵 서버
<exec_depend>nav2_lifecycle_manager</exec_depend>   # 생명주기 관리
<exec_depend>teleop_twist_keyboard</exec_depend>    # 키보드 조종
```

---

## ⚙️ 3. 핵심 설정 파일

### sim.yaml - 시뮬레이션 설정

| 파라미터 | 값 | 설명 |
|---------|-----|------|
| `num_agent` | 1 | 에이전트 수 (1 또는 2) |
| `map_path` | `$HOME/ros2_prj/sim_ws/src/f1tenth_gym_ros/maps/levine` | 맵 경로 (확장자 제외) |
| `ego_namespace` | `ego_racecar` | Ego 차량 네임스페이스 |
| `opp_namespace` | `opp_racecar` | 상대 차량 네임스페이스 |
| `scan_beams` | 1080 | LiDAR 빔 개수 |
| `scan_fov` | 4.7 | LiDAR FOV (라디안, 약 270도) |
| `scan_distance_to_base_link` | 0.275 | LiDAR 오프셋 (미터) |
| `sx, sy, stheta` | 0.0, 0.0, 0.0 | Ego 시작 위치 (x, y, theta) |
| `sx1, sy1, stheta1` | 2.0, 0.5, 0.0 | 상대 차량 시작 위치 |
| `kb_teleop` | True | 키보드 조종 활성화 |

---

## 🚀 4. 실행 방법

### 방법 1️⃣: Native 설치 (Ubuntu 20.04)

#### 사전 요구사항
- **ROS2 Foxy** 설치: https://docs.ros.org/en/foxy/Installation.html

#### F1TENTH Gym 설치
```bash
cd $HOME/ros2_prj/f1tenth_gym
pip3 install -e .
```

#### Gym 단독 실행 (테스트)
```bash
cd $HOME/ros2_prj/f1tenth_gym/examples
python3 waypoint_follow.py
```

#### ROS2 시뮬레이션 실행

**워크스페이스 빌드:**
```bash
cd $HOME/ros2_prj/sim_ws
source /opt/ros/foxy/setup.bash
colcon build
```

**시뮬레이션 실행:**
```bash
source /opt/ros/foxy/setup.bash
source install/local_setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```
→ RViz 창이 열리며 시뮬레이션이 시작됩니다.

**키보드로 차량 조종 (별도 터미널):**
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
- `i`: 전진
- `u/o`: 전진 + 좌우회전
- `,`: 후진
- `m/.`: 후진 + 좌우회전
- `k`: 정지

### 방법 2️⃣: Docker (NVIDIA GPU 있음)

#### 사전 요구사항
- Docker
- nvidia-docker2
- rocker (OSRF의 GUI 포워딩 도구)

#### 실행 단계

**이미지 빌드:**
```bash
cd $HOME/ros2_prj/sim_ws/src/f1tenth_gym_ros
docker build -t f1tenth_gym_ros -f Dockerfile .
```

**컨테이너 실행:**
```bash
rocker --nvidia --x11 --volume .:/sim_ws/src/f1tenth_gym_ros -- f1tenth_gym_ros
```

**컨테이너 내부에서 시뮬레이션 실행:**
```bash
source /opt/ros/foxy/setup.bash
source install/local_setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

### 방법 3️⃣: Docker (GPU 없음 - noVNC)

#### 실행 단계

**컨테이너 시작:**
```bash
cd $HOME/ros2_prj/sim_ws/src/f1tenth_gym_ros
docker-compose up
```

**컨테이너 내부 접속 (별도 터미널):**
```bash
docker exec -it f1tenth_gym_ros-sim-1 /bin/bash
```

**시뮬레이션 실행:**
```bash
source /opt/ros/foxy/setup.bash
source install/local_setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

**브라우저에서 접속:**
- URL: http://localhost:8080/vnc.html
- Connect 버튼 클릭

---

## 📡 5. ROS2 토픽 구조

### 단일 에이전트 모드 (num_agent=1)

#### Published Topics:

| 토픽 | 타입 | 설명 |
|------|------|------|
| `/scan` | `sensor_msgs/LaserScan` | Ego LiDAR 스캔 |
| `/ego_racecar/odom` | `nav_msgs/Odometry` | Ego 오도메트리 |
| `/map` | `nav_msgs/OccupancyGrid` | 환경 맵 |
| `/tf` | `tf2_msgs/TFMessage` | TF 트리 (map → ego_racecar/base_link) |

#### Subscribed Topics:

| 토픽 | 타입 | 설명 |
|------|------|------|
| `/drive` | `ackermann_msgs/AckermannDriveStamped` | Ego 제어 명령 (속도, 조향각) |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | RViz 위치 리셋 |
| `/cmd_vel` | `geometry_msgs/Twist` | 키보드 조종 (kb_teleop=True일 때) |

### 다중 에이전트 모드 (num_agent=2)

#### 추가 Published Topics:

| 토픽 | 타입 | 설명 |
|------|------|------|
| `/opp_scan` | `sensor_msgs/LaserScan` | 상대 LiDAR 스캔 |
| `/opp_racecar/odom` | `nav_msgs/Odometry` | 상대 오도메트리 |
| `/ego_racecar/opp_odom` | `nav_msgs/Odometry` | Ego 플래너용 상대 오도메트리 |
| `/opp_racecar/opp_odom` | `nav_msgs/Odometry` | 상대 플래너용 Ego 오도메트리 |

#### 추가 Subscribed Topics:

| 토픽 | 타입 | 설명 |
|------|------|------|
| `/opp_drive` | `ackermann_msgs/AckermannDriveStamped` | 상대 제어 명령 |
| `/goal_pose` | `geometry_msgs/PoseStamped` | 상대 위치 리셋 |

---

## 🏗️ 6. 아키텍처 다이어그램

```
┌─────────────────────────────────────────────────────────────┐
│                     사용자 입력                              │
│  (키보드 / 자율주행 노드 / RViz 2D Pose Estimate)           │
└──────────────────────┬──────────────────────────────────────┘
                       │
                       ↓ (ROS2 Topics)
┌─────────────────────────────────────────────────────────────┐
│            gym_bridge.py (ROS2 Node)                        │
│  ┌─────────────────────────────────────────────────┐        │
│  │ Publishers: /scan, /odom, /map, /tf             │        │
│  │ Subscribers: /drive, /initialpose, /cmd_vel     │        │
│  │ Timers: drive_timer(10ms), timer(4ms)           │        │
│  └─────────────────────────────────────────────────┘        │
└──────────────────────┬──────────────────────────────────────┘
                       │
                       ↓ (Ackermann → Gym Actions)
┌─────────────────────────────────────────────────────────────┐
│          F1TENTH Gym Environment (Python)                   │
│  ┌─────────────────────────────────────────────────┐        │
│  │ - Vehicle Dynamics (Single-track model)         │        │
│  │ - Collision Detection (GJK Algorithm)           │        │
│  │ - LiDAR Simulation (Ray-casting)                │        │
│  │ - Map Handling (PNG → Occupancy Grid)           │        │
│  └─────────────────────────────────────────────────┘        │
└──────────────────────┬──────────────────────────────────────┘
                       │
                       ↓ (Observations)
┌─────────────────────────────────────────────────────────────┐
│              ROS2 Publishers                                │
│  - LaserScan, Odometry, TF Transforms                       │
└──────────────────────┬──────────────────────────────────────┘
                       │
                       ↓
┌─────────────────────────────────────────────────────────────┐
│                    RViz2 시각화                             │
│  - 차량 모델, LiDAR 스캔, 맵, TF 프레임                      │
└─────────────────────────────────────────────────────────────┘
```

### 런치 파일 구성 (gym_bridge_launch.py)

런치 파일은 다음 6개 노드를 실행합니다:

1. **bridge_node**: Gym-ROS2 브릿지 (메인 시뮬레이터)
2. **rviz_node**: RViz2 시각화
3. **map_server_node**: Nav2 맵 서버
4. **nav_lifecycle_node**: Nav2 생명주기 관리자
5. **ego_robot_publisher**: Ego 차량 URDF 발행
6. **opp_robot_publisher**: 상대 차량 URDF 발행 (num_agent=2일 때만)

---

## 📦 7. 중요 파일 요약

### F1TENTH Gym (Python 시뮬레이터)

| 파일 | 역할 | 라인 수 |
|------|------|---------|
| `gym/f110_gym/envs/f110_env.py` | OpenAI Gym 환경 메인 클래스 | 418 |
| `gym/f110_gym/envs/base_classes.py` | RaceCar & Simulator 클래스 | 630 |
| `gym/f110_gym/envs/dynamic_models.py` | 차량 동역학 모델 (Single-track) | 425 |
| `gym/f110_gym/envs/laser_models.py` | LiDAR 시뮬레이션 (Ray-casting) | 649 |
| `gym/f110_gym/envs/collision_models.py` | 충돌 감지 (GJK 알고리즘) | 338 |
| `gym/f110_gym/envs/rendering.py` | Pyglet/OpenGL 렌더링 | 335 |
| `examples/waypoint_follow.py` | 웨이포인트 추종 데모 | 10.3K |
| `setup.py` | 패키지 설정 | - |

### ROS2 Workspace

| 파일 | 역할 | 라인 수 |
|------|------|---------|
| `src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py` | Gym-ROS2 브릿지 노드 | 415 |
| `src/f1tenth_gym_ros/launch/gym_bridge_launch.py` | 런치 파일 (6개 노드 실행) | 94 |
| `src/f1tenth_gym_ros/config/sim.yaml` | 시뮬레이션 설정 | - |
| `src/f1tenth_gym_ros/launch/ego_racecar.xacro` | Ego 차량 URDF | 129 |
| `src/f1tenth_gym_ros/launch/opp_racecar.xacro` | 상대 차량 URDF | 129 |

---

## 🎨 8. 사용 가능한 맵

| 맵 이름 | 파일 | 설명 |
|---------|------|------|
| **Levine** | `levine.yaml/.pgm` | 소형 트랙 (13.3 KB) |
| **Spielberg** | `Spielberg_map.yaml/.png` | 대형 프로 트랙 (62 KB) |
| **Vegas** | `vegas.yaml/.png` | F1TENTH Gym 기본 맵 (IROS 2020) |
| **Berlin** | `berlin.yaml/.png` | 독일 베를린 트랙 |
| **Skirk** | `skirk.yaml/.png` | - |
| **Stata Basement** | `stata_basement.yaml/.png` | MIT 실내 맵 |

맵 파일 형식: ROS 표준 (YAML + PNG/PGM 이미지)

---

## 🛠️ 9. 개발 워크플로우

### 자체 자율주행 에이전트 개발

#### 옵션 1: 동일 워크스페이스에 새 패키지 생성
```bash
cd $HOME/ros2_prj/sim_ws/src
ros2 pkg create --build-type ament_python my_agent
# 노드 개발 후
colcon build --packages-select my_agent
ros2 run my_agent my_node
```

#### 옵션 2: 별도 Docker 컨테이너
- 새 ROS2 컨테이너 생성
- Docker 기본 네트워킹으로 자동 통신

### 맵 변경
```yaml
# sim.yaml 수정
map_path: '$HOME/ros2_prj/sim_ws/src/f1tenth_gym_ros/maps/Spielberg_map'
```
```bash
colcon build
```

### 커스텀 맵 추가
1. PNG/PGM 이미지 파일 생성
2. YAML 설정 파일 생성 (ROS 맵 형식)
3. `maps/` 디렉토리에 추가
4. `sim.yaml`에서 경로 수정

---

## 🧪 10. 테스트

### Gym 환경 단독 테스트
```bash
cd $HOME/ros2_prj/f1tenth_gym/gym/f110_gym/unittest
python3 dynamics_test.py
python3 scan_sim.py
```

### ROS2 패키지 테스트
```bash
cd $HOME/ros2_prj/sim_ws
colcon test --packages-select f1tenth_gym_ros
```

---

## 📚 11. 참고 자료

### 공식 문서
- **F1TENTH Gym 문서**: https://f1tenth-gym.readthedocs.io/
- **F1TENTH 공식**: https://f1tenth.org/
- **ROS2 Foxy 문서**: https://docs.ros.org/en/foxy/

### 논문 인용
```
@inproceedings{okelly2020f1tenth,
  title={F1TENTH: An Open-source Evaluation Environment for Continuous Control and Reinforcement Learning},
  author={O'Kelly, Matthew and Zheng, Hongrui and Karthik, Dhruv and Mangharam, Rahul},
  booktitle={NeurIPS 2019 Competition and Demonstration Track},
  pages={77--89},
  year={2020},
  organization={PMLR}
}
```

### 관련 프로젝트
- **FormulaZero**: https://github.com/travelbureau/f0_icml_code
- **TunerCar**: ICRA 2020 논문
- **IROS 2020 Virtual Racing Competition**: 온라인 경쟁 플랫폼

---

## ⚠️ 알려진 이슈 및 제한사항

### 플랫폼별 이슈
- **Windows**: Python 3.8만 지원 (2021년 10월 기준)
- **MacOS Big Sur+**: OpenGL 프레임워크 오류 발생 시 `pip3 install pyglet==1.5.20` 설치
- **Linux**: NVIDIA GPU 없을 경우 noVNC 사용 필요

### 성능 제한
- 단일 스레드 실행 (병렬화 미지원)
- 최대 2개 에이전트 지원
- 실시간보다 최대 30배 빠른 실행 (하드웨어에 따라 다름)

---

## 🎯 프로젝트 활용 사례

이 프로젝트는 다음 작업에 적합합니다:

✅ **자율주행 알고리즘 개발 및 검증**
- 경로 계획 (Path Planning)
- 장애물 회피 (Obstacle Avoidance)
- 속도 제어 (Velocity Control)

✅ **강화학습 연구**
- DQN, PPO, SAC 등 알고리즘 훈련
- 보상 함수 설계
- 정책 최적화

✅ **다중 에이전트 경쟁 시나리오**
- 레이싱 전략 개발
- 경쟁적 학습 (Competitive Learning)
- 협력적 주행 (Cooperative Driving)

✅ **실물 F1TENTH 차량 배포 전 시뮬레이션**
- 알고리즘 검증
- 파라미터 튜닝
- 안전성 테스트

---

## 📊 프로젝트 통계

- **총 코드 라인 수**: 약 3,000+ 줄 (Python)
- **지원 맵 수**: 6개
- **지원 에이전트 수**: 1-2개
- **LiDAR 빔 수**: 1080
- **물리 시뮬레이션 주기**: 0.01초 (100Hz)
- **ROS2 토픽 수**: 7-12개 (에이전트 수에 따라 다름)

---

## 🔄 업데이트 이력

- **최초 작성**: 2024년
- **프로젝트 버전**: 
  - f1tenth_gym: 0.2.1
  - f1tenth_gym_ros: 0.0.0
- **ROS2 버전**: Foxy Fitzroy

---

## 📝 결론

**ROS2_PRJ**는 F1TENTH 자율주행 레이싱 시뮬레이션을 위한 완전한 통합 플랫폼입니다. Python 기반의 고성능 시뮬레이터와 ROS2 생태계를 완벽히 연결하여, 연구자와 개발자가 자율주행 알고리즘을 효율적으로 개발하고 테스트할 수 있도록 지원합니다.

이 프로젝트의 주요 강점:
- 🚀 **고성능**: 실시간보다 최대 30배 빠른 실행
- 🎯 **정확성**: 물리 기반 차량 동역학 모델
- 🔧 **유연성**: 단일/다중 에이전트, 다양한 맵 지원
- 🌐 **호환성**: ROS2 표준 준수, 실제 로봇과 동일한 인터페이스
- 📚 **문서화**: 상세한 문서와 예제 코드 제공

---

**작성일**: 2024년  
**분석 대상**: `$HOME/ros2_prj/` 전체 프로젝트
