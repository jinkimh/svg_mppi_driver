# SVG-MPPI Driver for F1TENTH Gym ROS2

> **ROS 2 Distribution**: Humble Hawksbill  
> **Source**: Based on `proj-svg_mppi_humble`  
> **Tested on**: Ubuntu 22.04  
> **Dependencies**: f1tenth_gym_ros

F1TENTH Gym ROS2 시뮬레이터를 위한 **SVG-MPPI (Stein Variational Guided Model Predictive Path Integral)** 제어 드라이버입니다. CSV 파일에서 레이스라인 경로를 로드하고, Odometry를 구독하여 `AckermannDriveStamped` 제어 명령을 발행합니다.

---

## 📋 목차

- [개요](#개요)
- [주요 기능](#주요-기능)
- [프로젝트 구조](#프로젝트-구조)
- [설치 및 빌드](#설치-및-빌드)
- [사용법](#사용법)
- [f1tenth_gym_ros와 통합](#f1tenth_gym_ros와-통합)
- [패키지 구성](#패키지-구성)
- [ROS2 토픽](#ros2-토픽)
- [참고 자료](#참고-자료)

---

## 개요

이 패키지는 `proj-svg_mppi_humble`의 모든 MPPI 관련 패키지들을 `sim_ws`에 통합한 것입니다. SVG-MPPI, Forward MPPI, Reverse MPPI, Stein Variational MPC 등 다양한 MPPI 변형 알고리즘을 지원합니다. `pure_pursuit_driver`와 동일한 구조로 설계되어 F1TENTH Gym ROS2 시뮬레이터와 완전히 통합됩니다.

### 핵심 특징

- ✅ **SVG-MPPI**: Stein Variational Guided MPPI 알고리즘
- ✅ **Forward MPPI**: 기본 MPPI 알고리즘 (Williams et al., 2017)
- ✅ **Reverse MPPI**: 역방향 샘플링 기반 MPPI
- ✅ **Stein Variational MPC**: SVGD 기반 MPC
- ✅ **경로 추종 및 장애물 회피**: 로컬 costmap 기반
- ✅ **CSV 파일 경로 로드**: 레이스라인 경로 데이터 지원
- ✅ **F1TENTH Gym 통합**: `f1tenth_gym_ros`와 완전 호환

---

## 주요 기능

### 1. MPPI 알고리즘 변형

- **Forward MPPI**: 기본 MPPI 알고리즘 (Williams et al., 2017)
- **Reverse MPPI**: 역방향 샘플링 기반 MPPI
- **SVG-MPPI**: Stein Variational Gradient Descent를 활용한 개선된 MPPI
- **SV-MPC**: Stein Variational MPC

### 2. 경로 추종 및 장애물 회피

- Reference SDF 기반 경로 추종
- 로컬 costmap 기반 장애물 회피
- 동적 장애물 처리

### 3. 실시간 제어

- 고주파 제어 루프 (기본 40Hz)
- 실시간 경로 최적화
- 충돌률 모니터링

---

## 프로젝트 구조

```
svg_mppi_driver/
├── src/                          # 모든 MPPI 관련 패키지
│   ├── mppi_controller/          # MPPI 컨트롤러 (핵심)
│   │   ├── src/                  # 소스 코드
│   │   ├── include/              # 헤더 파일
│   │   ├── config/               # 설정 파일
│   │   └── launch/               # 런치 파일
│   ├── local_costmap_generator/  # 로컬 costmap 생성
│   ├── reference_sdf_generator/  # Reference SDF 생성
│   ├── reference_waypoint_loader/# Waypoint 로더
│   ├── custom_msgs/              # 커스텀 메시지
│   │   ├── ackermann_msgs/
│   │   ├── mppi_metrics_msgs/
│   │   └── waypoint_msg/
│   ├── racecar_model/            # 레이스카 모델
│   ├── simulator/                # 시뮬레이터 (선택사항)
│   ├── system_bringup/           # 시스템 통합 런치
│   └── eval/                     # 평가 도구
│
├── launch/                       # 런치 파일
│   ├── svg_mppi_budapest_launch.py    # Budapest 맵 통합 런치 (권장)
│   └── svg_mppi_launch.py             # 일반 런치 파일
│
├── config/                       # 설정 파일 (선택사항)
│
├── racelines/                    # 레이스라인 경로 데이터
│   └── Budapest_raceline_vehicleaware.csv
│
├── maps/                         # 맵 파일 (참고용)
│   ├── Budapest_map.png
│   └── Budapest_map.yaml
│
├── README.md                     # 이 파일
└── .gitignore                    # Git 무시 파일
```

---

## 설치 및 빌드

### 1. 의존성 설치

```bash
# ROS2 Humble (이미 설치되어 있어야 함)
sudo apt-get install ros-humble-grid-map-ros \
                     ros-humble-grid-map-core \
                     ros-humble-grid-map-msgs \
                     ros-humble-tf2-ros \
                     ros-humble-tf2-eigen \
                     ros-humble-tf2-geometry-msgs \
                     ros-humble-visualization-msgs \
                     ros-humble-nav-msgs \
                     ros-humble-ackermann-msgs
```

### 2. 워크스페이스 빌드

```bash
cd /home/jin/ros2_prj/sim_ws
colcon build --packages-select \
    ackermann_msgs \
    mppi_metrics_msgs \
    waypoint_msg \
    mppi_controller \
    local_costmap_generator \
    reference_sdf_generator \
    reference_waypoint_loader \
    racecar_model \
    system_bringup

# 또는 모든 패키지 빌드
colcon build --packages-up-to svg_mppi_driver
```

### 3. 환경 설정

```bash
source install/setup.bash
```

---

## 사용법

### 기본 실행

#### Budapest 맵으로 실행 (권장)

```bash
cd /home/jin/ros2_prj/sim_ws
source install/setup.bash

# Budapest 맵 통합 런치 (시뮬레이터 + MPPI 컨트롤러)
ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py
```

#### 다른 맵으로 실행

```bash
# 일반 런치 파일 사용
ros2 launch svg_mppi_driver svg_mppi_launch.py \
    sim_config:=sim_budapest.yaml \
    reference_waypoint_csv:=/path/to/raceline.csv
```

#### RViz2 없이 실행

```bash
ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py use_rviz:=false
```

### 파라미터 설정

MPPI 컨트롤러 파라미터는 `src/mppi_controller/config/mppi_controller.yaml`에서 설정할 수 있습니다:

```yaml
/**:
  ros__parameters:
    mpc_mode: svg_mppi  # "forward_mppi", "reverse_mppi", "sv_mpc", "svg_mppi"
    svg_mppi:
      sample_batch_num: 8000
      lambda: 3.0
      steer_cov: 0.01
      # ... 기타 파라미터
```

### 레이스라인 파일 지정

기본적으로 `racelines/Budapest_raceline_vehicleaware.csv`를 사용합니다. 다른 파일을 사용하려면:

```bash
ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py \
    reference_waypoint_csv:=/path/to/your/raceline.csv
```

---

## 패키지 구성

### 핵심 패키지

1. **mppi_controller**: MPPI 알고리즘 구현
   - Forward MPPI
   - Reverse MPPI
   - SVG-MPPI
   - Stein Variational MPC

2. **local_costmap_generator**: 로컬 costmap 생성
   - 장애물 레이어 생성
   - 거리 필드 계산

3. **reference_sdf_generator**: Reference SDF 생성
   - 경로 추종을 위한 Signed Distance Field

4. **reference_waypoint_loader**: Waypoint 로더
   - CSV 파일에서 waypoint 로드
   - Reference 경로 제공

### 지원 패키지

5. **custom_msgs**: 커스텀 메시지 정의
   - `ackermann_msgs`: Ackermann 제어 메시지
   - `mppi_metrics_msgs`: MPPI 메트릭스 메시지
   - `waypoint_msg`: Waypoint 메시지

6. **racecar_model**: 레이스카 URDF 모델

7. **system_bringup**: 통합 런치 파일

8. **simulator**: F1TENTH Gym 시뮬레이터 (선택사항)

9. **eval**: 성능 평가 도구

---

## f1tenth_gym_ros와 통합

이 패키지는 `f1tenth_gym_ros`와 완전히 통합되어 있습니다. 런치 파일이 다음을 자동으로 처리합니다:

1. **Gym Bridge**: F1TENTH Gym 시뮬레이터 실행
2. **Map Server**: 맵 서버 실행 및 활성화
3. **Robot State Publisher**: 차량 모델 발행
4. **MPPI 컨트롤러**: 경로 추종 및 장애물 회피

### 통합 구조

```
f1tenth_gym_ros (gym_bridge)
    ↓
    ├── /ego_racecar/odom → MPPI Controller
    ├── /map → Local Costmap Generator
    └── /drive ← MPPI Controller
```

---

## ROS2 토픽

### 구독 (Subscriptions)

- `/ego_racecar/odom`: 차량 Odometry (remapped from `/odom`)
- `/reference_sdf`: Reference SDF (GridMap)
- `/local_costmap`: 로컬 costmap (GridMap)
- `/is_active_ad`: 자율주행 활성화 신호

### 발행 (Publications)

- `/drive`: Ackermann 제어 명령
- `/mppi/best_path`: 최적 경로 시각화
- `/mppi/candidate_paths`: 후보 경로 시각화
- `/mppi/collision_rate`: 충돌률
- `/mppi/cost`: 비용
- `/mppi/calculation_time`: 계산 시간

---

## 참고 자료

- 원본 프로젝트: `proj-svg_mppi_humble`
- MPPI 알고리즘: [Williams et al., 2017](https://arxiv.org/abs/1707.02342)
- F1TENTH Gym: [f1tenth_gym_ros](../f1tenth_gym_ros)

---

**작성일**: 2026-01-13  
**버전**: 1.0.0  
**라이선스**: MIT (원본 프로젝트와 동일)
