# Adaptive Lookahead 프로젝트 ROS2 통합 분석 보고서

## 🎯 요약

**결론**: ✅ **통합 가능하지만 수정 필요**

`adaptive_lookahead` 프로젝트는 **Pure Pursuit 기반 자율주행 드라이버**로, sim_ws에 통합 가능합니다. 다만 현재는 **독립 실행형 시뮬레이션**으로 설계되어 있어 **ROS2 노드로 변환**이 필요합니다.

---

## 📊 프로젝트 개요

### 현재 구조
- **타입**: 독립 실행형 Python 시뮬레이션
- **알고리즘**: Adaptive Lookahead Pure Pursuit
- **입력**: CSV 파일 (웨이포인트 + lookahead 거리)
- **출력**: CSV 진단 파일, PNG 플롯
- **물리 엔진**: 자체 구현 Kinematic bicycle model

### 주요 기능
1. **레이스라인 생성**: 맵에서 센터라인/레이스라인 추출
2. **Adaptive Lookahead 할당**: 각 웨이포인트별 최적 lookahead 거리 계산
3. **Pure Pursuit 시뮬레이션**: 경로 추종 시뮬레이션 및 성능 평가

---

## 🔍 현재 구현 분석

### 1. 핵심 알고리즘 (`simulate_pure_pursuit.py`)

#### Pure Pursuit 제어기
```python
def pure_pursuit_delta(x, y, theta, lookahead_pt, wheelbase, Ld, delta_max):
    # Ackermann 기하학 기반 조향각 계산
    alpha = atan2(dy, dx) - theta
    delta = atan2(2.0 * wheelbase * sin(alpha), Ld)
    delta = clip(delta, -delta_max, delta_max)
    return delta, alpha
```

**특징**:
- ✅ Ackermann 기하학 사용 (F1TENTH와 호환)
- ✅ Lookahead 거리 기반 조향각 계산
- ✅ 최대 조향각 제한

#### 속도 제어
```python
# 목표 속도 결정
v_target = v_ref  # CSV에서 읽은 참조 속도
v_target = apply_steering_slowdown(v_target, delta)  # 조향 감속
v_target = apply_lateral_accel_limit(v_target, delta)  # 횡가속도 제한

# 실제 속도 업데이트 (가속/감속 제한)
v_actual = step_speed(v_actual, v_target, a_acc, a_brake, dt)
```

**특징**:
- ✅ 가속/감속 제한 반영
- ✅ 횡가속도 제한
- ✅ 조향 감속 옵션

#### 물리 시뮬레이션 (현재 구현)
```python
def step_bicycle_pose(x, y, theta, v, delta, wheelbase, dt):
    # Kinematic bicycle model
    x = x + v * cos(theta) * dt
    y = y + v * sin(theta) * dt
    theta = theta + (v / wheelbase) * tan(delta) * dt
    return x, y, theta
```

**⚠️ 문제점**: 
- 자체 시뮬레이션을 사용하지만, **sim_ws에서는 F1TENTH Gym의 물리 엔진을 사용해야 함**
- 이 부분을 **제거**하고 **Odometry를 구독**해야 함

### 2. 데이터 흐름

**현재**:
```
CSV 파일 (경로)
    ↓
Pure Pursuit 알고리즘
    ↓
자체 Kinematic 모델 (물리 시뮬레이션)
    ↓
CSV 진단 파일 출력
```

**통합 후 필요**:
```
CSV 파일 (경로) → 로드 → 내부 경로 저장
    ↓
ROS2 Odometry 구독 (차량 상태)
    ↓
Pure Pursuit 알고리즘 (조향각/속도 계산)
    ↓
AckermannDriveStamped 발행 (제어 명령)
    ↓
F1TENTH Gym 물리 엔진 (실제 시뮬레이션)
```

---

## ✅ 통합 가능성 평가

### 1. 호환성 분석

| 항목 | adaptive_lookahead | sim_ws (F1TENTH Gym) | 호환성 |
|------|-------------------|---------------------|--------|
| **제어 인터페이스** | 내부 함수 (`delta`, `v`) | `AckermannDriveStamped` | ✅ 변환 필요 |
| **차량 상태** | 자체 시뮬레이션 | `Odometry` 토픽 | ✅ 구독 필요 |
| **경로 형식** | CSV (`x_m`, `y_m`, `v_mps`) | ROS2 `Path` 또는 CSV | ✅ CSV 유지 가능 |
| **차량 모델** | Kinematic bicycle | Dynamic Single-track | ⚠️ 다르지만 제어만 사용 |
| **조향각 범위** | ±30° (기본) | ±24° (기본) | ⚠️ 설정 조정 필요 |
| **휠베이스** | 0.245 m | 0.330 m (lf+lr) | ⚠️ 파라미터 조정 필요 |
| **물리 엔진** | 자체 Kinematic | F1TENTH Gym Dynamic | ✅ 제거하고 Gym 사용 |

### 2. 주요 차이점

#### 차량 파라미터 불일치

**adaptive_lookahead** (`f1tenth_vehicle.yaml`):
```yaml
wheelbase_m: 0.245     # m
delta_max_deg: 30.0    # deg
width_m: 0.296         # m
```

**F1TENTH Gym** (`dynamic_models.py` 기본값):
```python
lf = 0.15875  # 전륜-중심 (m)
lr = 0.17145  # 후륜-중심 (m)
wheelbase = lf + lr = 0.3302  # m
delta_max = 0.4189 rad = ±24°  # deg
width = 0.31  # m
```

**해결책**:
- ✅ 파라미터를 F1TENTH Gym 값에 맞춰 조정
- ✅ 또는 config 파일로 쉽게 변경 가능

#### 물리 모델 차이

**adaptive_lookahead**: Kinematic bicycle (5 DOF)
- 단순 기하학 모델
- 속도 = 직접 제어
- 조향각 = 직접 제어

**F1TENTH Gym**: Dynamic Single-track (7 DOF)
- 비선형 동역학
- 가속도/조향 속도 입력
- 슬립각, 요율 등 고려

**해결책**:
- ✅ **제어 알고리즘만 사용**: 물리 시뮬레이션은 제거
- ✅ **AckermannDriveStamped**: `speed`와 `steering_angle` 직접 사용
- ✅ F1TENTH Gym이 내부적으로 제어 입력을 처리

---

## 🛠️ 통합 방안

### 방안 1: ROS2 노드로 완전 변환 (권장)

#### 필요한 수정사항

1. **ROS2 노드 생성**
   ```python
   # f1tenth_gym_ros/src/pure_pursuit_driver/pure_pursuit_driver.py
   import rclpy
   from rclpy.node import Node
   from nav_msgs.msg import Odometry
   from ackermann_msgs.msg import AckermannDriveStamped
   from geometry_msgs.msg import PoseStamped
   import pandas as pd
   from adaptive_lookahead.src.simulate_pure_pursuit import (
       pure_pursuit_delta, nearest_point_idx_window, 
       lookahead_point_from_idx
   )
   ```

2. **자체 시뮬레이션 제거**
   - ❌ `step_bicycle_pose()` 사용 제거
   - ✅ `Odometry` 토픽에서 현재 위치/속도 구독
   - ✅ 경로는 CSV에서 로드하여 내부 저장

3. **토픽 통신 구현**
   ```python
   # 구독
   /ego_racecar/odom → 현재 위치, 속도
   /scan → (선택) 장애물 회피에 활용 가능
   
   # 발행
   /drive → AckermannDriveStamped (speed, steering_angle)
   ```

4. **경로 로딩**
   ```python
   # CSV 파일 로드
   ref_csv = pd.read_csv("path/to/raceline.csv")
   ref_xy = ref_csv[["x_m", "y_m"]].values
   ref_v = ref_csv["v_mps"].values if "v_mps" in ref_csv else default_v
   ref_ld = ref_csv["ld_m"].values if "ld_m" in ref_csv else None
   ```

5. **제어 루프**
   ```python
   def timer_callback(self):
       # 1. 현재 Odometry에서 위치/속도 추출
       x, y, yaw = self.current_pose
       v_current = self.current_velocity
       
       # 2. 가장 가까운 웨이포인트 찾기
       i = nearest_point_idx_window([x, y], self.ref_xy, i0=self.last_idx, win=300)
       
       # 3. Lookahead 포인트 계산
       if self.ld_mode == "column":
           Ld = self.ref_ld[i]
       else:
           Ld = self.ld_min + self.ld_kv * self.ref_v[i]
       
       lookahead_pt, _ = lookahead_point_from_idx(self.ref_xy, i, Ld)
       
       # 4. Pure Pursuit 조향각 계산
       delta, alpha = pure_pursuit_delta(x, y, yaw, lookahead_pt, 
                                         self.wheelbase, Ld, self.delta_max)
       
       # 5. 목표 속도 결정
       v_target = self.ref_v[i]
       v_target = self.apply_constraints(v_target, delta)
       
       # 6. 제어 명령 발행
       drive_msg = AckermannDriveStamped()
       drive_msg.drive.speed = v_target
       drive_msg.drive.steering_angle = delta
       self.drive_pub.publish(drive_msg)
   ```

### 방안 2: 기존 코드 최소 수정 (빠른 프로토타입)

#### 수정사항

1. **ROS2 래퍼 노드 생성**
   - 기존 `simulate_pure_pursuit.py` 로직은 최대한 유지
   - ROS2 인터페이스만 추가

2. **물리 시뮬레이션 부분만 교체**
   ```python
   # 기존
   x, y, yaw = step_bicycle_pose(x, y, yaw, v_actual, delta, wheelbase, dt)
   
   # 변경
   # Odometry에서 읽어옴 (자체 시뮬레이션 제거)
   x, y, yaw = self.current_pose  # Odometry에서
   v_actual = self.current_velocity  # Odometry에서
   ```

3. **타이머 기반 제어 루프**
   ```python
   self.control_timer = self.create_timer(0.01, self.control_callback)  # 100Hz
   ```

---

## 📋 통합 체크리스트

### 필수 작업

- [ ] **ROS2 노드 생성**
  - [ ] `pure_pursuit_driver` 패키지 생성
  - [ ] `pure_pursuit_driver_node.py` 작성
  - [ ] `setup.py`에 entry point 추가

- [ ] **토픽 구독 구현**
  - [ ] `/ego_racecar/odom` 구독 (위치, 속도)
  - [ ] Odometry 메시지 파싱

- [ ] **토픽 발행 구현**
  - [ ] `/drive` 발행 (`AckermannDriveStamped`)
  - [ ] 제어 루프 (10-100 Hz)

- [ ] **경로 로딩**
  - [ ] CSV 파일 로드 함수
  - [ ] 경로 데이터 저장 (numpy array)

- [ ] **제어 알고리즘 통합**
  - [ ] `pure_pursuit_delta()` 함수 재사용
  - [ ] Lookahead 포인트 계산 로직 재사용
  - [ ] 속도 제약 로직 재사용

- [ ] **파라미터 조정**
  - [ ] 휠베이스: 0.245 → 0.330 (또는 config로)
  - [ ] 최대 조향각: 30° → 24° (또는 config로)
  - [ ] 차량 너비 등 기타 파라미터

### 선택 작업

- [ ] **자체 시뮬레이션 제거**
  - [ ] `step_bicycle_pose()` 함수 사용 제거
  - [ ] `step_speed()` 함수 제거 (Gym이 처리)
  - [ ] 로깅 코드 제거 또는 ROS2 로깅으로 변경

- [ ] **ROS2 메시지 변환**
  - [ ] CSV 경로 → `nav_msgs/Path` 변환 (선택)
  - [ ] 진단 데이터 → ROS2 토픽 발행 (선택)

- [ ] **설정 파일 통합**
  - [ ] `config/vehicle/f1tenth_vehicle.yaml` → ROS2 파라미터
  - [ ] 런치 파일에서 경로 지정

---

## 🔧 구현 예시 구조

### 새로운 ROS2 패키지 구조

```
sim_ws/src/
└── pure_pursuit_driver/              # 새 패키지
    ├── pure_pursuit_driver/
    │   ├── __init__.py
    │   └── pure_pursuit_node.py     # 메인 노드
    ├── config/
    │   ├── pure_pursuit.yaml        # 파라미터 설정
    │   └── racelines/                # 경로 CSV 파일
    │       └── levine_raceline.csv
    ├── launch/
    │   └── pure_pursuit_launch.py
    ├── package.xml
    └── setup.py
```

### 노드 인터페이스

**구독 토픽**:
- `/ego_racecar/odom` (nav_msgs/Odometry): 차량 현재 상태
- `/map` (nav_msgs/OccupancyGrid): (선택) 경로 검증용

**발행 토픽**:
- `/drive` (ackermann_msgs/AckermannDriveStamped): 제어 명령
- `/pure_pursuit/target_path` (nav_msgs/Path): (선택) 시각화용

**파라미터**:
```yaml
pure_pursuit_driver:
  ros__parameters:
    # 경로 설정
    raceline_csv: '/path/to/raceline.csv'
    
    # Lookahead 설정
    ld_mode: 'column'  # 'speed', 'fixed', 'column'
    ld_column: 'ld_m'  # ld_mode='column'일 때
    ld_min: 0.5
    ld_kv: 0.25
    ld_fixed: 1.0
    
    # 차량 파라미터
    wheelbase: 0.3302  # F1TENTH Gym 값
    delta_max_deg: 24.0  # F1TENTH Gym 값
    
    # 속도 제약
    a_acc: 2.0
    a_brake: 4.0
    a_lat_max: 7.5
    use_steer_slowdown: true
    slowdown_gain: 0.5
    v_floor: 1.0
    
    # 제어 주기
    control_hz: 50.0
```

---

## ⚠️ 주의사항 및 제한사항

### 1. 물리 모델 차이

**문제**:
- adaptive_lookahead는 Kinematic 모델 기반 설계
- F1TENTH Gym은 Dynamic 모델 사용

**영향**:
- 조향각 응답이 다를 수 있음
- 속도 프로파일이 약간 다를 수 있음

**대응**:
- ✅ Pure Pursuit 알고리즘 자체는 모델 독립적
- ✅ 실제 F1TENTH Gym에서 테스트 후 파라미터 튜닝

### 2. 제어 주기

**현재**: 
- adaptive_lookahead: `dt=0.01` (100 Hz)

**ROS2 통합**:
- Odometry 업데이트: `timer_callback` 4ms (250 Hz)
- 제어 명령 발행: 독립적인 타이머로 50-100 Hz 권장

### 3. 경로 형식

**CSV 형식 요구사항**:
```csv
x_m,y_m,v_mps,ld_m
0.0,0.0,3.0,1.2
0.5,0.1,4.0,1.5
...
```

**필수 컬럼**: `x_m`, `y_m`
**선택 컬럼**: `v_mps` (없으면 기본값), `ld_m` (adaptive 모드 시)

### 4. 경로 루프 처리

**현재**: CSV 경로가 루프인지 확인 필요
- 트랙 완주 시 경로 끝에 도달하면 처음으로 돌아가야 함
- 인덱스 모듈로 연산: `idx % len(ref_xy)`

---

## 📊 통합 난이도 평가

| 작업 | 난이도 | 예상 시간 | 우선순위 |
|------|--------|-----------|----------|
| ROS2 노드 기본 구조 | ⭐⭐ | 1-2시간 | 높음 |
| Odometry 구독 구현 | ⭐ | 30분 | 높음 |
| AckermannDriveStamped 발행 | ⭐ | 30분 | 높음 |
| CSV 경로 로딩 | ⭐ | 30분 | 높음 |
| Pure Pursuit 로직 통합 | ⭐⭐ | 1-2시간 | 높음 |
| 파라미터 조정 | ⭐⭐ | 1-2시간 | 중간 |
| 테스트 및 디버깅 | ⭐⭐⭐ | 3-5시간 | 중간 |
| 진단/로깅 개선 | ⭐ | 1시간 | 낮음 |

**총 예상 시간**: **8-12시간** (경험자 기준)

---

## 🎯 통합 전략 권장사항

### 단계별 접근

#### Phase 1: 기본 통합 (MVP)
1. ROS2 노드 생성
2. Odometry 구독
3. CSV 경로 로드
4. Pure Pursuit 조향각 계산
5. AckermannDriveStamped 발행 (고정 속도)

**목표**: 차량이 경로를 따라 움직이는지 확인

#### Phase 2: 속도 제어 추가
1. CSV에서 속도 프로파일 읽기
2. 속도 제약 로직 추가
3. 조향 감속 옵션 추가

**목표**: 실제 레이스라인 속도로 추종

#### Phase 3: Adaptive Lookahead
1. CSV에서 `ld_m` 컬럼 읽기
2. 웨이포인트별 lookahead 적용

**목표**: Adaptive Lookahead 성능 검증

#### Phase 4: 최적화 및 개선
1. 파라미터 튜닝
2. 진단 데이터 발행
3. RViz 시각화 추가

**목표**: 프로덕션 준비

---

## 📝 코드 스니펫 예시

### 기본 ROS2 노드 구조

```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
import pandas as pd
import numpy as np
from math import atan2, sin, cos, tan

class PurePursuitDriver(Node):
    def __init__(self):
        super().__init__('pure_pursuit_driver')
        
        # 파라미터 선언
        self.declare_parameter('raceline_csv', '')
        self.declare_parameter('wheelbase', 0.3302)
        self.declare_parameter('delta_max_deg', 24.0)
        self.declare_parameter('ld_mode', 'column')  # 'speed', 'fixed', 'column'
        self.declare_parameter('ld_column', 'ld_m')
        self.declare_parameter('ld_min', 0.5)
        self.declare_parameter('ld_kv', 0.25)
        self.declare_parameter('control_hz', 50.0)
        
        # 경로 로드
        csv_path = self.get_parameter('raceline_csv').value
        self.load_raceline(csv_path)
        
        # 현재 상태
        self.current_pose = None
        self.current_velocity = 0.0
        self.last_ref_idx = 0
        
        # 구독
        self.odom_sub = self.create_subscription(
            Odometry,
            '/ego_racecar/odom',
            self.odom_callback,
            10
        )
        
        # 발행
        self.drive_pub = self.create_publisher(
            AckermannDriveStamped,
            '/drive',
            10
        )
        
        # 제어 타이머
        control_period = 1.0 / self.get_parameter('control_hz').value
        self.control_timer = self.create_timer(control_period, self.control_callback)
        
    def load_raceline(self, csv_path):
        """CSV 경로 로드"""
        df = pd.read_csv(csv_path)
        self.ref_xy = df[['x_m', 'y_m']].values.astype(float)
        self.ref_v = df['v_mps'].values if 'v_mps' in df.columns else np.ones(len(df)) * 3.0
        if self.get_parameter('ld_mode').value == 'column':
            ld_col = self.get_parameter('ld_column').value
            self.ref_ld = df[ld_col].values if ld_col in df.columns else None
        else:
            self.ref_ld = None
            
    def odom_callback(self, msg):
        """Odometry 업데이트"""
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        yaw = self.quaternion_to_yaw(ori)
        self.current_pose = (pos.x, pos.y, yaw)
        self.current_velocity = msg.twist.twist.linear.x
        
    def control_callback(self):
        """제어 루프"""
        if self.current_pose is None:
            return
            
        x, y, yaw = self.current_pose
        
        # 가장 가까운 웨이포인트 찾기
        i = self.nearest_point_idx([x, y])
        
        # Lookahead 거리 계산
        Ld = self.compute_lookahead(i)
        
        # Lookahead 포인트 찾기
        lookahead_pt, _ = self.lookahead_point_from_idx(i, Ld)
        
        # Pure Pursuit 조향각 계산
        wheelbase = self.get_parameter('wheelbase').value
        delta_max = self.get_parameter('delta_max_deg').value * np.pi / 180.0
        delta, alpha = self.pure_pursuit_delta(x, y, yaw, lookahead_pt, wheelbase, Ld, delta_max)
        
        # 목표 속도 결정
        v_target = self.ref_v[i]
        v_target = self.apply_speed_constraints(v_target, delta)
        
        # 제어 명령 발행
        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        drive_msg.drive.speed = v_target
        drive_msg.drive.steering_angle = delta
        self.drive_pub.publish(drive_msg)
        
    def pure_pursuit_delta(self, x, y, theta, lookahead_pt, wheelbase, Ld, delta_max):
        """Pure Pursuit 조향각 계산 (기존 함수 재사용)"""
        dx = lookahead_pt[0] - x
        dy = lookahead_pt[1] - y
        alpha = self.wrap_angle(atan2(dy, dx) - theta)
        delta = atan2(2.0 * wheelbase * sin(alpha), max(1e-6, Ld))
        delta = np.clip(delta, -delta_max, delta_max)
        return delta, alpha
    
    # ... 기타 헬퍼 함수들 ...
```

---

## 🎓 참고 자료

### 관련 논문
- **Adaptive Lookahead Pure-Pursuit for Autonomous Racing**
  - Varundev Sukhil, Madhur Behl
  - arXiv:2111.08873
  - https://arxiv.org/abs/2111.08873

### 기존 구현 참고
- `adaptive_lookahead/src/simulate_pure_pursuit.py`: Pure Pursuit 로직
- `f1tenth_gym_ros/gym_bridge.py`: ROS2 인터페이스 예시

---

## 📊 최종 판단

### ✅ 통합 가능성: **높음 (85%)**

**장점**:
- ✅ Pure Pursuit 알고리즘이 명확하게 분리되어 있음
- ✅ ROS2 의존성이 없어 깔끔하게 통합 가능
- ✅ CSV 경로 형식이 간단하여 로딩 용이
- ✅ 제어 인터페이스가 `AckermannDriveStamped`와 호환

**단점/주의사항**:
- ⚠️ 자체 시뮬레이션 부분 제거 필요
- ⚠️ 차량 파라미터 조정 필요 (휠베이스, 조향각)
- ⚠️ 물리 모델 차이로 인한 튜닝 필요 가능성

**권장사항**:
1. ✅ **Phase 1 (MVP)부터 시작**: 기본 Pure Pursuit만 먼저 통합
2. ✅ **파라미터를 config 파일로**: 쉽게 조정 가능하도록
3. ✅ **기존 코드 재사용**: `pure_pursuit_delta()` 등 핵심 함수는 그대로 사용
4. ✅ **단계적 통합**: 속도 제어 → Adaptive Lookahead 순서로 추가

**결론**: **sim_ws에 주행 드라이버로 통합 가능하며, 약간의 수정 작업이 필요합니다.**

---

**작성일**: 2024년  
**분석 대상**: `/home/jin/ros2_prj/adaptive_lookahead/` 프로젝트
