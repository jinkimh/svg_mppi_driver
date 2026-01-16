# F1TENTH 시뮬레이터 파일 입출력 분석

## 🎯 가장 상위 실행 파일

**`f110_env.py`의 `F110Env` 클래스**가 최상위 실행 파일입니다.
- **등록**: `__init__.py`에서 `gym.make('f110_gym:f110-v0')`로 등록
- **실행 방법**: `gym.make('f110_gym:f110-v0', **kwargs)`로 인스턴스 생성 후 `step()`, `reset()` 호출

---

## 📊 파일별 입출력 관계도

```
사용자 코드
    ↓
┌─────────────────────────────────────────┐
│  __init__.py                            │
│  - 역할: Gym 환경 등록                     │
│  - 입력: 없음                             │
│  - 출력: 'f110-v0' 환경 ID                │
└─────────────────────────────────────────┘
    ↓ (gym.make('f110_gym:f110-v0'))
┌─────────────────────────────────────────┐
│  f110_env.py (F110Env) ⭐ 최상위 실행      │
│  - 역할: OpenAI Gym 인터페이스             │
│  - 입력:                                 │
│    • action: np.ndarray(num_agents, 2)  │
│      [steering_angle, velocity]         │
│  - 출력:                                 │
│    • obs: dict {                        │
│        'ego_idx': int,                  │
│        'scans': [np.ndarray],           │
│        'poses_x': [float],              │
│        'poses_y': [float],              │
│        'poses_theta': [float],          │
│        'linear_vels_x': [float],        │
│        'ang_vels_z': [float],           │
│        'collisions': [bool],            │
│        'lap_times': [float],            │
│        'lap_counts': [int]              │
│      }                                  │
│    • reward: float (기본값: timestep)   │
│    • done: bool                         │
│    • info: dict {'checkpoint_done': []} │
└─────────────────────────────────────────┘
    ↓ (self.sim.step(action))
┌─────────────────────────────────────────┐
│  base_classes.py (Simulator)            │
│  - 역할: 다중 차량 시뮬레이션 조율       │
│  - 입력:                                 │
│    • control_inputs:                    │
│      np.ndarray(num_agents, 2)          │
│      [steering_angle, velocity]         │
│  - 출력:                                 │
│    • observations: dict {               │
│        'ego_idx': int,                  │
│        'scans': [np.ndarray(num_beams)],│
│        'poses_x': [float],              │
│        'poses_y': [float],              │
│        'poses_theta': [float],          │
│        'linear_vels_x': [float],        │
│        'linear_vels_y': [float],        │
│        'ang_vels_z': [float],           │
│        'collisions': np.ndarray         │
│      }                                  │
└─────────────────────────────────────────┘
    ↓
    ├─→ RaceCar.update_pose() ──────┐
    ├─→ collision_models.collision() │
    └─→ RaceCar.update_scan()        │
         ↓                           │
         ├─→ laser_models.ScanSimulator2D.scan()
         └─→ collision_models.ray_cast()
```

---

## 📁 파일별 상세 입출력

### 1. `__init__.py`
**역할**: Gym 환경 등록
41223344565555567879809
**입력**: 없음

**출력**: 
- Gym 환경 ID: `'f110-v0'`
- Entry point: `'f110_gym.envs:F110Env'`

---

### 2. `f110_env.py` ⭐ **최상위 실행 파일**

**클래스**: `F110Env(gym.Env)`

**주요 메서드**:

#### `__init__(**kwargs)`
- **입력**:
  - `map` (str): 맵 이름 또는 경로
  - `num_agents` (int): 에이전트 수 (기본값: 2)
  - `params` (dict): 차량 파라미터
  - `timestep` (float): 물리 시뮬레이션 주기 (기본값: 0.01)
  - `ego_idx` (int): Ego 차량 인덱스 (기본값: 0)
  - `lidar_dist` (float): LiDAR 오프셋 (기본값: 0)

- **출력**: F110Env 인스턴스

#### `step(action)`
- **입력**:
  - `action`: `np.ndarray(num_agents, 2)`
    - 각 행: `[steering_angle, velocity]`
    - steering_angle: 조향각 (라디안)
    - velocity: 속도 (m/s)

- **출력**: `(obs, reward, done, info)`
  - `obs` (dict):
    ```python
    {
        'ego_idx': int,                    # Ego 차량 인덱스
        'scans': [np.ndarray(num_beams)],  # LiDAR 스캔 (각 에이전트)
        'poses_x': [float],                # X 좌표
        'poses_y': [float],                # Y 좌표
        'poses_theta': [float],            # 회전각 (라디안)
        'linear_vels_x': [float],          # X 방향 속도
        'linear_vels_y': [float],          # Y 방향 속도
        'ang_vels_z': [float],             # Z축 각속도
        'collisions': np.ndarray,          # 충돌 플래그
        'lap_times': [float],              # 랩 타임
        'lap_counts': [int]                # 랩 카운트
    }
    ```
  - `reward` (float): 기본값 `self.timestep` (물리 시뮬레이션 주기)
  - `done` (bool): 시뮬레이션 종료 여부 (충돌 또는 2랩 완료)
  - `info` (dict): `{'checkpoint_done': []}`

#### `reset(poses)`
- **입력**:
  - `poses`: `np.ndarray(num_agents, 3)`
    - 각 행: `[x, y, theta]` (초기 위치 및 각도)

- **출력**: `(obs, reward, done, info)` (step()과 동일)

#### `render(mode='human')`
- **입력**:
  - `mode` (str): `'human'` 또는 `'human_fast'`

- **출력**: 없음 (화면에 렌더링)

---

### 3. `base_classes.py`

#### `Simulator` 클래스
**역할**: 다중 차량 시뮬레이션 조율 및 충돌 체크

**주요 메서드**:

##### `step(control_inputs)`
- **입력**:
  - `control_inputs`: `np.ndarray(num_agents, 2)`
    - `[steering_angle, velocity]` (각 에이전트)

- **출력**:
  - `observations` (dict):
    ```python
    {
        'ego_idx': int,
        'scans': [np.ndarray(num_beams)],
        'poses_x': [float],
        'poses_y': [float],
        'poses_theta': [float],
        'linear_vels_x': [float],
        'linear_vels_y': [float],
        'ang_vels_z': [float],
        'collisions': np.ndarray(num_agents)
    }
    ```

##### `reset(poses)`
- **입력**:
  - `poses`: `np.ndarray(num_agents, 3)` `[x, y, theta]`

- **출력**: 없음 (내부 상태 리셋)

#### `RaceCar` 클래스
**역할**: 단일 차량의 물리 시뮬레이션 및 LiDAR 스캔

**주요 메서드**:

##### `update_pose(raw_steer, vel)`
- **입력**:
  - `raw_steer` (float): 원하는 조향각
  - `vel` (float): 원하는 속도

- **출력**:
  - `current_scan`: `np.ndarray(num_beams)` (LiDAR 스캔 데이터)

**내부 호출**:
- `dynamic_models.vehicle_dynamics_st()`: 차량 동역학 계산
- `dynamic_models.pid()`: 제어 입력 계산

##### `update_scan(agent_scans, agent_index)`
- **입력**:
  - `agent_scans`: 스캔 배열 리스트
  - `agent_index`: 현재 에이전트 인덱스

- **출력**: 없음 (agent_scans를 수정)

**내부 호출**:
- `laser_models.ScanSimulator2D.scan()`: 맵에서 LiDAR 스캔
- `collision_models.ray_cast()`: 다른 차량에 대한 레이 캐스팅

##### `check_ttc(current_scan)`
- **입력**:
  - `current_scan`: `np.ndarray(num_beams)`

- **출력**: 없음 (내부 상태 수정: `self.in_collision`)

**내부 호출**:
- `laser_models.check_ttc_jit()`: TTC (Time To Collision) 체크

##### `check_collision(agent_poses)`
- **입력**:
  - `agent_poses`: `np.ndarray(num_agents, 3)`

- **출력**:
  - `in_collision` (bool): 충돌 여부

**내부 호출**:
- `collision_models.get_vertices()`: 차량 정점 계산
- `collision_models.collision_multiple()`: 다중 충돌 체크

---

### 4. `dynamic_models.py`

#### `vehicle_dynamics_st(x, u_init, ...)`
**역할**: Single-track 차량 동역학 모델 (Pacejka 타이어 모델)

- **입력**:
  - `x`: `np.ndarray(7,)` - 상태 벡터
    - `[x, y, steer_angle, vel, yaw_angle, yaw_rate, slip_angle]`
  - `u_init`: `np.ndarray(2,)` - 제어 입력
    - `[steering_velocity, acceleration]`
  - 차량 파라미터: `mu, C_Sf, C_Sr, lf, lr, h, m, I, ...`

- **출력**:
  - `f`: `np.ndarray(7,)` - 상태 변화율 (dx/dt)

**호출 위치**: `RaceCar.update_pose()` 내부

#### `pid(speed, steer, current_speed, current_steer, ...)`
**역할**: PID 제어기 (속도/조향각 → 가속도/조향 속도)

- **입력**:
  - `speed` (float): 목표 속도
  - `steer` (float): 목표 조향각
  - `current_speed` (float): 현재 속도
  - `current_steer` (float): 현재 조향각
  - 제약 조건: `max_sv, max_a, max_v, min_v`

- **출력**:
  - `accl` (float): 가속도
  - `sv` (float): 조향 속도

**호출 위치**: `RaceCar.update_pose()` 내부

#### `accl_constraints(vel, accl, v_switch, a_max, v_min, v_max)`
- **입력**: 속도, 가속도, 제약 조건
- **출력**: 제약된 가속도

#### `steering_constraint(steering_angle, steering_velocity, ...)`
- **입력**: 조향각, 조향 속도, 제약 조건
- **출력**: 제약된 조향 속도

---

### 5. `laser_models.py`

#### `ScanSimulator2D` 클래스
**역할**: 2D LiDAR 스캔 시뮬레이션

##### `scan(pose, rng, std_dev=0.01)`
- **입력**:
  - `pose`: `np.ndarray(3,)` `[x, y, theta]` (스캔 위치)
  - `rng`: `numpy.random.Generator` (노이즈 생성용)
  - `std_dev` (float): 노이즈 표준편차 (기본값: 0.01)

- **출력**:
  - `scan`: `np.ndarray(num_beams)` - LiDAR 스캔 거리 배열

**내부 호출**:
- `get_scan()`: 레이 트레이싱으로 거리 계산
- `trace_ray()`: 개별 빔 추적

##### `set_map(map_path, map_ext)`
- **입력**:
  - `map_path` (str): 맵 YAML 파일 경로
  - `map_ext` (str): 맵 이미지 확장자 (`.png`, `.pgm`)

- **출력**:
  - `flag` (bool): 성공 여부

**내부 호출**:
- `get_dt()`: Distance Transform 계산

#### `ray_cast(pose, scan, scan_angles, vertices)`
**역할**: 다른 차량에 대한 레이 캐스팅 (다중 에이전트)

- **입력**:
  - `pose`: `np.ndarray(3,)` `[x, y, theta]` (현재 차량 위치)
  - `scan`: `np.ndarray(num_beams)` (원본 스캔)
  - `scan_angles`: `np.ndarray(num_beams)` (스캔 각도)
  - `vertices`: `np.ndarray(4, 2)` (다른 차량의 정점)

- **출력**:
  - `new_scan`: `np.ndarray(num_beams)` (수정된 스캔)

**호출 위치**: `RaceCar.ray_cast_agents()` 내부

#### `check_ttc_jit(scan, vel, scan_angles, cosines, side_distances, ttc_thresh)`
**역할**: TTC (Time To Collision) 체크 (JIT 컴파일)

- **입력**:
  - `scan`: `np.ndarray(num_beams)`
  - `vel` (float): 현재 속도
  - `scan_angles`: `np.ndarray(num_beams)`
  - `cosines`: `np.ndarray`
  - `side_distances`: `np.ndarray`
  - `ttc_thresh` (float): TTC 임계값

- **출력**:
  - `in_collision` (bool): 충돌 위험 여부

**호출 위치**: `RaceCar.check_ttc()` 내부

---

### 6. `collision_models.py`

#### `collision(vertices1, vertices2)`
**역할**: GJK 알고리즘 기반 2개 객체 충돌 검사

- **입력**:
  - `vertices1`: `np.ndarray(n, 2)` (첫 번째 객체 정점)
  - `vertices2`: `np.ndarray(m, 2)` (두 번째 객체 정점)

- **출력**:
  - `overlap` (bool): 충돌 여부

**호출 위치**: `collision_multiple()` 내부

#### `collision_multiple(vertices)`
**역할**: 다중 객체 페어와이즈 충돌 검사 (JIT 컴파일)

- **입력**:
  - `vertices`: `np.ndarray(num_bodies, 4, 2)` (모든 객체 정점)

- **출력**:
  - `collisions`: `np.ndarray(num_vertices,)` (각 객체의 충돌 플래그)

**호출 위치**: `Simulator.check_collision()` 내부

#### `get_vertices(pose, length, width)`
**역할**: 차량 포즈에서 4개 정점 계산

- **입력**:
  - `pose`: `np.ndarray(3,)` `[x, y, theta]`
  - `length` (float): 차량 길이
  - `width` (float): 차량 너비

- **출력**:
  - `vertices`: `np.ndarray(4, 2)` (4개 모서리 좌표)

**호출 위치**: `RaceCar.check_collision()` 내부

---

### 7. `rendering.py`

#### `EnvRenderer` 클래스
**역할**: Pyglet/OpenGL 기반 시각화

##### `__init__(width, height)`
- **입력**:
  - `width` (int): 창 너비
  - `height` (int): 창 높이

- **출력**: 렌더러 인스턴스

##### `update_map(map_path, map_ext)`
- **입력**:
  - `map_path` (str): 맵 파일 경로 (확장자 제외)
  - `map_ext` (str): 맵 이미지 확장자

- **출력**: 없음 (내부 맵 데이터 업데이트)

##### `update_poses(poses)`
- **입력**:
  - `poses`: `np.ndarray(num_agents, 3)` `[x, y, theta]`

- **출력**: 없음 (렌더링 데이터 업데이트)

##### `on_draw()`
- **입력**: 없음 (Pyglet 이벤트)

- **출력**: 없음 (화면에 그리기)

**호출 위치**: `F110Env.render()` 내부

---

## 🔄 실행 흐름 요약

1. **사용자 코드**: `env = gym.make('f110_gym:f110-v0', ...)`
2. **F110Env.step(action)** 호출
   - `action`: `[steering, velocity]` (각 에이전트)
3. **Simulator.step(control_inputs)** 호출
   - 각 `RaceCar.update_pose()` 호출
     - `vehicle_dynamics_st()`: 동역학 계산
     - `pid()`: 제어 입력 계산
   - `Simulator.check_collision()`: 충돌 체크
     - `get_vertices()`: 정점 계산
     - `collision_multiple()`: 충돌 검사
   - 각 `RaceCar.update_scan()` 호출
     - `ScanSimulator2D.scan()`: 맵에서 스캔
     - `ray_cast()`: 다른 차량에 대한 스캔 수정
4. **관측값 반환**: `obs` dict 반환
5. **(선택) 렌더링**: `render()` 호출 시 `EnvRenderer` 사용

---

## 📝 핵심 포인트

- **최상위 실행 파일**: `f110_env.py`의 `F110Env` 클래스
- **주요 인터페이스**: `step(action)` → `(obs, reward, done, info)`
- **데이터 흐름**: 
  - 입력: `[steering, velocity]` (제어)
  - 출력: `{'scans', 'poses', 'collisions', ...}` (관측)
- **모듈화**: 각 파일이 독립적인 기능 제공
  - `dynamic_models`: 차량 동역학
  - `laser_models`: LiDAR 시뮬레이션
  - `collision_models`: 충돌 감지
  - `rendering`: 시각화
