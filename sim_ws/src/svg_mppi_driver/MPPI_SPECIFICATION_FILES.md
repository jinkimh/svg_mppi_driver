# MPPI 명세 파일 목록

## 📋 개요

MPPI 컨트롤러의 명세는 다음 파일들로 정의됩니다:

---

## 🔧 파라미터 파일 (YAML)

### 1. `config/mppi_controller.yaml`
**위치**: `/home/jin/ros2_prj/sim_ws/src/svg_mppi_driver/install/mppi_controller/config/mppi_controller.yaml`

**역할**: MPPI 컨트롤러의 모든 파라미터 정의
- 목표함수 가중치 (`q_dist`, `q_angle`, `q_terminal_dist`, `q_terminal_angle`)
- 충돌 비용 가중치 (`collision_weight`)
- 제약사항 (`max_steer_angle`, `min_steer_angle`, `max_accel`, `min_accel`)
- SVG-MPPI 알고리즘 파라미터 (`lambda`, `alpha`, `steer_cov`, etc.)
- 예측 파라미터 (`prediction_step_size`, `prediction_interval`)

**주요 섹션**:
- `common/`: 공통 파라미터 (목표함수, 제약사항)
- `svg_mppi/`: SVG-MPPI 알고리즘 파라미터
- `forward_mppi/`, `reverse_mppi/`, `stein_variational_mpc/`: 다른 알고리즘 파라미터

---

## 💻 핵심 구현 파일

### 1. 목표함수 및 비용 함수 정의

#### `include/mppi_controller/mpc_base.hpp`
**역할**: MPC Base 클래스 인터페이스
- 비용 함수 인터페이스 정의
- 상태 예측 인터페이스 정의

#### `src/mpc_base.cpp`
**역할**: 목표함수 및 비용 함수 구현
- **목표함수 계산**: `state_cost()` 함수
  - 경로 추종 비용 (running + terminal)
  - 충돌 비용
- **상태 예측**: `predict_state_seq()` 함수
- **비용 계산**: `calc_sample_costs()` 함수

**핵심 함수**:
```cpp
// 경로 추종 비용 계산
std::pair<double, double> state_cost(
    const StateSeq& global_state_seq,
    const StateSeq& local_state_seq,
    const grid_map::GridMap& local_obstacle_map,
    const grid_map::GridMap& ref_path_map) const;

// Running Cost:
//   q_dist * (distance_to_ref)^2
//   q_angle * (angle_diff)^2
//   collision_weight * collision_layer_value

// Terminal Cost:
//   q_terminal_dist * (terminal_distance)^2
//   q_terminal_angle * (terminal_angle_diff)^2
//   collision_weight * terminal_collision_value
```

### 2. SVG-MPPI 알고리즘 구현

#### `include/mppi_controller/stein_variational_guided_mppi.hpp`
**역할**: SVG-MPPI 클래스 인터페이스
- MPPI 알고리즘 인터페이스 정의
- 가중치 계산 인터페이스

#### `src/stein_variational_guided_mppi.cpp`
**역할**: SVG-MPPI 알고리즘 구현
- 샘플링 및 가중치 계산
- Stein Variational Gradient Descent (SVGD) 적용
- 최적 제어 시퀀스 계산

**핵심 함수**:
```cpp
// MPPI 문제 해결
std::pair<ControlSeq, double> solve(const State& initial_state);

// 가중치 계산
std::vector<double> calc_weights(
    const PriorSamplesWithCosts& prior_samples_with_costs,
    const ControlSeq& nominal_control_seq) const;
```

### 3. 제어 입력 제약사항

#### `include/mppi_controller/prior_samples_with_costs.hpp`
**역할**: 샘플링 및 제약사항 적용
- 제어 입력 샘플링
- 제약사항 적용 (clamp)

#### `src/prior_samples_with_costs.cpp`
**역할**: 제약사항 구현
- 조향각 제약: `std::clamp(steering_angle, min_steer, max_steer)`
- 제어 입력 제약 적용

**핵심 코드**:
```cpp
// 제어 입력 제약 적용
for (size_t j = 0; j < CONTROL_SPACE::dim; j++) {
    for (size_t k = 0; k < prediction_horizon_ - 1; k++) {
        noised_control_seq_samples_[i](k, j) =
            std::clamp(noised_control_seq_samples_[i](k, j),
                      min_control_inputs_[j],
                      max_control_inputs_[j]);
    }
}
```

### 4. 파라미터 구조체 정의

#### `include/mppi_controller/common.hpp`
**역할**: 파라미터 구조체 정의
- `Params::Common`: 공통 파라미터 구조체
- `Params::SVGuidedMPPI`: SVG-MPPI 파라미터 구조체
- 상태 공간 및 제어 공간 정의

**핵심 구조체**:
```cpp
struct Params {
    struct Common {
        double q_dist;              // 경로 거리 가중치
        double q_angle;             // 각도 차이 가중치
        double q_terminal_dist;     // 터미널 거리 가중치
        double q_terminal_angle;    // 터미널 각도 가중치
        double collision_weight;    // 충돌 비용 가중치
        double max_steer_angle;     // 최대 조향각
        double min_steer_angle;     // 최소 조향각
        double max_accel;           // 최대 가속도
        double min_accel;           // 최소 가속도
        // ...
    };
    
    struct SVGuidedMPPI {
        double lambda;              // 온도 파라미터
        double alpha;               // 이전 제어 입력 가중치
        double steer_cov;           // 조향각 공분산
        // ...
    };
};
```

### 5. ROS 인터페이스

#### `include/mppi_controller/mppi_controller_ros.hpp`
**역할**: ROS 노드 인터페이스
- ROS 파라미터 선언
- Publisher/Subscriber 정의

#### `src/mppi_controller_ros.cpp`
**역할**: ROS 노드 구현
- 파라미터 로드 및 적용
- 제어 루프 구현
- 제어 명령 발행

---

## 📊 파일 구조 요약

```
mppi_controller/
├── config/
│   └── mppi_controller.yaml          # 파라미터 정의 (목표함수, 제약사항)
├── include/mppi_controller/
│   ├── common.hpp                    # 파라미터 구조체 정의
│   ├── mpc_base.hpp                  # 목표함수 인터페이스
│   ├── mpc_base.cpp                  # 목표함수 구현 ⭐
│   ├── stein_variational_guided_mppi.hpp  # SVG-MPPI 인터페이스
│   ├── stein_variational_guided_mppi.cpp  # SVG-MPPI 구현 ⭐
│   ├── prior_samples_with_costs.hpp       # 제약사항 인터페이스
│   ├── prior_samples_with_costs.cpp       # 제약사항 구현 ⭐
│   └── mppi_controller_ros.hpp            # ROS 인터페이스
└── src/
    └── mppi_controller_ros.cpp            # ROS 구현
```

---

## 🎯 핵심 명세 파일

### 목표함수 정의
- **파일**: `src/mpc_base.cpp`
- **함수**: `state_cost()`
- **라인**: 363-428 (경로 추종 + 충돌 비용)
- **파라미터**: `config/mppi_controller.yaml`의 `common/` 섹션

### 제약사항 정의
- **파일**: `src/prior_samples_with_costs.cpp`
- **함수**: 샘플링 루프 내 `std::clamp()`
- **라인**: 77-83, 203-209
- **파라미터**: `config/mppi_controller.yaml`의 `common/max_steer_angle`, `common/min_steer_angle`

### 알고리즘 파라미터
- **파일**: `config/mppi_controller.yaml`
- **섹션**: `svg_mppi/`
- **주요 파라미터**: `lambda`, `alpha`, `steer_cov`, `num_svgd_iteration`

---

## 📝 파라미터 파일 상세 구조

### `config/mppi_controller.yaml` 구조

```yaml
/**:
  ros__parameters:
    # 시스템 파라미터
    control_cmd_topic: drive
    reference_speed: 1.5
    
    # 목표함수 가중치 (common/)
    common:
      q_dist: 1.0              # 경로 거리 가중치
      q_angle: 0.1              # 각도 차이 가중치
      q_terminal_dist: 2.0      # 터미널 거리 가중치
      q_terminal_angle: 0.5     # 터미널 각도 가중치
      collision_weight: 2.0     # 충돌 비용 가중치
      
    # 제약사항 (common/)
    common:
      max_steer_angle: 0.45     # 최대 조향각 [rad]
      min_steer_angle: -0.45    # 최소 조향각 [rad]
      max_accel: 5.0            # 최대 가속도 [m/s²]
      min_accel: -3.0            # 최소 가속도 [m/s²]
      max_steer_rate: 3.2       # 최대 조향각 변화율 [rad/s]
      
    # SVG-MPPI 알고리즘 파라미터
    svg_mppi:
      lambda: 3.0               # 온도 파라미터
      alpha: 0.1                # 이전 제어 입력 가중치
      steer_cov: 0.01           # 조향각 공분산
      num_svgd_iteration: 10    # SVGD 반복 횟수
      # ...
```

---

## 🔍 주요 파일별 역할

| 파일 | 역할 | 핵심 내용 |
|------|------|----------|
| `mppi_controller.yaml` | 파라미터 정의 | 목표함수 가중치, 제약사항, 알고리즘 파라미터 |
| `mpc_base.cpp` | 목표함수 구현 | 경로 추종 비용, 충돌 비용 계산 |
| `stein_variational_guided_mppi.cpp` | 알고리즘 구현 | MPPI 샘플링, 가중치 계산, 최적화 |
| `prior_samples_with_costs.cpp` | 제약사항 구현 | 제어 입력 제약 적용 |
| `common.hpp` | 파라미터 구조체 | 파라미터 타입 정의 |
| `mppi_controller_ros.cpp` | ROS 인터페이스 | 파라미터 로드, 제어 루프 |

---

## 💡 수정 시 주의사항

### 목표함수 수정
- **파일**: `src/mpc_base.cpp`의 `state_cost()` 함수
- **영향**: 모든 비용 계산에 영향
- **주의**: 비용 스케일 균형 유지

### 제약사항 수정
- **파일**: `src/prior_samples_with_costs.cpp`의 clamp 로직
- **영향**: 제어 입력 범위에 영향
- **주의**: 물리적 한계 고려

### 파라미터 수정
- **파일**: `config/mppi_controller.yaml`
- **영향**: 알고리즘 동작 전반에 영향
- **주의**: 파라미터 간 상호작용 고려
