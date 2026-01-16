# Rebuild Guide

## 현재 상태

`install/`, `build/`, `log/` 디렉토리가 삭제되었습니다. 이제 `colcon build`를 실행하여 모든 패키지를 다시 빌드할 수 있습니다.

## 현재 src/ 디렉토리 구조

```
src/
├── f1tenth_gym_ros/                          ✅ 소스 코드 있음
├── pure_pursuit_driver/                      ✅ 소스 코드 있음
├── pure_pursuit_with_adaptive_lookahead_driver/  ✅ 소스 코드 있음
└── svg_mppi_driver/                          ✅ 소스 코드 있음
```

## 필요한 추가 패키지

`svg_mppi_driver`가 의존하는 다음 패키지들의 소스 코드가 필요합니다:

1. **mppi_controller** - MPPI 제어 알고리즘 (C++)
2. **local_costmap_generator** - 지역 비용 맵 생성 (C++)
3. **reference_waypoint_loader** - 참조 경로 로더 (C++)
4. **reference_sdf_generator** - 참조 SDF 생성기 (C++)

이 패키지들은 이전에 `proj-svg_mppi_humble`에 있었을 가능성이 높습니다.

## 빌드 방법

### 1. 기본 패키지만 빌드 (svg_mppi_driver 제외)

```bash
cd ~/ros2_prj/sim_ws
colcon build --packages-select f1tenth_gym_ros pure_pursuit_driver pure_pursuit_with_adaptive_lookahead_driver
source install/setup.bash
```

### 2. svg_mppi_driver 빌드 (의존성 패키지 필요)

필요한 패키지들의 소스 코드를 `src/` 디렉토리에 추가한 후:

```bash
cd ~/ros2_prj/sim_ws
colcon build
source install/setup.bash
```

## 필요한 패키지 소스 코드 찾기

다음 방법으로 소스 코드를 찾을 수 있습니다:

1. **원본 저장소에서 클론**
   - Maintainer: Kohei Honda (0905honda@gmail.com)
   - GitHub 또는 다른 Git 저장소에서 찾기

2. **이전 워크스페이스 확인**
   ```bash
   find ~ -type d -name "mppi_controller" -o -name "local_costmap_generator" 2>/dev/null
   ```

3. **Git 히스토리 확인** (이전에 proj-svg_mppi_humble에 있었다면)

## 대안: svg_mppi_driver 의존성 제거

만약 이 패키지들의 소스 코드를 찾을 수 없다면, `svg_mppi_driver`를 수정하여:
- 이 의존성들을 선택적으로 만들거나
- 다른 방법으로 구현할 수 있습니다.

## 참고

- 모든 빌드 산출물은 `install/` 디렉토리에 생성됩니다
- `build/` 디렉토리는 빌드 중간 파일을 저장합니다
- `log/` 디렉토리는 빌드 로그를 저장합니다
