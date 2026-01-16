# RViz2 플러그인 오류 해결 가이드

## ❌ 오류 메시지

```
The class required for this view controller, 'rviz/ThirdPersonFollower', could not be loaded.
Error: According to the loaded plugin descriptions the class rviz/ThirdPersonFollower 
with base class type rviz_common::ViewController does not exist. 
Declared types are rviz_default_plugins/ThirdPersonFollower ...
```

## 🔍 원인

RViz2 (ROS2 Humble)에서는 플러그인 이름이 변경되었습니다:
- **이전**: `rviz/ThirdPersonFollower`
- **현재**: `rviz_default_plugins/ThirdPersonFollower`

RViz 설정 파일(.rviz)이 오래된 형식을 사용하고 있을 때 발생합니다.

## ✅ 해결 방법

### 방법 1: 자동 수정 스크립트 사용

```bash
cd /home/jin/ros2_prj
./fix_rviz_plugins.sh <rviz_config_file.rviz>
```

예시:
```bash
./fix_rviz_plugins.sh proj-svg_mppi_humble/data/rviz/rviz.rviz
```

### 방법 2: 수동 수정

RViz 설정 파일을 열어서 다음 변경을 수행:

**변경 전:**
```xml
<Class>rviz/ThirdPersonFollower</Class>
<Class>rviz/Grid</Class>
<Class>rviz/Map</Class>
```

**변경 후:**
```xml
<Class>rviz_default_plugins/ThirdPersonFollower</Class>
<Class>rviz_default_plugins/Grid</Class>
<Class>rviz_default_plugins/Map</Class>
```

### 방법 3: RViz 설정 파일 재생성

1. RViz2를 실행합니다
2. 필요한 디스플레이를 다시 추가합니다
3. 새로운 설정으로 저장합니다

## 📋 변경되는 플러그인 목록

다음 플러그인들이 `rviz/`에서 `rviz_default_plugins/`로 변경됩니다:

- `rviz/ThirdPersonFollower` → `rviz_default_plugins/ThirdPersonFollower`
- `rviz/Grid` → `rviz_default_plugins/Grid`
- `rviz/Map` → `rviz_default_plugins/Map`
- `rviz/Path` → `rviz_default_plugins/Path`
- `rviz/LaserScan` → `rviz_default_plugins/LaserScan`
- `rviz/Axes` → `rviz_default_plugins/Axes`
- `rviz/PointStamped` → `rviz_default_plugins/PointStamped`
- `rviz/Polygon` → `rviz_default_plugins/Polygon`
- `rviz/RobotModel` → `rviz_default_plugins/RobotModel`
- `rviz/MarkerArray` → `rviz_default_plugins/MarkerArray`
- `rviz/Marker` → `rviz_default_plugins/Marker`
- `rviz/Odometry` → `rviz_default_plugins/Odometry`
- `rviz/PointCloud2` → `rviz_default_plugins/PointCloud2`
- `rviz/PointCloud` → `rviz_default_plugins/PointCloud`
- `rviz/TF` → `rviz_default_plugins/TF`
- `rviz/Image` → `rviz_default_plugins/Image`

## 🔧 Launch 파일에서 RViz 설정 파일 제거 (임시 해결)

RViz 설정 파일을 사용하지 않고 RViz를 빈 상태로 시작:

```python
rviz_node = Node(
    package='rviz2',
    executable='rviz2',
    name='rviz',
    output='screen',
    # arguments=['-d', rviz_config]  # 이 줄을 주석 처리
)
```

사용자가 RViz에서 직접 디스플레이를 추가할 수 있습니다.

## 💡 예방 방법

1. **새로운 RViz 설정 파일 생성**: RViz2에서 직접 설정을 저장
2. **Launch 파일에서 설정 파일 제거**: 사용자가 직접 설정하도록 함
3. **자동 수정 스크립트 사용**: 기존 설정 파일을 자동으로 업데이트

## 📝 참고

- RViz2는 ROS2 Humble에서 기본 플러그인 이름이 변경되었습니다
- 이전 ROS1 또는 초기 RViz2 설정 파일과 호환되지 않습니다
- 백업 파일(.backup)이 자동으로 생성됩니다
