# Build/Install/Log 폴더 삭제 안전성 확인

## ✅ 기술적으로 안전함

`build/`, `install/`, `log/` 폴더는 모두 **재생성 가능**한 폴더입니다:

- **build/**: 빌드 중간 파일들 (컴파일된 오브젝트 파일, CMake 캐시 등)
- **install/**: 빌드 결과물 (실행 파일, 라이브러리, 설정 파일 등)
- **log/**: 빌드 로그 파일들

이들은 모두 `colcon build` 명령으로 재생성됩니다.

## ⚠️ 현재 상황 고려사항

### 1. 소스 코드 상태

현재 `svg_mppi_driver/mppi_controller_etc/` 아래의 패키지들은:
- ✅ `package.xml` 존재
- ✅ `CMakeLists.txt` 존재 (기본 구조만)
- ❌ **실제 소스 코드 없음** (C++ 파일, 메시지 정의 파일 등)

### 2. 삭제 후 영향

**삭제해도 안전하지만**, 다음을 고려해야 합니다:

1. **기존 빌드된 패키지 사용 불가**
   - `install/` 폴더의 패키지들은 현재 실행 중인 노드에서 사용 중일 수 있음
   - 삭제 후 재빌드 전까지 해당 패키지 사용 불가

2. **재빌드 필요**
   - 소스 코드가 완전한 패키지들은 재빌드 가능
   - 소스 코드가 없는 패키지들은 빌드 실패

3. **의존성 문제**
   - 다른 패키지가 `install/`의 패키지에 의존하는 경우 빌드 실패 가능

## 🔧 삭제 전 확인사항

### 1. 실행 중인 노드 확인

```bash
ros2 node list
ros2 topic list
```

실행 중인 노드가 있다면 먼저 종료하는 것이 좋습니다.

### 2. 소스 코드 완성도 확인

```bash
# mppi_controller_etc 패키지들의 소스 코드 확인
find src/svg_mppi_driver/mppi_controller_etc -name "*.cpp" -o -name "*.hpp" -o -name "*.msg"
```

소스 코드가 없으면 빌드할 수 없습니다.

## 💡 권장 사항

### 옵션 1: 안전하게 삭제 (권장)

1. **모든 ROS2 노드 종료**
   ```bash
   pkill -9 -f "ros2"
   ros2 daemon stop
   ```

2. **삭제**
   ```bash
   cd /home/jin/ros2_prj/sim_ws
   rm -rf build/ install/ log/
   ```

3. **재빌드** (소스 코드가 완성된 후)
   ```bash
   colcon build
   ```

### 옵션 2: 백업 후 삭제

```bash
cd /home/jin/ros2_prj/sim_ws
# 백업
mkdir -p ../backup_$(date +%Y%m%d)
cp -r install ../backup_$(date +%Y%m%d)/
# 삭제
rm -rf build/ install/ log/
```

### 옵션 3: 점진적 삭제

```bash
# log만 먼저 삭제 (가장 안전)
rm -rf log/

# build만 삭제 (재빌드 필요)
rm -rf build/

# install은 소스 코드 완성 후 삭제
rm -rf install/
```

## 📋 체크리스트

삭제 전 확인:

- [ ] 실행 중인 ROS2 노드 없음
- [ ] 소스 코드가 완성된 패키지들 확인
- [ ] 백업 필요 시 백업 완료
- [ ] 재빌드 계획 수립

## ✅ 결론

**기술적으로는 안전하지만**, 현재 상황에서는:

1. **소스 코드가 없는 패키지들이 있으므로** 삭제 후 즉시 재빌드할 수 없습니다.
2. **실행 중인 노드가 있다면** 먼저 종료하는 것이 좋습니다.
3. **백업을 권장**합니다 (특히 `install/` 폴더).

**권장 순서:**
1. 모든 노드 종료
2. 백업 (선택사항)
3. 삭제
4. 소스 코드 완성
5. 재빌드
