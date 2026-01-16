#!/bin/bash
# RViz2 플러그인 이름 수정 스크립트
# rviz/ -> rviz_default_plugins/ 로 변경

if [ -z "$1" ]; then
    echo "사용법: $0 <rviz_config_file.rviz>"
    exit 1
fi

RVIZ_FILE="$1"

if [ ! -f "$RVIZ_FILE" ]; then
    echo "오류: 파일을 찾을 수 없습니다: $RVIZ_FILE"
    exit 1
fi

# 백업 생성
cp "$RVIZ_FILE" "${RVIZ_FILE}.backup"
echo "백업 생성: ${RVIZ_FILE}.backup"

# 플러그인 이름 변경
sed -i 's|rviz/ThirdPersonFollower|rviz_default_plugins/ThirdPersonFollower|g' "$RVIZ_FILE"
sed -i 's|rviz/Grid|rviz_default_plugins/Grid|g' "$RVIZ_FILE"
sed -i 's|rviz/Map|rviz_default_plugins/Map|g' "$RVIZ_FILE"
sed -i 's|rviz/Path|rviz_default_plugins/Path|g' "$RVIZ_FILE"
sed -i 's|rviz/LaserScan|rviz_default_plugins/LaserScan|g' "$RVIZ_FILE"
sed -i 's|rviz/Axes|rviz_default_plugins/Axes|g' "$RVIZ_FILE"
sed -i 's|rviz/PointStamped|rviz_default_plugins/PointStamped|g' "$RVIZ_FILE"
sed -i 's|rviz/Polygon|rviz_default_plugins/Polygon|g' "$RVIZ_FILE"
sed -i 's|rviz/RobotModel|rviz_default_plugins/RobotModel|g' "$RVIZ_FILE"
sed -i 's|rviz/MarkerArray|rviz_default_plugins/MarkerArray|g' "$RVIZ_FILE"
sed -i 's|rviz/Marker|rviz_default_plugins/Marker|g' "$RVIZ_FILE"
sed -i 's|rviz/Odometry|rviz_default_plugins/Odometry|g' "$RVIZ_FILE"
sed -i 's|rviz/PointCloud2|rviz_default_plugins/PointCloud2|g' "$RVIZ_FILE"
sed -i 's|rviz/PointCloud|rviz_default_plugins/PointCloud|g' "$RVIZ_FILE"
sed -i 's|rviz/TF|rviz_default_plugins/TF|g' "$RVIZ_FILE"
sed -i 's|rviz/Image|rviz_default_plugins/Image|g' "$RVIZ_FILE"

echo "✅ 수정 완료: $RVIZ_FILE"
echo "변경 사항:"
grep -n "rviz_default_plugins" "$RVIZ_FILE" | head -5 || echo "변경된 내용 없음"
