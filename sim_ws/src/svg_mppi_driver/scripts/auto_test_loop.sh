#!/bin/bash
# 충돌률 0 초과 시 자동 중지 및 재시작 루프

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="/home/jin/ros2_prj/sim_ws"
MAX_ATTEMPTS=10  # 최대 재시도 횟수
ATTEMPT=1

echo "============================================================"
echo "자동 테스트 루프 시작 (충돌률 > 0 시 즉시 중지 및 재시작)"
echo "최대 재시도 횟수: $MAX_ATTEMPTS"
echo "============================================================"

while [ $ATTEMPT -le $MAX_ATTEMPTS ]; do
    echo ""
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo "시도 $ATTEMPT/$MAX_ATTEMPTS"
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    
    # 기존 노드 중지
    echo "기존 노드 중지 중..."
    cd "$WS_DIR" && ./stop_all_ros2_nodes.sh > /dev/null 2>&1
    sleep 2
    
    # 시뮬레이션 시작 (백그라운드)
    echo "시뮬레이션 시작 중..."
    cd "$WS_DIR"
    source install/setup.bash 2>/dev/null
    timeout 180 ros2 launch svg_mppi_driver svg_mppi_budapest_launch.py use_rviz:=false > /tmp/mppi_test_attempt_${ATTEMPT}.log 2>&1 &
    SIM_PID=$!
    
    sleep 5  # 시뮬레이션 초기화 대기
    
    # 충돌률 모니터링 시작
    echo "충돌률 모니터링 시작..."
    cd "$WS_DIR"
    source install/setup.bash 2>/dev/null
    python3 "$SCRIPT_DIR/auto_test_with_collision_stop.py" &
    MONITOR_PID=$!
    
    # 모니터링 프로세스 종료 대기
    wait $MONITOR_PID
    MONITOR_EXIT_CODE=$?
    
    # 시뮬레이션 프로세스도 중지
    kill $SIM_PID 2>/dev/null
    wait $SIM_PID 2>/dev/null
    
    # 모든 노드 중지
    cd "$WS_DIR" && ./stop_all_ros2_nodes.sh > /dev/null 2>&1
    sleep 2
    
    if [ $MONITOR_EXIT_CODE -eq 1 ]; then
        echo ""
        echo "❌ 충돌 감지! 시뮬레이션 중지됨"
        echo "   로그 파일: /tmp/mppi_test_attempt_${ATTEMPT}.log"
        echo ""
        
        # 다음 시도로 진행
        ATTEMPT=$((ATTEMPT + 1))
        
        if [ $ATTEMPT -le $MAX_ATTEMPTS ]; then
            echo "5초 후 재시작..."
            sleep 5
        fi
    else
        echo ""
        echo "✅ 충돌 없음! 테스트 성공"
        echo "   로그 파일: /tmp/mppi_test_attempt_${ATTEMPT}.log"
        echo ""
        exit 0
    fi
done

echo ""
echo "============================================================"
echo "최대 재시도 횟수 도달. 테스트 종료"
echo "============================================================"
exit 1
