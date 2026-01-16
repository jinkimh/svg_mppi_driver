#!/bin/bash
# Regression test script for SVG MPPI simulation
# This script verifies that all components are running correctly

set -e

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# Configuration
TEST_TIMEOUT=45  # seconds to wait for system to stabilize
CHECK_INTERVAL=5  # seconds between checks
MIN_NODES=10  # minimum number of nodes expected
MIN_TOPICS=15  # minimum number of topics expected

# Source ROS 2 environment
source /opt/ros/humble/setup.bash
if [ -f install/setup.bash ]; then
    source install/setup.bash
fi

echo "=========================================="
echo "SVG MPPI Simulation Regression Test"
echo "=========================================="
echo ""

# Function to check if a condition is met
check_condition() {
    local description=$1
    local command=$2
    local expected=$3
    
    echo -n "Checking $description... "
    if eval "$command" | grep -q "$expected"; then
        echo -e "${GREEN}✓${NC}"
        return 0
    else
        echo -e "${RED}✗${NC}"
        return 1
    fi
}

# Function to check if a topic exists
check_topic() {
    local topic=$1
    local description=$2
    
    echo -n "Checking topic $topic ($description)... "
    if timeout 1 ros2 topic info $topic > /dev/null 2>&1; then
        local pub_count=$(timeout 1 ros2 topic info $topic 2>&1 | grep "Publisher count" | awk '{print $3}')
        if [ "$pub_count" -gt 0 ]; then
            echo -e "${GREEN}✓${NC} (Publisher: $pub_count)"
            return 0
        else
            echo -e "${YELLOW}⚠${NC} (No publisher)"
            return 1
        fi
    else
        echo -e "${RED}✗${NC} (Topic not found)"
        return 1
    fi
}

# Test 1: Build check
echo "Test 1: Build check"
echo "----------------------------------------"
if [ ! -d "install" ]; then
    echo -e "${RED}✗ Install directory not found. Please build first.${NC}"
    exit 1
fi
echo -e "${GREEN}✓ Build check passed${NC}"
echo ""

# Test 2: Launch system and wait for stabilization
echo "Test 2: Launch system and wait for stabilization"
echo "----------------------------------------"
echo "Launching system bringup (this may take a while)..."
ros2 launch system_bringup simulation_bringup.launch.py use_rviz:=false > /tmp/regression_test_launch.log 2>&1 &
LAUNCH_PID=$!

echo "Waiting $TEST_TIMEOUT seconds for system to stabilize..."
sleep $TEST_TIMEOUT
echo -e "${GREEN}✓ System launched${NC}"
echo ""

# Test 3: Check node count
echo "Test 3: Check node count"
echo "----------------------------------------"
NODE_COUNT=$(ros2 node list 2>/dev/null | wc -l)
echo "Found $NODE_COUNT nodes (minimum expected: $MIN_NODES)"
if [ "$NODE_COUNT" -ge "$MIN_NODES" ]; then
    echo -e "${GREEN}✓ Node count check passed${NC}"
else
    echo -e "${YELLOW}⚠ Node count is lower than expected${NC}"
fi
echo ""

# Test 4: Check essential nodes
echo "Test 4: Check essential nodes"
echo "----------------------------------------"
ESSENTIAL_NODES=(
    "/gym_bridge"
    "/map_server"
    "/local_costmap_generator"
    "/reference_waypoint_loader"
    "/reference_sdf_generator"
    "/mppi_controller"
)

FAILED_NODES=0
for node in "${ESSENTIAL_NODES[@]}"; do
    if ros2 node list 2>/dev/null | grep -q "$node"; then
        echo -e "${GREEN}✓${NC} $node"
    else
        echo -e "${RED}✗${NC} $node"
        FAILED_NODES=$((FAILED_NODES + 1))
    fi
done

if [ $FAILED_NODES -eq 0 ]; then
    echo -e "${GREEN}✓ All essential nodes are running${NC}"
else
    echo -e "${RED}✗ $FAILED_NODES essential node(s) are not running${NC}"
fi
echo ""

# Test 5: Check essential topics
echo "Test 5: Check essential topics"
echo "----------------------------------------"
ESSENTIAL_TOPICS=(
    "/odom"
    "/scan"
    "/map"
    "/drive"
    "/local_costmap"
    "/reference_waypoint"
    "/reference_sdf"
)

FAILED_TOPICS=0
for topic in "${ESSENTIAL_TOPICS[@]}"; do
    if ! check_topic "$topic" ""; then
        FAILED_TOPICS=$((FAILED_TOPICS + 1))
    fi
done

if [ $FAILED_TOPICS -eq 0 ]; then
    echo -e "${GREEN}✓ All essential topics are published${NC}"
else
    echo -e "${RED}✗ $FAILED_TOPICS essential topic(s) are not published${NC}"
fi
echo ""

# Test 6: Check TF tree
echo "Test 6: Check TF tree"
echo "----------------------------------------"
TF_CHECKS=0
if timeout 2 ros2 run tf2_ros tf2_echo map ego_racecar/base_link 2>&1 | grep -q "At time"; then
    echo -e "${GREEN}✓${NC} TF: map → ego_racecar/base_link"
    TF_CHECKS=$((TF_CHECKS + 1))
else
    echo -e "${RED}✗${NC} TF: map → ego_racecar/base_link"
fi

if timeout 2 ros2 run tf2_ros tf2_echo ego_racecar/base_link ego_racecar/laser 2>&1 | grep -q "At time"; then
    echo -e "${GREEN}✓${NC} TF: ego_racecar/base_link → ego_racecar/laser"
    TF_CHECKS=$((TF_CHECKS + 1))
else
    echo -e "${RED}✗${NC} TF: ego_racecar/base_link → ego_racecar/laser"
fi

if [ $TF_CHECKS -eq 2 ]; then
    echo -e "${GREEN}✓ TF tree check passed${NC}"
else
    echo -e "${YELLOW}⚠ Some TF transforms are missing${NC}"
fi
echo ""

# Test 7: Check data flow
echo "Test 7: Check data flow"
echo "----------------------------------------"
DATA_FLOW_CHECKS=0

# Flow 1: Reference waypoint → SDF
if timeout 1 ros2 topic info /reference_waypoint 2>&1 | grep -q "Subscription count: 1"; then
    echo -e "${GREEN}✓${NC} Flow 1: /reference_waypoint has subscriber"
    DATA_FLOW_CHECKS=$((DATA_FLOW_CHECKS + 1))
else
    echo -e "${RED}✗${NC} Flow 1: /reference_waypoint has no subscriber"
fi

# Flow 2: Scan → Costmap
if timeout 1 ros2 topic info /scan 2>&1 | grep -q "Subscription count: 1"; then
    echo -e "${GREEN}✓${NC} Flow 2: /scan has subscriber"
    DATA_FLOW_CHECKS=$((DATA_FLOW_CHECKS + 1))
else
    echo -e "${RED}✗${NC} Flow 2: /scan has no subscriber"
fi

# Flow 3: Odom → MPPI, Drive → Simulator
if timeout 1 ros2 topic info /odom 2>&1 | grep -q "Subscription count: 1"; then
    echo -e "${GREEN}✓${NC} Flow 3: /odom has subscriber"
    DATA_FLOW_CHECKS=$((DATA_FLOW_CHECKS + 1))
else
    echo -e "${RED}✗${NC} Flow 3: /odom has no subscriber"
fi

if [ $DATA_FLOW_CHECKS -eq 3 ]; then
    echo -e "${GREEN}✓ Data flow check passed${NC}"
else
    echo -e "${YELLOW}⚠ Some data flows are incomplete${NC}"
fi
echo ""

# Test 8: Check for errors in launch log
echo "Test 8: Check for errors in launch log"
echo "----------------------------------------"
ERROR_COUNT=$(grep -iE "ERROR|FATAL|failed|died" /tmp/regression_test_launch.log 2>/dev/null | wc -l || echo "0")
if [ "$ERROR_COUNT" -eq 0 ]; then
    echo -e "${GREEN}✓ No errors found in launch log${NC}"
else
    echo -e "${YELLOW}⚠ Found $ERROR_COUNT error(s) in launch log${NC}"
    echo "Last 10 error lines:"
    grep -iE "ERROR|FATAL|failed|died" /tmp/regression_test_launch.log 2>/dev/null | tail -10 || true
fi
echo ""

# Summary
echo "=========================================="
echo "Regression Test Summary"
echo "=========================================="
TOTAL_TESTS=8
PASSED_TESTS=0

if [ "$NODE_COUNT" -ge "$MIN_NODES" ]; then PASSED_TESTS=$((PASSED_TESTS + 1)); fi
if [ $FAILED_NODES -eq 0 ]; then PASSED_TESTS=$((PASSED_TESTS + 1)); fi
if [ $FAILED_TOPICS -eq 0 ]; then PASSED_TESTS=$((PASSED_TESTS + 1)); fi
if [ $TF_CHECKS -eq 2 ]; then PASSED_TESTS=$((PASSED_TESTS + 1)); fi
if [ $DATA_FLOW_CHECKS -eq 3 ]; then PASSED_TESTS=$((PASSED_TESTS + 1)); fi
if [ "$ERROR_COUNT" -eq 0 ]; then PASSED_TESTS=$((PASSED_TESTS + 1)); fi

echo "Tests passed: $PASSED_TESTS / $TOTAL_TESTS"
echo ""

if [ $PASSED_TESTS -eq $TOTAL_TESTS ]; then
    echo -e "${GREEN}✓ All regression tests passed!${NC}"
    EXIT_CODE=0
else
    echo -e "${YELLOW}⚠ Some tests failed. Please check the output above.${NC}"
    EXIT_CODE=1
fi

# Cleanup
echo ""
echo "Cleaning up..."
kill $LAUNCH_PID 2>/dev/null || true
pkill -f "gym_bridge|map_server|local_costmap|reference|mppi" 2>/dev/null || true
sleep 2

echo "Regression test completed."
exit $EXIT_CODE
