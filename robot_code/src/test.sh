#!/bin/bash

echo "=========================================="
echo "COMPREHENSIVE ROBOT SYSTEM TEST"
echo "=========================================="

TEST_RESULTS=()

# Function to log test results
log_test() {
    if [ $1 -eq 0 ]; then
        echo "✅ $2"
        TEST_RESULTS+=("✅ $2")
    else
        echo "❌ $2"
        TEST_RESULTS+=("❌ $2")
    fi
}

# Motor movement function
test_movement() {
    LINEAR_SPEED=${1:-0.05}
    ANGULAR_SPEED=${2:-0.0}
    DURATION=${3:-3}
    
    timeout 3 ros2 topic pub /controller/cmd_vel geometry_msgs/msg/Twist "{
      linear: {x: $LINEAR_SPEED, y: 0.0, z: 0.0}, 
      angular: {x: 0.0, y: 0.0, z: $ANGULAR_SPEED}
    }"
    
    
    sleep 3
    
    timeout 3 ros2 topic pub /controller/cmd_vel geometry_msgs/msg/Twist "{
      linear: {x: 0.0, y: 0.0, z: 0.0}, 
      angular: {x: 0.0, y: 0.0, z: 0.0}
    }" 
	
	echo "ending"
    

    ros2 topic pub /ros_robot_controller/set_motor ros_robot_controller_msgs/msg/MotorsState "{
      data: [
        {id: 1, rps: 0.0},
        {id: 2, rps: 0.0}, 
        {id: 3, rps: 0.0},
        {id: 4, rps: 0.0}
      ]
    }" --once
}

# Test 1: IMU Data - IMPROVED VERSION
echo ""
echo "1. TESTING IMU SENSOR..."
echo "   Checking if IMU topic is active..."

# Check if topic exists and has publishers
IMU_INFO=$(ros2 topic info /ros_robot_controller/imu_raw --verbose 2>/dev/null)
if [ $? -eq 0 ]; then
    PUBLISHER_COUNT=$(echo "$IMU_INFO" | grep "Publisher count" | awk '{print $3}')
    if [ "$PUBLISHER_COUNT" -gt 0 ]; then
        echo "   IMU topic is active with $PUBLISHER_COUNT publisher(s)"
        echo "   Testing IMU data flow for 3 seconds..."
        
        # Capture IMU data with timeout
        timeout 3 ros2 topic echo /ros_robot_controller/imu_raw > /tmp/imu_test.txt 2>/dev/null &
        sleep 4
        
        if [ -s /tmp/imu_test.txt ]; then
            LINE_COUNT=$(wc -l < /tmp/imu_test.txt)
            echo "   IMU data flowing - received $LINE_COUNT lines"
            echo "   Sample data:"
            head -5 /tmp/imu_test.txt | while read line; do echo "     $line"; done
            log_test 0 "IMU Sensor - Data flowing ($LINE_COUNT lines)"
        else
            echo "   No IMU data received during test period"
            log_test 1 "IMU Sensor - No data received"
        fi
    else
        echo "   IMU topic exists but has no publishers"
        log_test 1 "IMU Sensor - No publishers"
    fi
else
    echo "   IMU topic not found"
    log_test 1 "IMU Sensor - Topic not found"
fi


# Test 2: Motor Control
echo ""
echo "2. TESTING MOTOR CONTROL..."
echo "   Moving forward at 0.1 m/s for 2 seconds..."
echo "   WARNING: Ensure robot is on jack stand or wheels are elevated!"
test_movement 0.1 0.0 2
echo "   Did the wheels move forward for 2 seconds? (y/n)"
read -r MOTOR_RESPONSE
if [[ $MOTOR_RESPONSE == [Yy]* ]]; then
    log_test 0 "Motor Control - Movement successful"
else
    log_test 1 "Motor Control - Movement failed"
fi

# Test 3: Buzzer
echo ""
echo "3. TESTING BUZZER..."
echo "   Activating buzzer for 1 second..."

ros2 topic pub /ros_robot_controller/set_buzzer ros_robot_controller_msgs/msg/BuzzerState "{freq: 200, on_time: 0.1, off_time: 0.1, repeat: 2}" --once



echo "   Did you hear the buzzer? (y/n)"
read -r BUZZER_RESPONSE
if [[ $BUZZER_RESPONSE == [Yy]* ]]; then
    log_test 0 "Buzzer - Functioning"
else
    log_test 1 "Buzzer - Not functioning"
fi

# Test 4: Battery Monitor
echo ""
echo "4. TESTING BATTERY MONITOR..."
echo "   Reading battery level..."
BATTERY_DATA=$(ros2 topic echo /ros_robot_controller/battery --once 2>/dev/null | grep "data:" | head -1 | awk '{print $2}')
if [ -n "$BATTERY_DATA" ]; then
    echo "   Battery Level: $BATTERY_DATA"
    log_test 0 "Battery Monitor - Data available"
else
    log_test 1 "Battery Monitor - No data"
fi

# Test 5: Joystick Input
echo ""
echo "5. TESTING JOYSTICK INPUT..."
echo "   PLEASE MOVE THE JOYSTICK IN ALL DIRECTIONS"
echo "   - Move left/right sticks"
echo "   - Press some buttons"
echo "   - Do this for 5 seconds"
echo ""
echo "   Starting joystick monitoring for 5 seconds..."
echo "   >>> MOVE JOYSTICK NOW <<<"
timeout 5 ros2 topic echo /joy > /tmp/joystick_test.txt &
sleep 6  # Extra second to ensure capture

if [ -s /tmp/joystick_test.txt ]; then
    JOYSTICK_LINES=$(wc -l < /tmp/joystick_test.txt)
    echo "   Joystick messages received: $JOYSTICK_LINES"
    if [ $JOYSTICK_LINES -gt 5 ]; then
        echo "   Sample joystick data:"
        head -2 /tmp/joystick_test.txt
        log_test 0 "Joystick Input - Working"
    else
        log_test 1 "Joystick Input - Limited data (only $JOYSTICK_LINES lines)"
    fi
else
    log_test 1 "Joystick Input - No data received"
fi

# Final Results
echo ""
echo "=========================================="
echo "TEST RESULTS SUMMARY"
echo "=========================================="

PASSED_TESTS=()
FAILED_TESTS=()

for result in "${TEST_RESULTS[@]}"; do
    if [[ $result == ✅* ]]; then
        PASSED_TESTS+=("$result")
    else
        FAILED_TESTS+=("$result")
    fi
done

echo ""
echo "PASSED TESTS:"
if [ ${#PASSED_TESTS[@]} -eq 0 ]; then
    echo "   None"
else
    for passed in "${PASSED_TESTS[@]}"; do
        echo "   $passed"
    done
fi

echo ""
echo "FAILED TESTS:"
if [ ${#FAILED_TESTS[@]} -eq 0 ]; then
    echo "   None 🎉"
else
    for failed in "${FAILED_TESTS[@]}"; do
        echo "   $failed"
    done
fi

echo ""
echo "DETAILED SUMMARY:"
TOTAL_TESTS=${#TEST_RESULTS[@]}
SUCCESSFUL_TESTS=${#PASSED_TESTS[@]}
SUCCESS_RATE=$((SUCCESSFUL_TESTS * 100 / TOTAL_TESTS))

echo "   Total Tests: $TOTAL_TESTS"
echo "   Passed: $SUCCESSFUL_TESTS"
echo "   Failed: $((TOTAL_TESTS - SUCCESSFUL_TESTS))"
echo "   Success Rate: $SUCCESS_RATE%"

echo ""
if [ $SUCCESS_RATE -eq 100 ]; then
    echo "🎉 EXCELLENT! ALL TESTS PASSED!"
    echo "   System is ready for barebone process."
elif [ $SUCCESS_RATE -ge 80 ]; then
    echo "⚠️  GOOD! MOST TESTS PASSED."
    echo "   System is mostly functional for barebone process."
elif [ $SUCCESS_RATE -ge 60 ]; then
    echo "⚠️  FAIR! SOME TESTS FAILED."
    echo "   Check failed components before barebone process."
else
    echo "❌ POOR! MULTIPLE TESTS FAILED."
    echo "   System needs attention before barebone process."
fi

echo "=========================================="

# Cleanup
rm -f /tmp/imu_test.txt /tmp/joystick_test.txt
