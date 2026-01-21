#!/bin/bash
# Test MAVROS2 service availability and names

echo "======================================"
echo "MAVROS2 Service Availability Test"
echo "======================================"
echo ""

echo "1. Checking MAVROS state topic..."
echo "   (Should show connected: true if working)"
timeout 2 ros2 topic echo /mavros/state --once 2>/dev/null
if [ $? -eq 0 ]; then
    echo "   ✅ State topic available"
else
    echo "   ❌ State topic not available"
fi
echo ""

echo "2. Checking arming service..."
ros2 service list | grep -q "/mavros/mavros/arming"
if [ $? -eq 0 ]; then
    echo "   ✅ Arming service available: /mavros/mavros/arming"
else
    echo "   ❌ Arming service NOT found"
fi
echo ""

echo "3. Checking set_mode service..."
ros2 service list | grep -q "/mavros/set_mode"
if [ $? -eq 0 ]; then
    echo "   ✅ Set mode service available: /mavros/set_mode"
else
    echo "   ❌ Set mode service NOT found"
fi
echo ""

echo "4. Checking takeoff service..."
ros2 service list | grep -q "/mavros/mavros/takeoff"
if [ $? -eq 0 ]; then
    echo "   ✅ Takeoff service available: /mavros/mavros/takeoff"
else
    echo "   ❌ Takeoff service NOT found"
fi
echo ""

echo "5. All MAVROS services:"
echo "   (These are the available command services)"
ros2 service list | grep mavros | grep -E "(arming|mode|takeoff)" | sort
echo ""

echo "======================================"
echo "Test Complete"
echo "======================================"
