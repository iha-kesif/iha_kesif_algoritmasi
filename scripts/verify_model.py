#!/usr/bin/env python3
"""
Verify that the fixed_wing_uav.sdf model is correctly configured
Checks for required links and joints referenced by ArduPilot plugin
"""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path


def check_xml_valid(sdf_path):
    """Check if XML is valid"""
    try:
        ET.parse(sdf_path)
        print("✓ XML syntax is valid")
        return True
    except ET.ParseError as e:
        print(f"✗ XML syntax error: {e}")
        return False


def check_required_elements(sdf_path):
    """Check if all required links and joints exist"""
    tree = ET.parse(sdf_path)
    root = tree.getroot()
    
    # Required joints referenced in ArduPilot plugin
    required_joints = [
        'propeller_joint',
        'aileron_left_joint',
        'aileron_right_joint',
        'elevator_joint',
        'rudder_joint'
    ]
    
    # Required links that joints connect to
    required_links = [
        'base_link',
        'propeller',
        'aileron_left',
        'aileron_right',
        'elevator',
        'rudder'
    ]
    
    # Find all joints in the model
    found_joints = []
    for joint in root.iter('joint'):
        name = joint.get('name')
        if name:
            found_joints.append(name)
    
    # Find all links in the model
    found_links = []
    for link in root.iter('link'):
        name = link.get('name')
        if name:
            found_links.append(name)
    
    # Check joints
    print("\nChecking required joints:")
    all_joints_ok = True
    for joint_name in required_joints:
        if joint_name in found_joints:
            print(f"  ✓ {joint_name}")
        else:
            print(f"  ✗ {joint_name} - MISSING!")
            all_joints_ok = False
    
    # Check links
    print("\nChecking required links:")
    all_links_ok = True
    for link_name in required_links:
        if link_name in found_links:
            print(f"  ✓ {link_name}")
        else:
            print(f"  ✗ {link_name} - MISSING!")
            all_links_ok = False
    
    return all_joints_ok and all_links_ok


def check_ardupilot_plugin(sdf_path):
    """Check if ArduPilot plugin is configured"""
    tree = ET.parse(sdf_path)
    root = tree.getroot()
    
    # Look for ArduPilot plugin
    for plugin in root.iter('plugin'):
        filename = plugin.get('filename')
        if filename and 'ArduPilot' in filename:
            print("\n✓ ArduPilot plugin is configured")
            
            # Check control channels reference correct joints
            channels_ok = True
            for control in plugin.iter('control'):
                channel = control.get('channel')
                joint_elem = control.find('jointName')
                if joint_elem is not None:
                    joint_name = joint_elem.text
                    print(f"  Channel {channel} -> {joint_name}")
            
            return True
    
    print("\n✗ ArduPilot plugin not found")
    return False


def check_sensors(sdf_path):
    """Check if required sensors are present"""
    tree = ET.parse(sdf_path)
    root = tree.getroot()
    
    required_sensors = ['camera', 'imu_sensor', 'gps', 'air_speed']
    found_sensors = []
    
    for sensor in root.iter('sensor'):
        name = sensor.get('name')
        if name:
            found_sensors.append(name)
    
    print("\nChecking sensors:")
    all_sensors_ok = True
    for sensor_name in required_sensors:
        if sensor_name in found_sensors:
            print(f"  ✓ {sensor_name}")
        else:
            print(f"  ⚠ {sensor_name} - Missing (may affect functionality)")
            all_sensors_ok = False
    
    return all_sensors_ok


def main():
    # Determine model path
    script_dir = Path(__file__).parent
    ws_dir = script_dir.parent if script_dir.name == 'scripts' else script_dir
    model_path = ws_dir / 'worlds' / 'models' / 'fixed_wing_uav.sdf'
    
    if not model_path.exists():
        print(f"✗ Model file not found: {model_path}")
        print("\nPlease run this script from the workspace root or scripts directory.")
        return 1
    
    print(f"Verifying model: {model_path}")
    print("=" * 60)
    
    # Run all checks
    xml_ok = check_xml_valid(model_path)
    if not xml_ok:
        print("\n❌ FAILED: Fix XML syntax errors first")
        return 1
    
    elements_ok = check_required_elements(model_path)
    plugin_ok = check_ardupilot_plugin(model_path)
    sensors_ok = check_sensors(model_path)
    
    print("\n" + "=" * 60)
    
    if elements_ok and plugin_ok:
        print("✅ SUCCESS: Model is correctly configured!")
        print("\nThe UAV should now spawn in Gazebo simulation.")
        print("Run: ros2 launch launch/test_basic.launch.py")
        return 0
    else:
        print("❌ FAILED: Model has configuration issues")
        print("\nThe UAV may not spawn or ArduPilot may fail to initialize.")
        print("Please fix the missing elements above.")
        return 1


if __name__ == '__main__':
    sys.exit(main())
