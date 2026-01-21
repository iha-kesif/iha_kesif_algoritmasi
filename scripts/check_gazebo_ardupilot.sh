#!/usr/bin/env bash
# check_gazebo_ardupilot.sh
# Quick diagnostic to verify ArduPilot plugin is loaded in Gazebo

set -euo pipefail

echo "=================================="
echo "GAZEBO ARDUPILOT PLUGIN DIAGNOSTICS"
echo "=================================="

# Check if Gazebo is running
echo -e "\n[1] Checking if Gazebo is running..."
if pgrep -f "gz sim" > /dev/null; then
    echo "  ✓ Gazebo process found"
    pgrep -af "gz sim"
else
    echo "  ✗ Gazebo is NOT running"
    echo "    Start with: gz sim worlds/runway_world.sdf"
    exit 1
fi

# Check if model is spawned
echo -e "\n[2] Checking if UAV model is spawned..."
if gz model -l 2>/dev/null | grep -q "fixed_wing_uav"; then
    echo "  ✓ Model 'fixed_wing_uav' found in simulation"
else
    echo "  ✗ Model 'fixed_wing_uav' NOT found"
    echo "    Spawn with: python3 scripts/spawn_model.py"
    exit 1
fi

# Check environment variable
echo -e "\n[3] Checking GZ_SIM_SYSTEM_PLUGIN_PATH..."
if [ -z "${GZ_SIM_SYSTEM_PLUGIN_PATH:-}" ]; then
    echo "  ⚠ GZ_SIM_SYSTEM_PLUGIN_PATH not set"
else
    echo "  ✓ GZ_SIM_SYSTEM_PLUGIN_PATH = $GZ_SIM_SYSTEM_PLUGIN_PATH"
fi

# Check if plugin library exists
echo -e "\n[4] Checking ArduPilot plugin library..."
PLUGIN_PATHS=(
    "/usr/local/lib/ardupilot_gazebo/libArduPilotPlugin.so"
    "/usr/local/lib/gz-sim-8/plugins/libArduPilotPlugin.so"
)

FOUND=false
for path in "${PLUGIN_PATHS[@]}"; do
    if [ -f "$path" ]; then
        echo "  ✓ Plugin found: $path"
        FOUND=true
        break
    fi
done

if [ "$FOUND" = false ]; then
    echo "  ✗ ArduPilot plugin library NOT found"
    echo "    Install with: ./scripts/install_ardupilot_gazebo_plugin.sh"
    exit 1
fi

# Check if ports are listening
echo -e "\n[5] Checking UDP ports..."
if netstat -an 2>/dev/null | grep -q ":9002.*LISTEN\|:9002"; then
    echo "  ✓ Port 9002 is active (something is listening)"
    netstat -an | grep ":9002"
else
    echo "  ⚠ Port 9002 not detected (may be normal if plugin not connected)"
fi

if netstat -an 2>/dev/null | grep -q ":9003.*LISTEN\|:9003"; then
    echo "  ✓ Port 9003 is active"
    netstat -an | grep ":9003"
else
    echo "  ⚠ Port 9003 not detected (may be normal if plugin not connected)"
fi

# Check model SDF for plugin configuration
echo -e "\n[6] Checking model SDF for ArduPilot plugin..."
SDF_FILE="worlds/models/fixed_wing_uav.sdf"
if [ -f "$SDF_FILE" ]; then
    if grep -q "ArduPilotPlugin" "$SDF_FILE"; then
        if grep -q "<!--.*ArduPilotPlugin" "$SDF_FILE"; then
            echo "  ⚠ ArduPilot plugin found but COMMENTED OUT in SDF"
            echo "    Uncomment the plugin block in $SDF_FILE"
        else
            echo "  ✓ ArduPilot plugin configured in SDF (not commented)"
            
            # Extract port configuration
            echo -e "\n     Port configuration in SDF:"
            grep -A 2 "fdm_port" "$SDF_FILE" | head -4
        fi
    else
        echo "  ✗ ArduPilot plugin NOT found in SDF"
        echo "    Add plugin configuration to $SDF_FILE"
    fi
else
    echo "  ✗ Model SDF file not found: $SDF_FILE"
fi

echo -e "\n=================================="
echo "DIAGNOSTIC COMPLETE"
echo "=================================="
echo -e "\nNext steps:"
echo "1. If all checks pass, run test: ./scripts/test_gazebo_control.py"
echo "2. Watch Gazebo GUI - you should see control surfaces moving"
echo "3. Check Gazebo terminal for any plugin errors"
