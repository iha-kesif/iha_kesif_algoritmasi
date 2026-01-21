#!/usr/bin/env bash
# install_ardupilot_gazebo_plugin.sh
# Build and install ArduPilot Gazebo plugin for Gazebo Sim (Harmonic/Jetty)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(dirname "${SCRIPT_DIR}")"
BUILD_DIR="${WORKSPACE_ROOT}/build/ardupilot_gazebo"

echo "[install_ardupilot_gazebo_plugin] Installing ArduPilot Gazebo plugin..."
echo "[install_ardupilot_gazebo_plugin] Build directory: ${BUILD_DIR}"

# Check if already cloned
if [ -d "${BUILD_DIR}" ]; then
  echo "[install_ardupilot_gazebo_plugin] Repository already exists. Pulling latest changes..."
  cd "${BUILD_DIR}"
  git pull
else
  echo "[install_ardupilot_gazebo_plugin] Cloning ardupilot_gazebo repository..."
  mkdir -p "$(dirname "${BUILD_DIR}")"
  git clone https://github.com/ArduPilot/ardupilot_gazebo.git "${BUILD_DIR}"
  cd "${BUILD_DIR}"
fi

# Check for required dependencies
echo "[install_ardupilot_gazebo_plugin] Checking dependencies..."
MISSING_DEPS=()

if ! command -v cmake &> /dev/null; then
  MISSING_DEPS+=("cmake")
fi

if ! dpkg -l | grep -q "libgz-sim8-dev"; then
  MISSING_DEPS+=("libgz-sim8-dev")
fi

if ! dpkg -l | grep -q "rapidjson-dev"; then
  MISSING_DEPS+=("rapidjson-dev")
fi

if [ ${#MISSING_DEPS[@]} -gt 0 ]; then
  echo "[install_ardupilot_gazebo_plugin] Missing dependencies: ${MISSING_DEPS[*]}"
  echo "[install_ardupilot_gazebo_plugin] Installing via apt..."
  sudo apt update
  sudo apt install -y "${MISSING_DEPS[@]}"
fi

# Build
echo "[install_ardupilot_gazebo_plugin] Building plugin..."
mkdir -p build_plugin
cd build_plugin

cmake .. \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DCMAKE_INSTALL_PREFIX=/usr/local

make -j$(nproc)

# Install
echo "[install_ardupilot_gazebo_plugin] Installing plugin (requires sudo)..."
sudo make install

# Update ldconfig
echo "[install_ardupilot_gazebo_plugin] Updating library cache..."
sudo ldconfig

# Verify installation - check multiple possible locations
PLUGIN_FOUND=false
PLUGIN_PATHS=(
  "/usr/local/lib/ardupilot_gazebo/libArduPilotPlugin.so"
  "/usr/local/lib/gz-sim-8/plugins/libArduPilotPlugin.so"
  "/usr/lib/gz-sim-8/plugins/libArduPilotPlugin.so"
)

for PLUGIN_SO in "${PLUGIN_PATHS[@]}"; do
  if [ -f "${PLUGIN_SO}" ]; then
    echo "[install_ardupilot_gazebo_plugin] ✓ Plugin found at: ${PLUGIN_SO}"
    PLUGIN_FOUND=true
    PLUGIN_DIR="$(dirname "${PLUGIN_SO}")"
    break
  fi
done

if [ "${PLUGIN_FOUND}" = false ]; then
  echo "[install_ardupilot_gazebo_plugin] ✗ Plugin installation failed. Expected file not found in any location." >&2
  exit 1
fi

# Set environment variable for Gazebo to find the plugin
echo ""
echo "[install_ardupilot_gazebo_plugin] Add this to your ~/.zshrc or run it before launching:"
echo "export GZ_SIM_SYSTEM_PLUGIN_PATH=${PLUGIN_DIR}:\$GZ_SIM_SYSTEM_PLUGIN_PATH"
echo ""
echo "[install_ardupilot_gazebo_plugin] Installation complete!"
echo "[install_ardupilot_gazebo_plugin] You can now uncomment the ArduPilot plugin block in fixed_wing_uav.sdf"
