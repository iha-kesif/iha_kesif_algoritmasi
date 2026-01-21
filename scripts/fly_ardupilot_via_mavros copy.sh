#!/usr/bin/env bash
# fly_ardupilot_via_mavros.sh
# Usage: ./fly_ardupilot_via_mavros.sh [MODE] [THROTTLE]
# Default MODE=FBWA (fixed-wing auto), THROTTLE=1600 (pwm)
MODE=${1:-FBWA}
THROTTLE=${2:-1600}
RC_CH3=${THROTTLE}
# channels array: [roll, pitch, throttle, yaw, ch5, ch6, ch7, ch8]
RC_CHANNELS=(1500 1500 ${RC_CH3} 1500 0 0 0 0)

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Optionally source workspace setup if present
if [ -f "${SCRIPT_DIR}/../install/setup.zsh" ]; then
  # shellcheck disable=SC1090
  source "${SCRIPT_DIR}/../install/setup.zsh"
fi

echo "[fly_ardupilot] waiting for MAVROS services/topics..."
# wait for set_mode service to appear
for i in {1..30}; do
  if ros2 service list | grep -q "/mavros/set_mode"; then
    echo "[fly_ardupilot] MAVROS services available"
    break
  fi
  echo -n "."
  sleep 1
done

if ! ros2 service list | grep -q "/mavros/set_mode"; then
  echo "\n[fly_ardupilot] timeout waiting for MAVROS. Make sure MAVROS is running and connected to SITL." >&2
  exit 1
fi

# set mode
echo "[fly_ardupilot] setting mode to ${MODE}"
if ! ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: '${MODE}'}"; then
  echo "[fly_ardupilot] failed to call set_mode service" >&2
  exit 1
fi

sleep 0.5

# arm
echo "[fly_ardupilot] arming vehicle"
if ! ros2 service call /mavros/mavros/arming mavros_msgs/srv/CommandBool "{value: true}"; then
  echo "[fly_ardupilot] arming failed" >&2
  exit 1
fi

sleep 0.5

# publish one-off RC override to set throttle
echo "[fly_ardupilot] publishing RC override (throttle=${RC_CH3})"
# Build channels array string for ros2 topic pub
CHAN_STR=""
for ch in "${RC_CHANNELS[@]}"; do
  if [ -n "${CHAN_STR}" ]; then
    CHAN_STR+=", "
  fi
  CHAN_STR+="${ch}"
done

MSG="{channels: [${CHAN_STR}]}"

# publish once
if ! ros2 topic pub --once /mavros/rc/override mavros_msgs/msg/OverrideRCIn "${MSG}"; then
  echo "[fly_ardupilot] failed to publish RC override" >&2
  exit 1
fi

echo "[fly_ardupilot] done. Vehicle should be armed and throttle applied. Monitor /mavros/state and /mavros/rc/override."