Map Interface (UAV Discovery)
================================

This small package provides a web-based map UI (Leaflet) and a ROS2 node that serves the UI and relays detection messages via WebSockets.

Files added:
- `map_server.py` : rclpy node that runs an aiohttp web server and broadcasts detection messages from the `uav/detections` topic to connected websockets.
- `detector_stub.py` : small test node that periodically publishes fake detection JSON messages to `uav/detections`.
- `web/` : static web assets (index.html, main.js, style.css) using Leaflet and OpenStreetMap tiles.
- `launch/map_interface_launch.py` : simple ROS2 launch file to run both nodes.

Quick start (assuming ROS 2 is installed and sourced):

1. Install Python deps for the package (aiohttp):

```bash
# from workspace root
python3 -m pip install -r <(echo "aiohttp") --user
```

2. Build the workspace and source the install (typical colcon steps):

```bash
colcon build --packages-select map_interface
source install/setup.bash
```

3. Run the launch file:

```bash
ros2 launch map_interface map_interface_launch.py
```

4. Open your browser to http://localhost:8080 to see the map. The `detector_stub` node will publish sample detections every ~5s which should appear as markers.

Notes / Next steps:
- Replace `detector_stub` with your camera/detection pipeline node which publishes JSON messages containing at least `lat` and `lon` fields.
- You can adapt `main.js` to request Google Maps tiles or use an API key—Leaflet defaults to OpenStreetMap (no key required).
- For production or distributed setups, consider using `rosbridge` or a secured WebSocket proxy.
