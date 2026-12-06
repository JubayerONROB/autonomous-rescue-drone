# Autonomous Rescue Drone – ROS-style Web Simulator

A browser simulator for the flood search-and-rescue quadcopter from
[JubayerONROB/autonomous-rescue-drone](https://github.com/JubayerONROB/autonomous-rescue-drone).
The defaults match that hardware: Pixhawk + Raspberry Pi 4B, Pi Camera v2, YOLOv8n at about 5 FPS, LiPo quad.

The drone flies a lawnmower search over a flooded village. While it flies it meets real problems such as wind gusts,
GPS loss, motor failure, sagging batteries, unmapped obstacles, rain, fog and radio loss.
It has to **detect each problem from its own sensors and decide what to do**.
Every drone parameter can be changed live in the left panel.

## Run

```bash
npm install
npm run dev        # http://localhost:5173
npm test           # headless scenario tests (no browser)
npm run build      # static build in dist/
```

## HUD 3D widgets

- **3D wind**: a weather vane around a mini drone that turns and tilts like the real one. The blue arrow is the true 3D wind, including up/downdraft; it turns amber above 75% of the wind limit and red above the limit. The orange arrow is the drone's own drag-model estimate. Air particles stream with the wind.
- **3D battery**: one cylinder per LiPo cell. Fill height shows state of charge and colour shows the loaded cell voltage (green → amber → red). The orange **RTL** plane is the charge level at which energy-to-home plus reserve runs out, so the drone turns home when the fill drops to it. The red **CUT** plane is where voltage sag would hit the critical cell voltage. A damaged cell sits lower and redder. Yellow particles show current draw.

## How it is built (ROS 2 architecture in the browser)

Everything is a node that talks only through typed topics. The nodes run on a small in-browser
middleware (`src/ros/rosCore.js`) with simulated time, timers, a parameter server, `/rosout`, and
introspection (topic Hz, `ros2 topic echo`, rqt_graph in the **ROS graph** tab).

| Node | Role | Key topics |
|---|---|---|
| `gazebo_sim` | Truth physics at 100 Hz: thrust vector, drag + wind, momentum-theory power, LiPo model; sensor plugins | pub `/drone/imu`, `/drone/gps/fix`, `/drone/baro`, `/drone/scan`, `/drone/esc_telemetry`, `/drone/battery`, `/camera/image_meta` |
| `state_estimator` | Per-axis Kalman filter for position, velocity and accelerometer bias. GPS innovation gating, dead-reckoning, optical flow, GSF-style compass check | `/drone/odom_est` |
| `flight_controller` | Cascaded position→velocity PID→thrust vector, tilt/thrust limits, land detector, wind estimator | `/fc/setpoint` → `/drone/actuator_cmd` |
| `obstacle_avoidance` | VFH-style detours from LiDAR; no-fly zones act as virtual obstacles | `/avoid/cmd` |
| `yolo_detector` + `survivor_tracker` | YOLOv8n emulator (pixels on target, light, rain, blur, fog, occlusion, look-alike clutter), elevation-model geo-location, centroid tracker | `/perception/detections`, `/rescue/candidates` |
| `battery_monitor` | Energy-to-home prediction with headwind and online pack-resistance estimation | `/battery/estimate` |
| `health_monitor` | ESC RPM vs command → motor health | `/diagnostics` |
| `telemetry_link` | 915 MHz link model, store-and-forward of geo-tags | `/telemetry/link_status`, `/gcs/inbox` |
| `mission_planner` | Lawnmower lanes sized from the camera footprint and overlap | `/mission/waypoints` |
| `mission_executive` | State machine plus failsafe arbitration. Writes every decision as *problem → action* | `/mission/events`, `/rescue/survivors` |

The autonomy nodes never read the simulator's hidden fault state. A motor failure is found only from ESC
telemetry, and a GPS glitch only from the filter's innovation gate.

## Real-life problems and how the drone responds

| Problem | How it is detected | Decision |
|---|---|---|
| Microburst / gust | Tilt saturation, ground-speed stall, wind estimate | Descend into weaker wind (shear), RTL above the wind limit, divert to a dry site |
| GPS loss | No fix | Hold on dead-reckoning → wait for the timeout → hop to dry ground and land. Over water: climb and wait while battery allows, then best-effort DR flight to dry land. With optical flow: RTL on flow |
| GPS multipath jump | Kalman innovation gate | Reject the jump, limit speed to 2 m/s until the filter re-converges |
| Compass interference | IMU vs GPS acceleration direction disagree | Switch yaw source to the GSF estimator (stops toilet-bowling) |
| Motor degradation | ESC RPM ratio | RTL at 3 m/s, or land nearby if hover margin is too small |
| Motor failure | ESC RPM ≈ 0 | Spinning controlled descent onto the nearest dry ground or flat roof |
| Battery cell damage / cold, aged pack | Voltage sag, energy-to-home check with estimated pack resistance | Smart RTL, or immediate landing below the critical cell voltage. Pre-flight refuses packs that would sag too far |
| Telemetry loss | Link quality | Continue autonomously and queue geo-tags (configurable: RTL or land) |
| Unmapped obstacle (crane) | LiDAR | VFH detour, climbing over canopy; skip waypoint if boxed in |
| Temporary no-fly zone | Geofence update from the GCS | Re-route around it, defer waypoints inside, exit if already inside |
| Bird strike | IMU spike | Stabilise, then check motors |
| Heavy rain / night | Predicted per-pass recall | Adaptive search: choose altitude **and** speed that keep recall ≥ 80% at the best coverage rate. Recommend thermal |
| Lens fogging | Image-quality metric | Lens heater on, hold until clear |
| False positives (barrel, tarp, mannequin) | Close-range verification | Descend, hover, and require persistent high-confidence hits, otherwise reject |

Inject any problem from the **Problems** tab, or enable *Random real-life problems* (Environment group).

## Connecting to real ROS 2

```bash
sudo apt install ros-$ROS_DISTRO-rosbridge-server
ros2 launch rosbridge_server rosbridge_websocket_launch.xml   # ws://localhost:9090
```

Click **Connect ROS** in the web app. Then:

| Simulator topic | ROS 2 topic | Type |
|---|---|---|
| `/drone/odom_est` | `/sim/drone/pose` | `geometry_msgs/msg/PoseStamped` |
| `/drone/gps/fix` | `/sim/drone/gps/fix` | `sensor_msgs/msg/NavSatFix` |
| `/drone/battery` | `/sim/drone/battery` | `sensor_msgs/msg/BatteryState` |
| `/mission/state` | `/sim/mission/state` | `std_msgs/msg/String` (JSON) |
| `/rescue/survivors` | `/sim/rescue/survivors` | `geometry_msgs/msg/PointStamped` |
| ← `/rescue/cmd` | `/rescue/cmd` | `std_msgs/msg/String`: `start`, `hold`, `resume`, `rtl`, `land` |

`ros2/rescue_gcs_node.py` is an example rclpy ground-station node that monitors the drone and forces RTL below 25% battery.

## Modelling notes and limits

- Rigid-body translation with a first-order attitude loop: no full 6-DoF rotor dynamics.
- Power comes from momentum theory (figure of merit 0.62, motor efficiency 0.78) plus parasitic drag. The battery is OCV(SoC) + internal resistance with temperature derating.
- YOLO is emulated statistically, not run on pixels. The model depends on pixels on target, so altitude, FOV and image width trade off like the real detector. Repo benchmark: P 0.72 / R 0.65.
- LiDAR is a 2D, 72-beam scan at flight altitude. Towers and cranes are not in the prior canopy/elevation model, so without LiDAR they are a real hazard (the repo lists obstacle sensing as future work).
- Distances are in ENU metres from the home pad. Lat/lon are referenced to the *Home latitude/longitude* parameters (default: Sylhet).
