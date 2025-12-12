# Autonomous Campus Mobile Robot

ROS 2 Humble software for an **AgileX Scout Mini** differential-drive robot. The robot localizes on a prebuilt map, plans and drives with Nav2, detects people with YOLOv8, and halts whenever a person enters its forward path. Navigation, the human stop, and teleoperation share one velocity arbiter.

Reference Work: https://github.com/Charlotte-AI-Research/apollo

---

## Highlights

- **Human safety stop:** YOLOv8 detects people on RealSense colour frames. Depth and camera intrinsics give each person's distance and bearing. If a person is within 1.5 m and ±30° of the camera axis, the robot holds still on the highest-priority velocity input until the person has been clear for 2 s.
- **Navigation stack:** AMCL localization on a prebuilt map, Nav2 with a Smac hybrid planner, a regulated pure-pursuit controller, and a behavior-tree navigator. Velocity commands go through `twist_mux`.
- **Hardware driver:** A `ros2_control` `SystemInterface` plugin that talks to the Scout Mini motor controllers over SocketCAN. It handles enable/disable, velocity commands, and status feedback.
- **Arbitration:** `twist_mux` ranks sources as human stop > teleop > navigation > external. Each source has a timeout, so a silent source releases the wheels.

---

## System Architecture

```mermaid
flowchart LR
    subgraph Sensors
        RS[RealSense D4xx<br/>colour + aligned depth]
        LI[RoboSense LiDAR<br/>/rslidar_points]
    end

    subgraph Perception
        DET[detection_node<br/>YOLOv8 · person]
        STOP[human_stop<br/>corridor check + hold]
    end

    subgraph Navigation
        LOC[map_server + AMCL]
        NAV[Nav2<br/>planner · controller · BT]
    end

    MUX{{twist_mux}}
    BASE[scout_mini_base<br/>ros2_control diff drive]
    HW[scout_mini_hardware<br/>SocketCAN]
    ROBOT((Scout Mini))

    RS -->|image_raw| DET
    DET -->|detected_objects| STOP
    RS -->|aligned depth + camera_info| STOP
    LI -->|pointcloud → scan| LOC
    LOC -->|map→odom TF| NAV
    NAV -->|navigation/cmd_vel| MUX
    STOP -->|safety/cmd_vel| MUX
    MUX -->|cmd_vel_unstamped| BASE
    BASE --> HW --> ROBOT
```

### Velocity priority (`scout_mini_base/config/scout_mini.yaml`)

| Source | Topic | Priority | Timeout |
|---|---|---|---|
| Human stop | `safety/cmd_vel` | 200 | 0.5 s |
| Teleop | `teleop/cmd_vel` | 100 | 0.5 s |
| Navigation | `navigation/cmd_vel` | 50 | 0.5 s |
| External | `cmd_vel` | 10 | 0.5 s |
| Software run-stop | `software_runstop` (lock) | 150 | — |

The human stop publishes only while it is holding the robot. Otherwise it stays silent, so navigation
and teleoperation keep control.

---

## Human Stop

`scout_mini_perception/safety_logic.py` holds the decision logic and `human_stop_node.py` wires it to ROS.

For each detected person:

1. **Bearing:** `atan2(c_x − u, f_x)` from the bounding-box centre `u` and the camera intrinsics.
2. **Distance:** the median of valid depth pixels in the central 50 % of the box, limited to 0.3–5.0 m.
   If no valid depth exists, the distance is treated as unknown.
3. **Zone:** the person is in the zone if `|bearing| ≤ 30°` and the distance is ≤ 1.5 m. An unknown
   distance inside the corridor also counts as in the zone, so the robot fails safe.

The stop latches when a person is in the zone. It releases 2.0 s after the last sighting in the zone.
While latched, the node publishes zero velocity at 20 Hz on `safety/cmd_vel`.

All thresholds live in `scout_mini_perception/config/perception_params.yaml`.

---

## Packages

| Package | Type | Purpose |
|---|---|---|
| `scout_mini_msgs` | ament_cmake | Driver state, motor state, and light command messages |
| `scout_mini_hardware` | ament_cmake | `ros2_control` hardware interface for the Scout Mini over CAN |
| `scout_mini_base` | ament_cmake | Controller manager, diff-drive controller, `twist_mux` config and launch |
| `scout_mini_description` | ament_cmake | URDF/xacro model of the Scout Mini and its meshes |
| `scout_mini_localization` | ament_cmake | Prebuilt map, AMCL and map_server launch, LiDAR → scan chain |
| `scout_mini_navigation` | ament_cmake | Nav2 parameters, navigation launch, and top-level `bringup.launch.py` |
| `scout_object_detector` | ament_cmake | `YoloDetection` message and YOLOv8 detection node |
| `scout_mini_perception` | ament_python | Human stop node, its decision logic, and unit tests |

---

## Topics

| Topic | Type | Producer → Consumer |
|---|---|---|
| `/camera/color/image_raw` | `sensor_msgs/Image` | RealSense → detector |
| `/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` (16UC1, mm) | RealSense → human stop |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | RealSense → human stop |
| `detected_objects` | `scout_object_detector/YoloDetection` | detector → human stop |
| `safety/cmd_vel` | `geometry_msgs/Twist` | human stop → twist_mux |
| `navigation/cmd_vel` | `geometry_msgs/Twist` | Nav2 → twist_mux |
| `/rslidar_points` | `sensor_msgs/PointCloud2` | RoboSense driver → pointcloud_to_laserscan |
| `/scan` | `sensor_msgs/LaserScan` | pointcloud_to_laserscan → AMCL, Nav2 costmaps |

Check the camera topic names with `ros2 topic list` on the robot. The RealSense wrapper's namespace
defaults differ between releases.

---

## Repository Layout

```
.
├── Dockerfile                     # ROS 2 Humble + Nav2 + YOLO dependencies
├── docker-compose.yml             # Container with X11, USB and /dev passthrough
├── .devcontainer/                 # VS Code dev container
└── src/                           # colcon workspace source (mounted at /apollo_ws/src)
    ├── scout_mini_base/
    ├── scout_mini_description/
    ├── scout_mini_hardware/
    ├── scout_mini_localization/
    ├── scout_mini_msgs/
    ├── scout_mini_navigation/
    ├── scout_mini_perception/
    └── scout_object_detector/
```

---

## Getting Started

### Requirements

- Ubuntu 22.04 with ROS 2 Humble, or the provided Docker image
- AgileX Scout Mini with a CAN (SocketCAN) interface
- RoboSense LiDAR (RSHELIOS-16P configuration assumed)
- Intel RealSense D4xx camera
- NVIDIA GPU recommended for YOLO inference. CPU works, at a lower frame rate.

### 1. Start the container

```bash
docker compose up -d --build
docker exec -it apollo bash
```

### 2. Install the external LiDAR driver

[`rslidar_sdk`](https://github.com/RoboSense-LiDAR/rslidar_sdk) is not in apt. Clone it into the
workspace and use the branch that matches ROS 2 Humble:

```bash
cd /apollo_ws/src
git clone https://github.com/RoboSense-LiDAR/rslidar_sdk.git
```

### 3. Build

```bash
cd /apollo_ws
colcon build --symlink-install
source install/setup.bash
```

### 4. Bring up the stack

```bash
# Full stack: base, navigation, perception (camera included)
ros2 launch scout_mini_navigation bringup.launch.py

# Without the camera-based human stop
ros2 launch scout_mini_navigation bringup.launch.py enable_perception:=false

# Navigation only, on a running base
ros2 launch scout_mini_navigation nav2.launch.py
```

Set the initial pose with the RViz **2D Pose Estimate** tool, then send a goal with the Nav2 goal tool.

YOLO weights (`yolov8n.pt`) are downloaded by Ultralytics on first run, so the first launch needs internet access.

---

## Known Limitations

- **Not a certified safety system.** The camera stop complements the LiDAR-based costmap. It does not replace an emergency stop or a safety-rated scanner.
- **Stale perception.** If the camera or detector stops publishing, the stop releases after 2 s. 
- **Field of view.** The stop only sees people inside the camera's ±30° corridor. People beside or behind the robot are handled only by the LiDAR costmap.
- **Latency.** Detection plus depth adds delay. The stop threshold leaves margin, but the robot's speed needs to stay low near people.
- **Depth is not time-synchronized with detections.** The node uses the most recent depth frame.
- **Map is static.** AMCL localizes against `scout_mini_localization/maps/4th_floor.pgm`.

---

## References

- [Nav2 documentation](https://docs.nav2.org/) and [navigation2 repository](https://github.com/ros-navigation/navigation2)
- [Intel RealSense ROS 2 wrapper](https://github.com/intelrealsense/realsense-ros), including the aligned-depth setup in its [ROS 2 docs](https://dev.intelrealsense.com/docs/ros2-wrapper)
- [pointcloud_to_laserscan](https://docs.ros.org/en/rolling/p/pointcloud_to_laserscan/)
- [Ultralytics YOLOv8](https://docs.ultralytics.com/)

## License

MIT. See [LICENSE](LICENSE). Packages carry their own license in `package.xml`. `scout_mini_hardware` is
Apache-2.0, with its upstream copyright notice kept in the sources.
