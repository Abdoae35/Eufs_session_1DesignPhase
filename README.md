# EUFS Sim2 — Validation & Testing Logs

Centralized documentation, validation reports, empirical telemetry data, Foxglove plots, and ROS 2 scripts for evaluating **EUFS Sim2** against the **Plan v2** criteria.

## Environment

| Property | Value |
|---|---|
| **Simulator** | EUFS Sim2 |
| **Runtime** | Docker (`aa1db3748bac`) |
| **Middleware** | ROS 2 Humble |
| **Recording & Plotting** | `ros2 bag` (`MCAP` + `--use-sim-time`) & Foxglove Studio (macOS) |

---

## Task Breakdown & Progress

| Task | Title | Est. Time | Logged Time | Status | Key Deliverables |
|---|---|---:|---:|---|---|
| **Task 1** | [ROS 2 Connection and Car Interface Validation](./tasks/task-01-ros2-interface-validation.md) | ~1.5 h | TBD | **Completed** | Topic/service discovery, ~20 Hz checks, Ackermann control, AS state machine, EBS & reset |
| **Task 2** | [Recording Setup (MCAP) and Foxglove Plotting](./tasks/task-02-recording-and-plotting.md) | ~1.0 h | TBD | **Completed** | [`scripts/record_bag.sh`](./scripts/record_bag.sh), MCAP + `--use-sim-time` setup, Foxglove Speed & Steering plots |
| **Task 3** | [Models, Sensors, and Noise Evaluation](./tasks/task-03-models-sensors-and-noise.md) | ~1.5 h | TBD | **Completed** | 6-subsystem code inventory, `DynamicBicycle` preset comparison, `cone_fusion` FOV proof, ZED2i impact |
| **Task 4** | Vehicle Dynamics | ~1.5 h | — | Pending | 75 m straight-line accel & 10 m/s step steer across vehicle models (speed, yaw rate, lateral accel) |
| **Task 5** | Formula Student Events | ~1.5 h | — | Pending | Acceleration, Skidpad, Autocross, Trackdrive with built-in controller (lap time, cones hit, finish) |
| **Task 6** | Batch Running and Repeatability | ~0.5 h | — | Pending | Headless script execution, real-time factor (>1x check), fixed-seed 5-run lap-time spread |
| **Task 7** | Final Write-Up and Plan v2 Scores | ~0.5 h | — | Pending | Summary metrics/plots, 0–10 scores for all 8 Plan v2 criteria with 1-line evidence, total hours |

---

## Essential Docker & ROS 2 Setup Cheatsheet

### 1. Re-Entering the Docker Container (macOS Terminal)

```bash
# Check container status
docker ps -a

# Start container if exited
docker start aa1db3748bac

# Open an interactive shell as user 'eufs'
docker exec -it aa1db3748bac bash

# Run a root command WITHOUT needing the Linux sudo password (-u 0)
docker exec -u 0 -it aa1db3748bac bash -c "<root_command_here>"
```

### 2. Sourcing ROS 2 & EUFS Inside Container Shells
Every new shell needs ROS 2 Humble and the EUFS workspace overlay sourced (or saved in `~/.bashrc`):

```bash
source /opt/ros/humble/setup.bash
source /opt/eufs/install/setup.bash

# Auto-source in every future container shell:
grep -qxF 'source /opt/ros/humble/setup.bash' ~/.bashrc || echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
grep -qxF 'source /opt/eufs/install/setup.bash' ~/.bashrc || [ -f /opt/eufs/install/setup.bash ] && echo 'source /opt/eufs/install/setup.bash' >> ~/.bashrc
```

### 3. Installing MCAP Support & Recording Bags

```bash
# One-time install (from macOS terminal as root):
docker exec -u 0 -it aa1db3748bac bash -c "apt-get update && apt-get install -y ros-humble-rosbag2-storage-mcap"

# Record all Tasks 4-6 topics in MCAP using simulation time (inside container):
~/record_bag.sh <run_name>

# Copy recorded bag from Docker to macOS host:
docker cp aa1db3748bac:/home/eufs/bags/<run_name> ~/eufs_logs/bags/
```

---

## Quick Reference: Topics, Services & Control Commands

### Core ROS 2 Topics

| Topic | Message Type | Measured Rate | Purpose |
|---|---|---:|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | 200 Hz | Gazebo simulation clock (`--use-sim-time`) |
| `/cmd` | `ackermann_msgs/msg/AckermannDriveStamped` | 20 Hz | Commanded steering angle, target speed, and acceleration |
| `/odom` | `nav_msgs/msg/Odometry` | 20 Hz | Vehicle `(x, y)` pose, linear velocity, and yaw rate |
| `/imu/data` | `sensor_msgs/msg/Imu` | 200 Hz | Lateral/longitudinal acceleration & angular velocity (yaw rate) |
| `/ros_can/wheel_speeds` | `eufs_msgs/msg/WheelSpeedsStamped` | 200 Hz | Actual steering angle (`speeds.steering`) & 4-wheel RPMs |
| `/plugin/oss_plugin/oss/data` | `geometry_msgs/msg/TwistWithCovarianceStamped` | 200 Hz | Optical Speed Sensor velocity telemetry |
| `/plugin/force_publisher/car_forces` | `eufs_msgs/msg/CarForces` | 20 Hz | Simulated longitudinal/lateral/vertical car forces |
| `/cones` | `eufs_msgs/msg/ConeWithColorProbabilityArray` | 20 Hz | Perceived track cones with covariance/color probability |
| `/plugin/cone_collision_tracker/colliding_cones` | `eufs_msgs/msg/ConeWithColorProbabilityArray` | 200 Hz | Cone collision tracking for FS events |
| `/sim/ros_can/state` | `eufs_msgs/msg/CanState` | 20 Hz | Autonomous System (`AS_*`) and mission (`AMI_*`) state IDs |
| `/ros_can/mission_completed` | `std_msgs/msg/Bool` | Event | Signals mission completion |
| `/driving_flag` | `std_msgs/msg/Bool` | Event | Go-Signal input to transition `AS_READY` → `AS_DRIVING` |

### Core ROS 2 Services

| Service | Service Type | Purpose |
|---|---|---|
| `/set_mission` | `eufs_msgs/srv/SetMission` | Selects autonomous mission (e.g., `mission: 4` = Trackdrive) |
| `/ebs` | `std_srvs/srv/Trigger` | Triggers Emergency Brake System (`AS_OFF`, zero velocity) |
| `/reset` | `std_srvs/srv/Trigger` | Resets simulation and vehicle state |

### Standard Vehicle Control Sequence

```bash
# 1. Reset simulation & select Trackdrive mission (AMI_TRACK_DRIVE = 14 -> AS_READY = 1)
ros2 service call /reset std_srvs/srv/Trigger "{}"
ros2 service call /set_mission eufs_msgs/srv/SetMission "{mission: 4}"

# 2. Send Go-Signal & confirm AS_DRIVING (2) on /sim/ros_can/state_str
ros2 topic pub --once /driving_flag std_msgs/msg/Bool "{data: true}"
ros2 topic echo --once /sim/ros_can/state_str

# 3. Publish Ackermann drive command at 20 Hz
timeout 5 ros2 topic pub -r 20 /cmd ackermann_msgs/msg/AckermannDriveStamped \
  "{drive: {steering_angle: 0.25, speed: 6.0, acceleration: 3.0}}"

# 4. Trigger Emergency Brake System (EBS)
ros2 service call /ebs std_srvs/srv/Trigger "{}"
```

---

## Repository Structure

```text
eufs_logs/
├── README.md                                        # Master index, 7-task tracker & setup cheatsheet
├── assets/
│   └── task2/                                       # Foxglove screenshots (Overview, Speed, Steering)
├── bags/
│   └── task2_test/                                  # Recorded MCAP test bag & metadata.yaml
├── scripts/
│   └── record_bag.sh                                # Reusable MCAP + sim-time recorder for Tasks 4-6
└── tasks/
    ├── task-01-ros2-interface-validation.md         # Task 1 report
    ├── task-02-recording-and-plotting.md            # Task 2 report
    └── task-03-models-sensors-and-noise.md          # Task 3 report
```
