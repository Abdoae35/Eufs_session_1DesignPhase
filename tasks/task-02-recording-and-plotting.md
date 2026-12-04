[← Back to Main Index](../README.md)

# Task 2: Recording Setup (MCAP) and Foxglove Plotting

- **Project:** EUFS Sim2
- **Environment:** Docker (`aa1db3748bac`) / ROS 2 Humble + Foxglove Studio (macOS)
- **Status:** Completed

---

## 1. Objective

Set up a single reusable `ros2 bag` recording script in **MCAP** format (`-s mcap`) synchronized to **simulation time** (`--use-sim-time`) that captures every telemetry, dynamics, and mission topic needed for **Tasks 4–6**, record a test run, transfer it from Docker to macOS, and plot **Speed** and **Steering** on the simulation-time axis in **Foxglove Studio**.

---

## 2. Container Setup & Prerequisites (What Was Done & Why)

### 2.1 Sourcing ROS 2 & EUFS Workspace Automatically
- **Why:** Every new `docker exec -it <container> bash` shell starts clean without `ros2` or custom `eufs_msgs` on `PATH` (`ros2: command not found`).
- **How:** Source both Humble and the EUFS workspace overlay, and append them to `~/.bashrc` inside the container so every future terminal loads them automatically:

```bash
source /opt/ros/humble/setup.bash
source /opt/eufs/install/setup.bash

# Persist in ~/.bashrc inside the container so new shells auto-load ROS 2 + EUFS
grep -qxF 'source /opt/ros/humble/setup.bash' ~/.bashrc || echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
grep -qxF 'source /opt/eufs/install/setup.bash' ~/.bashrc || [ -f /opt/eufs/install/setup.bash ] && echo 'source /opt/eufs/install/setup.bash' >> ~/.bashrc
```

### 2.2 Installing the MCAP Storage Plugin via Docker Root
- **Why:** Checking `ros2 bag record -h` initially showed only `-s {my_test_plugin,sqlite3}`. Unlike legacy SQLite (`.db3`), **MCAP (`.mcap`) embeds all message schemas (including custom `eufs_msgs`) inside the bag file itself**, allowing Foxglove on macOS to decode every topic directly without installing ROS 2 on the host Mac.
- **How:** Using `docker exec -u 0` from the macOS terminal runs commands as container `root` (UID `0`) without needing the container user's `sudo` password:

```bash
# Run on macOS host terminal as root (-u 0) inside the container
docker exec -u 0 -it aa1db3748bac bash -c "apt-get update && apt-get install -y ros-humble-rosbag2-storage-mcap"

# Verify inside container that 'mcap' is now available
ros2 bag record -h | grep -- "-s "
# Output: -s {my_test_plugin,mcap,sqlite3}, --storage {my_test_plugin,mcap,sqlite3}
```

---

## 3. Topic Selection Rationale (Covering Tasks 2, 4, 5, and 6)

Full simulator topics (`ros2 topic list`) and interfaces (`ros2 topic type`) were inspected so one script covers every downstream test:

| Category | Topic | Message Type | Measured Rate | Why We Record It |
|---|---|---|---:|---|
| **Sim Clock** | `/clock` | `rosgraph_msgs/msg/Clock` | 200 Hz | Physics clock so plots align to true simulation time rather than wall-clock lag |
| **Control** | `/cmd` | `ackermann_msgs/msg/AckermannDriveStamped` | 20 Hz (active) | Commanded target `speed`, `steering_angle`, and `acceleration` |
| **Steering & Wheels** | `/ros_can/wheel_speeds` | `eufs_msgs/msg/WheelSpeedsStamped` | 200 Hz | Actual `speeds.steering` (rad) feedback and 4-wheel speeds (RPM) |
| **Joints** | `/eufs/joint_states` | `sensor_msgs/msg/JointState` | Event / Sim | Joint positions and velocities |
| **Vehicle Dynamics (Task 4)** | `/odom` | `nav_msgs/msg/Odometry` | 20 Hz | Vehicle `(x, y)` distance (75 m check), forward speed (`twist.twist.linear.x`), yaw rate (`twist.twist.angular.z`) |
| **Vehicle Dynamics (Task 4)** | `/imu/data` | `sensor_msgs/msg/Imu` | 200 Hz | **Lateral acceleration** (`linear_acceleration.y`), longitudinal accel (`x`), and **yaw rate** (`angular_velocity.z`) |
| **Vehicle Dynamics (Task 4)** | `/ros_can/twist` | `geometry_msgs/msg/TwistWithCovarianceStamped` | 20 Hz | CAN-level vehicle velocity & yaw rate |
| **Vehicle Dynamics (Task 4)** | `/plugin/oss_plugin/oss/data` | `geometry_msgs/msg/TwistWithCovarianceStamped` | 200 Hz | Optical Speed Sensor ground-speed telemetry |
| **Vehicle Dynamics (Task 4)** | `/plugin/force_publisher/car_forces` | `eufs_msgs/msg/CarForces` | 20 Hz | Simulated longitudinal/lateral/vertical forces on the car |
| **FS Events (Task 5 & 6)** | `/sim/ros_can/state` & `/sim/ros_can/state_str` | `eufs_msgs/msg/CanState` & `std_msgs/msg/String` | 20 Hz | Autonomous state (`AS_OFF`, `AS_READY`, `AS_DRIVING`, `AS_FINISHED`) & mission (`AMI_*`) |
| **FS Events (Task 5 & 6)** | `/driving_flag` | `std_msgs/msg/Bool` | Event | Go-Signal trigger timestamp |
| **FS Events (Task 5 & 6)** | `/ros_can/mission_completed` | `std_msgs/msg/Bool` | Event | Confirms whether an FS mission completed cleanly |
| **FS Events (Task 5 & 6)** | `/plugin/cone_collision_tracker/colliding_cones` | `eufs_msgs/msg/ConeWithColorProbabilityArray` | 200 Hz | Tracks cone hits during FS event runs |
| **Perception / Map** | `/cones` & `/ground_truth/map` | `eufs_msgs/msg/ConeWithColorProbabilityArray` | ~14–20 Hz | Perceived cones and ground-truth track layout |
| **Transforms** | `/tf` & `/tf_static` | `tf2_msgs/msg/TFMessage` | 20 Hz / Static | Sensor and vehicle coordinate frames for 3D visualization in Foxglove |

---

## 4. Reusable Recording Script

Saved in the repository at [`scripts/record_bag.sh`](../scripts/record_bag.sh) (and inside the container at `~/record_bag.sh`):

```bash
#!/usr/bin/env bash
set -euo pipefail

BAG_DIR="${BAG_DIR:-$HOME/bags}"
mkdir -p "$BAG_DIR"

RUN_NAME="${1:-run_$(date +%Y%m%d_%H%M%S)}"
OUT_PATH="$BAG_DIR/$RUN_NAME"

ros2 bag record \
  -s mcap \
  --use-sim-time \
  -o "$OUT_PATH" \
  /clock \
  /cmd \
  /driving_flag \
  /odom \
  /imu/data \
  /ros_can/twist \
  /ros_can/wheel_speeds \
  /eufs/joint_states \
  /plugin/oss_plugin/oss/data \
  /plugin/force_publisher/car_forces \
  /sim/ros_can/state \
  /sim/ros_can/state_str \
  /ros_can/mission_completed \
  /plugin/cone_collision_tracker/colliding_cones \
  /cones \
  /ground_truth/map \
  /tf \
  /tf_static
```

**Key flags explained:**
- `-s mcap`: Selects the MCAP storage plugin instead of `sqlite3`.
- `--use-sim-time`: Subscribes the recorder node to `/clock` so `log_time` timestamps reflect **Gazebo simulation time** rather than host wall-clock time.
- `-o "$OUT_PATH"`: Writes `metadata.yaml` and `<run_name>_0.mcap` to a dedicated run folder (auto-timestamped if no name is supplied).

---

## 5. Test Recording Execution & Bag Verification

### Step 1: Record Test Bag Inside Docker
In **Container Terminal A**:
```bash
~/record_bag.sh task2_test
```

In **Container Terminal B**:
```bash
ros2 service call /reset std_srvs/srv/Trigger "{}"
ros2 service call /set_mission eufs_msgs/srv/SetMission "{mission: 4}"
ros2 topic pub --once /driving_flag std_msgs/msg/Bool "{data: true}"
timeout 5 ros2 topic pub -r 20 /cmd ackermann_msgs/msg/AckermannDriveStamped \
  "{drive: {steering_angle: 0.25, speed: 6.0, acceleration: 3.0}}"
```

### Step 2: Inspect Recorded MCAP Metadata
```bash
ros2 bag info ~/bags/task2_test
```

| Bag Property | Value | Significance |
|---|---|---|
| **Bag File** | [`bags/task2_test/task2_test_0.mcap`](../bags/task2_test/task2_test_0.mcap) | Self-contained MCAP recording + [`metadata.yaml`](../bags/task2_test/metadata.yaml) |
| **Bag Size** | `58.0 MiB` | Uncompressed CDR messages with embedded message schemas |
| **Duration** | `114.395 s` | Sim-time span from `6708.830 s` to `6823.225 s` |
| **Epoch Timestamp** | `1970-01-01` (`6708.83 s`) | **Confirms `--use-sim-time`:** Gazebo sim clock starts from Unix epoch `0.0 s` rather than wall-clock date |
| **Total Messages** | `129,829` | Reveals two distinct internal rate tiers: **200 Hz** (physics/IMU/wheel speeds) and **20 Hz** (odometry/CAN state/TF) |

> **Practical Timing Note Discovered for Tasks 4–6:** When `/set_mission`, `ros2 topic pub --once /driving_flag`, and `/cmd` were pasted back-to-back without waiting, `/sim/ros_can/state_str` transitioned to `AMIState: TRACK_DRIVE | ASState: READY` (at `t_rel = 98.41 s`), `/driving_flag` fired once (`t_rel = 99.85 s`), and 79 `/cmd` messages (`speed = 6.0 m/s`, `steering_angle = 0.25 rad`) were recorded (`t_rel = 101.17 s → 105.07 s`), while the safety interlock kept actuation gated in `AS_READY` (`vx = 0.0 m/s`). For Tasks 4–6 manoeuvres, always verify `AS_DRIVING` on `/sim/ros_can/state` after `AS_READY` settles before starting the timed manoeuvre.

### Step 3: Copy Bag from Docker to macOS Host
```bash
mkdir -p ~/eufs_logs/bags
docker cp aa1db3748bac:/home/eufs/bags/task2_test ~/eufs_logs/bags/
```

---

## 6. Foxglove Visualization & Plots on Simulation-Time Axis

### Steps Performed in Foxglove Studio
1. Opened [`bags/task2_test/task2_test_0.mcap`](../bags/task2_test/task2_test_0.mcap) directly in **Foxglove Studio** (`File → Open local file`).
2. Verified the **Overview** layout decoded custom `eufs_msgs` schemas (`ConeWithColorProbabilityArray`, `WheelSpeedsStamped`, `CanState`), 200 Hz `/imu/data` noise profiles, and the 3D TF sensor tree (`zed_r...`, `velodyne_link`, `gps_base_link`, `imu_base_link`) on the `1970-01-01` simulation-time timeline.
3. Created dedicated **`Speed`** and **`Steering`** tabs with **Plot** panels configured to **`X-axis value type: Timestamp`** (`Timestamp: Log time`, recorded via `--use-sim-time`):
   - **Speed Plot Series:**
     - `/odom.twist.twist.linear.x` *(Actual longitudinal speed, m/s)*
     - `/cmd.drive.speed` *(Commanded speed, m/s)*
   - **Steering Plot Series:**
     - `/ros_can/wheel_speeds.speeds.steering` *(Actual steering angle feedback at 200 Hz, rad — showing simulated sensor noise of `≈ ±0.03 rad`)*
     - `/cmd.drive.steering_angle` *(Commanded steering angle, rad)*

### Foxglove Overview (3D Sensor TF Tree, 200 Hz IMU, Cone Collision Tracker & Sim-Time Bar)
![Foxglove Overview Dashboard](../assets/task2/foxglove_overview.jpg)

### Speed vs. Simulation Time (`Speed` Tab & Series Configuration)
![Foxglove Speed Plot](../assets/task2/foxglove_speed_plot.png)

<details>
<summary>View Speed Plot Series Configuration Sidebar</summary>

![Speed Series Config](../assets/task2/foxglove_speed_series_config.png)
</details>

### Steering Angle vs. Simulation Time (`Steering` Tab & Series Configuration)
![Foxglove Steering Plot](../assets/task2/foxglove_steering_plot.jpg)

<details>
<summary>View Steering Plot Series Configuration Sidebar</summary>

![Steering Series Config](../assets/task2/foxglove_steering_series_config.png)
</details>

---

## 7. Final Checklist & Conclusion

- [x] Persisted ROS 2 Humble & EUFS workspace `source` setup inside the Docker container.
- [x] Installed `ros-humble-rosbag2-storage-mcap` and unlocked `-s mcap` recording.
- [x] Built a single reusable script ([`scripts/record_bag.sh`](../scripts/record_bag.sh)) recording all telemetry, dynamics, cone-collision, and mission-completion topics needed for Tasks 4–6 with `--use-sim-time`.
- [x] Verified simulation-time timestamps (`6708.83 s → 6823.225 s`, `1970-01-01` epoch) and discovered the simulator's `200 Hz` physics/sensor loop vs. `20 Hz` high-level telemetry rates.
- [x] Transferred `task2_test_0.mcap` to macOS, loaded custom `eufs_msgs` natively in Foxglove Studio, and configured Speed and Steering plots on the simulation-time axis.
