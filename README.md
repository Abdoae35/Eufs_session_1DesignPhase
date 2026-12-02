# EUFS Sim2 — Validation & Testing Logs

Centralized documentation, validation reports, empirical telemetry data, and ROS 2 command references for **EUFS Sim2**.

## Environment

| Property | Value |
|---|---|
| **Simulator** | EUFS Sim2 |
| **Runtime** | Docker |
| **Middleware** | ROS 2 Humble |

---

## Task Reports

| Task | Title | Status | Key Focus |
|---|---|---|---|
| **Task 1** | [ROS 2 Connection and Car Interface Validation](./tasks/task-01-ros2-interface-validation.md) | Completed | Topic/service discovery, ~20 Hz rate checks, Ackermann control, AS state machine, EBS & reset |

*(New task reports will be added to [`tasks/`](./tasks/) and indexed here as they arrive.)*

---

## Quick Reference

### Core ROS 2 Topics

| Topic | Message Type | Rate (Measured) | Purpose |
|---|---|---:|---|
| `/cmd` | `ackermann_msgs/msg/AckermannDriveStamped` | — | Sends steering, speed, and acceleration commands to the vehicle |
| `/odom` | `nav_msgs/msg/Odometry` (`Odometry`) | 20.008 Hz | Vehicle position, orientation, and velocity |
| `/cones` | `eufs_msgs/msg/ConeArrayWithCovariance` | 19.995 Hz | Detected track cone positions and covariance |
| `/sim/ros_can/state` | `eufs_msgs/msg/CanState` | 18.967 Hz | Autonomous System (`AS_*`) and mission (`AMI_*`) states |
| `/driving_flag` | `std_msgs/msg/Bool` | — | Go-Signal input to the autonomous state machine |

### Core ROS 2 Services

| Service | Service Type | Purpose |
|---|---|---|
| `/set_mission` | `eufs_msgs/srv/SetMission` | Selects the autonomous driving mission (e.g., `mission: 4` for Trackdrive) |
| `/ebs` | `std_srvs/srv/Trigger` | Activates the Emergency Brake System (EBS) |
| `/reset` | `std_srvs/srv/Trigger` | Resets simulation and vehicle state |

### Common CLI Snippets

```bash
# 1. Select Trackdrive mission (AMI_TRACK_DRIVE = 14 -> AS_READY = 1)
ros2 service call /set_mission eufs_msgs/srv/SetMission "{mission: 4}"

# 2. Send Go-Signal (transitions AS_READY -> AS_DRIVING = 2)
ros2 topic pub --once /driving_flag std_msgs/msg/Bool "{data: true}"

# 3. Publish Ackermann drive command at 20 Hz for 3 seconds
timeout 3 ros2 topic pub -r 20 /cmd ackermann_msgs/msg/AckermannDriveStamped \
  "{drive: {steering_angle: 0.25, speed: 4.0, acceleration: 2.5}}"

# 4. Measure topic publishing rate
timeout 3 ros2 topic hz /odom

# 5. Trigger Emergency Brake System (EBS) & check linear velocity
ros2 service call /ebs std_srvs/srv/Trigger "{}"
ros2 topic echo --once /odom --field twist.twist.linear

# 6. Reset simulation
ros2 service call /reset std_srvs/srv/Trigger "{}"
```

---

## Repository Structure

```text
eufs_logs/
├── README.md                                      # Project index & quick-reference cheatsheet
└── tasks/
    └── task-01-ros2-interface-validation.md       # Task 1 report
```
