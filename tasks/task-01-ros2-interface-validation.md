[← Back to Main Index](../README.md)

# Task 1: ROS 2 Connection and Car Interface Validation

- **Project:** EUFS Sim2
- **Environment:** Docker / ROS 2 Humble
- **Status:** Completed

---

## 1. Objective

The goal of this task was to verify that EUFS Sim2 is properly connected to ROS 2 and that its main vehicle interfaces work correctly. This included identifying control and sensor topics, testing vehicle movement, measuring publishing frequencies, and validating the autonomous driving state machine and emergency braking system.

---

## 2. ROS 2 Interface Discovery

The simulation was launched inside the existing Docker environment. ROS 2 CLI tools were used to inspect the available topics, message types, and services:

```bash
ros2 topic list
ros2 topic type <topic_name>
ros2 interface show <interface_type>
ros2 service list
```

### Identified Topics

| Topic | Message Type | Purpose |
|---|---|---|
| `/cmd` | `AckermannDriveStamped` | Sends steering and speed commands to the vehicle. |
| `/odom` | `Odometry` | Provides vehicle position, orientation, and velocity. |
| `/cones` | `ConeArrayWithCovariance` | Provides detected track cone information. |
| `/sim/ros_can/state` | `CanState` | Reports autonomous system and mission states. |
| `/driving_flag` | `Bool` | Provides the Go-Signal to the state machine. |

### Identified Services

| Service | Purpose |
|---|---|
| `/set_mission` | Selects the autonomous driving mission. |
| `/ebs` | Activates the Emergency Brake System. |
| `/reset` | Resets the simulation and vehicle state. |

---

## 3. Topic Frequency Validation

Publishing frequencies were measured using `ros2 topic hz` to verify that the simulation provides stable vehicle and sensor updates.

| Topic | Measured Frequency | Approximate Period |
|---|---:|---:|
| `/odom` | 20.008 Hz | ~0.05 s |
| `/cones` | 19.995 Hz | ~0.05 s |
| `/sim/ros_can/state` | 18.967 Hz | ~0.05 s |

All three topics operated at approximately **20 Hz**, publishing updates roughly every **0.05 seconds**.

**Example command:**

```bash
timeout 3 ros2 topic hz /odom
```

> Measures how frequently messages are published on `/odom` during a three-second measurement window.

---

## 4. Vehicle Control and Movement Validation

The vehicle control interface was tested by activating the Go-Signal and publishing Ackermann steering and propulsion commands.

### Step 1: Activate the Go-Signal

```bash
ros2 topic pub --once /driving_flag std_msgs/msg/Bool "{data: true}"
```

Publishes a single Boolean message with `data: true`, allowing the state machine to enter the driving state.

### Step 2: Publish Steering and Acceleration Commands

```bash
timeout 3 ros2 topic pub -r 20 /cmd ackermann_msgs/msg/AckermannDriveStamped "{drive: {steering_angle: 0.25, speed: 4.0, acceleration: 2.5}}"
```

**Command breakdown:**
- `-r 20`: Publishes commands at 20 Hz.
- `steering_angle: 0.25`: Requests a steering angle of 0.25 radians.
- `speed: 4.0`: Sets the target speed to 4.0 m/s.
- `acceleration: 2.5`: Specifies a target acceleration of 2.5 m/s².
- `timeout 3`: Stops the command publisher after 3 seconds.

### Observed Odometry Results

Vehicle movement was verified through `/odom` by comparing its position before and after the test:

| Measurement | Initial Position | Final Position |
|---|---:|---:|
| **X** | 0.0 m | 0.3084 m |
| **Y** | 0.0 m | 0.1781 m |

The change in position confirmed that the vehicle responded to the steering and propulsion commands.

---

## 5. Autonomous Driving State Machine Validation

The CAN state interface (`/sim/ros_can/state`) was inspected to verify how the simulation handles mission selection and autonomous driving state transitions.

### State Transition Summary

| Stage | Trigger | AS State | AMI State |
|---|---|---|---|
| **Initial** | Simulation startup | `AS_OFF (0)` | `AMI_NOT_SELECTED (10)` |
| **Mission Selected** | `/set_mission` (`mission: 4`) | `AS_READY (1)` | `AMI_TRACK_DRIVE (14)` |
| **Driving** | `/driving_flag` (`data: true`) | `AS_DRIVING (2)` | `AMI_TRACK_DRIVE (14)` |
| **Emergency Brake** | `/ebs` triggered | `AS_OFF (0)` | `AMI_NOT_SELECTED (10)` |

### Mission Selection

Inspect the `SetMission` service definition:

```bash
ros2 interface show eufs_msgs/srv/SetMission
```

Select the **Trackdrive** mission:

```bash
ros2 service call /set_mission eufs_msgs/srv/SetMission "{mission: 4}"
```

The service returned `success: True`, transitioning the state from `AS_OFF (0)` / `AMI_NOT_SELECTED (10)` to `AS_READY (1)` / `AMI_TRACK_DRIVE (14)`.

### Go-Signal Activation

Publishing `true` to `/driving_flag` transitioned the state machine from `AS_READY (1)` to `AS_DRIVING (2)` while retaining `AMI_TRACK_DRIVE (14)`:

```bash
ros2 topic pub --once /driving_flag std_msgs/msg/Bool "{data: true}"
```

---

## 6. Emergency Braking and Simulation Reset

### Emergency Brake System (EBS)

The Emergency Brake System was tested during the vehicle control validation sequence:

```bash
ros2 service call /ebs std_srvs/srv/Trigger "{}"
```

The service returned `success: True`. Vehicle velocity was checked via `/odom` and confirmed zero linear velocity:

```bash
ros2 topic echo --once /odom --field twist.twist.linear
```

The CAN state also returned to `AS_OFF (0)` and `AMI_NOT_SELECTED (10)`.

### Simulation Reset

Finally, the simulation was restored to its initial condition:

```bash
ros2 service call /reset std_srvs/srv/Trigger "{}"
```

The reset service returned `success: True`.

---

## 7. Final Results

All main Task 1 requirements were tested and verified:

- [x] Identified vehicle control, odometry, cone, and CAN state interfaces.
- [x] Inspected ROS 2 message and service definitions.
- [x] Measured ~20 Hz publishing rates for the main telemetry topics.
- [x] Published steering and acceleration commands and verified vehicle movement through odometry.
- [x] Verified mission selection and autonomous state transitions.
- [x] Tested the Go-Signal mechanism.
- [x] Activated the Emergency Brake System and verified zero reported linear velocity.
- [x] Successfully reset the simulation.

### Conclusion

EUFS Sim2 demonstrated functional ROS 2 communication, vehicle actuation, telemetry publishing, mission selection, and basic emergency braking behavior. The core interfaces required for further simulation testing are accessible and ready for use in subsequent tasks.

> **Note:** These tests validate the basic simulation interfaces and observed state transitions. Full behavioral equivalence with the real ADS-DV system has not yet been established.
