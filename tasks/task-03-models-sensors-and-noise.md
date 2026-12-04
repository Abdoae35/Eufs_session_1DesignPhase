[← Back to Main Index](../README.md)

# Task 3: Models, Sensors, and Noise Evaluation

- **Project:** EUFS Sim2
- **Environment:** Docker (`aa1db3748bac`) / ROS 2 Humble (`/opt/eufs/src/eufs_sim2`, `/opt/eufs/src/vehicle_models`, `/opt/eufs/src/map_lib`)
- **Status:** Completed

### External & Project References
- **EUFS Sim2 Documentation:** [https://eufs.gitlab.io/simulation_group/eufs_sim2/](https://eufs.gitlab.io/simulation_group/eufs_sim2/)
- **EUFS Sim2 GitLab Repository:** [https://gitlab.com/eufs/public/eufs_sim2](https://gitlab.com/eufs/public/eufs_sim2)
- **Original `eufs_sim` (v1 Gazebo Classic) Reference:** [https://gitlab.com/eufs/public/eufs_sim](https://gitlab.com/eufs/public/eufs_sim)
- **Stereolabs ZED 2i Specifications:** [https://www.stereolabs.com/products/zed-2i](https://www.stereolabs.com/products/zed-2i)
- **Related Prior Reports:** [Task 1 — ROS 2 Interface Validation](./task-01-ros2-interface-validation.md) · [Task 2 — Recording & Plotting](./task-02-recording-and-plotting.md)

---

## 1. Objective

1. Inventory everything implemented in `eufs_sim2` across **6 subsystems**: **vehicle models, tyre model, actuators, sensors, environment, and control unit**.
2. Verify from source code whether cone detections are **ground-truth coordinates filtered by range and field of view (FOV)** with **no raw camera or LiDAR simulation**.
3. Check whether **cone position noise, missed detections, false positives, or perception delay** can be configured.
4. Assess what this architecture means for testing our **Stereolabs ZED2i** stereo perception pipeline and downstream autonomous stack.

---

## 2. Architectural Shift: `eufs_sim` (v1) vs. `eufs_sim2`

Inspecting `/opt/eufs/src/eufs_sim2/docs/README.md` and `/opt/eufs/src/` reveals a fundamental architectural change from original `eufs_sim`:
- **No Gazebo / No 3D Physics or Rendering Engine:** EUFS retired Gazebo Classic (due to EOL and computational overhead) and replaced it with a **standalone 200 Hz C++ numerical simulation loop** (`eufs_core` + modular ROS 2 subnode plugins) lightweight enough to run on a Raspberry Pi.
- Consequently, **no optical camera rendering (`sensor_msgs/Image`) or ray-traced LiDAR point clouds (`sensor_msgs/PointCloud2`) exist anywhere in `eufs_sim2`**.

---

## 3. Complete Subsystem Inventory

### 3.1 Vehicle Models (`/opt/eufs/src/vehicle_models`)

The `vehicle_models` library implements a base `VehicleModel` class (`Update(state, command, dt)`) with Jacobian state-covariance propagation ($P' = J P J^T + Q$ using either `ConstantNoise` or speed-scaled `DynamicNoiseGenerator`):

| Model Class | Location in `/opt/eufs/src/vehicle_models/` | Description & Simulation Role |
|---|---|---|
| **`DynamicBicycle`** | `include/vehicle_models/models/dynamic_bicycle/` | **Active core model instantiated by `eufs_core`** (`eufs_sim2/src/eufs_core.cpp`). 3-DOF planar bicycle ($x, y, \psi$ + $v_x, v_y, \dot{\psi}$), rear-wheel drive, front-wheel steer, aero drag/downforce, Pacejka tyres. Zeroes $v_y$ and $\dot{\psi}$ below $v_x < 0.1\text{ m/s}$ to prevent numerical spin at rest; neglects roll, pitch, and lateral load transfer. |
| **`KinematicBicycle`** | `include/vehicle_models/models/kinematic_bicycle/` | Pure geometric Ackermann bicycle model without tyre slip angles (library class; not wired into `eufs_core` by default). |
| **Auxiliary 1D/2D Models** | `models/acceleration/`, `angular_accel_2d/`, `angular_vel_2d/`, `uniform_2d/` | Simplified motion models used for unit testing and state estimation (`AccelerationModel` includes `config/AccelerationModel/ads-dv-calculated.yaml`). |

#### Shipped `DynamicBicycle` Vehicle Parameter Presets (`config/DynamicBicycle/*.yaml`)
Selected at launch via the `core_params` ROS parameter in `/opt/eufs/src/eufs_sim2/launch/eufs_sim2.launch.py`:

| Parameter | `ads-dv-calculated.yaml` *(Default)* | `ads-dv-exp.yaml` | `ads-dv-tuned.yaml` | `ads-dv-wrong-car.yaml` *(AMZ Car)* |
|---|---:|---:|---:|---:|
| **Mass $m$ (kg)** | `300.0` | `300.0` | `300.0` | `190.0` |
| **Yaw Inertia $I_z$ ($\text{kg}\cdot\text{m}^2$)** | `172.44` | `150.65` | `150.30` | `110.0` |
| **Wheelbase $l$ (m)** | `1.53` | `1.53` | `1.53` | `1.53` |
| **Front Weight Split $w_{\text{front}}$** | `0.50` | `0.4928` | `0.4930` | `0.50` |
| **Axle Width (m)** | `1.20` | `1.20` | `1.20` | `1.40` |
| **Tyre `[A, B, C]`** | `[1.0, 1.4, 12.56]` | `[4.733, 1.745, 0.1011]` | `[3.669, 2.246, 0.1003]` | `[12.56, 1.38, 1.60]` |
| **Wheel Radius (m)** | `0.2525` | `0.2525` | `0.2525` | `0.2525` |
| **Rolling Resistance** | `0.02` | `0.01843` | `0.01746` | `0.0` |
| **Powertrain `overdrive`** | `0.01` | `0.05523` | `0.04970` | `0.0` |
| **Aero Downforce $C_{\text{down}}$** | `0.30` | `0.9762` | `0.9742` | `0.0` |
| **Aero Drag $C_{\text{drag}}$** | `0.50` | `0.01595` | `0.0` | `1.0` |
| **Accel Range ($\text{m/s}^2$)** | `[-5.2, +5.2]` | `[-5.2, +5.2]` | `[-5.2, +5.2]` | `[-5.0, +3.0]` |
| **Velocity Range ($\text{m/s}$)** | `[0.0, 30.0]` | `[0.0, 30.0]` | `[0.0, 30.0]` | `[0.0, 30.0]` |
| **Steering Range (rad)** | `[-0.37, +0.37]` *(rate `0.39 rad/s`)* | `[-0.37, +0.37]` | `[-0.37, +0.37]` | `[-0.52, +0.52]` |

> **Critical Parameter Caveat Found in Source Files:** The top of `ads-dv-calculated.yaml`, `ads-dv-exp.yaml`, and `ads-dv-tuned.yaml` explicitly states `# NOTE: This data is not correct, it is based on sketchy calculations`. Moreover, in `tyre_model.hpp`, `C` is the peak lateral friction multiplier ($\mu_{\text{peak}}$): `ads-dv-calculated.yaml` sets `C = 12.56` (an unphysical `12.56 g` peak grip — `A` and `C` appear swapped relative to `ads-dv-wrong-car.yaml`'s `A = 12.56, C = 1.60`), while `ads-dv-exp.yaml` and `ads-dv-tuned.yaml` set `C ≈ 0.10` (`0.10 g`, ice-like grip) and omit the `steering:` max-rate/angle block! This directly explains why Task 4 tests dynamics across all presets.

#### Visual Robot URDFs (`publish_urdf.launch.py`)
Two xacro robot descriptions ship under `eufs_racecar/robots/`: **`eufs`** (SISU-20D mesh, default) and **`ads-dv`** (ADS-DV mesh). Both are used strictly by `robot_state_publisher` for 3D visualization and static TF frames.

---

### 3.2 Tyre Model (`include/vehicle_models/tyre_model.hpp`)

- **3-Parameter Empirical Pacejka Magic Formula** (shared identically across front and rear axles, no $E$ curvature term):
  $$\mu_y(\alpha) = C \sin\!\big(B \arctan(A \alpha)\big), \qquad F_y = F_{z,\text{axle}} \cdot \mu_y(\alpha)$$
  where axle normal force $F_{z,\text{axle}}$ combines static weight distribution (`w_front`) and quadratic aerodynamic downforce ($F_{\text{down}} = C_{\text{down}} v_x^2$) via `FrontDownforceModel` and `RearDownforceModel`, and front/rear slip angles $\alpha_f, \alpha_r$ are computed by `FrontSlipAngleModel` and `RearSlipAngleModel`.
- **Omissions:** No combined longitudinal/lateral friction ellipse, no tyre temperature/pressure or wear model, no load sensitivity, and no relaxation length.

---

### 3.3 Actuators (`steering_model.cpp` & `powertrain_model.hpp`)

- **Steering Actuator (`SteeringModel`):** Front-axle slew-rate limiter + saturation clamp:
  $$|\Delta \delta| \le \dot{\delta}_{\max} \cdot \Delta t \quad (\dot{\delta}_{\max} = 0.39\text{ rad/s in default preset}), \qquad \delta \in [-\delta_{\max},\, +\delta_{\max}]$$
  No second-order servo dynamics, compliance, or pure transport delay.
- **Powertrain & Braking Actuator (`PowertrainModel`):** Rear-wheel-drive force generator with exponential motor torque roll-off (`overdrive`) for positive acceleration and direct linear force for braking:
  $$F_{\text{forward}} = \begin{cases} m \cdot \min\!\big(a_{\text{cmd}},\, a_{\max} e^{-\text{overdrive}\cdot v_x}\big) & a_{\text{cmd}} > 0 \\ m \cdot a_{\text{cmd}} & a_{\text{cmd}} \le 0 \end{cases}$$
  Input commands are clamped to `input_ranges` (`acceleration`, `velocity`, `steering`). No hydraulic brake lag, drivetrain delay, or individual wheel torque vectoring.

---

### 3.4 Sensors (`eufs_sim2/config/plugin_params.yaml` & `src/plugin/`)

| Plugin | Published Topic(s) | Rate | Noise / Drift Model |
|---|---|---:|---|
| **`imu_plugin`** | `/imu/data` (`sensor_msgs/msg/Imu`) | 200 Hz | `IndependentGaussian` 6×6 covariance (default `diag(1.0)` → $\sigma = 1.0$, matching the `±3` band observed in [Task 2 Foxglove plots](./task-02-recording-and-plotting.md)) + configurable `angular_velocity_drift_vector` & `linear_acceleration_drift_vector` |
| **`wheel_speed_plugin`** | `/ros_can/wheel_speeds` (`WheelSpeedsStamped`) | 200 Hz | `IndependentGaussian` 5×5 covariance: wheel variances `0.0004228`, steering variance `0.0001` ($\sigma = 0.01\text{ rad}$, matching the `±0.03 rad` steering noise in [Task 2](./task-02-recording-and-plotting.md)) |
| **`oss_plugin`** | `/plugin/oss_plugin/oss/data` (`TwistWithCovarianceStamped`) | 200 Hz | Optical Speed Sensor with `IndependentGaussian` 2×2 covariance (default `diag(1.0)`) |
| **`gnss_plugin`** | `/ros_can/fix` / `/plugin/gnss_plugin/fix` (`NavSatFix`) | 200 Hz | Simulated GNSS latitude/longitude fix |
| **`vehicle_state_plugin` / `twist_publisher` / `force_publisher` / `gt_transform`** | `/odom`, `/ros_can/twist`, `/plugin/force_publisher/car_forces`, `/tf` | 20 Hz | Ground-truth state, twist, car forces, and coordinate transforms |
| **`cone_fusion`** | `/cones`, `/cones/lenient`, `/camera/cones`, `/lidar_grid/cones` | 15 Hz | **Deterministic FOV + range filter on ground-truth cones** (zero dynamic noise; see Section 4) |
| **Static URDF Sensor Links** | `/tf_static` (`zed`, `VLP-16R`, `OS1-128`, `gps`, `imu`) | Static | Coordinate frames and `.dae` 3D meshes **only** — no simulated streams |

---

### 3.5 Environment (`map_lib`, `track_changer_plugin`, `cone_collision_tracker`)

- **2D Planar World (`z = 0`):** Flat uniform surface; no elevation changes, banking, kerbs, spatially varying tarmac grip, wet/dry patches, lighting, or weather.
- **Shipped CSV Cone Maps (`/opt/eufs/src/map_lib/maps/`):**
  - `competitions/FSUK/2023/trackdrive.csv` *(loaded at startup via `/eufs_sim2/file`)*
  - `tracks/acceleration.csv`
  - `tracks/skidpad.csv`
  - `tracks/small_track.csv`
  - Procedural random track generator (`map_lib/eufs_track_generator/track_generator.py`) + runtime map-switching services (`/eufs_sim2/file`, `/eufs_sim2/msg`, `/eufs_sim2/get_map`).
- **Cone Collision Tracking (`cone_collision_tracker`):** 2D proximity check (`collision_radius: 0.8 m`) publishing colliding cones on `/plugin/cone_collision_tracker/colliding_cones` at 200 Hz. Cones are non-physical markers (hitting a cone logs a collision without applying impact forces to the car).

---

### 3.6 Control Unit (`control_input` & `state_machine_plugin`)

- **`control_input`:** Subscribes to `/cmd` (`ackermann_msgs/msg/AckermannDriveStamped`) and forwards target steering/velocity/acceleration into `eufs_core`.
- **`state_machine` / `state_machine_plugin`:** Emulates the FS-AI ADS-DV `ros_can` state machine (`AS_OFF`, `AS_READY`, `AS_DRIVING`, `AS_EMERGENCY_BRAKE`, `AS_FINISHED`), mission selection (`/set_mission`), Go-Signal (`/driving_flag`), mission completion (`/ros_can/mission_completed`), EBS (`/ebs`), and simulation reset (`/reset`). Note `state_machine.enforce` defaults to `false` in `plugin_params.yaml`.
- **No Built-In Autonomous Driving Controller in `eufs_sim2`:** `/opt/eufs/src` contains **only** the simulator, models, and message/map libraries — no built-in path planner or Pure Pursuit/MPC driver node ships inside `eufs_sim2` itself (external `/cmd` node required for closed-loop driving in Task 5).

---

## 4. Verification: Cones Are Ground Truth Filtered by Range & FOV

Inspecting [`/opt/eufs/src/eufs_sim2/src/plugin/cone_fusion.cpp`](https://gitlab.com/eufs/public/eufs_sim2) confirms **100% geometric filtering with no raw camera or LiDAR simulation**:

```cpp
// From eufs_sim2/src/plugin/cone_fusion.cpp
bool ConeFusion::inRange(eufs::map::Cone cone, double minRange, double maxRange) {
    auto dist = cone.position.norm();
    return minRange <= dist && dist <= maxRange;
}

bool ConeFusion::inView(eufs::map::Cone cone, double fov) {
    float angle = atan2(cone.position(1), cone.position(0));
    return abs(angle) <= (fov / 2);
}
```

At `15.0 Hz`, `ConeFusion::FuseCones()`:
1. Reads exact 2D cone coordinates from `sim.GetTrack().ToCones()` and exact vehicle `(x, y, yaw)` from `sim.GetCore().GetState()`.
2. Rigidly transforms every cone into `base_footprint` via `Eigen::Rotation2D(-yaw) * (cone_pos - car_xy)`.
3. Evaluates two pure geometric frustums configured in `plugin_params.yaml`:
   - **`camera` (`/camera/cones`):** `fov_radians = 1.91889` (**`109.94°`**), `range = [1.0, 20.0] m`, `colour = true`.
   - **`lidar` (`/lidar_grid/cones`):** `fov_radians = 3.141593` (**`180.0°`**), `range = [1.0, 100.0] m`, `colour = false` (outputs `Color::UNKNOWN`).
4. Publishes `eufs::map::ToMsg(cones, 0.0)` — **exact coordinates with `0.0` covariance and no line-of-sight cone-to-cone occlusion**.

---

## 5. Can Cone Noise, Misses, or Delay Be Added?

Source inspection of `cone_fusion.cpp` and `track_changer.cpp` establishes an important distinction between **dynamic per-frame sensor imperfections** (not supported) and **one-time static map corruption at track load** (supported via `track_changer_plugin`):

| Imperfection | Dynamic Per-Frame (`cone_fusion`)? | Static Map-Load (`track_changer_plugin`)? | Code-Verified Behavior & Parameters |
|---|---|---|---|
| **Cone Position Noise** | **No** (`ToMsg(cones, 0.0)`) | **Partial (one-time static offset)** | `shift_cones_num`, `shift_cones_min_radius`, `shift_cones_max_radius` permanently displace $N$ cones once when `/eufs_sim2/file` loads a track. Zero frame-to-frame measurement jitter or distance-dependent variance. |
| **Missed Detections (False Negatives)** | **No** (only full sensor kill via failure service) | **Partial (one-time cone deletion)** | `remove_cones_num` permanently deletes $N$ cones from the loaded map. No probabilistic per-frame dropout as a function of range/angle; `CreateSensorFailureService` only disables the entire sensor stream (`enabled = false`). |
| **Color Errors / False Positives** | **No** | **Partial (one-time color swap)** | `color_change_to_orange`, `color_change_to_yellow`, `color_change_to_blue` permanently recolor $N$ cones on load. Zero false-positive clutter/ghost cones. |
| **Perception Delay (Latency)** | **No** | **No** | `FuseCones()` queries instantaneous `sim.GetCore().GetState()` and `GetTime()` with **zero latency queue or transport delay**. |

---

## 6. Implications for Testing Our ZED2i Perception Pipeline

Our physical car relies on a **[Stereolabs ZED2i](https://www.stereolabs.com/products/zed-2i)** stereo camera (`110°` max horizontal FOV, RGB stereo image pair + neural/disparity depth map). The findings above carry three direct consequences:

1. **Zero Validation of the ZED2i Perception Stack Itself:**
   - Because `eufs_sim2` publishes pre-extracted 2D cone centroids rather than `sensor_msgs/Image` stereo pairs or depth maps, **none** of our ZED2i SDK wrapper, exposure/white-balance tuning, YOLO/CNN cone detector, keypoint bounding-box depth extraction, or lighting/glare/motion-blur/occlusion robustness can be tested inside `eufs_sim2`. Real ZED2i `.svo2` recordings / ROS 2 bags (or a 3D renderer) remain mandatory for perception testing.
2. **Overly Optimistic Inputs to Downstream SLAM, Planning & Control:**
   - Although `cone_fusion.camera` mimics the ZED2i's `~110°` FOV, `1–20 m` range, and `15 Hz` rate, real stereo triangulation suffers **quadratic depth error growth** ($\sigma_z \propto z^2$, reaching $\ge 0.3\text{–}0.6\text{ m}$ near $15\text{–}20\text{ m}$), intermittent far-range dropouts, cone-behind-cone occlusions in tight hairpins/slaloms, occasional false positives, and **~30–80 ms end-to-end camera + inference latency** (which induces angular cone smearing during fast yaw rates if not ego-motion compensated).
   - Passing `0.0`-covariance, zero-delay cones directly into SLAM/planning risks hiding data-association fragility and latency instability that will appear on the real car.
3. **Recommended Mitigation When Using `eufs_sim2`:**
   - Use `track_changer_plugin` (`remove_cones_num`, `shift_cones_*`, `color_change_to_*`) to test map/loop-closure robustness against displaced or miscolored cones.
   - Add a lightweight ROS 2 **ZED2i noise/latency injection relay node** between `/camera/cones` and SLAM that adds range-quadratic Gaussian noise ($\sigma_r \propto d^2$), distance-based drop probability, false positives, and a configurable `50 ms` FIFO delay buffer.

---

## 7. Final Checklist

- [x] Inventoried all **vehicle models**, **Pacejka tyre model**, **steering & powertrain actuators**, **200 Hz/20 Hz/15 Hz sensors**, **2D CSV environment/tracks**, and **`ros_can` state-machine control unit** from `/opt/eufs/src/`.
- [x] Flagged critical parameter anomalies in the shipped `DynamicBicycle` YAML presets (`C = 12.56` vs `C = 0.1003`) ahead of Task 4 dynamics testing.
- [x] Verified in `cone_fusion.cpp` that cones are pure ground-truth coordinates filtered by range and FOV (`ToMsg(cones, 0.0)`), with no raw camera or LiDAR streams.
- [x] Verified what `cone_fusion` vs. `track_changer_plugin` can and cannot corrupt (static map-load mutations only; zero dynamic per-frame cone noise, dropouts, false positives, or delay).
- [x] Documented concrete engineering implications and mitigation steps for our **ZED2i** perception and SLAM pipeline.
