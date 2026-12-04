#!/usr/bin/env python3
"""
Task 4 Automated Vehicle Dynamics Evaluator for EUFS Sim2.
Runs two standard manoeuvres across all shipped DynamicBicycle parameter presets:
  1. Straight-line acceleration from rest over 75 m (followed by braking to 0 m/s)
  2. Step steer (0.20 rad ≈ 11.46 deg road-wheel angle) at a steady 10.0 m/s (ISO 7401 / Altair)

Uses /clock (rosgraph_msgs/msg/Clock) as the authoritative 200 Hz simulation clock.
"""

import json
import math
import signal
import subprocess
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from eufs_msgs.msg import CanState, CarForces, WheelSpeedsStamped
from eufs_msgs.srv import SetMission


MODEL_CONFIGS = [
    {
        "id": "ads-dv-calculated",
        "label": "ADS-DV Calculated (Default)",
        "orig_yaml": "/opt/eufs/src/vehicle_models/config/DynamicBicycle/ads-dv-calculated.yaml",
        "mass": 300.0,
        "wheelbase": 1.53,
        "patch_steering": None,
        "color": "#1f77b4",
    },
    {
        "id": "ads-dv-exp",
        "label": "ADS-DV Experimental",
        "orig_yaml": "/opt/eufs/src/vehicle_models/config/DynamicBicycle/ads-dv-exp.yaml",
        "mass": 300.0,
        "wheelbase": 1.53,
        "patch_steering": {"max_rate": 0.39, "max_angle": 0.384},
        "color": "#ff7f0e",
    },
    {
        "id": "ads-dv-tuned",
        "label": "ADS-DV Tuned",
        "orig_yaml": "/opt/eufs/src/vehicle_models/config/DynamicBicycle/ads-dv-tuned.yaml",
        "mass": 300.0,
        "wheelbase": 1.53,
        "patch_steering": {"max_rate": 0.39, "max_angle": 0.384},
        "color": "#2ca02c",
    },
    {
        "id": "ads-dv-wrong-car",
        "label": "ADS-DV Wrong Car (AMZ 190 kg)",
        "orig_yaml": "/opt/eufs/src/vehicle_models/config/DynamicBicycle/ads-dv-wrong-car.yaml",
        "mass": 190.0,
        "wheelbase": 1.53,
        "patch_steering": {"max_rate": 0.39, "max_angle": 0.52},
        "color": "#d62728",
    },
]


class DynamicsRecorderNode(Node):
    def __init__(self, mass: float):
        super().__init__("task4_dynamics_runner")
        self.mass = mass
        self.cmd_pub = self.create_publisher(AckermannDriveStamped, "/cmd", 10)
        self.flag_pub = self.create_publisher(Bool, "/driving_flag", 10)

        self.create_subscription(Clock, "/clock", self.clock_cb, 20)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 20)
        self.create_subscription(Imu, "/imu/data", self.imu_cb, 50)
        self.create_subscription(CarForces, "/plugin/force_publisher/car_forces", self.forces_cb, 20)
        self.create_subscription(WheelSpeedsStamped, "/ros_can/wheel_speeds", self.ws_cb, 50)
        self.create_subscription(CanState, "/sim/ros_can/state", self.state_cb, 20)

        self.reset_cli = self.create_client(Trigger, "/reset")
        self.mission_cli = self.create_client(SetMission, "/set_mission")

        self.reset_telemetry()

    def reset_telemetry(self):
        self.has_odom = False
        self.has_clock = False
        self.as_state = -1
        self.t_sim = 0.0
        self.x = 0.0
        self.y = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.yaw_rate = 0.0
        self.imu_ay = 0.0
        self.imu_ax = 0.0
        self.imu_wz = 0.0
        self.fy_tyre = 0.0
        self.fx_tyre = 0.0
        self.actual_steer = 0.0
        self.cmd_accel = 0.0
        self.cmd_steer = 0.0
        self.samples = []
        self.recording = False
        self.t_record0 = None
        self.prev_vy = 0.0
        self.prev_vx = 0.0
        self.prev_t = None

    def clock_cb(self, msg: Clock):
        self.t_sim = msg.clock.sec + msg.clock.nanosec * 1e-9
        self.has_clock = True

    def state_cb(self, msg: CanState):
        self.as_state = msg.as_state

    def imu_cb(self, msg: Imu):
        self.imu_ax = msg.linear_acceleration.x
        self.imu_ay = msg.linear_acceleration.y
        self.imu_wz = msg.angular_velocity.z

    def forces_cb(self, msg: CarForces):
        self.fy_tyre = (
            msg.front_left_lateral
            + msg.front_right_lateral
            + msg.rear_left_lateral
            + msg.rear_right_lateral
        )
        self.fx_tyre = (
            msg.front_left_longitudinal
            + msg.front_right_longitudinal
            + msg.rear_left_longitudinal
            + msg.rear_right_longitudinal
        )

    def ws_cb(self, msg: WheelSpeedsStamped):
        self.actual_steer = msg.speeds.steering

    def odom_cb(self, msg: Odometry):
        if not self.has_clock:
            return
        t = self.t_sim
        self.has_odom = True
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        wz = msg.twist.twist.angular.z

        ax_kin = 0.0
        ay_kin = vx * wz
        if self.prev_t is not None and (t - self.prev_t) > 1e-3:
            dt = t - self.prev_t
            ax_kin = (vx - self.prev_vx) / dt - vy * wz
            ay_kin = (vy - self.prev_vy) / dt + vx * wz

        self.prev_vx = vx
        self.prev_vy = vy
        self.prev_t = t
        self.vx = vx
        self.vy = vy
        self.yaw_rate = wz

        if self.recording:
            if self.t_record0 is None:
                self.t_record0 = t
            self.samples.append({
                "t": t - self.t_record0,
                "x": self.x,
                "y": self.y,
                "vx": vx,
                "vy": vy,
                "yaw_rate": wz,
                "ax_kin": ax_kin,
                "ay_kin": ay_kin,
                "ay_tyre": self.fy_tyre / self.mass,
                "ax_tyre": self.fx_tyre / self.mass,
                "imu_ax": self.imu_ax,
                "imu_ay": self.imu_ay,
                "imu_wz": self.imu_wz,
                "actual_steer": self.actual_steer,
                "cmd_accel": self.cmd_accel,
                "cmd_steer": self.cmd_steer,
            })

    def send_cmd(self, accel: float, steer: float):
        self.cmd_accel = float(accel)
        self.cmd_steer = float(steer)
        msg = AckermannDriveStamped()
        msg.drive.acceleration = self.cmd_accel
        msg.drive.steering_angle = self.cmd_steer
        self.cmd_pub.publish(msg)

    def spin_for_sim(self, duration_s: float, accel: float = 0.0, steer: float = 0.0):
        t_start = self.t_sim
        w0 = time.time()
        while rclpy.ok() and (self.t_sim - t_start) < duration_s and (time.time() - w0) < 15.0:
            self.send_cmd(accel, steer)
            rclpy.spin_once(self, timeout_sec=0.005)

    def reset_and_enter_driving(self):
        self.reset_telemetry()
        w0 = time.time()
        while rclpy.ok() and (not self.has_odom or not self.has_clock) and (time.time() - w0) < 10.0:
            rclpy.spin_once(self, timeout_sec=0.02)

        self.reset_cli.wait_for_service(timeout_sec=5.0)
        fut = self.reset_cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)

        # Explicitly wait until state machine reports AS_OFF (0) after /reset
        t_off0 = time.time()
        while rclpy.ok() and self.as_state != 0 and (time.time() - t_off0) < 5.0:
            self.send_cmd(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.01)
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.01)

        self.mission_cli.wait_for_service(timeout_sec=5.0)
        req = SetMission.Request()
        req.mission = 4  # AMI_TRACK_DRIVE
        fut = self.mission_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)

        # Wait until state machine enters AS_READY (1) first
        t_rdy0 = time.time()
        while rclpy.ok() and self.as_state != 1 and (time.time() - t_rdy0) < 5.0:
            self.send_cmd(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.01)

        # Wait through the ADS-DV 5.0s Ready-To-Drive timer until AS_DRIVING (2)
        t_wait0 = time.time()
        while rclpy.ok() and self.as_state != 2 and (time.time() - t_wait0) < 15.0:
            b = Bool()
            b.data = True
            self.flag_pub.publish(b)
            self.send_cmd(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.01)
        if self.as_state != 2:
            raise RuntimeError(f"Failed to enter AS_DRIVING (as_state={self.as_state})")
        self.prev_t = None

    def run_accel_75m(self):
        self.reset_and_enter_driving()
        self.samples = []
        self.t_record0 = None
        self.recording = True

        # Wait until recording captures first sample, then 0.5 s pre-launch baseline
        while rclpy.ok() and self.t_record0 is None:
            self.send_cmd(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.005)
        self.spin_for_sim(0.5, 0.0, 0.0)

        t_launch = self.t_sim - self.t_record0
        x0, y0 = self.x, self.y

        t_75m = None
        v_at_75m = 0.0
        w0 = time.time()
        while rclpy.ok() and (time.time() - w0) < 30.0:
            self.send_cmd(10.0, 0.0)  # Clamped by model's input_ranges.acceleration.max
            rclpy.spin_once(self, timeout_sec=0.005)
            dist = math.hypot(self.x - x0, self.y - y0)
            if dist >= 75.0:
                t_75m = (self.t_sim - self.t_record0) - t_launch
                v_at_75m = self.vx
                break

        # Brake cleanly without reversing
        w_brake = time.time()
        while rclpy.ok() and self.vx > 0.08 and (time.time() - w_brake) < 20.0:
            self.send_cmd(-5.2, 0.0)
            rclpy.spin_once(self, timeout_sec=0.005)
        self.spin_for_sim(0.4, 0.0, 0.0)
        self.recording = False

        s = self.samples
        accel_window = [p for p in s if (t_launch + 0.08) <= p["t"] <= (t_launch + t_75m)]
        peak_ax = max((p["ax_kin"] for p in accel_window), default=0.0)
        end_ax = accel_window[-1]["ax_kin"] if accel_window else 0.0
        max_yaw = max((abs(p["yaw_rate"]) for p in s), default=0.0)
        max_ay = max((abs(p["ay_kin"]) for p in s), default=0.0)
        stop_dist = math.hypot(self.x - x0, self.y - y0)

        metrics = {
            "t_launch": round(t_launch, 3),
            "time_0_to_75m_s": round(t_75m, 3),
            "speed_at_75m_mps": round(v_at_75m, 3),
            "peak_long_accel_mps2": round(peak_ax, 3),
            "accel_at_75m_mps2": round(end_ax, 3),
            "total_stop_dist_m": round(stop_dist, 3),
            "max_abs_yaw_rate_rads": round(max_yaw, 5),
            "max_abs_lat_accel_mps2": round(max_ay, 5),
        }
        return s, metrics

    def run_step_steer(self, target_vx: float = 10.0, step_rad: float = 0.20):
        self.reset_and_enter_driving()

        # Phase 1: Ramp smoothly to target_vx (10.0 m/s) straight ahead
        integ = 0.0
        prev_loop_t = self.t_sim
        settled_since = None
        w0 = time.time()
        while rclpy.ok() and (time.time() - w0) < 25.0:
            rclpy.spin_once(self, timeout_sec=0.005)
            dt = max(0.0, self.t_sim - prev_loop_t)
            prev_loop_t = self.t_sim
            err = target_vx - self.vx
            integ = max(-3.0, min(3.0, integ + err * dt))
            a_cmd = max(-5.0, min(5.2, 2.5 * err + 0.8 * integ))
            self.send_cmd(a_cmd, 0.0)
            if abs(err) < 0.08:
                if settled_since is None:
                    settled_since = self.t_sim
                elif (self.t_sim - settled_since) >= 1.0:
                    break
            else:
                settled_since = None

        # Start recording: 1.5 s straight steady-state at 10 m/s, then 5.5 s step steer at 0.20 rad
        self.samples = []
        self.t_record0 = None
        self.recording = True
        while rclpy.ok() and self.t_record0 is None:
            self.send_cmd(a_cmd, 0.0)
            rclpy.spin_once(self, timeout_sec=0.005)

        t_pre0 = self.t_sim
        while rclpy.ok() and (self.t_sim - t_pre0) < 1.5:
            rclpy.spin_once(self, timeout_sec=0.005)
            dt = max(0.0, self.t_sim - prev_loop_t)
            prev_loop_t = self.t_sim
            err = target_vx - self.vx
            integ = max(-3.0, min(3.0, integ + err * dt))
            a_cmd = max(-5.0, min(5.2, 2.5 * err + 0.8 * integ))
            self.send_cmd(a_cmd, 0.0)

        t_step = self.t_sim - self.t_record0
        t_step_abs = self.t_sim
        while rclpy.ok() and (self.t_sim - t_step_abs) < 5.5:
            rclpy.spin_once(self, timeout_sec=0.005)
            dt = max(0.0, self.t_sim - prev_loop_t)
            prev_loop_t = self.t_sim
            err = target_vx - self.vx
            integ = max(-4.0, min(4.0, integ + err * dt))
            a_cmd = max(-5.0, min(5.2, 3.0 * err + 1.0 * integ))
            self.send_cmd(a_cmd, step_rad)

        self.recording = False

        # Brake cleanly
        w_brake = time.time()
        while rclpy.ok() and self.vx > 0.08 and (time.time() - w_brake) < 15.0:
            self.send_cmd(-5.2, 0.0)
            rclpy.spin_once(self, timeout_sec=0.005)
        self.send_cmd(0.0, 0.0)

        s = self.samples
        ss_pts = [p for p in s if (t_step + 3.5) <= p["t"] <= (t_step + 5.4)]
        post_pts = [p for p in s if p["t"] >= t_step]

        ss_vx = float(np.mean([p["vx"] for p in ss_pts]))
        ss_vy = float(np.mean([p["vy"] for p in ss_pts]))
        ss_yaw = float(np.mean([p["yaw_rate"] for p in ss_pts]))
        ss_ay = float(np.mean([p["ay_kin"] for p in ss_pts]))
        ss_ay_tyre = float(np.mean([p["ay_tyre"] for p in ss_pts]))
        ss_beta_deg = math.degrees(math.atan2(ss_vy, ss_vx))

        peak_yaw = max((p["yaw_rate"] for p in post_pts), default=0.0)
        peak_ay = max((p["ay_kin"] for p in post_pts), default=0.0)
        yaw_overshoot_pct = ((peak_yaw - ss_yaw) / abs(ss_yaw) * 100.0) if abs(ss_yaw) > 1e-3 else 0.0

        t90_yaw = None
        t90_ay = None
        if abs(ss_yaw) > 1e-3:
            for p in post_pts:
                if p["yaw_rate"] >= 0.9 * ss_yaw:
                    t90_yaw = p["t"] - t_step
                    break
        if abs(ss_ay) > 1e-3:
            for p in post_pts:
                if p["ay_kin"] >= 0.9 * ss_ay:
                    t90_ay = p["t"] - t_step
                    break

        L = 1.53
        kus_rad_per_mps2 = ((step_rad - L * ss_yaw / ss_vx) / ss_ay) if abs(ss_ay) > 0.2 else None

        metrics = {
            "t_step_s": round(t_step, 3),
            "steady_vx_mps": round(ss_vx, 3),
            "steady_vy_mps": round(ss_vy, 3),
            "sideslip_deg": round(ss_beta_deg, 3),
            "steady_yaw_rate_rads": round(ss_yaw, 4),
            "peak_yaw_rate_rads": round(peak_yaw, 4),
            "yaw_overshoot_pct": round(yaw_overshoot_pct, 2),
            "t90_yaw_s": round(t90_yaw, 3) if t90_yaw is not None else None,
            "steady_lat_accel_mps2": round(ss_ay, 4),
            "steady_tyre_fy_over_m_mps2": round(ss_ay_tyre, 4),
            "peak_lat_accel_mps2": round(peak_ay, 4),
            "t90_lat_accel_s": round(t90_ay, 3) if t90_ay is not None else None,
            "understeer_grad_deg_per_g": round(math.degrees(kus_rad_per_mps2) * 9.81, 3)
            if kus_rad_per_mps2 is not None
            else None,
        }
        return s, metrics


def launch_sim_process(yaml_path: str, freq: float = 400.0, capture: bool = False):
    cmd = [
        "/opt/eufs/install/lib/eufs_sim2/eufs_sim2_node",
        "--ros-args",
        "--params-file",
        "/opt/eufs/install/share/eufs_sim2/config/plugin_params.yaml",
        "-p",
        f"core_params:={yaml_path}",
        "-p",
        f"frequency:={freq}",
        "-p",
        "sim_step:=0.005",
        "-r",
        "/plugin/cone_fusion/gt_cones:=/cones/lenient",
        "-r",
        "/plugin/cone_fusion/cones:=/cones",
        "-r",
        "/plugin/cone_fusion/map:=/map",
        "-r",
        "/plugin/cone_fusion/ground_truth/map:=/ground_truth/map",
        "-r",
        "/plugin/wheel_speed_plugin/wheel_speed:=/ros_can/wheel_speeds",
        "-r",
        "/plugin/vehicle_state_plugin/ground_truth/state:=/odom",
        "-r",
        "/plugin/state_publisher/ros_can/state_str:=/sim/ros_can/state_str",
        "-r",
        "/plugin/state_publisher/ros_can/state:=/sim/ros_can/state",
        "-r",
        "/complete_mission_flag:=/ros_can/mission_completed",
        "-r",
        "/fix:=/ros_can/fix",
        "-r",
        "/plugin/cone_fusion/camera/cones:=/camera/cones",
        "-r",
        "/plugin/cone_fusion/lidar_grid/cones:=/lidar_grid/cones",
        "-r",
        "/plugin/twist_publisher/twist:=/ros_can/twist",
        "-r",
        "/plugin/imu_plugin/imu/data:=/imu/data",
    ]
    if capture:
        return subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    return subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def test_unpatched_yaml_crash(yaml_path: str) -> str:
    proc = launch_sim_process(yaml_path, capture=True)
    try:
        out, _ = proc.communicate(timeout=3.0)
        return f"Exited with code {proc.returncode}: {out.strip()[-300:]}"
    except subprocess.TimeoutExpired:
        proc.terminate()
        proc.wait()
        return "Did not crash"


def prepare_patched_yaml(cfg: dict, out_dir: Path) -> str:
    if cfg["patch_steering"] is None:
        return cfg["orig_yaml"]
    text = Path(cfg["orig_yaml"]).read_text()
    st = cfg["patch_steering"]
    patch = f"\nsteering:\n  max_rate: {st['max_rate']}\n  max_angle: {st['max_angle']}\n"
    out_file = out_dir / f"{cfg['id']}-patched.yaml"
    out_file.write_text(text + patch)
    return str(out_file)


def generate_plots(accel_data: dict, step_data: dict, out_dir: Path):
    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3})

    # 1. 75 m Acceleration Comparison across all 4 models
    fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
    for cfg in MODEL_CONFIGS:
        mid = cfg["id"]
        s = accel_data[mid]["samples"]
        t0 = accel_data[mid]["metrics"]["t_launch"]
        t = [p["t"] - t0 for p in s]
        axes[0].plot(t, [p["vx"] for p in s], label=cfg["label"], color=cfg["color"], lw=2)
        axes[1].plot(t, [p["ax_kin"] for p in s], label=cfg["label"], color=cfg["color"], lw=1.8)
        axes[2].plot(t, [math.hypot(p["x"], p["y"]) for p in s], label=cfg["label"], color=cfg["color"], lw=2)

    axes[0].set_ylabel("Forward Speed $v_x$ (m/s)")
    axes[0].set_title("Task 4 — 75 m Straight-Line Acceleration from Rest (All 4 Vehicle Presets)")
    axes[0].legend(loc="upper right")
    axes[1].set_ylabel("Longitudinal Accel $a_x$ (m/s²)")
    axes[2].axhline(75.0, color="black", ls="--", lw=1.2, label="75 m Finish Line")
    axes[2].set_ylabel("Distance Travelled (m)")
    axes[2].set_xlabel("Simulation Time Since Launch $t - t_0$ (s)")
    axes[2].legend(loc="lower right")
    fig.tight_layout()
    fig.savefig(out_dir / "task4_accel_75m_comparison.png", dpi=160)
    plt.close(fig)

    # 2. Step Steer (0.20 rad at 10 m/s) Comparison across all 4 models
    fig, axes = plt.subplots(4, 1, figsize=(11, 11), sharex=True)
    for cfg in MODEL_CONFIGS:
        mid = cfg["id"]
        s = step_data[mid]["samples"]
        ts = step_data[mid]["metrics"]["t_step_s"]
        t = [p["t"] - ts for p in s]
        axes[0].plot(t, [p["actual_steer"] for p in s], label=cfg["label"], color=cfg["color"], lw=1.5, alpha=0.85)
        axes[1].plot(t, [p["vx"] for p in s], label=cfg["label"], color=cfg["color"], lw=1.8)
        axes[2].plot(t, [p["yaw_rate"] for p in s], label=cfg["label"], color=cfg["color"], lw=2.0)
        axes[3].plot(t, [p["ay_kin"] for p in s], label=cfg["label"], color=cfg["color"], lw=2.0)

    s0 = step_data["ads-dv-calculated"]["samples"]
    ts0 = step_data["ads-dv-calculated"]["metrics"]["t_step_s"]
    axes[0].plot([p["t"] - ts0 for p in s0], [p["cmd_steer"] for p in s0], "k--", lw=1.5, label="Commanded Step (0.20 rad)")
    axes[2].axhline(10.0 * math.tan(0.20) / 1.53, color="gray", ls=":", lw=1.4, label="Neutral Kinematic $\\dot{\\psi} = 1.325$ rad/s")
    axes[3].axhline(100.0 * math.tan(0.20) / 1.53, color="gray", ls=":", lw=1.4, label="Neutral Kinematic $a_y = 13.25$ m/s²")

    axes[0].set_ylabel("Steering Angle (rad)")
    axes[0].set_title("Task 4 — Step Steer (0.20 rad) at Steady 10 m/s Across All 4 Vehicle Presets")
    axes[0].legend(loc="lower right", fontsize=8.5)
    axes[1].set_ylabel("Forward Speed $v_x$ (m/s)")
    axes[1].set_ylim(8.0, 12.0)
    axes[2].set_ylabel("Yaw Rate $\\dot{\\psi}$ (rad/s)")
    axes[2].legend(loc="lower right", fontsize=8.5)
    axes[3].set_ylabel("Lateral Accel $a_y$ (m/s²)")
    axes[3].set_xlabel("Simulation Time Relative to Steering Step $t - t_{\\mathrm{step}}$ (s)")
    axes[3].legend(loc="lower right", fontsize=8.5)
    fig.tight_layout()
    fig.savefig(out_dir / "task4_step_steer_comparison.png", dpi=160)
    plt.close(fig)

    # 3. Clean Physics vs Raw 200 Hz Noisy IMU Overlay (Default Model Step Steer)
    fig, axes = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    s_def = step_data["ads-dv-calculated"]["samples"]
    ts_def = step_data["ads-dv-calculated"]["metrics"]["t_step_s"]
    t_def = [p["t"] - ts_def for p in s_def]
    axes[0].plot(t_def, [p["imu_wz"] for p in s_def], color="#aec7e8", lw=1.0, alpha=0.8, label="Noisy IMU `/imu/data.angular_velocity.z` (σ = 1.0 rad/s)")
    axes[0].plot(t_def, [p["yaw_rate"] for p in s_def], color="#1f77b4", lw=2.2, label="Clean Ground Truth `/odom.twist.twist.angular.z`")
    axes[0].set_ylabel("Yaw Rate (rad/s)")
    axes[0].set_title("Default Model (`ads-dv-calculated`) Step Steer: Clean Physics vs. Noisy `/imu/data`")
    axes[0].legend(loc="upper left")

    axes[1].plot(t_def, [p["imu_ay"] for p in s_def], color="#ffbb78", lw=1.0, alpha=0.8, label="Noisy IMU `/imu/data.linear_acceleration.y` (σ = 1.0 m/s²)")
    axes[1].plot(t_def, [p["ay_kin"] for p in s_def], color="#d62728", lw=2.2, label="Clean Centripetal $a_y = \\dot{v}_y + v_x \\dot{\\psi}$")
    axes[1].plot(t_def, [p["ay_tyre"] for p in s_def], color="#2ca02c", ls="--", lw=1.8, label="Tyre Lateral Force $F_y / m$ (`CarForces`)")
    axes[1].set_ylabel("Lateral Acceleration (m/s²)")
    axes[1].set_xlabel("Simulation Time Relative to Steering Step $t - t_{\\mathrm{step}}$ (s)")
    axes[1].legend(loc="upper left")
    fig.tight_layout()
    fig.savefig(out_dir / "task4_imu_vs_clean_dynamics.png", dpi=160)
    plt.close(fig)

    # 4. Top-Down X-Y Cornering Trajectories During Step Steer
    fig, ax = plt.subplots(figsize=(8.5, 7.5))
    for cfg in MODEL_CONFIGS:
        mid = cfg["id"]
        s = step_data[mid]["samples"]
        ts = step_data[mid]["metrics"]["t_step_s"]
        pts = [p for p in s if p["t"] >= ts]
        x0, y0 = pts[0]["x"], pts[0]["y"]
        ax.plot([p["x"] - x0 for p in pts], [p["y"] - y0 for p in pts], label=cfg["label"], color=cfg["color"], lw=2.2)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("ΔX from Step Point (m)")
    ax.set_ylabel("ΔY from Step Point (m)")
    ax.set_title("Task 4 — Top-Down Trajectory After 0.20 rad Step Steer at 10 m/s (5.5 s Window)")
    ax.legend()
    fig.tight_layout()
    fig.savefig(out_dir / "task4_step_steer_trajectories.png", dpi=160)
    plt.close(fig)


def main():
    out_dir = Path("/tmp/task4_out")
    yaml_dir = out_dir / "patched_yamls"
    out_dir.mkdir(parents=True, exist_ok=True)
    yaml_dir.mkdir(parents=True, exist_ok=True)

    crash_results = {}
    for cfg in MODEL_CONFIGS:
        if cfg["patch_steering"] is not None:
            print(f"[Check] Testing out-of-the-box unpatched YAML for {cfg['id']}...", flush=True)
            crash_results[cfg["id"]] = test_unpatched_yaml_crash(cfg["orig_yaml"])
            print(f"  -> {crash_results[cfg['id']]}", flush=True)

    rclpy.init()
    accel_results = {}
    step_results = {}

    for cfg in MODEL_CONFIGS:
        mid = cfg["id"]
        yaml_path = prepare_patched_yaml(cfg, yaml_dir)
        freq = 200.0 if mid == "ads-dv-calculated" else 600.0
        print(f"\n=== Running Model: {cfg['label']} ({yaml_path}) at {freq} Hz ===", flush=True)
        sim_proc = launch_sim_process(yaml_path, freq=freq, capture=False)
        time.sleep(1.0)

        bag_proc = None
        if mid == "ads-dv-calculated":
            bag_dir = out_dir / "bags"
            bag_dir.mkdir(parents=True, exist_ok=True)
            bag_path = bag_dir / "task4_default_dynamics"
            if bag_path.exists():
                subprocess.run(["rm", "-rf", str(bag_path)], check=False)
            bag_proc = subprocess.Popen([
                "ros2", "bag", "record", "-s", "mcap", "--use-sim-time",
                "-o", str(bag_path),
                "/clock", "/cmd", "/odom", "/imu/data", "/ros_can/wheel_speeds",
                "/plugin/force_publisher/car_forces", "/sim/ros_can/state"
            ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            time.sleep(0.8)

        runner = DynamicsRecorderNode(mass=cfg["mass"])
        try:
            a_samples, a_metrics = runner.run_accel_75m()
            print(f"  [75m Accel] {a_metrics}", flush=True)
            s_samples, s_metrics = runner.run_step_steer(target_vx=10.0, step_rad=0.20)
            print(f"  [Step Steer] {s_metrics}", flush=True)

            accel_results[mid] = {"samples": a_samples, "metrics": a_metrics}
            step_results[mid] = {"samples": s_samples, "metrics": s_metrics}
        finally:
            runner.destroy_node()
            if bag_proc is not None:
                bag_proc.send_signal(signal.SIGINT)
                try:
                    bag_proc.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    bag_proc.kill()
            sim_proc.terminate()
            try:
                sim_proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                sim_proc.kill()
            time.sleep(0.4)

    rclpy.shutdown()

    generate_plots(accel_results, step_results, out_dir)

    summary = {
        "out_of_box_yaml_check": crash_results,
        "accel_75m": {k: v["metrics"] for k, v in accel_results.items()},
        "step_steer_10mps": {k: v["metrics"] for k, v in step_results.items()},
    }
    (out_dir / "task4_summary.json").write_text(json.dumps(summary, indent=2))
    print("\n=== TASK 4 COMPLETE! Summary saved to /tmp/task4_out/task4_summary.json ===", flush=True)


if __name__ == "__main__":
    main()
